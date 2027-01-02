// libFuzzer entry point for malloy_formula (ADR 0027): the text of a typed formula and of
// a unit, both of which may come out of a scene file that somebody else made. Build and
// run it with the recipe in fuzz/parse_scenario_fuzzer.cpp; it is `malloy_formula_fuzzer`
// there. It needs no seeds:
//
//   cmake -E make_directory out/fuzz/formula_corpus
//   out/fuzz/malloy_formula_fuzzer out/fuzz/formula_corpus -dict=fuzz/formula.dict
//         -max_total_time=60 -timeout=10 -artifact_prefix=out/fuzz/
//
// Each input is read as a formula with units, as one without, and as a unit. What is
// promised of each, checked on every input, is:
//
//   - a refusal is a short text in printable ASCII, about a part that lies in the input;
//   - what is accepted is printable ASCII and tabs, and keeps to the limits;
//   - what is right with units is right without them, and gives the same;
//   - a value is the same to the bit with slopes and without, and what is not used has no
//     slope;
//   - a unit comes back from its own text.

#include <array>
#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <string>
#include <string_view>
#include <variant>
#include <vector>

#include <malloy/formula/formula.hpp>

namespace
{
namespace formula = malloy::formula;
using malloy::math::Real;

[[noreturn]] void fail(const char* why)
{
    std::fprintf(stderr, "formula_fuzzer: %s\n", why);
    __builtin_trap();
}

const std::vector<formula::Name>& names()
{
    static const std::vector<formula::Name> all{
        {"d", {1, 0, 0, 0, 0}},  {"rest", {1, 0, 0, 0, 0}}, {"v", {1, 0, -1, 0, 0}},
        {"k", {0, 1, -2, 0, 0}}, {"t", {0, 0, 1, 0, 0}},    {"x", {}},
        {"y", {}}};
    return all;
}

// Values at which something goes wrong more often than elsewhere.
constexpr std::array<Real, 10> odd{0.0, -0.0, 1.0, -1.0, 0.5, 1e-300, 1e300, 3.7, -42.0, 1e9};

bool printable(std::string_view text, bool tabs)
{
    for (const char c : text)
    {
        if ((c < 0x20 || c > 0x7E) && !(tabs && c == '\t'))
        {
            return false;
        }
    }
    return true;
}

void check(const formula::Problem& problem, std::string_view text)
{
    if (problem.at > text.size() || problem.length > text.size() - problem.at)
    {
        fail("a refusal is about a place outside the text");
    }
    if (problem.text.empty() || problem.text.size() > 500 || !printable(problem.text, false))
    {
        fail("a refusal is not a short printable text");
    }
}

bool same_value(Real a, Real b)
{
    return std::bit_cast<std::uint64_t>(a) == std::bit_cast<std::uint64_t>(b) ||
           (std::isnan(a) && std::isnan(b));
}

void check(const formula::Formula& one, std::string_view text, const std::vector<Real>& values)
{
    if (one.text() != text || !printable(text, true))
    {
        fail("a formula does not keep its text, or the text cannot be printed");
    }
    if (text.size() > formula::max_text || one.operations() > formula::max_operations)
    {
        fail("a formula is over a limit");
    }
    std::vector<Real> slopes(values.size(), 1.0);
    if (!same_value(one.value(values), one.value(values, slopes)))
    {
        fail("a value is another one when the slopes are asked for");
    }
    for (std::size_t i = 0; i < slopes.size(); ++i)
    {
        if (!one.uses(i) && slopes[i] != 0.0)
        {
            fail("a name that is not used has a slope");
        }
    }
}
} // namespace

extern "C" int LLVMFuzzerTestOneInput(const std::uint8_t* data, std::size_t size)
{
    if (size > formula::max_text + 50)
    {
        return -1; // the limit has been met, and more only makes the inputs long
    }
    const std::string text(reinterpret_cast<const char*>(data), size);
    std::vector<Real> values;
    std::size_t from = size;
    for (const char c : text)
    {
        from = from * 31 + static_cast<unsigned char>(c);
    }
    for (std::size_t i = 0; i < names().size(); ++i)
    {
        values.push_back(odd[(from >> (4 * i)) % odd.size()]);
    }

    const auto with_units = formula::compile(text, names());
    const auto without = formula::compile(text, names(), {}, false);
    for (const auto* const read : {&with_units, &without})
    {
        if (const auto* const problem = std::get_if<formula::Problem>(read))
        {
            check(*problem, text);
        }
        else
        {
            check(std::get<formula::Formula>(*read), text, values);
        }
    }
    if (const auto* const one = std::get_if<formula::Formula>(&with_units))
    {
        const auto* const plain = std::get_if<formula::Formula>(&without);
        if (plain == nullptr || !same_value(one->value(values), plain->value(values)))
        {
            fail("a formula with units is another one without them");
        }
    }

    const auto unit = formula::parse_unit(text);
    if (const auto* const problem = std::get_if<formula::Problem>(&unit))
    {
        check(*problem, text);
    }
    else
    {
        const std::string written = formula::to_text(std::get<formula::Unit>(unit));
        const auto again = formula::parse_unit(written);
        if (!std::holds_alternative<formula::Unit>(again) ||
            !formula::same(std::get<formula::Unit>(again), std::get<formula::Unit>(unit)))
        {
            fail("a unit does not come back from its own text");
        }
    }
    return 0;
}
