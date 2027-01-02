#include <malloy/formula/formula.hpp>

#include <algorithm>
#include <array>
#include <charconv>
#include <cmath>
#include <system_error>
#include <utility>

#include <malloy/formula/detail/text.hpp>

// Units: reading them, writing them, and working with their powers.
namespace malloy::formula
{
namespace
{
using math::Real;

constexpr Real unit_rounding = 1e-9;

struct Known
{
    const char* text;
    Unit unit; // powers of m, kg, s, C, K
};
constexpr std::array<Known, 12> known_units{{
    {"m", {1, 0, 0, 0, 0}},
    {"kg", {0, 1, 0, 0, 0}},
    {"s", {0, 0, 1, 0, 0}},
    {"C", {0, 0, 0, 1, 0}},
    {"K", {0, 0, 0, 0, 1}},
    {"N", {1, 1, -2, 0, 0}},
    {"J", {2, 1, -2, 0, 0}},
    {"W", {2, 1, -3, 0, 0}},
    {"Pa", {-1, 1, -2, 0, 0}},
    {"V", {2, 1, -2, -1, 0}},
    {"A", {0, 0, -1, 1, 0}},
    {"Hz", {0, 0, -1, 0, 0}},
}};
// What people call a few compound units. Hz is missing: 1/s is a rate of many kinds.
constexpr std::array<Known, 9> nice_units{{
    {"N", {1, 1, -2, 0, 0}},
    {"J", {2, 1, -2, 0, 0}},
    {"W", {2, 1, -3, 0, 0}},
    {"Pa", {-1, 1, -2, 0, 0}},
    {"V", {2, 1, -2, -1, 0}},
    {"A", {0, 0, -1, 1, 0}},
    {"N/m", {0, 1, -2, 0, 0}},
    {"N s/m", {0, 1, -1, 0, 0}},
    {"Pa s", {-1, 1, -1, 0, 0}},
}};

std::string plain_number(Real value)
{
    std::array<char, 40> digits{};
    const auto end = std::to_chars(digits.data(), digits.data() + digits.size(), value);
    return {digits.data(), end.ptr};
}

class UnitReader
{
public:
    explicit UnitReader(std::string_view text) : text_{text} {}

    std::variant<Unit, Problem> read()
    {
        if (text_.size() > max_unit_text)
        {
            fail(max_unit_text, text_.size() - max_unit_text,
                 "A unit can have at most " + std::to_string(max_unit_text) + " characters.");
            return *problem_;
        }
        skip();
        if (at_ == text_.size())
        {
            return Unit{};
        }
        const Unit out = product(false);
        if (at_ < text_.size()) // product() stops at nothing else
        {
            fail(at_, 1, "This bracket closes nothing.");
        }
        if (!std::all_of(detail::bases.begin(), detail::bases.end(),
                         [&](Real Unit::*base)
                         { return std::abs(out.*base) <= detail::max_exponent; }))
        {
            fail(0, text_.size(), "This unit has a power above 100.");
        }
        if (problem_)
        {
            return *problem_;
        }
        return out;
    }

private:
    void skip()
    {
        while (at_ < text_.size() && detail::is_space(text_[at_]))
        {
            ++at_;
        }
    }
    // The first problem is the one that is told.
    void fail(std::size_t at, std::size_t length, std::string say)
    {
        if (!problem_)
        {
            problem_ = Problem{at, length, std::move(say)};
        }
    }
    // What is at the place where the reading stopped. At the end there is nothing.
    std::size_t length_here() const
    {
        return at_ < text_.size() ? detail::character(text_, at_).size() : 0;
    }

    // Terms with spaces, * and / between them.
    Unit product(bool in_brackets)
    {
        Unit out = term(in_brackets);
        bool divided = false;
        while (!problem_)
        {
            skip();
            if (at_ == text_.size() || text_[at_] == ')')
            {
                return out;
            }
            if (text_[at_] == '/')
            {
                ++at_;
                divided = true;
                out = over(out, term(in_brackets));
                continue;
            }
            if (divided)
            {
                fail(at_, length_here(),
                     "It is not clear what is below the line in this unit. Use brackets, as in "
                     "J/(kg K).");
                return out;
            }
            at_ += text_[at_] == '*' ? 1 : 0;
            out = times(out, term(in_brackets));
        }
        return out;
    }

    Unit term(bool in_brackets)
    {
        skip();
        if (at_ < text_.size() && text_[at_] == '(' && !in_brackets)
        {
            const std::size_t open = at_++;
            const Unit inside = product(true);
            if (at_ == text_.size())
            {
                fail(open, 1, "This bracket is never closed.");
            }
            at_ += problem_ ? 0 : 1;
            return inside;
        }
        if (at_ < text_.size() && text_[at_] == '1' &&
            (at_ + 1 == text_.size() ||
             (!detail::is_digit(text_[at_ + 1]) && text_[at_ + 1] != '.')))
        {
            ++at_;
            return {};
        }
        const std::size_t from = at_;
        while (at_ < text_.size() && detail::is_letter(text_[at_]))
        {
            ++at_;
        }
        const std::string_view name = text_.substr(from, at_ - from);
        if (name.empty())
        {
            fail(from, length_here(), "A unit is missing here.");
            return {};
        }
        const auto known = std::find_if(known_units.begin(), known_units.end(),
                                        [&](const Known& k) { return name == k.text; });
        if (known == known_units.end())
        {
            fail(from, name.size(),
                 "There is no unit " + std::string{name} +
                     ". Use m, kg, s, C, K, N, J, W, Pa, V, A or Hz.");
            return {};
        }
        skip();
        if (at_ == text_.size() || text_[at_] != '^')
        {
            return known->unit;
        }
        ++at_;
        skip();
        Real exponent = 0.0;
        const auto [end, error] =
            std::from_chars(text_.data() + at_, text_.data() + text_.size(), exponent);
        if (error != std::errc{} || !(std::abs(exponent) <= detail::max_exponent))
        {
            fail(at_, length_here(), "A power of at most 100 belongs after ^.");
            return {};
        }
        at_ = static_cast<std::size_t>(end - text_.data());
        return power(known->unit, exponent);
    }

    std::string_view text_;
    std::size_t at_{0};
    std::optional<Problem> problem_;
};
} // namespace

bool same(const Unit& a, const Unit& b)
{
    return std::all_of(detail::bases.begin(), detail::bases.end(), [&](Real Unit::*base)
                       { return std::abs(a.*base - b.*base) <= unit_rounding; });
}
bool has_none(const Unit& unit) { return same(unit, Unit{}); }

Unit times(const Unit& a, const Unit& b)
{
    return {a.m + b.m, a.kg + b.kg, a.s + b.s, a.C + b.C, a.K + b.K};
}
Unit over(const Unit& a, const Unit& b) { return times(a, power(b, -1.0)); }
Unit power(const Unit& a, Real exponent)
{
    return {a.m * exponent, a.kg * exponent, a.s * exponent, a.C * exponent, a.K * exponent};
}

std::variant<Unit, Problem> parse_unit(std::string_view text) { return UnitReader{text}.read(); }

std::string to_text(const Unit& unit)
{
    for (const Known& nice : nice_units)
    {
        if (same(unit, nice.unit))
        {
            return nice.text;
        }
    }
    constexpr std::array<const char*, 5> base_names{"kg", "m", "s", "C", "K"};
    std::string above;
    std::string below;
    int count_below = 0;
    for (std::size_t i = 0; i < detail::bases.size(); ++i)
    {
        const Real exact = unit.*detail::bases[i];
        // A whole power that came out a rounding beside it is written whole.
        const Real whole = std::round(exact);
        const Real e = std::abs(exact - whole) <= unit_rounding ? whole : exact;
        if (e == 0.0)
        {
            continue;
        }
        std::string& side = e > 0.0 ? above : below;
        count_below += e > 0.0 ? 0 : 1;
        side += side.empty() ? "" : " ";
        side += base_names[i];
        if (std::abs(e) != 1.0)
        {
            side += "^" + plain_number(std::abs(e));
        }
    }
    if (below.empty())
    {
        return above;
    }
    return (above.empty() ? "1" : above) + "/" + (count_below > 1 ? "(" + below + ")" : below);
}
} // namespace malloy::formula
