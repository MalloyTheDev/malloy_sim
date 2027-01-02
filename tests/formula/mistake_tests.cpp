#include <test_check.hpp>

#include <array>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <optional>
#include <string>
#include <utility>
#include <variant>
#include <vector>

#include <malloy/formula/formula.hpp>

// Units, and what is said about a text that is no formula.
namespace
{
namespace formula = malloy::formula;
using formula::Name;
using formula::Problem;
using formula::Unit;
using malloy::math::Real;

Unit unit_of(const std::string& text)
{
    const auto read = formula::parse_unit(text);
    if (const Problem* const problem = std::get_if<Problem>(&read))
    {
        std::cerr << "the unit " << text << " was refused: " << problem->text << '\n';
        return {99, 99, 99, 99, 99}; // equal to none
    }
    return std::get<Unit>(read);
}

const std::vector<Name>& things()
{
    static const std::vector<Name> names{
        {"distance", {1, 0, 0, 0, 0}}, {"speed", {1, 0, -1, 0, 0}}, {"k", {0, 1, -2, 0, 0}},
        {"rest", {1, 0, 0, 0, 0}},     {"rho", {-3, 1, 0, 0, 0}},   {"area", {2, 0, 0, 0, 0}},
        {"angle", {}},                 {"time", {0, 0, 1, 0, 0}},   {"B", {4, 1, -2, 0, 0}},
        {"g1", {3.1, 1, -2, 0, 0}}};
    return names;
}
constexpr Unit newton{1, 1, -2, 0, 0};

std::string error_of(const std::string& text, const std::vector<Name>& names,
                     const std::optional<Unit>& wanted = {}, bool units = true)
{
    const auto read = formula::compile(text, names, wanted, units);
    const Problem* const problem = std::get_if<Problem>(&read);
    return problem != nullptr ? problem->text : "";
}

bool printable(const std::string& text)
{
    for (const char c : text)
    {
        if (c < 0x20 || c > 0x7E)
        {
            return false;
        }
    }
    return true;
}

struct Mistake
{
    std::string text;
    std::string sentence;
    std::size_t at;
    std::size_t length;
};

int expect(const std::vector<Mistake>& all, const std::vector<Name>& names,
           const std::optional<Unit>& wanted = {})
{
    for (const Mistake& m : all)
    {
        const auto read = formula::compile(m.text, names, wanted);
        const Problem* const problem = std::get_if<Problem>(&read);
        if (problem == nullptr)
        {
            std::cerr << m.text << " was taken\n";
            return 1;
        }
        if (problem->text != m.sentence || problem->at != m.at || problem->length != m.length)
        {
            std::cerr << m.text << " said: " << problem->text << " (" << problem->at << ", "
                      << problem->length << ")\n";
            return 1;
        }
    }
    return 0;
}

// The named units by their definitions in the SI, and what else a unit can look like.
int test_units()
{
    using formula::same;
    const std::vector<std::pair<std::string, Unit>> read{
        {"m", {1, 0, 0, 0, 0}},
        {"kg", {0, 1, 0, 0, 0}},
        {"s", {0, 0, 1, 0, 0}},
        {"C", {0, 0, 0, 1, 0}},
        {"K", {0, 0, 0, 0, 1}},
        {"N", unit_of("kg m/s^2")},
        {"J", unit_of("kg m^2/s^2")},
        {"W", unit_of("kg m^2/s^3")},
        {"Pa", unit_of("kg/(m s^2)")},
        {"V", unit_of("kg m^2/(s^2 C)")},
        {"A", unit_of("C/s")},
        {"Hz", unit_of("1/s")},
        {"N/m", {0, 1, -2, 0, 0}},
        {"m/s", {1, 0, -1, 0, 0}},
        {"m/s/s", {1, 0, -2, 0, 0}},
        {"kg/m^3", {-3, 1, 0, 0, 0}},
        {"J/(kg K)", {2, 0, -2, 0, -1}},
        {"N s/m", {0, 1, -1, 0, 0}},
        {"N*s/m", {0, 1, -1, 0, 0}},
        {" N\ts / m ", {0, 1, -1, 0, 0}},
        {"(N s)/(m)", {0, 1, -1, 0, 0}},
        {"1/s", {0, 0, -1, 0, 0}},
        {"m^2.1", {2.1, 0, 0, 0, 0}},
        {"m^-1", {-1, 0, 0, 0, 0}},
        {"m ^ 2", {2, 0, 0, 0, 0}},
        {"m^100", {100, 0, 0, 0, 0}},
        {"", {}},
        {"1", {}},
        {" ", {}},
    };
    for (const auto& [text, unit] : read)
    {
        if (!same(unit_of(text), unit))
        {
            std::cerr << "the unit " << text << " was read wrongly\n";
            return 1;
        }
    }

    const std::vector<std::pair<std::string, std::string>> written{
        {"kg m/s^2", "N"},         {"N m", "J"},
        {"J/s", "W"},              {"N/m^2", "Pa"},
        {"J/C", "V"},              {"C/s", "A"},
        {"kg/s^2", "N/m"},         {"kg/s", "N s/m"},
        {"kg/(m s)", "Pa s"},      {"N m^3", "kg m^4/s^2"},
        {"J/(kg K)", "m^2/(s^2 K)"}, {"Hz", "1/s"},
        {"m^2.1", "m^2.1"},        {"1/(m s)", "1/(m s)"},
        {"1", ""},
    };
    for (const auto& [from, to] : written)
    {
        MALLOY_CHECK_EQ(formula::to_text(unit_of(from)), to);
    }
    // A power that comes out a rounding beside a whole one is written whole.
    MALLOY_CHECK_EQ(formula::to_text(formula::power(formula::power(unit_of("m"), 1.0 / 3.0), 3.0)),
                    std::string{"m"});
    MALLOY_CHECK_EQ(formula::to_text({1.0 + 1e-12, 1e-12, 0, 0, 0}), std::string{"m"});

    // Every unit comes back from its text.
    for (int i = 0; i < 4000; ++i)
    {
        const auto e = [&](int k)
        {
            return ((i * 37 + k * 101) % 23 - 11) / (i % 3 == 0 ? 10.0 : 2.0) * ((i >> k) & 1);
        };
        const Unit u{e(0), e(1), e(2), e(3), e(4)};
        MALLOY_CHECK_TRUE(same(unit_of(formula::to_text(u)), u));
    }

    MALLOY_CHECK_FALSE(same({1, 0, 0, 0, 0}, {1.00001, 0, 0, 0, 0}));
    for (std::size_t i = 0; i < 5; ++i) // no power is left out of the comparison
    {
        std::array<Real, 5> one{};
        one[i] = 1.0;
        MALLOY_CHECK_FALSE(formula::has_none({one[0], one[1], one[2], one[3], one[4]}));
    }
    return 0;
}

int test_bad_units()
{
    const std::string kinds = "Use m, kg, s, C, K, N, J, W, Pa, V, A or Hz.";
    for (const Mistake& m : std::vector<Mistake>{
             {"km", "There is no unit km. " + kinds, 0, 2},
             {"N/mm", "There is no unit mm. " + kinds, 2, 2},
             {"J/kg K",
              "It is not clear what is below the line in this unit. Use brackets, as in J/(kg K).", 5,
              1},
             {"N/m*s",
              "It is not clear what is below the line in this unit. Use brackets, as in J/(kg K).", 3,
              1},
             {"m^", "A power of at most 100 belongs after ^.", 2, 0},
             {"m^x", "A power of at most 100 belongs after ^.", 2, 1},
             {"m^101", "A power of at most 100 belongs after ^.", 2, 1},
             {"m^nan", "A power of at most 100 belongs after ^.", 2, 1},
             {"m^-inf", "A power of at most 100 belongs after ^.", 2, 1},
             {"m^60 m^60", "This unit has a power above 100.", 0, 9},
             {"/s", "A unit is missing here.", 0, 1},
             {"m/", "A unit is missing here.", 2, 0},
             {"2 m", "A unit is missing here.", 0, 1},
             {"1.5 m", "A unit is missing here.", 0, 1},
             {"m^2^2", "A unit is missing here.", 3, 1},
             {"((m))", "A unit is missing here.", 1, 1},
             {"\xC2\xB5m", "A unit is missing here.", 0, 2},
             {"m/s \xC2\xB0",
              "It is not clear what is below the line in this unit. Use brackets, as in J/(kg K).", 4,
              2},
             {"(m", "This bracket is never closed.", 0, 1},
             {"m)", "This bracket closes nothing.", 1, 1},
             {"m)x", "This bracket closes nothing.", 1, 1},
             {std::string(200, ' ') + "m", "A unit can have at most 200 characters.", 200, 1}})
    {
        const auto read = formula::parse_unit(m.text);
        const Problem* const problem = std::get_if<Problem>(&read);
        MALLOY_CHECK_TRUE(problem != nullptr);
        if (problem->text != m.sentence || problem->at != m.at || problem->length != m.length)
        {
            std::cerr << m.text << " said: " << problem->text << " (" << problem->at << ", "
                      << problem->length << ")\n";
            return 1;
        }
    }
    return 0;
}

int test_units_of_formulas()
{
    for (const char* const good :
         {"-k * (distance - rest)", "-0.5 * rho * area * speed^2", "-B / distance^3", "0", "-0",
          "-g1 / distance^2.1", "k * distance * sin(angle)", "k * sqrt(distance * rest)",
          "k * sqrt(distance^2)", "if(distance > rest, k * rest, 0)",
          "if(distance > 0, 0, k * rest)", "k * max(distance - rest, 0)",
          "k * clamp(distance, 0, rest)", "k * distance * (distance / rest)^angle",
          "k * distance * exp(-distance / rest)", "k * rest * (angle + 1)", "k * abs(distance)",
          "k * (0 + distance)", "k * rest * atan2(distance, rest)",
          "k * distance * 2^(distance / rest)", "k * distance^(1/2) * rest^0.5",
          "k * min(0, distance)", "k * distance * 0^angle",
          "min(0, 0)", "clamp(0, 0, k * distance)", "k * distance + max(0, 0)"})
    {
        MALLOY_CHECK_EQ(error_of(good, things(), newton), std::string{});
    }
    if (expect({{"distance + speed",
                 "distance is in m and speed is in m/s, so they can't be added.", 0, 16},
                {"0 + distance + speed",
                 "0 + distance is in m and speed is in m/s, so they can't be added.", 0, 20},
                {"k * (distance - speed * 2)",
                 "distance is in m and speed * 2 is in m/s, so they can't be subtracted.", 5, 20},
                {"distance - 2",
                 "distance is in m and 2 has no unit, so they can't be subtracted. Give 2 a name and "
                 "the unit m.",
                 0, 12},
                {"2 + 3\t+ distance",
                 "2 + 3 has no unit and distance is in m, so they can't be added. Give 2 + 3 a name "
                 "and the unit m.",
                 0, 16},
                {"(1\t+ 2) - distance",
                 "(1 + 2) has no unit and distance is in m, so they can't be subtracted. Give (1 + 2) "
                 "a name and the unit m.",
                 0, 18},
                {"sin(distance)", "sin needs a number without a unit, and distance is in m.", 4, 8},
                {"2^distance", "A power needs a number without a unit, and distance is in m.", 2, 8},
                {"distance^angle",
                 "distance is in m, so its power has to be a plain number, such as 2 or 2.1.", 0, 14},
                {"if(distance > speed, 1, 2)",
                 "distance is in m and speed is in m/s, so they can't be compared.", 3, 16},
                {"min(distance, time)",
                 "distance is in m and time is in s, so they can't be used together here.", 4, 14},
                {"if(distance > 0, distance, time)",
                 "distance is in m and time is in s, so they can't be used together here.", 17, 14},
                {"clamp(distance, 0, time)",
                 "distance is in m and time is in s, so they can't be used together here.", 6, 17},
                {"clamp(0, distance, 1)",
                 "distance is in m and 1 has no unit, so they can't be used together here. Give 1 a "
                 "name and the unit m.",
                 9, 11},
                {"distance^60 * distance^60",
                 "The unit of distance^60 * distance^60 has a power above 100.", 0, 25},
                {"distance^101", "The unit of distance^101 has a power above 100.", 0, 12},
                {"distance + area * distance * distance / rest / (rest)",
                 "distance is in m and area * distance * di...ance / rest / (rest) is in m^2, so "
                 "they can't be added.",
                 0, 53}},
               things()) != 0 ||
        expect({{"k * distance", "The formula gives N, and it should give m.", 0, 12}}, things(),
               Unit{1, 0, 0, 0, 0}) != 0 ||
        expect({{"3", "The formula gives a number without a unit, and it should give N.", 0, 1},
                {" 0 * distance ", "The formula gives m, and it should give N.", 1, 12}},
               things(), newton) != 0 ||
        expect({{"speed", "The formula gives m/s, and it should give a number without a unit.", 0,
                 5}},
               things(), Unit{}) != 0)
    {
        return 1;
    }
    // Wrong with units, and right in a scene that has none.
    for (const char* const bad :
         {"exp(speed)", "log(distance)", "cos(time)", "tan(area)", "atan2(distance, speed)",
          "clamp(distance, 0, 1)", "max(1, distance)", "distance^2 + distance",
          "distance^distance", "distance^60 * distance^60"})
    {
        MALLOY_CHECK_FALSE(error_of(bad, things()).empty());
        MALLOY_CHECK_EQ(error_of(bad, things(), newton, false), std::string{});
    }
    const auto unit = [](const char* text, bool units)
    {
        const auto read = formula::compile(text, things(), {}, units);
        const formula::Formula* const one = std::get_if<formula::Formula>(&read);
        return one != nullptr ? one->unit() : Unit{99, 99, 99, 99, 99};
    };
    MALLOY_CHECK_TRUE(formula::same(unit("-B / distance^3", true), newton));
    MALLOY_CHECK_TRUE(formula::same(unit("sqrt(area) * speed", true), {2, 0, -1, 0, 0}));
    MALLOY_CHECK_TRUE(formula::has_none(unit("atan2(distance, rest)", true)));
    MALLOY_CHECK_TRUE(formula::has_none(unit("B", false)));
    return 0;
}

int test_sentences()
{
    const std::vector<Name> names{
        {"distance", {1, 0, 0, 0, 0}}, {"speed", {1, 0, -1, 0, 0}}, {"k", {}}};
    const std::string deep = "This goes too deep: at most 50 brackets or powers inside each other.";
    const std::string unused = "This character is not used in a formula.";
    std::string sum = "k"; // 201 operations
    std::string powers = "k";
    for (int i = 0; i < 201; ++i)
    {
        sum += "+k";
        powers += i < 51 ? "^1" : "";
    }
    return expect(
        {{"distanse", "There is nothing called distanse here. Did you mean distance?", 0, 8},
         {"2 * Speed", "There is nothing called Speed here. Did you mean speed?", 4, 5},
         {"sqr(k)", "There is nothing called sqr here. Did you mean sqrt?", 0, 3},
         {"2 * Pi", "There is nothing called Pi here. Did you mean pi?", 4, 2},
         {"volume",
          "There is nothing called volume here. The names to use are distance, speed, k.", 0, 6},
         {std::string(300, 'q'),
          "There is nothing called qqqqqqqqqqqqqqqqqqqq...qqqqqqqqqqqqqqqqqqqq here. The names to "
          "use are distance, speed, k.",
          0, 300},
         {"", "The formula is empty.", 0, 0},
         {"  ", "The formula is empty.", 0, 2},
         {"1 +", "The formula stops here, and something should follow.", 3, 0},
         {"(1 + 2", "This bracket is never closed.", 0, 1},
         {"sin(k", "This bracket is never closed.", 3, 1},
         {"1 + 2)", "This bracket closes nothing.", 5, 1},
         {"1,5",
          "A comma only stands between the parts of a function. A decimal is written with a point, "
          "as in 1.5.",
          1, 1},
         {"2k", "Put * between a number and a name, as in 2 * mass.", 0, 2},
         {"2 k", "Something is missing before this, such as * or +.", 2, 1},
         {"k 2", "Something is missing before this, such as * or +.", 2, 1},
         {"2 (k)", "Something is missing before this, such as * or +.", 2, 1},
         {"k (2)", "k is not a function. Put * before the bracket to multiply.", 2, 1},
         {"sqrt k", "sqrt needs brackets after it, as in sqrt(x).", 0, 4},
         {"clamp", "clamp needs brackets after it, as in clamp(x, low, high).", 0, 5},
         {"min(k)", "min needs 2 parts between its brackets, and this has 1.", 0, 6},
         {"abs(k, k, k, k, k)", "abs needs 1 part between its brackets, and this has 5.", 0, 18},
         {"if(k < 2)", "if needs 3 parts between its brackets, and this has 1.", 0, 9},
         {"k > 2", "A comparison only works as the first part of if, as in if(speed > 0, a, b).", 2,
          1},
         {"if(k, 1, 2)", "The first part of if needs a comparison, as in if(speed > 0, a, b).", 3, 1},
         {"if(k", "The first part of if needs a comparison, as in if(speed > 0, a, b).", 3, 1},
         {"if(k = 2, 1, 2)", "The first part of if compares with <, >, <= or >=.", 5, 1},
         {"if(k < 2, 1 < 2, 3)",
          "A comparison only works as the first part of if, as in if(speed > 0, a, b).", 12, 1},
         {"k = 2", "A formula has no =. Write only what it should give.", 2, 1},
         {"2 \xE2\x88\x92 1", "This dash is not a minus sign. Type - instead.", 2, 3},
         {"2 \xE2\x80\x93 1", "This dash is not a minus sign. Type - instead.", 2, 3},
         {"2 \xC3\x97 1", "Type * to multiply.", 2, 2},
         {"k\xC2\xB2", "Type a power with ^, as in speed^2.", 1, 2},
         {"k ; 2", unused, 2, 1},
         {"k\n+ 2", unused, 1, 1},
         {"2 * \xCF\x80", unused, 4, 2}, // the letter pi
         {"k + \xFF\xFF", unused, 4, 1},
         {std::string("k\0", 2), unused, 1, 1},
         {"1 / 0", "1 / 0 is not a number that can be used.", 0, 5},
         {"k + sqrt(1\t-\t3)", "sqrt(1 - 3) is not a number that can be used.", 4, 11},
         {"10^300 * 10^300", "10^300 * 10^300 is not a number that can be used.", 0, 15},
         {"1e999", "This number is too large or too small to be used.", 0, 5},
         {"k * 1e-400", "This number is too large or too small to be used.", 4, 6},
         {"1.2.3", "This number has two points.", 0, 4},
         {".", "A point alone is not a number.", 0, 1},
         {"* 2", "Something is missing before this *.", 0, 1},
         {"(k + )", "Something is missing before this ).", 5, 1},
         {std::string(51, '(') + "k" + std::string(51, ')'), deep, 51, 1},
         {std::string(51, '('), deep, 51, 0},
         {std::string(499, '('), deep, 51, 1},
         {powers, deep, 102, 1},
         {sum, "The formula is too long: it can have at most 200 operations.", 401, 1},
         {std::string(260, '-') + "k", "The formula is too long: it can have at most 200 operations.",
          200, 1},
         {std::string(500, ' ') + "k", "A formula can have at most 500 characters.", 500, 1}},
        names);
}

// One less than each limit is taken.
int test_limits_kept()
{
    const std::vector<Name> names{{"k", {}}};
    std::string sum = "k";
    for (int i = 0; i < 200; ++i)
    {
        sum += "+k";
    }
    MALLOY_CHECK_EQ(error_of(sum, names), std::string{});
    MALLOY_CHECK_EQ(error_of(std::string(50, '(') + "k" + std::string(50, ')'), names),
                    std::string{});
    MALLOY_CHECK_EQ(error_of(std::string(499, ' ') + "k", names), std::string{});
    MALLOY_CHECK_EQ(error_of("k * 1e-300", names), std::string{});

    std::vector<Name> many;
    for (std::size_t i = 0; i < formula::max_names; ++i)
    {
        many.push_back({"n" + std::to_string(i), {}});
    }
    MALLOY_CHECK_EQ(error_of("n63", many), std::string{});
    MALLOY_CHECK_TRUE(error_of("volume", many).ends_with("n10, n11 and others."));
    many.push_back({"one_more", {}});
    MALLOY_CHECK_EQ(error_of("1", many), std::string{"A formula can have at most 64 names to use."});
    return 0;
}

int test_names()
{
    MALLOY_CHECK_EQ(formula::name_error("wind_speed2"), std::string{});
    MALLOY_CHECK_EQ(formula::name_error(std::string(40, 'x')), std::string{});
    for (const std::string& bad :
         {std::string{}, std::string{"two words"}, std::string{"2x"}, std::string{"pi"},
          std::string{"if"}, std::string{"sqrt"}, std::string{"x-y"}, std::string{"\xC3\xA9"},
          std::string("x\0", 2), std::string(41, 'x')})
    {
        const std::string error = formula::name_error(bad);
        MALLOY_CHECK_TRUE(!error.empty() && printable(error));
        MALLOY_CHECK_EQ(error_of("1", {{bad, {}}}), error);
    }
    const std::string twice = "There are two things called x.";
    MALLOY_CHECK_EQ(error_of("1", {{"x", {}}, {"y", {}}, {"x", {}}}), twice);
    MALLOY_CHECK_EQ(error_of("1", {{"x", {}}, {"x", {}}}), twice);
    return 0;
}

// Damaged texts are refused with a sentence and a place, or are formulas that can be used.
int test_damaged_texts()
{
    const std::vector<std::string> good{
        "-k * (distance - rest)", "-0.5 * rho * area * speed^2", "if(distance > rest, k * rest, 0)",
        "clamp(k * distance, -1e3, 1.5e3)", "min(max(angle, 2), atan2(rest, distance))^2.1",
        "exp(-angle) + log(abs(angle) + 1) - tan(pi)", "--angle^-2^angle", "J/(kg K) m^2.5"};
    const std::vector<std::string> pieces{
        "(", ")", ",", "+", "-", "*", "/", "^", "<", ">=", "=", "if(", "min(", "pi", "rest", "1e308",
        "1e-320", "0", ".", "1e", " ", "\t", "\n", "\xC2\xB2", "\xE2\x88\x92", "\xFF", "nan", "inf"};
    std::uint64_t state = 1;
    const auto below = [&](std::size_t n) // SplitMix64
    {
        state += 0x9E3779B97F4A7C15ULL;
        std::uint64_t z = state;
        z = (z ^ (z >> 30U)) * 0xBF58476D1CE4E5B9ULL;
        z = (z ^ (z >> 27U)) * 0x94D049BB133111EBULL;
        return static_cast<std::size_t>((z ^ (z >> 31U)) % n);
    };
    int taken = 0;
    for (int i = 0; i < 30000; ++i)
    {
        std::string text = good[below(good.size())];
        for (std::size_t k = below(4); k > 0; --k)
        {
            const std::size_t at = below(text.size() + 1);
            switch (below(4))
            {
            case 0:
                text.insert(at, pieces[below(pieces.size())]);
                break;
            case 1:
                text.erase(at, 1 + below(5));
                break;
            case 2:
                text.insert(at, 1, static_cast<char>(below(256)));
                break;
            default:
                text.insert(at, text.substr(below(text.size() + 1)));
                break;
            }
        }
        const auto read = formula::compile(text, things(), {}, below(2) == 0);
        const auto unit = formula::parse_unit(text);
        for (const Problem* const problem :
             {std::get_if<Problem>(&read), std::get_if<Problem>(&unit)})
        {
            if (problem != nullptr)
            {
                MALLOY_CHECK_TRUE(problem->at <= text.size() &&
                                  problem->length <= text.size() - problem->at);
                MALLOY_CHECK_TRUE(!problem->text.empty() && problem->text.size() < 400 &&
                                  printable(problem->text));
            }
        }
        if (const formula::Formula* const one = std::get_if<formula::Formula>(&read))
        {
            ++taken;
            std::vector<Real> values(things().size(), 1.25);
            std::vector<Real> slopes(values.size());
            const Real value = one->value(values);
            const Real with = one->value(values, slopes);
            MALLOY_CHECK_TRUE(value == with || (std::isnan(value) && std::isnan(with)));
        }
    }
    MALLOY_CHECK_TRUE(taken > 3000 && taken < 27000);
    return 0;
}
} // namespace

int mistake_tests(); // called by main() in formula_tests.cpp

int mistake_tests()
{
    if (test_units() != 0 || test_bad_units() != 0 || test_units_of_formulas() != 0 ||
        test_sentences() != 0 || test_limits_kept() != 0 || test_names() != 0 ||
        test_damaged_texts() != 0)
    {
        return 1;
    }
    return 0;
}
