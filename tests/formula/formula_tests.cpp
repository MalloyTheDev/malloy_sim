#include <test_check.hpp>

#include <algorithm>
#include <array>
#include <bit>
#include <clocale>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <limits>
#include <optional>
#include <string>
#include <utility>
#include <variant>
#include <vector>

#include <malloy/formula/formula.hpp>

// What a formula gives: its value and its slopes. What it refuses is in mistake_tests.cpp.
namespace
{
using malloy::formula::compile;
using malloy::formula::Formula;
using malloy::formula::Name;
using malloy::formula::Problem;
using malloy::math::Real;

// A formula without units, or none with the reason printed.
std::optional<Formula> made(const std::string& text, const std::vector<Name>& names)
{
    auto read = compile(text, names, {}, false);
    if (const Problem* const problem = std::get_if<Problem>(&read))
    {
        std::cerr << text << " was refused: " << problem->text << '\n';
        return std::nullopt;
    }
    return std::get<Formula>(std::move(read));
}

const std::vector<Name>& xyz()
{
    static const std::vector<Name> names{{"x", {}}, {"y", {}}, {"z", {}}};
    return names;
}
constexpr std::array<Real, 3> at_xyz{3.0, -2.0, 0.5};

struct Known
{
    const char* text;
    Real value;
};

// Each at x = 3, y = -2, z = 1/2, to a few units in the last place.
int compare(const std::vector<Known>& all)
{
    for (const Known& k : all)
    {
        const std::optional<Formula> formula = made(k.text, xyz());
        MALLOY_CHECK_TRUE(formula.has_value());
        const Real got = formula->value(at_xyz);
        if (!(std::abs(got - k.value) <= 1e-15 * std::max(1.0, std::abs(k.value))))
        {
            std::cerr.precision(17);
            std::cerr << k.text << " gave " << got << " and not " << k.value << '\n';
            return 1;
        }
    }
    return 0;
}

// By hand. The order of reading is the one of school: powers first and from the right,
// then the sign, then * and /, then + and -, both from the left.
int test_order()
{
    return compare({
        {"1", 1}, {"1.5e3", 1500}, {".5", 0.5}, {"5.", 5}, {"2E-2", 0.02}, {"0", 0},
        {"1 + 2 * 3", 7}, {"(1 + 2) * 3", 9}, {"1 - 2 - 3", -4}, {"12 / 3 / 2", 2},
        {"12 / (3 * 2)", 2}, {"2 * 3 / 4", 1.5}, {"2 ^ 3 ^ 2", 512}, {"(2 ^ 3) ^ 2", 64},
        {"-2 ^ 2", -4}, {"(-2) ^ 2", 4}, {"2 ^ -1", 0.5}, {"2 ^ -2 ^ 2", 0.0625},
        {"-x", -3}, {"--x", 3}, {"---x", -3}, {"+x", 3}, {"-+-x", 3}, {"1 - -1", 2},
        {"2 * -x", -6}, {"-x ^ 2", -9}, {"x ^ 2", 9}, {"x ^ 3", 27}, {"y ^ 3", -8},
        {"x ^ 0", 1}, {"x ^ 1", 3}, {"x ^ -2", 1.0 / 9}, {"x ^ y", 1.0 / 9},
        {"x ^ 2 ^ 2", 81}, {"2 ^ x", 8}, {"x - y", 5}, {"x + y", 1}, {"x * y", -6},
        {"x / y", -1.5}, {"((((x))))", 3}, {"\tx\t", 3}, {"x-y-z", 4.5}, {"x*-y", 6},
    });
}

// Texts put together by chance, with the answers of another reader: Python's own, which
// binds as above, working in whole fractions.
int test_against_fractions()
{
    return compare({
        {"min(10 * 0.25 + 10, y / 0.25 - 2)", -10},
        {"(2) / 10 / 1.5 - 0.25 + y + 0.25 * x - y * 3 + z / 0.25", 199.0 / 30},
        {"2 / z - 1.5 + y + y * x + 2 - z + (max(z, 3)) / (1.5 - 10)", -74.0 / 17},
        {"if(z <= y, 1.5, z) + 2 / 10", 7.0 / 10},
        {"(3) / if(10 < y, 10, z)", 6},
        {"min(2^-1, z + 1.5 + 2 + 3)", 1.0 / 2},
        {"3 * 2 - x^3 - 10 - 0.25 - y^-2", -63.0 / 2},
        {"x * 0.25 * 0.25 + 3 + 0.25 - 2 / 1.5", 101.0 / 48},
        {"-z + 0.25 / x - 2 - (z) / z + 0.25", -19.0 / 6},
        {"y^-2^2 - max(z, 1.5) * 2^-1 + 0.25 / 3 + 10", 451.0 / 48},
        {"if((x - y)^-2^2 > min(1.5, 10), (1.5), max(x, 10))", 10},
        {"(z) * (x - y)^-2", 1.0 / 50},
        {"(-10) * (-z) - 1.5 - 2 + x * 10 - 0.25 * 2 / 2 * x + (z)", 125.0 / 4},
        {"-(x - y)^-2^2 / 2 * 3 + x / 1.5 - if(z >= 10, z, y) - x * x", -6253.0 / 1250},
        {"2 - 2 - 3 - 3 - 1.5 / 3 - 2 + z + 3 - y - 2", -5},
        {"2 + 3 - 2 + if(y <= y, 2, 0.25) * -0.25 / (x - y)^3", 749.0 / 250},
        {"(x^3) / -(10) + z^-1 + 2^3", 73.0 / 10},
        {"10 + x + 0.25 * z + 1.5 - y * 1.5 + 1.5 / max(3, 1.5)", 145.0 / 8},
        {"if((y) >= if(0.25 < x, 2, 2), -0.25, max(z, z))", 1.0 / 2},
        {"if(z < 2, x, y) / 10 + x - y - 0.25 / 3 - 3 * 0.25", 67.0 / 15},
        {"1.5 * z * 2 / 0.25 + 0.25 / 10 / -z", 119.0 / 20},
        {"-z / -x * 1.5 - 10", -39.0 / 4},
        {"min(3 + 2 / 10, x^-2^2)", 1.0 / 81},
        {"0.25 * z * z / 2 * x - 2 * 0.25 * 1.5 + x - 2 + y", -53.0 / 32},
        {"--3 + z^-2^2 / (z)", 35},
        {"(-z) / (z / 10 / x * z)", -60},
        {"(2) / 3 - z + 10 * 10 / y^3 + (z * y / z)", -43.0 / 3},
        {"((x - y)^2^2 * z * 0.25 - 1.5 + 0.25)", 615.0 / 8},
        {"min(-3 - z, if(x^-2^2 >= max(x, z), -z, (z)))", -7.0 / 2},
        {"-if(z^3 > -3, if(2 >= 2, 1.5, y), -1.5)", -3.0 / 2},
    });
}

// The functions. What is not plain was worked out to 50 digits from the series, by a
// program that shares nothing with this one.
int test_functions()
{
    const Real pi = 3.141592653589793238;
    return compare({
        {"pi", pi}, {"x ^ 0.5", 1.7320508075688772935}, {"x ^ (1 / 2)", 1.7320508075688772935},
        {"x ^ z", 1.7320508075688772935}, {"sqrt(x)", 1.7320508075688772935},
        {"x ^ 2.1", 10.045108566305139910}, {"x ^ z ^ z", 2.1745814281919670041},
        {"abs(y)", 2}, {"abs(x)", 3}, {"abs(0)", 0}, {"sqrt(16)", 4}, {"sqrt(x * x)", 3},
        {"exp(0)", 1}, {"exp(1)", 2.7182818284590452354}, {"exp(z)", 1.6487212707001281468},
        {"log(1)", 0}, {"log(x)", 1.0986122886681096914}, {"log(exp(x))", 3},
        {"sin(x)", 0.14112000805986722210}, {"cos(x)", -0.98999249660044545727},
        {"tan(z)", 0.54630248984379051326}, {"sin(y)", -0.90929742682568169540},
        {"sin(pi / 2)", 1}, {"cos(pi)", -1}, {"sin(pi / 6)", 0.5}, {"tan(pi / 4)", 1},
        {"atan2(1, 1)", pi / 4}, {"atan2(0, -1)", pi}, {"atan2(-1, 0)", -pi / 2},
        {"atan2(y, x)", -0.58800260354756755125}, {"atan2(x, y)", 2.1587989303424641705},
        {"min(x, y)", -2}, {"max(x, y)", 3}, {"min(y, x)", -2}, {"max(y, x)", 3},
        {"clamp(x, 0, 1)", 1}, {"clamp(y, 0, 1)", 0}, {"clamp(z, 0, 1)", 0.5},
        {"clamp(x, y, z)", 0.5}, {"clamp(x, 2, 2)", 2},
        {"if(x > 2, 10, 20)", 10}, {"if(x < 2, 10, 20)", 20},
        {"if(x >= 3, 1, 0)", 1}, {"if(x > 3, 1, 0)", 0}, {"if(x <= 3, 1, 0)", 1},
        {"if(x < 3, 1, 0)", 0}, {"if(1 < 2, x, y)", 3}, {"if(x + y > z * 2, 5, 6)", 6},
        {"if(x > 0, if(y > 0, 1, 2), 3)", 2}, {"if(y > 0, sqrt(y), 7)", 7},
        {"if(x > 0, x, 1 / (x - 3))", 3}, {"sin(x)^2 + cos(x)^2", 1},
        {"0.5 * 1.2 * 0.47 * pi * z^2 * x^2", 1.9933405387027238098},
        {"exp(-x) + log(x + 1) * cos(x * z)", 0.14784965216120101},
    });
}

// What is not a number shows, and no choice or power hides it.
int test_not_finite()
{
    for (const char* const text :
         {"sqrt(y)", "log(y)", "y ^ 0.5", "y ^ z", "min(sqrt(y), 1)", "min(1, sqrt(y))",
          "max(sqrt(y), 1)", "max(1, sqrt(y))", "clamp(sqrt(y), 0, 1)", "clamp(z, sqrt(y), 1)",
          "clamp(z, 0, sqrt(y))", "if(sqrt(y) > 0, 1, 2)", "if(0 > sqrt(y), 1, 2)",
          "if(sqrt(y) <= 0, 1, 2)", "if(0 >= sqrt(y), 1, 2)", "clamp(z, x, y)",
          "0 * (1 / (x - 3))", "sqrt(y) ^ 0", "1 ^ sqrt(y)", "sqrt(y) ^ (x - 3)"})
    {
        const std::optional<Formula> formula = made(text, xyz());
        MALLOY_CHECK_TRUE(formula.has_value());
        if (!std::isnan(formula->value(at_xyz)))
        {
            std::cerr << text << " gave a number\n";
            return 1;
        }
    }
    const Real endless = std::numeric_limits<Real>::infinity();
    for (const Known& k : std::vector<Known>{{"1 / (x - 3)", endless}, {"-1 / (x - 3)", -endless},
                                             {"exp(1000 * x)", endless}, {"log(x - 3)", -endless}})
    {
        const std::optional<Formula> formula = made(k.text, xyz());
        MALLOY_CHECK_TRUE(formula.has_value());
        MALLOY_CHECK_EQ(formula->value(at_xyz), k.value);
    }

    // A wrong count of values is no value, and so is a formula that nobody compiled.
    const Formula one = *made("x", {{"x", {}}});
    std::array<Real, 2> two{5.0, 5.0};
    MALLOY_CHECK_TRUE(std::isnan(one.value({})));
    MALLOY_CHECK_TRUE(std::isnan(one.value(two)));
    MALLOY_CHECK_TRUE(std::isnan(one.value(std::array<Real, 1>{1.0}, two)));
    MALLOY_CHECK_TRUE(two[0] == 0.0 && two[1] == 0.0);
    std::array<Real, 1> slope{5.0};
    MALLOY_CHECK_TRUE(std::isnan(one.value({}, slope)) && slope[0] == 0.0);
    const Formula empty;
    MALLOY_CHECK_TRUE(std::isnan(empty.value({})) && std::isnan(empty.value({}, {})));
    MALLOY_CHECK_TRUE(empty.names() == 0 && empty.operations() == 0 && !empty.uses(0));
    return 0;
}

const std::vector<Name>& abc()
{
    static const std::vector<Name> names{{"a", {}}, {"b", {}}, {"c", {}}, {"never", {}}};
    return names;
}

// The slopes by the rules of school, worked out to 25 digits beside this program, at
// a = 5/4, b = 2, c = -3/4. No two names have the same value, so a swapped pair shows.
int test_known_slopes()
{
    struct Slopes
    {
        const char* text;
        std::array<Real, 3> by;
    };
    for (const Slopes& k : std::vector<Slopes>{
             {"a + b", {1, 1, 0}},
             {"a - b", {1, -1, 0}},
             {"a * b * c", {-1.5, -0.9375, 2.5}},
             {"a / b", {0.5, -0.3125, 0}},
             {"-a", {-1, 0, 0}},
             {"a^2 + c^3", {2.5, 0, 1.6875}},
             {"a^4", {7.8125, 0, 0}},
             {"a^b", {2.5, 0.34866179892845274338, 0}},
             {"2^a", {1.6485911177319254914, 0, 0}},
             {"a^2.1", {2.6842336042293789347, 0, 0}},
             {"abs(c) * abs(b)", {0, 0.75, -2}},
             {"sqrt(a)", {0.44721359549995793928, 0, 0}},
             {"exp(-a)", {-0.28650479686019010032, 0, 0}},
             {"log(a)", {0.8, 0, 0}},
             {"sin(a * b)", {-1.6022872310938674297, -1.0014295194336671435, 0}},
             {"cos(a + b)", {0.10819513453010837704, 0.10819513453010837704, 0}},
             {"tan(a)", {10.057509621834828685, 0, 0}},
             {"atan2(a, b)", {0.35955056179775280899, -0.22471910112359550562, 0}},
             {"min(a, b) + max(b, c)", {1, 1, 0}},
             {"min(b, a) + max(c, b)", {1, 1, 0}},
             {"clamp(a, c, b)", {1, 0, 0}},
             {"clamp(b, c, a)", {1, 0, 0}},
             {"clamp(c, a, b)", {1, 0, 0}},
             {"if(a < b, a * c, b)", {-0.75, 0, 1.25}},
             {"if(a > b, a * c, b)", {0, 1, 0}},
             {"exp(-a / 2) * cos(3 * b) / c",
              {0.34262807950264217485, -0.59824135486520963106, -0.91367487867371246625}}})
    {
        const std::optional<Formula> formula = made(k.text, abc());
        MALLOY_CHECK_TRUE(formula.has_value());
        std::array<Real, 4> slopes{9.0, 9.0, 9.0, 9.0};
        formula->value(std::array<Real, 4>{1.25, 2.0, -0.75, 7.0}, slopes);
        for (std::size_t i = 0; i < 3; ++i)
        {
            if (!(std::abs(slopes[i] - k.by[i]) <= 4e-15 * std::max(1.0, std::abs(k.by[i]))))
            {
                std::cerr.precision(17);
                std::cerr << k.text << ", slope " << i << ": " << slopes[i] << " and not "
                          << k.by[i] << '\n';
                return 1;
            }
        }
        MALLOY_CHECK_EQ(slopes[3], 0.0); // it does not use the last name
    }
    return 0;
}

// Every function and operator at many places, against the difference of two values.
int test_slopes_against_differences()
{
    int compared = 0;
    for (const char* const text :
         {"a + b", "a - b", "a * b", "a / b", "-a", "a^2", "a^3", "a^4", "a^-2", "a^2.1", "a^0",
          "a^0.5", "a^b", "2^a", "a^2^b", "abs(a - 2)", "sqrt(a)", "exp(-a)", "log(a + b)",
          "sin(a * b)", "cos(a + b)", "tan(a / 3)", "atan2(a, b)", "atan2(a, -b)", "min(a, b)",
          "max(a, b)", "clamp(a, 0.5, b)", "clamp(a, b, 3.2)", "clamp(a, b / 2, b)",
          "if(a < b, a * c, b / c)", "if(a >= b, a^2, sin(c))", "a * a * a - b * c / a",
          "-5 * (a - 2) - 3 * b", "-0.5 * 1.2 * b * abs(b)", "exp(-a / 2) * cos(3 * b) / c",
          "sqrt(a^2 + b^2 + c^2)", "1 / (a + 1 / (b + 1 / c))",
          "((a + b) * (b + c) + (c + a) * (a - b)) / (1 + a * b * c)"})
    {
        const std::optional<Formula> formula = made(text, abc());
        MALLOY_CHECK_TRUE(formula.has_value());
        for (int k = 0; k < 40; ++k)
        {
            const std::array<Real, 4> x{0.3 + 0.083 * k, 3.1 - 0.061 * k, 0.7 + 0.029 * k, 1.0};
            std::array<Real, 4> slopes{};
            const Real with = formula->value(x, slopes);
            // The same to the bit with slopes and without.
            MALLOY_CHECK_TRUE(std::bit_cast<std::uint64_t>(with) ==
                              std::bit_cast<std::uint64_t>(formula->value(x)));
            for (std::size_t i = 0; i < 3; ++i)
            {
                const Real h = 1e-5 * x[i];
                std::array<Real, 4> up = x;
                std::array<Real, 4> down = x;
                up[i] += h;
                down[i] -= h;
                const Real difference =
                    (formula->value(up) - formula->value(down)) / (up[i] - down[i]);
                const Real size = std::max({1.0, std::abs(with), std::abs(slopes[i])});
                if (!(std::abs(slopes[i] - difference) <= 3e-8 * size * size))
                {
                    std::cerr << text << ", slope " << i << ": " << slopes[i]
                              << " and the difference is " << difference << '\n';
                    return 1;
                }
                ++compared;
            }
        }
    }
    MALLOY_CHECK_EQ(compared, 38 * 40 * 3);
    return 0;
}

// Corners, walls, and numbers near both ends of what a number can be.
int test_slopes_at_corners()
{
    const auto slope_of_a = [](const char* text, Real a, Real b)
    {
        const std::optional<Formula> formula = made(text, abc());
        std::array<Real, 4> slopes{};
        if (formula)
        {
            formula->value(std::array<Real, 4>{a, b, 1.0, 1.0}, slopes);
        }
        return slopes[0];
    };
    MALLOY_CHECK_EQ(slope_of_a("abs(a) + b", 0, 0), 0.0);
    MALLOY_CHECK_EQ(slope_of_a("min(a, 2 * a)", 0, 0), 1.0);
    MALLOY_CHECK_EQ(slope_of_a("max(a, 2 * a)", 0, 0), 1.0);
    MALLOY_CHECK_EQ(slope_of_a("clamp(a, 0, 1)", 2, 0), 0.0);
    MALLOY_CHECK_EQ(slope_of_a("clamp(a, 0, 1)", 0.5, 0), 1.0);
    MALLOY_CHECK_EQ(slope_of_a("clamp(a, 0, 1)", 1, 0), 1.0);
    MALLOY_CHECK_EQ(slope_of_a("if(a < b, 3 * a, 5 * a)", 2, 2), 5.0);
    MALLOY_CHECK_EQ(slope_of_a("a^1", 0, 0), 1.0);
    MALLOY_CHECK_EQ(slope_of_a("a^2", 0, 0), 0.0);

    // The rule of the header: a good value with a slope that is not.
    const Formula root = *made("sqrt(a)", abc());
    std::array<Real, 4> slopes{};
    MALLOY_CHECK_EQ(root.value(std::array<Real, 4>{0.0, 1.0, 1.0, 1.0}, slopes), 0.0);
    MALLOY_CHECK_TRUE(std::isinf(slopes[0]) && slopes[0] > 0.0);
    const Formula product = *made("sqrt(a) * a", abc());
    MALLOY_CHECK_EQ(product.value(std::array<Real, 4>{0.0, 1.0, 1.0, 1.0}, slopes), 0.0);
    MALLOY_CHECK_TRUE(std::isnan(slopes[0]));
    // What does not change with a has no slope, also at such a wall.
    MALLOY_CHECK_EQ(slope_of_a("a + sqrt(0 * b) * 2", 1, 1), 1.0);

    // The angle from (1, 1) is a quarter turn at any size, and its slope is 1 / (2 size).
    // The square of either size is no longer a number.
    MALLOY_CHECK_NEAR(slope_of_a("atan2(a, b)", 1e200, 1e200) * 2e200, 1.0, 1e-15);
    MALLOY_CHECK_NEAR(slope_of_a("atan2(a, b)", 1e-200, 1e-200) * 2e-200, 1.0, 1e-15);
    return 0;
}

// More names and more values that wait than fit in the room that is there from the start.
// 1 + 2 (1 + 2 (... n1)), twenty deep, changes 2^20 times as fast as n1.
int test_many_slopes()
{
    std::string text; // the deep part first, so that the most wait long before the end
    for (int i = 0; i < 20; ++i)
    {
        text += "(1+2*";
    }
    text += "n1" + std::string(20, ')');
    std::vector<Name> names;
    for (std::size_t i = 0; i < malloy::formula::max_names; ++i)
    {
        const std::string name = "n" + std::to_string(i);
        names.push_back({name, {}});
        text += "+" + name + "*" + std::to_string(i % 10);
    }
    const std::optional<Formula> formula = made(text, names);
    MALLOY_CHECK_TRUE(formula.has_value());
    std::vector<Real> slopes(names.size());
    // The sum of i % 10 over 64 names is 6 x 45 + 6, then 2^20 - 1 from the ones and 2^20.
    MALLOY_CHECK_EQ(formula->value(std::vector<Real>(names.size(), 1.0), slopes),
                    276.0 + 1048575.0 + 1048576.0);
    for (std::size_t i = 0; i < names.size(); ++i)
    {
        MALLOY_CHECK_EQ(slopes[i], static_cast<Real>(i % 10) + (i == 1 ? 1048576.0 : 0.0));
    }
    return 0;
}

// Many values wait at once: three for each level, as deep as it goes.
int test_deep()
{
    // Each level holds a sum, a product and a power open: x+2*y^(x+2*y^(...z)).
    std::string text;
    for (std::size_t i = 0; i < malloy::formula::max_nesting / 2; ++i)
    {
        text += "x+2*y^(";
    }
    text += "z" + std::string(malloy::formula::max_nesting / 2, ')');
    const std::optional<Formula> formula = made(text, xyz());
    MALLOY_CHECK_TRUE(formula.has_value());
    std::array<Real, 3> slopes{};
    // With y = 1 every power is 1, so the whole is x + 2.
    MALLOY_CHECK_EQ(formula->value(std::array<Real, 3>{4.0, 1.0, 9.0}, slopes), 6.0);
    MALLOY_CHECK_EQ(slopes[0], 1.0);
    return 0;
}

int test_what_it_says_of_itself()
{
    const std::vector<Name> names{{"k", {}}, {"speed", {}}, {"time", {}}};
    const Formula one = *made("k * speed - k", names);
    MALLOY_CHECK_TRUE(one.uses(0) && one.uses(1) && !one.uses(2) && !one.uses(3));
    MALLOY_CHECK_EQ(one.names(), std::size_t{3});
    MALLOY_CHECK_EQ(one.operations(), std::size_t{2});
    MALLOY_CHECK_EQ(one.text(), std::string{"k * speed - k"});
    MALLOY_CHECK_TRUE(one.bytes() > one.text().size());
    MALLOY_CHECK_EQ(made("-k * (k - 2)", names)->operations(), std::size_t{3});
    MALLOY_CHECK_EQ(made("if(k < 2, 1, sin(k))", names)->operations(), std::size_t{3});
    // A name that is used twice is kept once.
    MALLOY_CHECK_TRUE(made("k*k", {{"k", {}}, {"m", {}}})->bytes() <
                      made("k*m", {{"k", {}}, {"m", {}}})->bytes());
    // What is the same for all values is worked out once, so it holds less.
    MALLOY_CHECK_TRUE(made("k + (1 + 2 + 3 + 4)", names)->bytes() <
                      made("k + (1 + k + 3 + 4)", names)->bytes());
    return 0;
}

// A program that sets a country where a number has a comma changes nothing.
int test_countries()
{
    const auto run = []
    {
        const auto unit = malloy::formula::parse_unit("m^2.1/s^0.5");
        std::string out = std::holds_alternative<malloy::formula::Unit>(unit)
                              ? to_text(std::get<malloy::formula::Unit>(unit))
                              : "refused";
        const auto formula = compile("1.5e1 + x * 0.25", xyz(), {}, false);
        out += std::holds_alternative<Formula>(formula) &&
                       std::get<Formula>(formula).value(at_xyz) == 15.75
                   ? " 15.75"
                   : " wrong";
        const auto refused = compile("1,5", xyz());
        out += std::holds_alternative<Problem>(refused) ? " refused" : " taken";
        return out;
    };
    const std::string expected = "m^2.1/s^0.5 15.75 refused";
    MALLOY_CHECK_EQ(run(), expected);
    for (const char* const country : {"de_DE.UTF-8", "de-DE", "fr_FR.UTF-8", "fr-FR"})
    {
        if (std::setlocale(LC_ALL, country) != nullptr) // not every system has them
        {
            const std::string there = run();
            std::setlocale(LC_ALL, "C");
            MALLOY_CHECK_EQ(there, expected);
        }
    }
    return 0;
}
} // namespace

int mistake_tests(); // in mistake_tests.cpp

int main()
{
    if (test_order() != 0 || test_against_fractions() != 0 || test_functions() != 0 ||
        test_not_finite() != 0 || test_known_slopes() != 0 ||
        test_slopes_against_differences() != 0 || test_slopes_at_corners() != 0 ||
        test_many_slopes() != 0 || test_deep() != 0 || test_what_it_says_of_itself() != 0 ||
        test_countries() != 0 || mistake_tests() != 0)
    {
        return 1;
    }
    std::cout << "malloy_formula_tests passed\n";
    return 0;
}
