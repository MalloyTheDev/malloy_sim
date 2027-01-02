#pragma once

#include <cstddef>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <variant>
#include <vector>

#include <malloy/math/real.hpp>

// A typed formula: one line of text, such as `-k * (distance - rest)`, checked once and
// turned into a short list of operations (ADR 0027).
//
// It has numbers, names, + - * / ^, brackets, a few functions, and one choice,
// if(a < b, this, that). It has no loops, no assignment, no memory and no randomness, so
// its value depends on the values it is handed and on nothing else, and there is a limit
// to the work it does. Nothing here throws or depends on the country of the program, and
// every message is a sentence in printable ASCII.
namespace malloy::formula
{
// Powers of meter, kilogram, second, coulomb and kelvin. They may be fractions: a typed
// pull that falls off as distance^2.1 has a constant with m^3.1 in it.
struct Unit
{
    math::Real m{0.0};
    math::Real kg{0.0};
    math::Real s{0.0};
    math::Real C{0.0};
    math::Real K{0.0};
};

// The same to within the rounding of a few sums of fractions.
bool same(const Unit& a, const Unit& b);
bool has_none(const Unit& unit);
Unit times(const Unit& a, const Unit& b);
Unit over(const Unit& a, const Unit& b);
Unit power(const Unit& a, math::Real exponent);

// Why a text was refused: a sentence or two, and the part of the text it is about, in
// bytes. The part lies inside the text, and is empty when what is wrong is missing or is
// not in the text.
struct Problem
{
    std::size_t at{0};
    std::size_t length{0};
    std::string text;
};

inline constexpr std::size_t max_unit_text = 200; // bytes

// "N/m", "m/s", "kg/m^3", "J/(kg K)", "m^2.1", and "" or "1" for no unit. The units are
// m kg s C K and N J W Pa V A Hz, without prefixes: "km" is refused, since a unit here
// scales nothing. No power may be above 100.
std::variant<Unit, Problem> parse_unit(std::string_view text);

// Back to text, which parse_unit() reads as the same unit, and "" for no unit.
std::string to_text(const Unit& unit);

// A name a formula may use, such as "distance" in m.
struct Name
{
    std::string name;
    Unit unit;
};

// Why a name cannot be given, or nothing when it can: 1 to 40 letters from a to z or A to
// Z, digits and _, not starting with a digit, and none of the function names.
std::string name_error(std::string_view name);

inline constexpr std::size_t max_text = 500;       // bytes
inline constexpr std::size_t max_operations = 200; // operators and functions
inline constexpr std::size_t max_nesting = 50;
inline constexpr std::size_t max_names = 64;

namespace detail
{
enum class Op : unsigned char
{
    Number, Name,
    Negative, Square, Cube, PowerOf, // PowerOf: to a power known beforehand
    Abs, Sqrt, Exp, Log, Sin, Cos, Tan,
    Add, Subtract, Multiply, Divide, Power, Atan2, Min, Max,
    Less, Greater, LessOrSame, GreaterOrSame,
    Clamp, If
};

// One operation on the values that wait, the last of them first.
struct Step
{
    Op op{Op::Number};
    std::size_t name{0};
    math::Real number{0.0};
};
} // namespace detail

// A formula that was checked. Only compile() makes one that has a value.
class Formula
{
public:
    // The value for the values of the names, in the order they were given to compile().
    // It may be infinite or not a number, as 1/distance is at 0: whoever uses it checks.
    // It is not a number either when the count of values is wrong. A part that is not a
    // number makes the whole not a number, unless an `if` leaves that part out.
    math::Real value(std::span<const math::Real> values) const;

    // The same value to the bit, and how fast it changes with each name: slopes[i] is its
    // derivative with respect to name i, and 0 for a name it does not use. At a corner
    // (min at a tie, the edge of an if) it is the slope of the side the value was taken
    // from, and 0 for abs at 0. `slopes` may not overlap `values`.
    //
    // A SLOPE CAN BE INFINITE OR NOT A NUMBER WHERE THE VALUE IS A GOOD ONE. sqrt(y) is 0
    // at y = 0 and its slope there is infinite, and sqrt(y) * y has a slope there that is
    // not a number. So whoever uses the slopes checks each of them, and not only the
    // value. When the value is not a number the slopes mean nothing.
    math::Real value(std::span<const math::Real> values, std::span<math::Real> slopes) const;

    // As it was typed. Every text that is accepted is printable ASCII and tabs.
    const std::string& text() const { return text_; }
    // The unit of the result. Without units, or for a plain 0, it has none.
    const Unit& unit() const { return unit_; }
    // The operators and functions in the text.
    std::size_t operations() const { return operations_; }
    std::size_t names() const { return names_; }
    bool uses(std::size_t name) const;
    // What it holds beside itself, for whoever counts the size of a copy.
    std::size_t bytes() const
    {
        return text_.size() + steps_.size() * sizeof(detail::Step) +
               used_.size() * sizeof(std::size_t);
    }

private:
    friend class Parser; // in src/formula/parse.cpp

    template <bool with_slopes>
    math::Real run(std::span<const math::Real> values, math::Real* slopes) const;

    std::string text_;
    std::vector<detail::Step> steps_;
    std::vector<std::size_t> used_; // the names it uses, each once
    Unit unit_;
    std::size_t operations_{0};
    std::size_t names_{0};
    std::size_t depth_{0}; // the most values that wait at once
};

// Checks a text against the names it may use and the unit it should give. Without
// `wanted` any unit will do, and unit() says which. With `units` false nothing is said
// about units, for a scene that has none.
std::variant<Formula, Problem> compile(std::string_view text, std::span<const Name> names,
                                       std::optional<Unit> wanted = std::nullopt,
                                       bool units = true);
} // namespace malloy::formula
