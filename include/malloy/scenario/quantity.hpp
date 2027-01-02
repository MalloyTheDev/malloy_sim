#pragma once

#include <cstdint>
#include <span>
#include <string>
#include <vector>

#include <malloy/math/quat.hpp>
#include <malloy/math/real.hpp>
#include <malloy/math/vec3.hpp>
#include <malloy/scenario/run.hpp>

// Physical quantities as a person reads them (issue #81, docs/11 section 6): a
// label, a value and a unit. A front end lays out the rows it is handed, so the
// wording, the units and the number format are in one place, tested without a
// window.
namespace malloy::scenario
{
// A dimension as powers of the world's base units of mass (M), length (L),
// charge (Q) and time (T). `radian` marks an angular velocity, whose unit is
// written rad / T although a radian is dimensionless, and `torque` a torque, which
// has the dimension of an energy but is never written in joules.
struct Dimension
{
    int mass{0};
    int length{0};
    int charge{0};
    int time{0};
    bool radian{false};
    bool torque{false};

    bool operator==(const Dimension&) const = default;
};

namespace dimension
{
inline constexpr Dimension none{};
inline constexpr Dimension mass{1, 0, 0, 0};
inline constexpr Dimension length{0, 1, 0, 0};
inline constexpr Dimension charge{0, 0, 1, 0};
inline constexpr Dimension time{0, 0, 0, 1};
inline constexpr Dimension velocity{0, 1, 0, -1};
inline constexpr Dimension angular_velocity{0, 0, 0, -1, true};
inline constexpr Dimension acceleration{0, 1, 0, -2};
inline constexpr Dimension momentum{1, 1, 0, -1}; // and impulse
inline constexpr Dimension angular_momentum{1, 2, 0, -1};
inline constexpr Dimension inertia{1, 2, 0, 0};
inline constexpr Dimension force{1, 1, 0, -2};
inline constexpr Dimension energy{1, 2, 0, -2}; // heat, and temperature (k_B = 1)
inline constexpr Dimension torque{1, 2, 0, -2, false, true};
inline constexpr Dimension pressure{1, -1, 0, -2};
inline constexpr Dimension stiffness{1, 0, 0, -2};
inline constexpr Dimension damping{1, 0, 0, -1};     // and drag that grows with the speed
inline constexpr Dimension square_drag{1, -1, 0, 0}; // and with its square
inline constexpr Dimension power{1, 2, 0, -3};
inline constexpr Dimension area{0, 2, 0, 0};
inline constexpr Dimension volume{0, 3, 0, 0};
inline constexpr Dimension volume_flow{0, 3, 0, -1};
inline constexpr Dimension density{1, -3, 0, 0};
inline constexpr Dimension viscosity{1, -1, 0, -1};
inline constexpr Dimension gravitational_constant{-1, 3, 0, -2};
inline constexpr Dimension coulomb_constant{1, 3, -2, -2};
inline constexpr Dimension electric_field{1, 1, -1, -2};
inline constexpr Dimension magnetic_field{1, 0, -1, -1};
} // namespace dimension

// What the numbers of a run are in (ADR 0016). A scenario file does not say, so it
// has none. A scene does (malloy/scene/scene.hpp).
enum class Units
{
    None, // plain numbers, labeled by the base units of their world: "M L^2 / T^2"
    SI,   // kilograms, meters, seconds and coulombs, and what is made of them: "J"
};

// The one place a unit is spelled. Nothing is ever converted: the units say how a
// number is read. A quantity with no dimension reads "dimensionless".
std::string unit_label(const Dimension& dimension, Units units = Units::None);

// A value for reading: six significant digits, in fixed notation from 0.001 up
// to 1,000,000 with trailing zeros dropped, and in scientific notation with five
// digits after the point outside that range. The range is judged after rounding,
// so 999999.7 reads 1.00000e+06. Zero of either sign reads 0; an infinity or a
// NaN reads "Non-finite". The same in every locale. Where there is less room,
// `digits` asks for fewer (1 to 6); the notation follows the same range, and the
// digits before the point are all kept, so 123456 stays 123456.
std::string format_number(math::Real value, int digits = 6);

// A stretch of time as people say it, for seconds and no other unit: "90 s", "2.5 days",
// "1.75 years". It has up to three digits, and a year is one of 365.25 days.
std::string format_span(math::Real seconds);

// How much time has passed, to follow a clock that runs in such steps: "3 y 109 d",
// "109 d 6 h", "6 h 05 min". Below an hour it is format_number() with its " s".
std::string format_clock(math::Real seconds);

// What the marks along so many seconds are counted in, so that there are a few of them and
// their numbers stay short: {86400, "d"}.
struct ClockUnit
{
    math::Real length{1}; // in seconds
    const char* name{"s"};
};
ClockUnit clock_unit(math::Real seconds);

// A value for copying: the shortest text that reads back as the same double.
std::string format_exact(math::Real value);

// One row. It holds either numbers (one for a scalar, X Y Z for a vector, W X Y
// Z for a quaternion) or, when `components` is empty, `text`: a count, a name,
// or the reason there is no number.
struct Component
{
    const char* axis{""}; // "X", "Y", "Z", "W", or "" for a scalar
    math::Real value{0.0};
};

struct Quantity
{
    std::string label;
    Dimension dimension{};
    std::vector<Component> components;
    std::string text;
    std::string note; // what the quantity includes, for a tooltip; may be empty
    std::string unit{}; // what the numbers are in where it is not the unit of `dimension`

    bool has_value() const { return !components.empty(); }
};

Quantity scalar(std::string label, const Dimension& dimension, math::Real value,
                std::string note = {});
Quantity vector(std::string label, const Dimension& dimension, const math::Vec3& value,
                std::string note = {});
Quantity quaternion(std::string label, const math::Quat& value, std::string note = {});
Quantity text(std::string label, std::string value, std::string note = {});

// A row in SI as people say it where water runs in pipes: a pressure in bar and a flow in L/s. The
// rest stays as it is.
Quantity in_daily_units(Quantity row);

// The system readouts of each type a scene can hold, in the order and wording of docs/11
// section 6.4. A pressure or first speed that does not exist yet is a row that
// says why; a wall that is not thermal has no heat row, and a run in which no
// fast pair was missed (issue #90) has no row for it.
std::vector<Quantity> quantities(const NBody3DReadout& r);
std::vector<Quantity> quantities(const Particle3DReadout& r);
std::vector<Quantity> quantities(const Rigid3DReadout& r);
std::vector<Quantity> quantities(const Spring3DReadout& r);
std::vector<Quantity> quantities(const Charge3DReadout& r);
std::vector<Quantity> quantities(const CarReadout& r);
std::vector<Quantity> quantities(const PipeReadout& r);

// The impulse each of the six walls has delivered since the start.
std::vector<Quantity> wall_impulses(const particles::ParticleWorld3D& world);

// How far each readout is from where it started, as text for a person, one for
// each row of `now`, in its order. A single value that did not start at 0 gives
// the difference as a percentage of the first value ("-0.0054 %"); any other
// gives the size of the difference in the row's own unit, for a vector the
// length of it. "0 %" or "0" when nothing changed. Empty for a row without a value now
// or at the start; `start` must be rows of the same world. Whether a value
// should have stayed the same is not said: friction or a wall may change it.
std::vector<std::string> changes(std::span<const Quantity> start, std::span<const Quantity> now);

// The seed as an exact integer, with the reason when nothing draws from it:
// "42", "42 (not used: no thermal walls)", or "not used" for a type that has
// no random numbers.
std::string seed_text(const Scenario& scenario);

// Rows as text for the clipboard, one value a line, in full precision with its
// unit: "Position (world) X: 0.1 L".
std::string copy_text(std::span<const Quantity> rows, Units units = Units::None);
} // namespace malloy::scenario
