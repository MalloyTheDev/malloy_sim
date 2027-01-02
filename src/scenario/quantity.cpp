#include <malloy/scenario/quantity.hpp>

#include <algorithm>
#include <array>
#include <charconv>
#include <cmath>
#include <cstdint>
#include <string_view>
#include <utility>

namespace malloy::scenario
{
namespace
{
// Large enough for any double in the formats used here: 17 digits, a sign, a
// point and an exponent, or six integer digits and eight decimals.
using Buffer = std::array<char, 64>;

template <typename... Format>
std::string_view print(Buffer& buffer, math::Real value, Format... format)
{
    char* const first = buffer.data();
    const auto result = std::to_chars(first, first + buffer.size(), value, format...);
    return {first, static_cast<std::size_t>(result.ptr - first)};
}

// The exponent of a number printed in scientific notation: "-5.00000e-07" is
// -7. from_chars takes no plus sign.
int exponent_of(std::string_view text)
{
    std::string_view digits = text.substr(text.find('e') + 1);
    if (!digits.empty() && digits.front() == '+')
    {
        digits.remove_prefix(1);
    }
    int exponent = 0;
    std::from_chars(digits.data(), digits.data() + digits.size(), exponent);
    return exponent;
}

// Multiplies `out` by symbol^power, for a positive power.
void append_factor(std::string& out, int& factors, const char* symbol, int power)
{
    if (power <= 0)
    {
        return;
    }
    if (factors++ > 0)
    {
        out += ' ';
    }
    out += symbol;
    if (power > 1)
    {
        out += '^' + std::to_string(power);
    }
}

// The units of SI with a name of their own, or that are made of one.
struct NamedUnit
{
    Dimension dimension;
    const char* name;
};
constexpr std::array named_units{
    NamedUnit{dimension::torque, "N m"},
    NamedUnit{dimension::force, "N"},
    NamedUnit{dimension::energy, "J"},
    NamedUnit{dimension::power, "W"},
    NamedUnit{dimension::pressure, "Pa"},
    NamedUnit{dimension::stiffness, "N/m"},
    NamedUnit{dimension::damping, "N s/m"},
    NamedUnit{dimension::viscosity, "Pa s"},
    NamedUnit{dimension::coulomb_constant, "N m^2/C^2"},
    NamedUnit{dimension::electric_field, "N/C"},
    NamedUnit{dimension::magnetic_field, "T"},
};

constexpr const char* origin_note = "Taken about the world origin.";

void add_heat(std::vector<Quantity>& rows, const char* wall,
              const std::optional<math::Real>& heat)
{
    if (heat)
    {
        rows.push_back(scalar(std::string{"Heat from wall "} + wall, dimension::energy, *heat,
                              "Energy this thermal wall has given the gas since the start. "
                              "Negative when it has taken energy out."));
    }
}

// Only once a pair has been missed, so a run without one shows the rows it
// always did. Text, because a count of events is not a quantity to plot.
template <typename MissedPairs>
void add_missed(std::vector<Quantity>& rows, const MissedPairs& missed)
{
    if (missed.count > 0)
    {
        rows.push_back(text("Missed collisions",
                            std::to_string(missed.count) + " (first: " +
                                std::to_string(missed.first_a) + " and " +
                                std::to_string(missed.first_b) + " in step " +
                                std::to_string(missed.first_step) + ")",
                            "Objects that moved so far in one step that they passed through "
                            "each other. Use a smaller timestep."));
    }
}
} // namespace

std::string unit_label(const Dimension& d, Units units)
{
    const bool si = units == Units::SI;
    if (si)
    {
        for (const NamedUnit& unit : named_units)
        {
            if (d == unit.dimension)
            {
                return unit.name;
            }
        }
    }
    const std::array<const char*, 4> symbols =
        si ? std::array{"kg", "m", "C", "s"} : std::array{"M", "L", "Q", "T"};

    std::string top;
    int above = 0;
    append_factor(top, above, "rad", d.radian ? 1 : 0);
    std::string bottom;
    int below = 0;
    const std::array<int, 4> powers{d.mass, d.length, d.charge, d.time};
    for (std::size_t i = 0; i < symbols.size(); ++i)
    {
        append_factor(top, above, symbols[i], powers[i]);
        append_factor(bottom, below, symbols[i], -powers[i]);
    }

    if (above == 0 && below == 0)
    {
        return "dimensionless";
    }
    if (below == 0)
    {
        return top;
    }
    if (above == 0)
    {
        top = "1";
    }
    if (below > 1)
    {
        return top + " / (" + bottom + ")";
    }
    return top + (si ? "/" : " / ") + bottom; // "m/s^2", as SI is written
}

std::string format_number(math::Real value, int digits)
{
    const int after = std::clamp(digits, 1, 6) - 1; // digits after the first
    if (!std::isfinite(value))
    {
        return "Non-finite";
    }
    if (value == math::Real{0})
    {
        return "0";
    }
    // The scientific form is rounded to the digits asked for, so its exponent is
    // that of the ROUNDED value, which is what decides the notation.
    Buffer buffer{};
    const std::string_view text = print(buffer, value, std::chars_format::scientific, after);
    const int exponent = exponent_of(text);
    if (exponent < -3 || exponent > 5)
    {
        return std::string{text};
    }
    Buffer plain{};
    std::string out{print(plain, value, std::chars_format::fixed, std::max(after - exponent, 0))};
    if (out.find('.') != std::string::npos)
    {
        out.erase(out.find_last_not_of('0') + 1);
        if (out.back() == '.')
        {
            out.pop_back();
        }
    }
    return out;
}

namespace
{
constexpr math::Real minute = 60;
constexpr math::Real hour = 60 * minute;
constexpr math::Real day = 24 * hour;
constexpr math::Real year = math::Real{365.25} * day;
} // namespace

std::string format_span(math::Real seconds)
{
    struct Name
    {
        math::Real length;
        const char* one;
        const char* many;
    };
    constexpr std::array names{Name{year, " year", " years"}, Name{day, " day", " days"},
                               Name{hour, " hour", " hours"}, Name{minute, " min", " min"}};
    for (const Name& name : names)
    {
        // By what it reads as: 59.99 s is a minute.
        const std::string text = format_number(seconds / name.length, 3);
        if (std::abs(seconds) >= name.length * (1 - math::Real{0.0005}))
        {
            return text + (text == "1" ? name.one : name.many);
        }
    }
    return format_number(seconds, 3) + " s";
}

ClockUnit clock_unit(math::Real seconds)
{
    for (const ClockUnit& unit :
         {ClockUnit{year, "y"}, ClockUnit{day, "d"}, ClockUnit{hour, "h"}, ClockUnit{minute, "min"}})
    {
        if (seconds >= 3 * unit.length)
        {
            return unit;
        }
    }
    return {};
}

std::string format_clock(math::Real seconds)
{
    // A step that ends a rounding error before the hour is one that ends on it.
    const math::Real now = seconds * (1 + math::Real{1e-9});
    if (!(now >= hour))
    {
        return format_number(seconds) + " s";
    }
    if (now >= math::Real{1e6} * year)
    {
        return format_span(seconds);
    }
    const auto two = [now](math::Real large, const char* first, math::Real small,
                           const char* second, std::size_t digits) {
        const math::Real many = std::floor(now / large);
        const math::Real most = std::ceil(large / small) - 1; // 365, 23 or 59
        const math::Real left = std::floor((now - many * large) / small);
        std::string rest = std::to_string(static_cast<int>(std::clamp(left, math::Real{0}, most)));
        rest.insert(0, digits - std::min(digits, rest.size()), '0');
        return std::to_string(static_cast<int>(many)) + first + rest + second;
    };
    if (now >= year)
    {
        return two(year, " y ", day, " d", 1);
    }
    return now >= day ? two(day, " d ", hour, " h", 1) : two(hour, " h ", minute, " min", 2);
}

std::string format_exact(math::Real value)
{
    if (!std::isfinite(value))
    {
        return "Non-finite";
    }
    Buffer buffer{};
    return std::string{print(buffer, value)};
}

std::vector<std::string> changes(std::span<const Quantity> start, std::span<const Quantity> now)
{
    std::vector<std::string> out;
    out.reserve(now.size());
    for (std::size_t i = 0; i < now.size(); ++i)
    {
        const std::vector<Component>& to = now[i].components;
        if (i >= start.size() || to.empty() || start[i].components.size() != to.size())
        {
            out.emplace_back();
            continue;
        }
        const std::vector<Component>& from = start[i].components;
        if (to.size() == 1 && from[0].value != math::Real{0})
        {
            // Of two values this close the difference is exact; a ratio is not.
            const math::Real percent = (to[0].value - from[0].value) /
                                       std::abs(from[0].value) * math::Real{100};
            out.push_back(!std::isfinite(percent) ? format_number(percent)
                                                  : (percent > math::Real{0} ? "+" : "") +
                                                        format_number(percent, 3) + " %");
            continue;
        }
        math::Real size{0};
        for (std::size_t c = 0; c < to.size(); ++c)
        {
            size = std::hypot(size, to[c].value - from[c].value);
        }
        out.push_back(format_number(size, 4));
    }
    return out;
}

Quantity scalar(std::string label, const Dimension& dimension, math::Real value,
                std::string note)
{
    return Quantity{std::move(label), dimension, {{"", value}}, {}, std::move(note)};
}

Quantity vector(std::string label, const Dimension& dimension, const math::Vec3& value,
                std::string note)
{
    return Quantity{std::move(label),
                    dimension,
                    {{"X", value.x}, {"Y", value.y}, {"Z", value.z}},
                    {},
                    std::move(note)};
}

Quantity quaternion(std::string label, const math::Quat& value, std::string note)
{
    return Quantity{std::move(label),
                    dimension::none,
                    {{"W", value.w}, {"X", value.v.x}, {"Y", value.v.y}, {"Z", value.v.z}},
                    {},
                    std::move(note)};
}

Quantity text(std::string label, std::string value, std::string note)
{
    return Quantity{std::move(label), dimension::none, {}, std::move(value), std::move(note)};
}

std::vector<Quantity> quantities(const NBody3DReadout& r)
{
    return {scalar("Total energy", dimension::energy, r.energy,
                   "Kinetic energy plus the softened gravitational potential of every pair."),
            vector("Linear momentum (world)", dimension::momentum, r.momentum),
            vector("Angular momentum (world, about origin)", dimension::angular_momentum,
                   r.angular_momentum, origin_note)};
}

std::vector<Quantity> quantities(const Particle3DReadout& r)
{
    const char* const pressure = "Wall pressure (average since start)";
    std::vector<Quantity> rows{
        scalar("Total energy", dimension::energy, r.energy,
               "Kinetic energy plus gravitational potential energy."),
        vector("Linear momentum (world)", dimension::momentum, r.momentum),
        scalar("Gas temperature (k_B = 1)", dimension::energy, r.temperature,
               "Mean kinetic energy per degree of freedom, in energy units. Measured in "
               "the lab frame, so a drifting gas counts its drift as heat."),
        r.pressure ? scalar(pressure, dimension::pressure, *r.pressure)
                   : text(pressure, "Not available before the first step",
                          "An average over time has no value before any time has passed.")};
    add_heat(rows, "min_x", r.heat.min_x);
    add_heat(rows, "max_x", r.heat.max_x);
    add_heat(rows, "min_y", r.heat.min_y);
    add_heat(rows, "max_y", r.heat.max_y);
    add_heat(rows, "min_z", r.heat.min_z);
    add_heat(rows, "max_z", r.heat.max_z);
    add_missed(rows, r.missed);
    return rows;
}

std::vector<Quantity> quantities(const Rigid3DReadout& r)
{
    std::vector<Quantity> rows{
        scalar("Total energy", dimension::energy, r.energy,
               "Kinetic energy plus the potentials of gravity and of the applied force."),
        vector("Linear momentum (world)", dimension::momentum, r.momentum),
        vector("Angular momentum (world, about origin)", dimension::angular_momentum,
               r.angular_momentum, origin_note)};
    add_missed(rows, r.missed);
    return rows;
}

std::vector<Quantity> quantities(const Spring3DReadout& r)
{
    return {scalar("Total energy", dimension::energy, r.energy,
                   "Kinetic plus elastic energy. Damping removes energy."),
            scalar("Kinetic energy", dimension::energy, r.kinetic),
            scalar("Elastic energy", dimension::energy, r.elastic),
            vector("Linear momentum (world)", dimension::momentum, r.momentum)};
}

std::vector<Quantity> quantities(const Charge3DReadout& r)
{
    return {scalar("Total energy", dimension::energy, r.energy,
                   "Kinetic energy plus the Coulomb and uniform electric field potentials. A "
                   "magnetic field does no work."),
            vector("Linear momentum (world)", dimension::momentum, r.momentum),
            r.first_speed ? scalar("Speed of charge 0", dimension::velocity, *r.first_speed)
                          : text("Speed of charge 0", "Not available",
                                 "The scenario has no charged particle.")};
}

std::vector<Quantity> quantities(const CarReadout& r)
{
    return {scalar("Total energy", dimension::energy, r.energy,
                   "Kinetic energy plus the energy of height."),
            scalar("Kinetic energy", dimension::energy, r.kinetic, "The turning parts are in it."),
            scalar("Potential energy", dimension::energy, r.potential,
                   "Measured from the height of the start of the road."),
            scalar("Drive work", dimension::energy, r.drive_work,
                   "What the drives have put in at the road. It is not fuel."),
            scalar("Road heat", dimension::energy, r.road_heat,
                   "Lost to the road load: air, tires and bearings together."),
            scalar("Brake heat", dimension::energy, r.brake_heat),
            scalar("Energy balance", dimension::energy,
                   r.energy + r.road_heat + r.brake_heat - r.drive_work,
                   "Total energy plus both heats less the work of the drives. It stays the same "
                   "but for rounding, until somebody changes something.")};
}

std::vector<Quantity> quantities(const PipeReadout& r)
{
    return {scalar("Water in tanks", dimension::volume, r.water),
            scalar("Water from outside", dimension::volume, r.from_outside,
                   "What the inflows and the lakes have given, less what they took."),
            scalar("Water that left", dimension::volume, r.left,
                   "Out of open ends into the air, and over the rims of tanks."),
            scalar("Water balance", dimension::volume, r.water + r.left - r.from_outside,
                   "Water in tanks and water that left, less the water from outside. It stays the "
                   "same but for rounding, until somebody changes something."),
            scalar("Total energy", dimension::energy, r.energy,
                   "Kinetic energy plus the energy of height."),
            scalar("Kinetic energy", dimension::energy, r.kinetic, "Of the water in the pipes."),
            scalar("Potential energy", dimension::energy, r.potential,
                   "Of the water in the tanks, measured from height 0."),
            scalar("Pump work", dimension::energy, r.pump_work,
                   "Given to the water. The motors took more."),
            scalar("Energy brought", dimension::energy, r.brought,
                   "The height of the water from outside, less that of the water that left and the "
                   "energy of its speed."),
            scalar("Friction heat", dimension::energy, r.heat,
                   "From the walls, bends and valves, from falling water and at dry mouths."),
            scalar("Stopped water", dimension::energy, r.stopped,
                   "What moving water had when a valve was shut or a tap was turned. A real pipe "
                   "would bang."),
            scalar("Lost by the step", dimension::energy, r.step_loss,
                   "What the size of the timestep has cost. A shorter one loses less."),
            scalar("Energy balance", dimension::energy,
                   r.energy + r.heat + r.stopped + r.step_loss - r.pump_work - r.brought,
                   "Total energy, the heat and the two losses, less the work of the pumps and the "
                   "energy brought. It stays the same but for rounding, until somebody changes "
                   "something.")};
}

std::vector<Quantity> wall_impulses(const particles::ParticleWorld3D& world)
{
    const particles::WallImpulse3D& w = world.wall_impulse();
    const auto row = [](const char* wall, math::Real value) {
        return scalar(std::string{"Impulse from wall "} + wall, dimension::momentum, value);
    };
    return {row("min_x", w.min_x), row("max_x", w.max_x), row("min_y", w.min_y),
            row("max_y", w.max_y), row("min_z", w.min_z), row("max_z", w.max_z)};
}

std::string seed_text(const Scenario& s)
{
    const auto shown = [](std::uint64_t seed, bool thermal) {
        return std::to_string(seed) + (thermal ? "" : " (not used: no thermal walls)");
    };
    if (s.type == ScenarioType::Particles3D)
    {
        return shown(s.particle3d_settings.seed, has_thermal_wall(s.particle3d_settings));
    }
    if (s.type == ScenarioType::Particles)
    {
        return shown(s.particle_settings.seed, has_thermal_wall(s.particle_settings));
    }
    return "not used";
}

Quantity in_daily_units(Quantity row)
{
    const bool pressure = row.dimension == dimension::pressure;
    if (!row.has_value() || (!pressure && row.dimension != dimension::volume_flow))
    {
        return row;
    }
    for (Component& part : row.components)
    {
        part.value = pressure ? part.value / math::Real{100000} : part.value * math::Real{1000};
    }
    row.unit = pressure ? "bar" : "L/s";
    return row;
}

std::string copy_text(std::span<const Quantity> rows, Units units)
{
    std::string out;
    for (const Quantity& row : rows)
    {
        if (!row.has_value())
        {
            out += row.label + ": " + row.text + '\n';
            continue;
        }
        const std::string unit =
            row.unit.empty() ? unit_label(row.dimension, units) : row.unit;
        for (const Component& c : row.components)
        {
            out += row.label;
            if (c.axis[0] != '\0')
            {
                out += std::string{" "} + c.axis;
            }
            out += ": " + format_exact(c.value) + ' ' + unit + '\n';
        }
    }
    return out;
}
} // namespace malloy::scenario
