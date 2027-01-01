#include <malloy/scenario/quantity.hpp>

#include <array>
#include <charconv>
#include <cmath>
#include <cstdint>
#include <string_view>
#include <utility>

#include <malloy/scenario/load.hpp>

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

Quantity wall_temperature(const char* wall, math::Real value)
{
    std::string label = std::string{"Wall temperature "} + wall + " (k_B = 1)";
    if (value == math::Real{0})
    {
        return text(std::move(label), "Specular wall",
                    "A specular wall reflects a particle and has no temperature.");
    }
    return scalar(std::move(label), dimension::energy, value);
}

void add_contact_settings(std::vector<Quantity>& rows, math::Real restitution,
                          math::Real friction)
{
    rows.push_back(scalar("Restitution", dimension::none, restitution,
                          "Bounciness of every contact: 1 is perfectly elastic."));
    rows.push_back(scalar("Friction coefficient", dimension::none, friction));
}

Quantity softening(math::Real value)
{
    return scalar("Softening length", dimension::length, value,
                  "Keeps the force between two close bodies finite.");
}
} // namespace

std::string unit_label(const Dimension& d)
{
    std::string top;
    int above = 0;
    append_factor(top, above, "rad", d.radian ? 1 : 0);
    append_factor(top, above, "M", d.mass);
    append_factor(top, above, "L", d.length);
    append_factor(top, above, "Q", d.charge);
    append_factor(top, above, "T", d.time);

    std::string bottom;
    int below = 0;
    append_factor(bottom, below, "M", -d.mass);
    append_factor(bottom, below, "L", -d.length);
    append_factor(bottom, below, "Q", -d.charge);
    append_factor(bottom, below, "T", -d.time);

    if (above == 0 && below == 0)
    {
        return "dimensionless";
    }
    if (below == 0)
    {
        return top;
    }
    return (above == 0 ? std::string{"1"} : top) + " / " +
           (below > 1 ? "(" + bottom + ")" : bottom);
}

std::string format_number(math::Real value)
{
    if (!std::isfinite(value))
    {
        return "Non-finite";
    }
    if (value == math::Real{0})
    {
        return "0";
    }
    // The scientific form is rounded to six digits, so its exponent is that of
    // the ROUNDED value, which is what decides the notation.
    Buffer buffer{};
    const std::string_view text = print(buffer, value, std::chars_format::scientific, 5);
    const int exponent = exponent_of(text);
    if (exponent < -3 || exponent > 5)
    {
        return std::string{text};
    }
    Buffer plain{};
    std::string out{print(plain, value, std::chars_format::fixed, 5 - exponent)};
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

std::string format_exact(math::Real value)
{
    if (!std::isfinite(value))
    {
        return "Non-finite";
    }
    Buffer buffer{};
    return std::string{print(buffer, value)};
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
    return rows;
}

std::vector<Quantity> quantities(const Rigid3DReadout& r)
{
    return {scalar("Total energy", dimension::energy, r.energy,
                   "Kinetic energy plus the potentials of gravity and of the applied force."),
            vector("Linear momentum (world)", dimension::momentum, r.momentum),
            vector("Angular momentum (world, about origin)", dimension::angular_momentum,
                   r.angular_momentum, origin_note)};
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

std::vector<Quantity> wall_impulses(const particles::ParticleWorld3D& world)
{
    const particles::WallImpulse3D& w = world.wall_impulse();
    const auto row = [](const char* wall, math::Real value) {
        return scalar(std::string{"Impulse from wall "} + wall, dimension::momentum, value);
    };
    return {row("min_x", w.min_x), row("max_x", w.max_x), row("min_y", w.min_y),
            row("max_y", w.max_y), row("min_z", w.min_z), row("max_z", w.max_z)};
}

std::vector<Quantity> parameters(const Scenario& s)
{
    if (!is_3d(s.type))
    {
        return {};
    }
    std::vector<Quantity> rows{
        scalar("Fixed timestep", dimension::time, s.simulation.dt),
        text("Steps", std::to_string(s.steps)),
        text("Report interval (steps)", std::to_string(s.output_every),
             "Steps between printed report lines."),
    };
    switch (domain_of(s.type))
    {
    case Domain::Gravity:
        rows.push_back(scalar("Gravitational constant", dimension::gravitational_constant,
                              s.nbody_settings.g));
        rows.push_back(softening(s.nbody_settings.softening));
        break;
    case Domain::Particles:
    {
        const particles::ParticleSettings3D& p = s.particle3d_settings;
        const particles::WallTemperature3D& t = p.wall_temperature;
        rows.push_back(vector("Gravity (world)", dimension::acceleration, p.gravity));
        add_contact_settings(rows, p.restitution, p.friction);
        rows.push_back(vector("Box minimum", dimension::length, p.bounds.min));
        rows.push_back(vector("Box maximum", dimension::length, p.bounds.max));
        rows.push_back(wall_temperature("min_x", t.min_x));
        rows.push_back(wall_temperature("max_x", t.max_x));
        rows.push_back(wall_temperature("min_y", t.min_y));
        rows.push_back(wall_temperature("max_y", t.max_y));
        rows.push_back(wall_temperature("min_z", t.min_z));
        rows.push_back(wall_temperature("max_z", t.max_z));
        break;
    }
    case Domain::Rigid:
    {
        const rigid::Rigid3DSettings& p = s.rigid3d_settings;
        rows.push_back(vector("Gravity (world)", dimension::acceleration, p.gravity));
        rows.push_back(
            vector("Applied force on every body (world)", dimension::force, p.force));
        rows.push_back(
            vector("Applied torque on every body (world)", dimension::energy, p.torque));
        add_contact_settings(rows, p.restitution, p.friction);
        rows.push_back(text("Ground planes", std::to_string(p.ground.size())));
        break;
    }
    case Domain::Springs:
        break; // everything else a spring file sets belongs to a spring or a node
    case Domain::Charges:
    {
        const charges::Charge3DSettings& p = s.charge3d_settings;
        rows.push_back(scalar("Coulomb constant", dimension::coulomb_constant, p.k));
        rows.push_back(vector("Electric field (world)", dimension::electric_field, p.electric));
        rows.push_back(vector("Magnetic field (world)", dimension::magnetic_field, p.magnetic));
        rows.push_back(softening(p.softening));
        break;
    }
    }
    return rows;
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

std::string copy_text(std::span<const Quantity> rows)
{
    std::string out;
    for (const Quantity& row : rows)
    {
        if (!row.has_value())
        {
            out += row.label + ": " + row.text + '\n';
            continue;
        }
        const std::string unit = unit_label(row.dimension);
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

std::string run_details(const Scenario& s, const std::string& file_name, std::uint64_t tick)
{
    return "Scenario: " + file_name + "\nType: " + type_name(s.type) +
           "\nFixed timestep: " + format_exact(s.simulation.dt) + ' ' +
           unit_label(dimension::time) + "\nSteps: " + std::to_string(s.steps) +
           "\nSeed: " + seed_text(s) + "\nTick: " + std::to_string(tick) +
           "\nUnits: normalized (default)\n";
}
} // namespace malloy::scenario
