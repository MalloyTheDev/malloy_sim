#include <malloy/scenario/settings.hpp>

#include <charconv>
#include <cmath>
#include <initializer_list>
#include <limits>
#include <string_view>
#include <system_error>
#include <type_traits>
#include <utility>

#include <malloy/scenario/load.hpp>

namespace malloy::scenario
{
namespace
{
// Everything about a setting but where its values are.
struct About
{
    std::string name;
    std::string label;
    Dimension dimension{};
    std::string rule;
    std::string note;
};

// A value of a setting: its axis, and the field of the scenario it is.
template <typename Field>
struct Place
{
    const char* axis;
    Field* field;
};

const char* const finite_square = "a number with a finite square (below about 1.3e154)";

template <typename Vec, typename Visit>
void visit_vector(Vec& v, About about, Visit& visit)
{
    visit(std::move(about), {Place{"X", &v.x}, Place{"Y", &v.y}, Place{"Z", &v.z}});
}

template <typename Settings, typename Visit>
void visit_contact(Settings& s, Visit& visit)
{
    visit(About{"restitution", "Restitution", dimension::none, "from 0 to 1",
                "The bounciness of every contact: 1 is perfectly elastic."},
          {Place{"", &s.restitution}});
    visit(About{"friction", "Friction coefficient", dimension::none, "0 or more", "0 is frictionless."},
          {Place{"", &s.friction}});
}

template <typename Field, typename Visit>
void visit_softening(Field& softening, Visit& visit)
{
    visit(About{"softening", "Softening length", dimension::length, "0 or more, and below about 1.3e154",
                "Keeps the force finite when two bodies come close."},
          {Place{"", &softening}});
}

// The one list of settings: `visit` is called for each with what is known about
// it and the fields of `s` that hold it. Reading and writing both go through
// here, so what is shown and what is changed cannot drift apart. `S` is a
// Scenario, const or not.
template <typename S, typename Visit>
void for_each_setting(S& s, Visit&& visit)
{
    if (!fits_a_scene(s.type))
    {
        return;
    }
    const Domain domain = domain_of(s.type);
    visit(About{"dt", "Fixed timestep", dimension::time,
                domain == Domain::Springs
                    ? "more than 0, and short enough for these springs to stay stable"
                : domain == Domain::Cars
                    ? "more than 0, and short enough for the fastest of these cars"
                    : "more than 0",
                "The simulated time of one step."},
          {Place{"", &s.simulation.dt}});
    visit(About{"steps", "Steps", dimension::none, "a whole number from 0 to 100000000",
                "The length of the run."},
          {Place{"", &s.steps}});
    visit(About{"output_every", "Report interval (steps)", dimension::none,
                "a whole number from 0 to 2147483647",
                "Steps between printed report lines. 0 prints only the first."},
          {Place{"", &s.output_every}});
    switch (domain)
    {
    case Domain::Gravity:
        visit(About{"g", "Gravitational constant", dimension::gravitational_constant, "0 or more", {}},
              {Place{"", &s.nbody_settings.g}});
        visit_softening(s.nbody_settings.softening, visit);
        break;
    case Domain::Particles:
    {
        auto& p = s.particle3d_settings;
        auto& t = p.wall_temperature;
        visit(About{"seed", "Seed", dimension::none, "a whole number from 0 to 18446744073709551615",
                    "Starts the random numbers that a thermal wall draws. Without one it "
                    "changes nothing."},
              {Place{"", &p.seed}});
        visit_vector(p.gravity, About{"gravity", "Gravity (world)", dimension::acceleration,
                                      "a finite number", {}},
                     visit);
        visit_contact(p, visit);
        visit(About{"bounds", "Box", dimension::length,
                    "larger at each maximum than at its minimum, with room for every particle",
                    "Every particle starts where the file put it, also in another box. One "
                    "outside is put back at the wall by the first step."},
              {Place{"min_x", &p.bounds.min.x}, Place{"max_x", &p.bounds.max.x},
               Place{"min_y", &p.bounds.min.y}, Place{"max_y", &p.bounds.max.y},
               Place{"min_z", &p.bounds.min.z}, Place{"max_z", &p.bounds.max.z}});
        visit(About{"wall_temperature", "Wall temperature (k_B = 1)", dimension::energy, "0 or more",
                    "0 is an ordinary wall. Above 0 the wall is thermal: it sends particles "
                    "back with random speeds of that temperature."},
              {Place{"min_x", &t.min_x}, Place{"max_x", &t.max_x}, Place{"min_y", &t.min_y},
               Place{"max_y", &t.max_y}, Place{"min_z", &t.min_z}, Place{"max_z", &t.max_z}});
        break;
    }
    case Domain::Rigid:
    {
        auto& p = s.rigid3d_settings;
        visit_vector(p.gravity,
                     About{"gravity", "Gravity (world)", dimension::acceleration, finite_square, {}}, visit);
        visit_vector(p.force, About{"force", "Applied force on every body (world)", dimension::force,
                                    finite_square, {}},
                     visit);
        visit_vector(p.torque, About{"torque", "Applied torque on every body (world)", dimension::torque,
                                     finite_square, {}},
                     visit);
        visit_contact(p, visit);
        break;
    }
    case Domain::Springs:
        break; // everything else a spring file sets belongs to a spring or a node
    case Domain::Charges:
    {
        auto& p = s.charge3d_settings;
        visit(About{"coulomb", "Coulomb constant", dimension::coulomb_constant, "0 or more", {}},
              {Place{"", &p.k}});
        visit_vector(p.electric, About{"efield", "Electric field (world)", dimension::electric_field,
                                       finite_square, {}},
                     visit);
        visit_vector(p.magnetic, About{"bfield", "Magnetic field (world)", dimension::magnetic_field,
                                       finite_square, {}},
                     visit);
        visit_softening(p.softening, visit);
        break;
    }
    case Domain::Cars:
        visit(About{"gravity", "Gravity", dimension::acceleration, "0 or more",
                    "Straight down. The slope of the road says how much of it pulls a car along."},
              {Place{"", &s.road_settings.gravity}});
        break; // the road's stretches are objects
    case Domain::Pipes:
    {
        auto& p = s.pipe_settings;
        visit(About{"gravity", "Gravity", dimension::acceleration, "more than 0",
                    "Straight down."},
              {Place{"", &p.gravity}});
        visit(About{"density", "Density of the liquid", dimension::density, "more than 0",
                    "These start as water at 20 degrees C."},
              {Place{"", &p.density}});
        visit(About{"viscosity", "Viscosity of the liquid", dimension::viscosity, "0 or more",
                    "How thick it is. Oil has a hundred times that of water."},
              {Place{"", &p.viscosity}});
        visit(About{"vapor_pressure", "Vapor pressure", dimension::pressure, "0 or more",
                    "Below this the liquid boils and a real pipe is no longer full. It counts from "
                    "a vacuum, and serves only to warn."},
              {Place{"", &p.vapor_pressure}});
        visit(About{"air_pressure", "Air pressure", dimension::pressure, "0 or more",
                    "It counts from a vacuum, and serves only to warn: it presses on every surface "
                    "alike."},
              {Place{"", &p.air_pressure}});
        break; // the vessels and the pipes are objects
    }
    }
}

template <typename Field>
std::string to_text(Field value)
{
    if constexpr (std::is_same_v<Field, math::Real>)
    {
        return format_exact(value);
    }
    else
    {
        return std::to_string(value);
    }
}

template <typename Field>
constexpr SettingKind kind_of()
{
    return std::is_same_v<Field, math::Real>      ? SettingKind::Real
           : std::is_same_v<Field, std::uint64_t> ? SettingKind::Seed
                                                  : SettingKind::Count;
}

std::string_view trimmed(std::string_view text)
{
    const std::size_t first = text.find_first_not_of(" \t\r\n");
    if (first == std::string_view::npos)
    {
        return {};
    }
    return text.substr(first, text.find_last_not_of(" \t\r\n") - first + 1);
}

// The whole of `text` as a number, in every locale the same: what the parser
// takes, so an optional sign, and no hexadecimal, infinity or NaN.
template <typename Field>
bool from_text(std::string_view text, Field& value)
{
    text = trimmed(text);
    if (std::is_signed_v<Field> && text.size() > 1 && text[0] == '+' && text[1] != '-')
    {
        text.remove_prefix(1); // from_chars takes no plus sign, and a seed has none
    }
    const char* const end = text.data() + text.size();
    Field read{};
    const std::from_chars_result result = std::from_chars(text.data(), end, read);
    if (result.ec != std::errc{} || result.ptr != end)
    {
        return false;
    }
    if constexpr (std::is_same_v<Field, math::Real>)
    {
        if (!std::isfinite(read))
        {
            return false;
        }
    }
    value = read;
    return true;
}

// Puts the texts of one setting into `s`. Returns false, and writes nothing,
// when one of them is not a number of its kind.
bool write(Scenario& s, std::size_t which, const Setting& setting)
{
    bool good = true;
    std::size_t at = 0;
    for_each_setting(s, [&]<typename Field>(const About&,
                                            std::initializer_list<Place<Field>> places) {
        if (at++ != which)
        {
            return;
        }
        std::vector<Field> read(places.size());
        good = setting.values.size() == places.size();
        for (std::size_t i = 0; good && i < read.size(); ++i)
        {
            good = from_text(setting.values[i].text, read[i]);
        }
        for (std::size_t i = 0; good && i < read.size(); ++i)
        {
            *(places.begin() + i)->field = read[i];
        }
    });
    return good;
}

// A count has a range of its own, which no world checks: the limits are the
// parser's (limit_error), and named here for the setting that breaks them.
bool in_range(const Scenario& s)
{
    return s.steps >= 0 && s.steps <= max_scenario_steps && s.output_every >= 0;
}
} // namespace

std::vector<Setting> settings(const Scenario& scenario)
{
    std::vector<Setting> out;
    for_each_setting(scenario, [&out]<typename Field>(About about,
                                                      std::initializer_list<Place<Field>> places) {
        Setting row{std::move(about.label), about.dimension, kind_of<std::remove_const_t<Field>>(),
                    std::move(about.rule), std::move(about.note), {},
                    std::move(about.name)};
        for (const Place<Field>& place : places)
        {
            row.values.push_back(SettingValue{place.axis, to_text(*place.field)});
        }
        out.push_back(std::move(row));
    });
    return out;
}

SettingsResult with_settings(const Scenario& base, std::span<const Setting> wanted)
{
    SettingsResult out;
    out.scenario = base;
    if (wanted.size() != settings(base).size())
    {
        out.error = "these are not the settings of this scenario";
        return out;
    }
    std::vector<bool> refused(wanted.size(), false);
    for (std::size_t i = 0; i < wanted.size(); ++i)
    {
        refused[i] = !write(out.scenario, i, wanted[i]) || !in_range(out.scenario);
        if (refused[i])
        {
            out.scenario.steps = base.steps; // so that only the count at fault is named
            out.scenario.output_every = base.output_every;
        }
    }
    // The world says no more than that it refuses (issue #71). No rule spans two
    // settings, so the one at fault is refused on its own as well.
    const sim_core::StepStatus status = validate(out.scenario);
    if (status != sim_core::StepStatus::Ok)
    {
        for (std::size_t i = 0; i < wanted.size(); ++i)
        {
            Scenario alone = base;
            write(alone, i, wanted[i]);
            refused[i] = refused[i] || validate(alone) != sim_core::StepStatus::Ok;
        }
    }
    for (std::size_t i = 0; i < wanted.size(); ++i)
    {
        if (refused[i])
        {
            out.errors.push_back(
                SettingError{i, wanted[i].label + " must be " + wanted[i].rule + '.'});
        }
    }
    if (!out.errors.empty())
    {
        return out;
    }
    out.error = status == sim_core::StepStatus::Ok
                    ? limit_error(out.scenario)
                    : std::string{"invalid configuration: "} + status_text(status);
    return out;
}

std::string changed_settings(const Scenario& used, const Scenario& file)
{
    const auto joined = [](const Setting& s) {
        std::string out;
        for (const SettingValue& v : s.values)
        {
            out += (out.empty() ? "" : ", ") + std::string{v.axis} +
                   (v.axis[0] == '\0' ? "" : " ") + v.text;
        }
        return out;
    };
    const std::vector<Setting> now = settings(used);
    const std::vector<Setting> then = settings(file);
    std::string out;
    for (std::size_t i = 0; i < now.size() && i < then.size(); ++i)
    {
        const std::string a = joined(now[i]);
        const std::string b = joined(then[i]);
        if (a != b)
        {
            out += now[i].label + ": " + a + " (file: " + b + ")\n";
        }
    }
    return out;
}

std::string run_details(const Scenario& used, const Scenario& file,
                        const std::string& file_name, std::uint64_t tick)
{
    const std::string changed = changed_settings(used, file);
    return "Scenario: " + file_name + "\nType: " + type_name(used.type) +
           "\nFixed timestep: " + format_exact(used.simulation.dt) + ' ' +
           unit_label(dimension::time) + "\nSteps: " + std::to_string(used.steps) +
           "\nSeed: " + seed_text(used) + "\nTick: " + std::to_string(tick) +
           "\nUnits: normalized (default)\nModified from file: " +
           (changed.empty() ? "no\n" : "yes\n" + changed);
}
} // namespace malloy::scenario
