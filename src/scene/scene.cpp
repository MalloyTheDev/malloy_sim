#include <malloy/scene/scene.hpp>

#include <algorithm>
#include <cmath>
#include <map>
#include <optional>
#include <string_view>

#include <malloy/scenario/load.hpp>
#include <malloy/scenario/problems.hpp>

namespace malloy::scene
{
namespace
{
using scenario::EntityKind;
using scenario::ScenarioType;

// As many as scenario::problems() lists.
constexpr std::size_t max_listed = 100;
constexpr std::size_t max_name = 200;
constexpr const char* no_number = "has no number of its own";

// Takes one character of valid UTF-8 from the front, or returns nothing.
std::optional<char32_t> take_character(std::string_view& text)
{
    const auto byte = [&](std::size_t i) { return static_cast<unsigned char>(text[i]); };
    const unsigned char first = byte(0);
    const std::size_t length = first < 0x80   ? 1
                               : first < 0xC2 ? 0
                               : first < 0xE0 ? 2
                               : first < 0xF0 ? 3
                               : first < 0xF5 ? 4
                                              : 0;
    if (length == 0 || length > text.size())
    {
        return std::nullopt;
    }
    char32_t out = length == 1 ? first : first & (0x7FU >> length);
    for (std::size_t i = 1; i < length; ++i)
    {
        if ((byte(i) & 0xC0U) != 0x80U)
        {
            return std::nullopt;
        }
        out = (out << 6U) | (byte(i) & 0x3FU);
    }
    text.remove_prefix(length);
    const bool longer_than_needed = (length == 3 && out < 0x800) || (length == 4 && out < 0x10000);
    const bool half_a_pair = out >= 0xD800 && out <= 0xDFFF;
    return longer_than_needed || half_a_pair || out > 0x10FFFF ? std::nullopt : std::optional{out};
}

Problem about(const Thing& thing, std::string reason, std::string field = {})
{
    return Problem{thing.id, label(thing), std::move(field), std::move(reason)};
}

// The problems of a draft as those of the scene it was made from.
std::vector<Problem> in_scene(const Scene& scene, const SceneDraft& made,
                              const std::vector<scenario::Problem>& found)
{
    std::vector<Problem> out;
    for (const scenario::Problem& p : found)
    {
        Problem problem{p.field.empty() ? no_id : scene.science.id, {}, p.field, p.reason};
        if (p.entity)
        {
            const std::vector<Id>& ids = p.entity->kind == EntityKind::Spring  ? made.springs
                                         : p.entity->kind == EntityKind::Plane ? made.planes
                                                                               : made.bodies;
            problem.id = ids[p.entity->index];
            problem.who = label(*find(scene, problem.id));
        }
        out.push_back(std::move(problem));
    }
    return out;
}
// Where a science of a 3D type keeps a constant.
Real& value_of(const Constant& constant, scenario::Scenario& science)
{
    return std::string_view{constant.setting} == "g" ? science.nbody_settings.g
                                                     : science.charge3d_settings.k;
}
} // namespace

std::string label(const Thing& thing)
{
    return thing.name.empty() ? std::string{scenario::kind_name(thing.object.kind)} + ' ' +
                                    std::to_string(thing.id)
                              : thing.name;
}

std::string label(const Science& science)
{
    return science.name.empty() ? scenario::domain_name(scenario::domain_of(science.settings.type))
                                : science.name;
}

const char* joined_to_itself(Real end)
{
    return end == Real{no_id} ? "has both ends in the open air" : "joins an object to itself";
}

std::string name_error(const std::string& name)
{
    if (name.size() > max_name)
    {
        return "a name can have at most " + std::to_string(max_name) + " bytes";
    }
    for (std::string_view rest = name; !rest.empty();)
    {
        const std::optional<char32_t> c = take_character(rest);
        if (!c)
        {
            return "a name must be valid UTF-8";
        }
        // The line and paragraph separators end a line as well.
        if (*c < 0x20 || (*c >= 0x7F && *c < 0xA0) || *c == 0x2028 || *c == 0x2029)
        {
            return "a name must be one line, without control characters";
        }
    }
    return {};
}

std::string describe(const Problem& problem)
{
    return problem.who.empty() ? problem.reason : problem.who + ": " + problem.reason;
}

const Thing* find(const Scene& scene, Id id)
{
    const auto at = std::find_if(scene.things.begin(), scene.things.end(),
                                 [&](const Thing& t) { return t.id == id; });
    return at == scene.things.end() ? nullptr : &*at;
}

Thing* find(Scene& scene, Id id)
{
    return const_cast<Thing*>(find(std::as_const(scene), id));
}

Id add(Scene& scene, scenario::Object object, std::string name)
{
    if (scene.last_id >= max_id)
    {
        return no_id;
    }
    scene.things.push_back(Thing{++scene.last_id, std::move(name), std::move(object)});
    return scene.last_id;
}

Scene blank_scene(ScenarioType type, Units units)
{
    Scene scene = open_draft(scenario::blank_draft(type), units);
    if (units == Units::SI)
    {
        for (const Constant& constant : constants(type))
        {
            value_of(constant, scene.science.settings) = constant.value;
        }
    }
    return scene;
}

Scene open_draft(const scenario::Draft& draft, Units units)
{
    Scene scene;
    scene.name = draft.name;
    scene.notes = draft.notes;
    scene.units = units;
    scene.science.settings = draft.settings;
    for (const scenario::Object& body : draft.bodies)
    {
        add(scene, body);
    }
    for (const scenario::Object& plane : draft.planes)
    {
        add(scene, plane);
    }
    for (scenario::Object spring : draft.springs)
    {
        // The bodies were given the Ids from 1 in their order, and the open air of a pipe is -1
        // there and 0 here.
        for (const char* const end : scenario::end_names(spring.kind))
        {
            for (Real& node : scenario::values_of(spring, end))
            {
                node += Real{1};
            }
        }
        add(scene, std::move(spring));
    }
    scene.science.id = ++scene.last_id;
    return scene;
}

SceneDraft to_draft(const Scene& scene)
{
    SceneDraft out;
    out.draft.name = scene.name;
    out.draft.notes = scene.notes;
    out.draft.settings = scene.science.settings;
    const auto refuse = [&](Problem problem) {
        if (out.problems.size() < max_listed)
        {
            out.problems.push_back(std::move(problem));
        }
    };
    const Science& science = scene.science;
    if (!scenario::fits_a_scene(science.settings.type))
    {
        refuse({science.id, {}, {}, "a scene needs one of the 3D types, cars or pipes"});
    }
    if (scene.last_id > max_id || science.id == no_id || science.id > scene.last_id)
    {
        refuse({science.id, label(science), {}, no_number});
    }
    if (std::string error = name_error(science.name); !error.empty())
    {
        refuse({science.id, label({science.id, {}, science.settings}), "name", std::move(error)});
    }

    std::map<Id, std::size_t> bodies; // where each sits in draft.bodies
    std::map<Id, const Thing*> seen;
    for (const Thing& thing : scene.things)
    {
        if (thing.id == no_id || thing.id > scene.last_id || thing.id > max_id)
        {
            refuse(about(thing, no_number));
            continue;
        }
        if (thing.id == science.id || !seen.emplace(thing.id, &thing).second)
        {
            refuse(about(thing, "has the number of another object"));
            continue;
        }
        if (std::string error = name_error(thing.name); !error.empty())
        {
            refuse({thing.id, label({thing.id, {}, thing.object}), "name", std::move(error)});
        }
        switch (scenario::entity_kind(thing.object.kind))
        {
        case EntityKind::Body:
            bodies.emplace(thing.id, out.bodies.size());
            out.bodies.push_back(thing.id);
            out.draft.bodies.push_back(thing.object);
            break;
        case EntityKind::Plane:
            out.planes.push_back(thing.id);
            out.draft.planes.push_back(thing.object);
            break;
        case EntityKind::Spring:
            out.springs.push_back(thing.id);
            out.draft.springs.push_back(thing.object);
            break;
        }
    }
    for (std::size_t i = 0; i < out.springs.size(); ++i)
    {
        const scenario::Object& spring = out.draft.springs[i];
        const auto ends = scenario::end_names(spring.kind);
        const auto a = scenario::values_of(spring, ends[0]);
        const auto b = scenario::values_of(spring, ends[1]);
        if (!a.empty() && !b.empty() && a[0] == b[0])
        {
            refuse(about(*seen.at(out.springs[i]), joined_to_itself(a[0]), ends[1]));
            continue;
        }
        for (const char* const end : ends)
        {
            for (Real& value : scenario::values_of(out.draft.springs[i], end))
            {
                if (spring.kind == scenario::ObjectKind::Pipe && value == Real{no_id})
                {
                    value = Real{-1}; // the open air
                    continue;
                }
                const bool an_id = value >= Real{1} && value <= static_cast<Real>(max_id) &&
                                   value == std::floor(value);
                const auto joined = an_id ? bodies.find(static_cast<Id>(value)) : bodies.end();
                if (joined == bodies.end())
                {
                    refuse(
                        about(*seen.at(out.springs[i]), "joins an object that is not there", end));
                    continue;
                }
                value = static_cast<Real>(joined->second);
            }
        }
    }
    return out;
}

std::vector<Problem> problems(const Scene& scene)
{
    SceneDraft made = to_draft(scene);
    if (!made.problems.empty())
    {
        return made.problems;
    }
    made.draft.settings.steps = 0; // a run of a scene has no end to be too far away
    made.draft.settings.output_every = 0;
    return in_scene(scene, made, scenario::check(made.draft, true).problems);
}

std::vector<Problem> warnings(const Scene& scene)
{
    SceneDraft made = to_draft(scene);
    made.draft.settings.steps = 0;
    made.draft.settings.output_every = 0;
    std::vector<Problem> out =
        in_scene(scene, made, scenario::check(made.draft, true).warnings);
    if (scene.units != Units::SI)
    {
        return out;
    }
    for (const Constant& constant : constants(scene.science.settings.type))
    {
        const Real used = value_of(constant, made.draft.settings);
        if (used != constant.value)
        {
            out.push_back({scene.science.id,
                           {},
                           constant.setting,
                           std::string{"the "} + constant.name + " is " +
                               scenario::format_exact(used) + ", and measured it is " +
                               scenario::format_exact(constant.value)});
        }
    }
    return out;
}

std::vector<Constant> constants(ScenarioType type)
{
    switch (type)
    {
    case ScenarioType::NBody:
    case ScenarioType::NBody3D:
        return {{"g", "gravitational constant", 6.67430e-11}};
    case ScenarioType::Charges:
    case ScenarioType::Charges3D:
        // 1 / (4 pi epsilon_0), of the electric constant 8.8541878188e-12 F/m.
        return {{"coulomb", "Coulomb constant", 8.9875517862e9}};
    case ScenarioType::Particles:
    case ScenarioType::Particles3D:
    case ScenarioType::Rigid:
    case ScenarioType::Rigid3D:
    case ScenarioType::Springs:
    case ScenarioType::Springs3D:
    case ScenarioType::Cars: // gravity at a place is no constant of nature
    case ScenarioType::Pipes:
        break;
    }
    return {};
}
} // namespace malloy::scene
