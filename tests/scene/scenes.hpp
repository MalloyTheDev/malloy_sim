#pragma once

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <initializer_list>
#include <iostream>
#include <string>
#include <utility>
#include <vector>

#include <malloy/scenario/draft.hpp>
#include <malloy/scenario/load.hpp>
#include <malloy/scene/timeline.hpp>

// What the scene tests share.
namespace scene_tests
{
using namespace malloy::scene;
using malloy::math::Vec3;
using malloy::scenario::EntityKind;
using malloy::scenario::Object;
using malloy::scenario::ObjectKind;
using malloy::scenario::ScenarioType;

inline constexpr std::initializer_list<ScenarioType> types_3d = {
    ScenarioType::NBody3D, ScenarioType::Particles3D, ScenarioType::Rigid3D,
    ScenarioType::Springs3D, ScenarioType::Charges3D};
// Every science that a scene can hold.
inline constexpr std::initializer_list<ScenarioType> sciences = {
    ScenarioType::NBody3D,   ScenarioType::Particles3D, ScenarioType::Rigid3D,
    ScenarioType::Springs3D, ScenarioType::Charges3D,   ScenarioType::Cars,
    ScenarioType::Pipes};

// The first name of the field that holds where an object is, or how high the water of a tank
// stands, which is what moves there.
inline const char* place_of(ScenarioType type)
{
    return type == ScenarioType::Cars ? "position" : type == ScenarioType::Pipes ? "level" : "px";
}

// Every number of a state, bit for bit, with the Ids, what the contact solver
// remembers, and what was lost to rounding. Two runs that agree here are the same run.
inline std::vector<std::uint64_t> bits(const Worlds& worlds)
{
    std::vector<std::uint64_t> out{worlds.tick_count(),
                                   std::bit_cast<std::uint64_t>(worlds.elapsed_time())};
    const auto put = [&](auto... values) {
        (out.push_back(std::bit_cast<std::uint64_t>(static_cast<double>(values))), ...);
    };
    const auto put3 = [&](const Vec3& v) { put(v.x, v.y, v.z); };
    for (const EntityKind kind : {EntityKind::Body, EntityKind::Spring, EntityKind::Plane})
    {
        out.push_back(worlds.count(kind));
        for (const Id id : worlds.ids(kind))
        {
            out.push_back(id);
        }
    }
    const malloy::scenario::Scenario s = worlds.moment();
    for (const auto& b : s.bodies3d)
    {
        put(b.mass), put3(b.position), put3(b.velocity);
    }
    for (const auto& b : s.particle_list3d)
    {
        put(b.mass, b.radius), put3(b.position), put3(b.velocity);
    }
    for (const auto& b : s.charge_list3d)
    {
        put(b.mass, b.charge), put3(b.position), put3(b.velocity);
    }
    for (const auto& b : s.spring_bodies3d)
    {
        put(b.mass), put3(b.position), put3(b.velocity);
    }
    for (const auto& b : s.rigid_bodies3d)
    {
        put(b.mass, b.radius, b.orientation.w);
        put3(b.orientation.v), put3(b.position), put3(b.velocity), put3(b.angular_velocity);
        put3(b.inertia), put3(b.half_extents);
    }
    for (const auto& spring : s.spring_network3d.springs())
    {
        put(spring.a, spring.b, spring.rest_length, spring.stiffness, spring.damping);
    }
    for (const auto& plane : s.rigid3d_settings.ground)
    {
        put3(plane.normal), put(plane.offset);
    }
    put(s.nbody_settings.g, s.nbody_settings.softening);
    put(s.rigid3d_settings.friction, s.rigid3d_settings.restitution);
    put3(s.rigid3d_settings.gravity), put3(s.rigid3d_settings.force),
        put3(s.rigid3d_settings.torque);
    put(s.charge3d_settings.k, s.charge3d_settings.softening);
    put3(s.charge3d_settings.electric), put3(s.charge3d_settings.magnetic);
    put(s.particle3d_settings.friction, s.particle3d_settings.restitution);
    put3(s.particle3d_settings.gravity);
    put3(s.particle3d_settings.bounds.min), put3(s.particle3d_settings.bounds.max);
    out.push_back(s.particle3d_settings.seed);
    for (const auto& c : s.car_list)
    {
        put(c.position, c.velocity, c.mass, c.turning_mass, c.drag_constant, c.drag_linear,
            c.drag_square, c.drive_force, c.power, c.speed_limit, c.grip, c.throttle, c.brake);
    }
    put(s.road_settings.gravity);
    for (const auto& stretch : s.road_settings.stretches)
    {
        put(stretch.length, stretch.grade);
    }
    put(s.pipe_settings.gravity, s.pipe_settings.density, s.pipe_settings.viscosity,
        s.pipe_settings.vapor_pressure, s.pipe_settings.air_pressure);
    for (const auto& v : s.vessels)
    {
        put(static_cast<int>(v.kind), v.elevation, v.area, v.height, v.level, v.inflow);
    }
    for (const auto& at : s.vessel_places)
    {
        put(at.x, at.y);
    }
    for (const auto& p : s.pipe_list)
    {
        out.push_back(p.from.vessel), out.push_back(p.to.vessel);
        put(p.from.height, p.to.height, p.length, p.diameter, p.roughness, p.wall_friction, p.loss,
            p.opening, p.jet_diameter, p.one_way, p.pump_head, p.pump_flow, p.pump_exponent,
            p.pump_speed, p.pump_efficiency, p.pump_best_flow, p.flow);
    }
    if (worlds.pipes() != nullptr)
    {
        for (const auto& t : worlds.pipes()->vessel_tallies())
        {
            put(t.inflow_volume, t.inflow_energy, t.spilled_volume, t.spilled_energy,
                t.lake_volume, t.lake_energy, t.step_loss);
        }
        for (const auto& t : worlds.pipes()->pipe_tallies())
        {
            put(t.volume, t.pump_work, t.pump_input, t.wall_heat, t.fitting_heat, t.fall_heat,
                t.starved_heat, t.air_volume, t.air_energy, t.jet_energy, t.stopped_energy,
                t.step_loss);
        }
        for (const double head : worlds.pipes()->heads())
        {
            put(head);
        }
    }
    if (worlds.cars() != nullptr)
    {
        for (const auto& tally : worlds.cars()->tallies())
        {
            put(tally.distance, tally.drive_work, tally.road_heat, tally.brake_heat);
        }
    }
    if (worlds.particles() != nullptr)
    {
        const auto& heat = worlds.particles()->wall_heat();
        const auto& hit = worlds.particles()->wall_impulse();
        put(heat.min_x, heat.max_x, heat.min_y, heat.max_y, heat.min_z, heat.max_z);
        put(hit.min_x, hit.max_x, hit.min_y, hit.max_y, hit.min_z, hit.max_z);
    }
    if (worlds.rigid() != nullptr)
    {
        for (const auto& contact : worlds.rigid()->warm_contacts())
        {
            put(contact.a, contact.b, contact.ground ? 1 : 0, contact.key, contact.normal_impulse);
            put3(contact.local), put3(contact.tangent_impulse);
        }
    }
    for (const Id id : worlds.pipes() != nullptr ? std::vector<Id>{} : worlds.ids(EntityKind::Body))
    {
        put(worlds.inspect(id).back().components.at(0).value);
    }
    for (const Worlds::TooFarOut& far : worlds.too_far_out())
    {
        out.push_back(far.id);
        out.push_back(far.tick);
    }
    return out;
}

inline Object made(ObjectKind kind,
                   std::initializer_list<std::pair<const char*, std::vector<double>>> values)
{
    Object out{kind, {}};
    for (const malloy::scenario::Field& field : malloy::scenario::fields(kind))
    {
        out.values.insert(out.values.end(), field.count, field.start);
    }
    for (const auto& [name, numbers] : values)
    {
        const auto at = malloy::scenario::values_of(out, name);
        for (std::size_t i = 0; i < numbers.size() && i < at.size(); ++i)
        {
            at[i] = numbers[i];
        }
    }
    return out;
}

// The same object, but for the last places of a turn and the length of its axis, which a
// file's axis and angle do not hold (scenario::make_draft()).
inline bool alike(Object a, Object b)
{
    for (Object* const object : {&a, &b})
    {
        const auto axis = malloy::scenario::values_of(*object, "axisx");
        const double length = axis.empty() ? 0.0 : std::hypot(axis[0], axis[1], axis[2]);
        const auto angle = malloy::scenario::values_of(*object, "angle");
        const bool turned = length > 0.0 && !angle.empty() && angle[0] != 0.0;
        for (double& x : axis)
        {
            // One that is not turned has no axis, and -0.1 about one is 0.1 about the
            // opposite one.
            x = turned ? std::copysign(x / length, x * angle[0]) : 0.0;
        }
        if (turned)
        {
            angle[0] = std::abs(angle[0]);
        }
    }
    return a.kind == b.kind &&
           std::equal(a.values.begin(), a.values.end(), b.values.begin(), b.values.end(),
                      [](double x, double y) { return std::abs(x - y) <= 1e-10; });
}

// Gives the objects the Ids from 1, and the science the one after them, so that the tests
// can name them. In a scene somebody builds the science comes first.
inline void number_from_one(Scene& scene)
{
    const Id gap = scene.science.id;
    const auto moved = [&](Id id) { return id > gap ? id - 1 : id; };
    for (Thing& thing : scene.things)
    {
        thing.id = moved(thing.id);
        for (const char* const end : malloy::scenario::end_names(thing.object.kind))
        {
            if (malloy::scenario::entity_kind(thing.object.kind) == EntityKind::Spring)
            {
                double& joined = malloy::scenario::values_of(thing.object, end)[0];
                joined = static_cast<double>(moved(static_cast<Id>(joined)));
            }
        }
    }
    scene.science.id = scene.last_id;
}

// A small scene of each science with something going on in it: two things that act on
// each other and one that is alone. The objects are 1, 2, 3 and so on, a floor first and
// springs last, and the science has the number after them.
inline Scene busy(ScenarioType type)
{
    Scene scene = blank_scene(type, Units::None);
    scene.science.settings.simulation.dt = 0.005;
    switch (type)
    {
    case ScenarioType::NBody3D:
        scene.science.settings.nbody_settings.softening = 0.05;
        add(scene, made(ObjectKind::Body3, {{"mass", {5.0}}, {"px", {0, 0, 0}}}), "Star");
        add(scene,
            made(ObjectKind::Body3, {{"mass", {0.1}}, {"px", {1, 0, 0}}, {"vx", {0, 2.2, 0}}}),
            "Planet");
        add(scene,
            made(ObjectKind::Body3, {{"mass", {0.01}}, {"px", {3, 0, 1}}, {"vx", {0, 1.1, 0}}}));
        break;
    case ScenarioType::Particles3D:
        scene.science.settings.particle3d_settings.seed = 7;
        scene.science.settings.particle3d_settings.wall_temperature.min_x = 2.0;
        scene.science.settings.particle3d_settings.friction = 0.2;
        add(scene,
            made(ObjectKind::Particle3,
                 {{"mass", {1.0}}, {"radius", {0.2}}, {"px", {-0.5, 0, 0}}, {"vx", {2, 0.1, 0}}}),
            "Left");
        add(scene,
            made(ObjectKind::Particle3,
                 {{"mass", {2.0}}, {"radius", {0.2}}, {"px", {0.5, 0, 0}}, {"vx", {-3, 0, 1}}}),
            "Right");
        add(scene,
            made(ObjectKind::Particle3,
                 {{"mass", {1.0}}, {"radius", {0.1}}, {"px", {0, 0.6, 0.6}}, {"vx", {1, 2, 3}}}));
        break;
    case ScenarioType::Rigid3D:
        add(scene,
            made(ObjectKind::Box3, {{"mass", {1.0}}, {"hx", {0.5, 0.5, 0.5}}, {"px", {0, 0, 0.5}}}),
            "Crate");
        add(scene,
            made(ObjectKind::Box3,
                 {{"mass", {2.0}}, {"hx", {0.5, 0.4, 0.5}}, {"px", {0.1, 0, 1.52}}}),
            "Upper");
        add(scene,
            made(ObjectKind::Sphere3,
                 {{"mass", {1.0}}, {"radius", {0.3}}, {"px", {-3, 0, 1}}, {"vx", {3, 0, 0}}}));
        break;
    case ScenarioType::Springs3D:
    {
        const Id a = add(scene, made(ObjectKind::SpringNode3, {{"mass", {1.0}}, {"px", {0, 0, 0}}}),
                         "Left bead");
        const Id b = add(scene,
                         made(ObjectKind::SpringNode3,
                              {{"mass", {2.0}}, {"px", {1.2, 0, 0}}, {"vx", {0, 1, 0}}}),
                         "Right bead");
        const Id c =
            add(scene, made(ObjectKind::SpringNode3, {{"mass", {1.0}}, {"px", {1.2, 1, 0}}}));
        const auto joined = [&](Id from, Id to)
        {
            return made(ObjectKind::Spring, {{"a", {static_cast<double>(from)}},
                                             {"b", {static_cast<double>(to)}},
                                             {"rest_length", {1.0}},
                                             {"stiffness", {20.0}},
                                             {"damping", {0.1}}});
        };
        add(scene, joined(a, b));
        add(scene, joined(b, c), "Link");
        break;
    }
    case ScenarioType::Cars:
        add(scene, made(ObjectKind::Stretch, {{"length", {40}}, {"grade", {0.08}}}), "Climb");
        add(scene,
            made(
                ObjectKind::Car,
                {{"throttle", {1}}, {"position", {20}}, {"velocity", {10}}, {"speed_limit", {12}}}),
            "Van");
        add(scene, made(ObjectKind::Car, {{"brake", {0.2}}, {"position", {38}}, {"velocity", {9}}}),
            "Coupe");
        add(scene, made(ObjectKind::Car, {{"position", {55}}, {"velocity", {-3}}}));
        add(scene, made(ObjectKind::Stretch, {{"length", {60}}, {"grade", {-0.05}}}));
        break;
    case ScenarioType::Pipes:
    {
        // A lake feeds a tank, that one feeds a lower one, and that has a hole.
        const Id lake = add(scene, made(ObjectKind::Lake, {{"elevation", {3}}, {"px", {-5, 0}}}),
                            "Spring");
        const Id upper = add(scene,
                             made(ObjectKind::Tank, {{"area", {0.05}},
                                                     {"level", {0.6}},
                                                     {"elevation", {0.5}},
                                                     {"inflow", {0.001}},
                                                     {"px", {0, 1}}}),
                             "Barrel");
        const Id lower =
            add(scene, made(ObjectKind::Tank, {{"area", {0.03}}, {"level", {0.2}}, {"px", {3, 1}}}));
        const auto between = [&](Id from, double from_height, Id to, double length, double width) {
            return made(ObjectKind::Pipe, {{"length", {length}},
                                           {"diameter", {width}},
                                           {"from", {static_cast<double>(from)}},
                                           {"from_height", {from_height}},
                                           {"to", {static_cast<double>(to)}}});
        };
        add(scene, between(lake, 2, upper, 5, 0.02), "Supply");
        add(scene, between(upper, 0, lower, 1, 0.03));
        add(scene, between(lower, 0.1, no_id, 0.5, 0.02), "Hole");
        break;
    }
    default:
        scene.science.settings.charge3d_settings.magnetic = Vec3{0, 0, 1};
        scene.science.settings.charge3d_settings.softening = 0.01;
        add(scene,
            made(ObjectKind::Charge3,
                 {{"mass", {1.0}}, {"q", {1.0}}, {"px", {0, 0, 0}}, {"vx", {1, 0, 0}}}),
            "Proton");
        add(scene,
            made(ObjectKind::Charge3,
                 {{"mass", {1.0}}, {"q", {-1.0}}, {"px", {1, 0, 0}}, {"vx", {0, 1, 0.2}}}),
            "Electron");
        add(scene, made(ObjectKind::Charge3, {{"mass", {1.0}}, {"q", {0.5}}, {"px", {0, 3, 1}}}));
        break;
    }
    number_from_one(scene);
    return scene;
}

inline Timeline begun(Record record, Keep keep = {})
{
    Timeline::Begun begun = Timeline::begin(std::move(record), keep);
    for (const Problem& problem : begun.problems)
    {
        std::cerr << "a scene did not start: " << describe(problem) << '\n';
    }
    return std::move(begun.run).value();
}
inline Timeline begun(Scene scene) { return begun(Record{std::move(scene), {}}); }

// Changes one setting of the science that is there.
inline SetSetting setting(const Worlds& worlds, std::string name, std::vector<double> values)
{
    return {worlds.science(), std::move(name), std::move(values)};
}

inline std::string first(const std::vector<Problem>& problems)
{
    return problems.empty() ? std::string{} : describe(problems.front());
}

inline const char* setting_of(ScenarioType type)
{
    return type == ScenarioType::NBody3D     ? "g"
           : type == ScenarioType::Charges3D ? "coulomb"
           : type == ScenarioType::Cars      ? "gravity"
           : type == ScenarioType::Pipes     ? "gravity"
                                             : "friction";
}

// A run of each science with one change of every sort, made as it goes.
inline Timeline changed_run(ScenarioType type, Keep keep = {})
{
    Timeline run = begun(Record{busy(type), {}}, keep);
    const Object third = *run.worlds().object(3);
    run.go_to(20);
    const bool water = type == ScenarioType::Pipes;
    run.change(water ? Set{2, "inflow", {0.002}} : Set{2, "mass", {3.0}});
    run.change(water                        ? Change{Pour{3, 0.004}}
               : type == ScenarioType::Cars ? Change{Push{3, {400, 0, 0}, {}}}
                                            : Change{Push{3, {0.4, -0.2, 0.3}, {}}});
    run.go_to(45);
    Id id = no_id;
    Object again = third;
    for (double& x : malloy::scenario::values_of(again, water ? "px" : place_of(type)))
    {
        x = -x - 0.35;
    }
    run.add(again, "Added", &id);
    run.go_to(60);
    run.change(SetName{2, "Heavy"});
    run.go_to(80);
    run.remove(1);
    if (type != ScenarioType::Springs3D) // which has no settings
    {
        run.change(setting(run.worlds(), setting_of(type), {0.6}));
    }
    run.go_to(95);
    run.change(type == ScenarioType::Cars ? Set{id, "velocity", {0.5}}
               : water                    ? Set{id, "level", {0.5}}
                                          : Set{id, "vx", {0.5, 0.5, 0.5}});
    run.go_to(120);
    return run;
}
} // namespace scene_tests
