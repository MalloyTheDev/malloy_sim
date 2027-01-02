#pragma once

#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <sstream>
#include <string>
#include <type_traits>
#include <vector>

#include <malloy/math/real.hpp>
#include <malloy/scenario/scenario.hpp>

// Every number of a scenario, in one fixed order. The scenario tests and the
// parser's fuzzer compare two scenarios with it, and the tests also use it to put
// bad values into one.
namespace scenario_numbers
{
using malloy::math::Real;

enum class Kind
{
    Free,     // any number a file can hold
    Width,    // a box's half-width: a body without a size is written without them,
              // so 0 and -0 are the same
    Computed, // not on the object's line: a box's inertia, which follows from its size
              // and mass, and everything but the place and radius of an immovable disc
    Turned,   // read from a direction or an angle, so the last places may differ
};

// Calls visit(number, kind) for the settings and the objects of the scenario's
// own type. `Any` is Scenario or const Scenario.
template <typename Any, typename Visit>
void each_number(Any& s, Visit visit)
{
    using malloy::scenario::ScenarioType;
    const auto all = [&](Kind kind, auto&... values) { (visit(values, kind), ...); };
    const auto free2 = [&](auto& v) { all(Kind::Free, v.x, v.y); };
    const auto free3 = [&](auto& v) { all(Kind::Free, v.x, v.y, v.z); };
    const auto point2 = [&](auto& list) {
        for (auto& b : list)
        {
            all(Kind::Free, b.mass);
            free2(b.position);
            free2(b.velocity);
        }
    };
    const auto point3 = [&](auto& list) {
        for (auto& b : list)
        {
            all(Kind::Free, b.mass);
            free3(b.position);
            free3(b.velocity);
        }
    };
    const auto springs = [&](auto& network) {
        // The network gives its springs out to be read only, so a changed list
        // has to be put back.
        auto list = network.springs();
        for (auto& spring : list)
        {
            all(Kind::Free, spring.rest_length, spring.stiffness, spring.damping);
        }
        if constexpr (!std::is_const_v<Any>)
        {
            network.clear();
            for (const auto& spring : list)
            {
                network.add(spring);
            }
        }
    };

    all(Kind::Free, s.simulation.dt);
    switch (s.type)
    {
    case ScenarioType::NBody:
    case ScenarioType::NBody3D:
        all(Kind::Free, s.nbody_settings.g, s.nbody_settings.softening);
        point2(s.bodies);
        point3(s.bodies3d);
        break;
    case ScenarioType::Particles:
    {
        auto& p = s.particle_settings;
        auto& t = p.wall_temperature;
        all(Kind::Free, p.restitution, p.friction, t.min_x, t.max_x, t.min_y, t.max_y);
        free2(p.gravity);
        free2(p.bounds.min);
        free2(p.bounds.max);
        point2(s.particle_list);
        for (auto& particle : s.particle_list)
        {
            all(Kind::Free, particle.radius);
        }
        break;
    }
    case ScenarioType::Particles3D:
    {
        auto& p = s.particle3d_settings;
        auto& t = p.wall_temperature;
        all(Kind::Free, p.restitution, p.friction, t.min_x, t.max_x, t.min_y, t.max_y,
            t.min_z, t.max_z);
        free3(p.gravity);
        free3(p.bounds.min);
        free3(p.bounds.max);
        point3(s.particle_list3d);
        for (auto& particle : s.particle_list3d)
        {
            all(Kind::Free, particle.radius);
        }
        break;
    }
    case ScenarioType::Rigid:
        all(Kind::Free, s.rigid_settings.restitution, s.rigid_settings.friction);
        free2(s.rigid_settings.gravity);
        for (auto& plane : s.rigid_settings.ground)
        {
            all(Kind::Turned, plane.normal.x, plane.normal.y);
            all(Kind::Free, plane.offset);
        }
        for (auto& b : s.rigid_bodies)
        {
            const bool box = b.half_extents.x != Real{0} || b.half_extents.y != Real{0};
            const Kind unless_static = b.is_static() ? Kind::Computed : Kind::Free;
            const Kind unless_box = box ? Kind::Computed : Kind::Free;
            all(unless_static, b.velocity.x, b.velocity.y, b.angular_velocity);
            all(box ? unless_box : unless_static, b.inertia, b.local_center_of_mass.x,
                b.local_center_of_mass.y);
            all(unless_static, b.mass);
            all(Kind::Width, b.half_extents.x, b.half_extents.y);
            all(unless_box, b.radius);
            all(Kind::Free, b.angle);
            free2(b.position);
        }
        break;
    case ScenarioType::Rigid3D:
        all(Kind::Free, s.rigid3d_settings.restitution, s.rigid3d_settings.friction);
        free3(s.rigid3d_settings.gravity);
        free3(s.rigid3d_settings.force);
        free3(s.rigid3d_settings.torque);
        for (auto& plane : s.rigid3d_settings.ground)
        {
            all(Kind::Turned, plane.normal.x, plane.normal.y, plane.normal.z);
            all(Kind::Free, plane.offset);
        }
        for (auto& b : s.rigid_bodies3d)
        {
            const bool box = b.half_extents.x != Real{0} || b.half_extents.y != Real{0} ||
                             b.half_extents.z != Real{0};
            all(Kind::Free, b.mass);
            all(box ? Kind::Computed : Kind::Free, b.inertia.x, b.inertia.y, b.inertia.z,
                b.radius);
            all(Kind::Width, b.half_extents.x, b.half_extents.y, b.half_extents.z);
            all(Kind::Turned, b.orientation.w, b.orientation.v.x, b.orientation.v.y,
                b.orientation.v.z);
            free3(b.angular_velocity);
            free3(b.position);
            free3(b.velocity);
        }
        break;
    case ScenarioType::Charges:
        all(Kind::Free, s.charge_settings.k, s.charge_settings.softening,
            s.charge_settings.magnetic);
        free2(s.charge_settings.electric);
        point2(s.charge_list);
        for (auto& particle : s.charge_list)
        {
            all(Kind::Free, particle.charge);
        }
        break;
    case ScenarioType::Charges3D:
        all(Kind::Free, s.charge3d_settings.k, s.charge3d_settings.softening);
        free3(s.charge3d_settings.electric);
        free3(s.charge3d_settings.magnetic);
        point3(s.charge_list3d);
        for (auto& particle : s.charge_list3d)
        {
            all(Kind::Free, particle.charge);
        }
        break;
    case ScenarioType::Springs:
    case ScenarioType::Springs3D:
        point2(s.spring_bodies);
        point3(s.spring_bodies3d);
        springs(s.spring_network);
        springs(s.spring_network3d);
        break;
    case ScenarioType::Cars:
        all(Kind::Free, s.road_settings.gravity);
        for (auto& stretch : s.road_settings.stretches)
        {
            all(Kind::Free, stretch.length, stretch.grade);
        }
        for (auto& c : s.car_list)
        {
            all(Kind::Free, c.position, c.velocity, c.mass, c.turning_mass, c.drag_constant,
                c.drag_linear, c.drag_square, c.drive_force, c.power, c.speed_limit, c.grip,
                c.throttle, c.brake);
        }
        break;
    case ScenarioType::Pipes:
        all(Kind::Free, s.pipe_settings.gravity, s.pipe_settings.density,
            s.pipe_settings.viscosity, s.pipe_settings.vapor_pressure,
            s.pipe_settings.air_pressure);
        for (auto& v : s.vessels)
        {
            all(Kind::Free, v.elevation, v.area, v.height, v.level, v.inflow);
        }
        for (auto& p : s.pipe_list)
        {
            all(Kind::Free, p.from.height, p.to.height, p.length, p.diameter, p.roughness,
                p.wall_friction, p.loss, p.opening, p.jet_diameter, p.pump_head, p.pump_flow,
                p.pump_exponent, p.pump_speed, p.pump_efficiency, p.pump_best_flow, p.flow);
        }
        for (auto& at : s.vessel_places)
        {
            all(Kind::Free, at.x, at.y);
        }
        break;
    }
}

// The values of a scenario that are not real numbers, and how long its lists are,
// the lists of the other types included.
inline std::vector<std::uint64_t> counts(const malloy::scenario::Scenario& s)
{
    std::vector<std::uint64_t> all{static_cast<std::uint64_t>(s.type),
                                   static_cast<std::uint64_t>(s.steps),
                                   static_cast<std::uint64_t>(s.output_every),
                                   s.particle_settings.seed,
                                   s.particle3d_settings.seed,
                                   s.bodies.size(),
                                   s.bodies3d.size(),
                                   s.particle_list.size(),
                                   s.particle_list3d.size(),
                                   s.rigid_bodies.size(),
                                   s.rigid_bodies3d.size(),
                                   s.rigid_settings.ground.size(),
                                   s.rigid3d_settings.ground.size(),
                                   s.charge_list.size(),
                                   s.charge_list3d.size(),
                                   s.spring_bodies.size(),
                                   s.spring_bodies3d.size(),
                                   s.spring_network.size(),
                                   s.spring_network3d.size()};
    for (const auto* network : {&s.spring_network, &s.spring_network3d})
    {
        for (const auto& spring : network->springs())
        {
            // As the real numbers a draft holds them as, exact up to 2^53.
            all.push_back(std::bit_cast<std::uint64_t>(static_cast<Real>(spring.a)));
            all.push_back(std::bit_cast<std::uint64_t>(static_cast<Real>(spring.b)));
        }
    }
    return all;
}

// The first place where two scenarios differ, or nothing. Numbers are compared bit
// for bit, so -0 and 0 differ, except that a Turned one may be `turned_by` off.
inline std::string difference(const malloy::scenario::Scenario& a,
                              const malloy::scenario::Scenario& b, Real turned_by = 0.0)
{
    std::ostringstream out;
    out.precision(17);
    const std::vector<std::uint64_t> counts_a = counts(a);
    const std::vector<std::uint64_t> counts_b = counts(b);
    if (counts_a != counts_b)
    {
        out << "the type, a count, a seed or the ends of a spring differ";
        return out.str();
    }
    struct Number
    {
        Real value;
        Kind kind;
    };
    std::vector<Number> first;
    each_number(a, [&](const Real& v, Kind kind) { first.push_back({v, kind}); });
    std::size_t at = 0;
    each_number(b, [&](const Real& v, Kind) {
        const Number& n = first[at++];
        const bool close = (n.kind == Kind::Turned && std::abs(n.value - v) <= turned_by) ||
                           (n.kind == Kind::Width && n.value == v);
        if (std::bit_cast<std::uint64_t>(n.value) != std::bit_cast<std::uint64_t>(v) &&
            !close && out.str().empty())
        {
            out << "number " << at - 1 << " is " << n.value << " in one and " << v
                << " in the other";
        }
    });
    return out.str();
}
} // namespace scenario_numbers
