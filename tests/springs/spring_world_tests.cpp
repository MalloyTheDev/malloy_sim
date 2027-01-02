#include <malloy/springs/springs.hpp>

#include <malloy/math/math.hpp>
#include <malloy/sim_core/sim_core.hpp>
#include <test_check.hpp>
#include <world_changes.hpp>

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include <iostream>
#include <limits>
#include <utility>
#include <vector>

using malloy::math::Real;
using malloy::math::Vec2;
using malloy::sim_core::SimulationSettings;
using malloy::sim_core::StepStatus;
using malloy::math::Vec3;
using malloy::springs::accumulate_spring_forces;
using malloy::springs::Spring;
using malloy::springs::SpringBody2D;
using malloy::springs::SpringBody3D;
using malloy::springs::SpringNetwork;
using malloy::springs::SpringWorld;
using malloy::springs::SpringWorld3D;
using malloy::springs::total_elastic_energy;
using malloy::springs::total_elastic_energy3d;
using malloy::springs::total_kinetic_energy;
using malloy::springs::total_kinetic_energy3d;
using malloy::springs::total_momentum;
using malloy::springs::total_momentum3d;

namespace
{
Spring make_spring(std::size_t a, std::size_t b, Real rest, Real k, Real c)
{
    Spring s;
    s.a = a;
    s.b = b;
    s.rest_length = rest;
    s.stiffness = k;
    s.damping = c;
    return s;
}

SpringBody2D body_at(Vec2 position, Vec2 velocity, Real mass)
{
    SpringBody2D b;
    b.position = position;
    b.velocity = velocity;
    b.mass = mass;
    return b;
}

template <class World>
int check_stability_refusal(World& world, StepStatus expected)
{
    const auto bodies = world.bodies();
    const auto forces = world.forces();
    const auto springs = world.network().springs();
    const auto ticks = world.tick_count();
    const auto elapsed = world.elapsed_time();
    for (int attempt = 0; attempt < 2; ++attempt)
    {
        MALLOY_CHECK_TRUE(world.validate() == expected);
        MALLOY_CHECK_TRUE(world.step().status == expected);
        MALLOY_CHECK_EQ(world.tick_count(), ticks);
        MALLOY_CHECK_NEAR(world.elapsed_time(), elapsed, 0.0);
        MALLOY_CHECK_EQ(world.bodies().size(), bodies.size());
        MALLOY_CHECK_EQ(world.forces().size(), forces.size());
        MALLOY_CHECK_EQ(world.network().size(), springs.size());
        for (std::size_t i = 0; i < bodies.size(); ++i)
        {
            const auto& actual = world.bodies()[i];
            MALLOY_CHECK_TRUE(malloy::math::approx_equal(actual.position, bodies[i].position, 0.0));
            MALLOY_CHECK_TRUE(malloy::math::approx_equal(actual.velocity, bodies[i].velocity, 0.0));
            MALLOY_CHECK_NEAR(actual.mass, bodies[i].mass, 0.0);
        }
        for (std::size_t i = 0; i < forces.size(); ++i)
        {
            MALLOY_CHECK_TRUE(malloy::math::approx_equal(world.forces()[i], forces[i], 0.0));
        }
        for (std::size_t i = 0; i < springs.size(); ++i)
        {
            const Spring& actual = world.network().springs()[i];
            MALLOY_CHECK_EQ(actual.a, springs[i].a);
            MALLOY_CHECK_EQ(actual.b, springs[i].b);
            MALLOY_CHECK_NEAR(actual.rest_length, springs[i].rest_length, 0.0);
            MALLOY_CHECK_NEAR(actual.stiffness, springs[i].stiffness, 0.0);
            MALLOY_CHECK_NEAR(actual.damping, springs[i].damping, 0.0);
        }
    }
    return 0;
}

template <class World, class Body, class Axis>
int test_network_stability(Axis axis)
{
    const auto make_world = [&](Real dt, const SpringNetwork& network,
                                std::initializer_list<Real> masses) {
        std::vector<Body> bodies;
        Real position = 0.0;
        for (const Real mass : masses)
        {
            bodies.push_back(Body{axis(position), {}, mass});
            position += 1.0;
        }
        return World{SimulationSettings{dt}, network, std::move(bodies)};
    };

    SpringNetwork chain;
    chain.add(make_spring(0, 1, 1.0, 1.0, 0.0));
    chain.add(make_spring(1, 2, 1.0, 1.0, 0.0));
    // #89: lambda_max is 200.01. Only the incident-edge bound certifies h=0.14.
    World refused{SimulationSettings{0.17}, chain,
                  {{axis(-1.0), {}, 100.0}, {axis(0.0), axis(0.001), 0.01},
                   {axis(1.0), {}, 100.0}}};
    MALLOY_CHECK_EQ(check_stability_refusal(refused, StepStatus::InvalidSettings), 0);
    MALLOY_CHECK_TRUE(make_world(0.14, chain, {100.0, 0.01, 100.0}).step().ok());

    // The high-mass hub needs the mass-row bound to pass at h=1.
    SpringNetwork star;
    std::vector<Body> star_bodies(11);
    star_bodies.front().mass = 1e6;
    for (std::size_t leaf = 1; leaf < star_bodies.size(); ++leaf)
    {
        star.add(make_spring(0, leaf, 1.0, 1.0, 0.0));
        star_bodies[leaf].position = axis(static_cast<Real>(leaf));
    }
    World heavy_hub{SimulationSettings{1.0}, star, std::move(star_bodies)};
    MALLOY_CHECK_TRUE(heavy_hub.validate() == StepStatus::Ok);

    // A per-row minimum would score (4/3)*h^2 and incorrectly pass.
    // The exact eigenvalue is 5/3 and the smaller global bound is 2.
    World light_hub = make_world(13.0 / 8.0, chain, {1.0, 3.0, 1.0});
    MALLOY_CHECK_EQ(check_stability_refusal(light_hub, StepStatus::InvalidSettings), 0);

    SpringNetwork damped_chain;
    damped_chain.add(make_spring(0, 1, 1.0, 0.0, 1.0));
    damped_chain.add(make_spring(1, 2, 1.0, 0.0, 1.0));
    MALLOY_CHECK_TRUE(make_world(0.45, damped_chain, {1.0, 1.0, 1.0}).step().ok());
    World damped_refused = make_world(0.75, damped_chain, {1.0, 1.0, 1.0});
    MALLOY_CHECK_EQ(check_stability_refusal(damped_refused, StepStatus::InvalidSettings), 0);

    // Noncommuting springs and dampers. Their separate maxima at h=1 are
    // each 3. The combined operator has a mode at 4.5.
    SpringNetwork mixed;
    mixed.add(make_spring(0, 1, 1.0, 1.5, 0.0));
    mixed.add(make_spring(1, 2, 1.0, 0.0, 0.75));
    World mixed_refused = make_world(1.0, mixed, {1.0, 1.0, 1.0});
    MALLOY_CHECK_EQ(check_stability_refusal(mixed_refused, StepStatus::InvalidSettings), 0);

    // The first two velocity-first steps have binary-exact forces and states.
    World trajectory{SimulationSettings{0.5}, mixed,
                     {{axis(0.0), {}, 1.0}, {axis(1.0), axis(1.0), 1.0},
                      {axis(2.0), {}, 1.0}}};
    const Real forces[2][3] = {{0.0, -3.0 / 4.0, 3.0 / 4.0},
                               {15.0 / 32.0, -21.0 / 32.0, 6.0 / 32.0}};
    const Real positions[2][3] = {{0.0, 1.0 + 5.0 / 16.0, 2.0 + 3.0 / 16.0},
                                  {15.0 / 128.0, 1.0 + 59.0 / 128.0, 2.0 + 54.0 / 128.0}};
    const Real velocities[2][3] = {{0.0, 5.0 / 8.0, 3.0 / 8.0},
                                   {15.0 / 64.0, 19.0 / 64.0, 30.0 / 64.0}};
    const auto modified_energy = [&] {
        const auto& bodies = trajectory.bodies();
        const auto direction = axis(1.0);
        const Real extension = malloy::math::dot(bodies[1].position - bodies[0].position,
                                                 direction) - 1.0;
        const Real spring_speed = malloy::math::dot(bodies[1].velocity - bodies[0].velocity,
                                                    direction);
        const Real damper_speed = malloy::math::dot(bodies[2].velocity - bodies[1].velocity,
                                                    direction);
        Real kinetic = 0.0;
        for (const Body& body : bodies)
        {
            kinetic += 0.5 * malloy::math::dot(body.velocity, body.velocity);
        }
        return kinetic + 0.75 * extension * extension - 0.375 * extension * spring_speed -
               (3.0 / 32.0) * damper_speed * damper_speed;
    };
    const Real initial_energy = modified_energy();
    for (std::size_t tick = 0; tick < 2; ++tick)
    {
        MALLOY_CHECK_TRUE(trajectory.step().ok());
        auto momentum = axis(0.0);
        for (std::size_t i = 0; i < 3; ++i)
        {
            const Body& body = trajectory.bodies()[i];
            MALLOY_CHECK_TRUE(malloy::math::approx_equal(body.position, axis(positions[tick][i]), 0.0));
            MALLOY_CHECK_TRUE(malloy::math::approx_equal(body.velocity, axis(velocities[tick][i]), 0.0));
            MALLOY_CHECK_TRUE(malloy::math::approx_equal(trajectory.forces()[i], axis(forces[tick][i]), 0.0));
            momentum += body.mass * body.velocity;
        }
        MALLOY_CHECK_TRUE(malloy::math::approx_equal(momentum, axis(1.0), 0.0));
        if (tick == 0)
        {
            MALLOY_CHECK_NEAR(modified_energy() - initial_energy, -75.0 / 512.0, 0.0);
        }
    }

    SpringNetwork disconnected;
    disconnected.add(make_spring(0, 1, 1.0, 1.5, 0.0));
    disconnected.add(make_spring(2, 3, 1.0, 0.0, 0.75));
    disconnected.add(make_spring(1, 4, 0.0, 0.0, 0.0));
    MALLOY_CHECK_TRUE(make_world(1.0, disconnected, {1.0, 1.0, 1.0, 1.0, 1.0, 1.0}).step().ok());
    MALLOY_CHECK_TRUE(make_world(1.0, SpringNetwork{}, {}).step().ok());

    SpringNetwork triangle = chain;
    triangle.add(make_spring(0, 2, 2.0, 1.0, 0.0));
    // The screen has bound 4, while the exact collinear triangle has 3.
    MALLOY_CHECK_TRUE(make_world(1.0, triangle, {1.0, 1.0, 1.0}).validate() ==
                      StepStatus::InvalidSettings);

    SpringNetwork tetrahedron;
    for (std::size_t a = 0; a < 4; ++a)
    {
        for (std::size_t b = a + 1; b < 4; ++b)
        {
            tetrahedron.add(make_spring(a, b, 1.0, 1.0, 0.0));
        }
    }
    MALLOY_CHECK_TRUE(make_world(0.81, tetrahedron, {1.0, 1.0, 1.0, 1.0}).validate() ==
                      StepStatus::Ok);
    MALLOY_CHECK_TRUE(make_world(0.82, tetrahedron, {1.0, 1.0, 1.0, 1.0}).validate() ==
                      StepStatus::InvalidSettings);

    const Real nearby = std::ldexp(1.0, -30);
    for (const Spring spring : {make_spring(0, 1, 1.0, 1.0, 0.0),
                                make_spring(0, 1, 1.0, 0.0, 0.5)})
    {
        SpringNetwork parallel;
        parallel.add(spring);
        parallel.add(spring);
        MALLOY_CHECK_TRUE(make_world(1.0 - nearby, parallel, {1.0, 1.0}).validate() ==
                          StepStatus::Ok);
        for (const Real dt : {1.0, std::nextafter(1.0, 2.0), 1.0 + nearby})
        {
            World limit = make_world(dt, parallel, {1.0, 1.0});
            MALLOY_CHECK_EQ(check_stability_refusal(limit, StepStatus::InvalidSettings), 0);
        }
    }

    // Ordinary summation drops every small edge when the large one comes first.
    const Real tiny = std::ldexp(1.0, -53);
    const Spring large = make_spring(0, 1, 1.0, 2.0 - 4.0 * tiny, 0.0);
    for (const bool large_first : {false, true})
    {
        SpringNetwork rounding;
        if (large_first)
        {
            rounding.add(large);
        }
        for (int i = 0; i < 4; ++i)
        {
            rounding.add(make_spring(0, 1, 1.0, tiny, 0.0));
        }
        if (!large_first)
        {
            rounding.add(large);
        }
        MALLOY_CHECK_TRUE(make_world(1.0, rounding, {1.0, 1.0}).validate() ==
                          StepStatus::InvalidSettings);
    }

    // Exercise a conservatively rounded row near the parser's entity limit.
    constexpr int edge_count = 99998;
    SpringNetwork wide_row;
    for (int i = 0; i < edge_count; ++i)
    {
        wide_row.add(make_spring(0, 1, 1.0, (2.0 - nearby) / edge_count, 0.0));
    }
    MALLOY_CHECK_TRUE(make_world(1.0, wide_row, {1.0, 1.0}).validate() == StepStatus::Ok);

    const auto check_extreme = [&](Real dt, Real mass, Real stiffness, Real damping) {
        SpringNetwork edge;
        edge.add(make_spring(0, 1, 1.0, stiffness, damping));
        MALLOY_CHECK_TRUE(make_world(dt, edge, {mass, mass}).validate() == StepStatus::Ok);
        MALLOY_CHECK_TRUE(make_world(2.0 * dt, edge, {mass, mass}).validate() ==
                          StepStatus::InvalidSettings);
        return 0;
    };
    const Real small_step = std::ldexp(1.0, -600);
    const Real large_step = std::ldexp(1.0, 600);
    MALLOY_CHECK_EQ(check_extreme(small_step, small_step, large_step, 0.0), 0);
    MALLOY_CHECK_EQ(check_extreme(large_step, std::ldexp(1.0, 300), std::ldexp(1.0, -900), 0.0), 0);
    const Real largest = std::numeric_limits<Real>::max();
    MALLOY_CHECK_EQ(check_extreme(0.5, largest, 0.0, largest), 0);

    // Coincident positive-coefficient edges are screened but have no axis.
    World coincident{SimulationSettings{0.5}, mixed, std::vector<Body>(3)};
    MALLOY_CHECK_TRUE(coincident.step().ok());
    for (const auto& force : coincident.forces())
    {
        MALLOY_CHECK_TRUE(malloy::math::approx_equal(force, axis(0.0), 0.0));
    }
    World coincident_refused{SimulationSettings{1.0}, mixed, std::vector<Body>(3)};
    MALLOY_CHECK_EQ(check_stability_refusal(coincident_refused, StepStatus::InvalidSettings), 0);
    return 0;
}

template <class World, class Body, class Axis>
int test_stability_validation(Axis axis)
{
    const Real nan = std::numeric_limits<Real>::quiet_NaN();
    const Real inf = std::numeric_limits<Real>::infinity();
    const std::vector<Body> close = {{axis(0.0), {}, 1.0},
                                     {axis(1.0), {}, 1.0},
                                     {axis(2.0), {}, 1.0}};
    const std::vector<Body> distant = {{axis(0.0), {}, 1.0},
                                       {axis(1e154), {}, 1.0},
                                       {axis(-1e154), {}, 1.0}};
    const Spring unstable = make_spring(0, 1, 1.0, 3.0, 0.0);
    const Spring far = make_spring(1, 2, 1.0, 0.0, 0.0);
    SpringNetwork both;
    both.add(unstable);
    both.add(far);
    World unstable_first{SimulationSettings{1.0}, both, distant};
    MALLOY_CHECK_EQ(check_stability_refusal(unstable_first, StepStatus::InvalidSettings), 0);

    SpringNetwork far_first;
    far_first.add(far);
    far_first.add(unstable);
    World far_world{SimulationSettings{1.0}, far_first, distant};
    MALLOY_CHECK_EQ(check_stability_refusal(far_world, StepStatus::InvalidState), 0);

    SpringNetwork same_edge;
    same_edge.add(make_spring(1, 2, 1.0, 3.0, 0.0));
    World same_edge_world{SimulationSettings{1.0}, same_edge, distant};
    MALLOY_CHECK_EQ(check_stability_refusal(same_edge_world, StepStatus::InvalidState), 0);

    for (const Spring malformed : {
             make_spring(0, 0, 1.0, 1.0, 0.0),
             make_spring(1, std::numeric_limits<std::size_t>::max(), 1.0, 1.0, 0.0),
             make_spring(1, 2, 1.0, -1.0, 0.0),
             make_spring(1, 2, 1.0, 1.0, nan)})
    {
        SpringNetwork bad_topology = both;
        bad_topology.add(malformed);
        World bad_world{SimulationSettings{1.0}, bad_topology, distant};
        MALLOY_CHECK_TRUE(bad_world.validate() == StepStatus::InvalidState);
        MALLOY_CHECK_TRUE(bad_world.step().status == StepStatus::InvalidState);
        for (const Real dt : {0.0, -1.0, inf, nan})
        {
            World bad_dt{SimulationSettings{dt}, bad_topology, distant};
            MALLOY_CHECK_TRUE(bad_dt.validate() == StepStatus::InvalidSettings);
        }
    }

    auto bad_mass = close;
    bad_mass.back().mass = 0.0;
    const World invalid_mass{SimulationSettings{1.0}, both, bad_mass};
    MALLOY_CHECK_TRUE(invalid_mass.validate() == StepStatus::InvalidState);
    auto bad_velocity = close;
    bad_velocity.back().velocity = axis(nan);
    const World invalid_velocity{SimulationSettings{1.0}, both, bad_velocity};
    MALLOY_CHECK_TRUE(invalid_velocity.validate() == StepStatus::InvalidState);

    SpringNetwork inert;
    inert.add(make_spring(0, 1, 0.0, 0.0, 0.0));
    const Real denorm = std::numeric_limits<Real>::denorm_min();
    World invalid_reduced{SimulationSettings{1.0}, inert,
                          {{axis(0.0), {}, denorm}, {axis(1.0), {}, 1.0}}};
    MALLOY_CHECK_EQ(check_stability_refusal(invalid_reduced, StepStatus::InvalidState), 0);

    // After one successful step both bodies are valid, but the edge length
    // can no longer be squared. A cached verdict must not hide the failure.
    World growing{SimulationSettings{1.0}, inert,
                  {{axis(-5e153), axis(-2e153), 1.0},
                   {axis(5e153), axis(2e153), 1.0}}};
    MALLOY_CHECK_TRUE(growing.step().ok());
    MALLOY_CHECK_EQ(growing.tick_count(), std::uint64_t{1});
    MALLOY_CHECK_EQ(check_stability_refusal(growing, StepStatus::InvalidState), 0);

    auto input = close;
    const World lvalue{SimulationSettings{0.5}, both, input};
    const auto input_address = reinterpret_cast<std::uintptr_t>(input.data());
    World rvalue{SimulationSettings{0.5}, both, std::move(input)};
    // Compare the saved address as an integer without touching expired storage.
    MALLOY_CHECK_TRUE(reinterpret_cast<std::uintptr_t>(rvalue.bodies().data()) != input_address);
    auto other_input = close;
    const World independent{SimulationSettings{0.5}, both, other_input};
    other_input.front().mass = 0.001;
    MALLOY_CHECK_NEAR(independent.bodies().front().mass, 1.0, 0.0);
    MALLOY_CHECK_TRUE(independent.validate() == StepStatus::Ok);

    World assigned{SimulationSettings{1.0}, inert,
                   {{axis(0.0), axis(0.25), 1.0}, {axis(1.0), {}, 1.0}}};
    MALLOY_CHECK_TRUE(assigned.step().ok());
    World copied{assigned};
    MALLOY_CHECK_EQ(copied.tick_count(), std::uint64_t{1});
    assigned = unstable_first;
    MALLOY_CHECK_EQ(assigned.bodies().size(), distant.size());
    MALLOY_CHECK_EQ(check_stability_refusal(assigned, StepStatus::InvalidSettings), 0);
    assigned = copied;
    MALLOY_CHECK_EQ(assigned.bodies().size(), std::size_t{2});
    MALLOY_CHECK_EQ(assigned.tick_count(), std::uint64_t{1});
    MALLOY_CHECK_TRUE(malloy::math::approx_equal(assigned.bodies()[0].position, axis(0.25), 0.0));

    World moved{std::move(assigned)};
    MALLOY_CHECK_EQ(check_stability_refusal(assigned, StepStatus::InvalidSettings), 0);
    MALLOY_CHECK_TRUE(moved.step().ok());
    assigned = std::move(moved);
    MALLOY_CHECK_EQ(assigned.tick_count(), std::uint64_t{2});
    MALLOY_CHECK_EQ(check_stability_refusal(moved, StepStatus::InvalidSettings), 0);
    World& same_world = assigned;
    assigned = same_world;
    assigned = std::move(same_world);
    MALLOY_CHECK_EQ(assigned.tick_count(), std::uint64_t{2});
    MALLOY_CHECK_TRUE(assigned.step().ok());
    MALLOY_CHECK_TRUE(lvalue.validate() == StepStatus::Ok);
    MALLOY_CHECK_TRUE(rvalue.validate() == StepStatus::Ok);
    return 0;
}
// Changing a running world (ADR 0020). `at` puts a body of a mass at a place on
// the axis, moving.
template <class World, class Body, class At>
int check_changes(const At& at)
{
    const SimulationSettings sim{0.01};
    const std::vector<Body> four = {at(0.0, 1.0), at(1.3, 2.0), at(2.1, 0.5), at(3.4, 1.0)};
    MALLOY_CHECK_EQ(world_changes::check_object_changes(
                        [&](const std::vector<Body>& bodies) {
                            return World{sim, SpringNetwork{}, bodies};
                        },
                        four, at(5.0, 3.0), at(0.0, 0.0)),
                    "");

    // 0-1, 1-2, 2-3, 0-3, 1-3: every body holds springs on both sides of others.
    SpringNetwork network;
    network.add(make_spring(0, 1, 1.0, 10.0, 0.1));
    network.add(make_spring(1, 2, 1.0, 20.0, 0.2));
    network.add(make_spring(2, 3, 1.0, 30.0, 0.3));
    network.add(make_spring(0, 3, 3.0, 40.0, 0.4));
    network.add(make_spring(1, 3, 2.0, 50.0, 0.5));
    World start{sim, network, four};
    for (int i = 0; i < 30; ++i)
    {
        MALLOY_CHECK_TRUE(start.step().ok());
    }

    struct Left
    {
        std::size_t a;
        std::size_t b;
        Real stiffness;
    };
    const std::vector<std::vector<Left>> expected = {
        {{0, 1, 20.0}, {1, 2, 30.0}, {0, 2, 50.0}}, // without body 0
        {{1, 2, 30.0}, {0, 2, 40.0}},
        {{0, 1, 10.0}, {0, 2, 40.0}, {1, 2, 50.0}},
        {{0, 1, 10.0}, {1, 2, 20.0}},
    };
    for (std::size_t removed = 0; removed < four.size(); ++removed)
    {
        World world = start;
        MALLOY_CHECK_TRUE(world.remove(removed) == StepStatus::Ok);
        const std::vector<Spring>& springs = world.network().springs();
        MALLOY_CHECK_EQ(springs.size(), expected[removed].size());
        for (std::size_t i = 0; i < springs.size(); ++i)
        {
            MALLOY_CHECK_EQ(springs[i].a, expected[removed][i].a);
            MALLOY_CHECK_EQ(springs[i].b, expected[removed][i].b);
            MALLOY_CHECK_EQ(springs[i].stiffness, expected[removed][i].stiffness);
        }
        // The forces of the last step stay with their bodies.
        auto forces = start.forces();
        forces.erase(forces.begin() + static_cast<std::ptrdiff_t>(removed));
        MALLOY_CHECK_TRUE(world_changes::same_bits(world.forces(), forces));
        // No spring world remembers more than this, so the rest of the run is
        // that of a world built now.
        World built{sim, world.network(), world.bodies()};
        for (int i = 0; i < 50; ++i)
        {
            MALLOY_CHECK_TRUE(world.step().ok());
            MALLOY_CHECK_TRUE(built.step().ok());
        }
        MALLOY_CHECK_TRUE(world_changes::same_bits(world.bodies(), built.bodies()));
        MALLOY_CHECK_EQ(world.tick_count(), std::uint64_t{80});
    }

    // The network is checked as it would be at the start: one spring too stiff
    // is refused, and so is a mass too light for the springs on it.
    World world = start;
    SpringNetwork stiff = world.network();
    stiff.add(make_spring(0, 2, 2.0, 1e6, 0.0));
    MALLOY_CHECK_TRUE(world.set_network(stiff) == StepStatus::InvalidSettings);
    MALLOY_CHECK_TRUE(world.replace(1, at(1.3, 1e-4)) == StepStatus::InvalidSettings);
    SpringNetwork dangling = world.network();
    dangling.add(make_spring(0, 4, 1.0, 1.0, 0.0));
    MALLOY_CHECK_TRUE(world.set_network(dangling) == StepStatus::InvalidState);
    MALLOY_CHECK_TRUE(world_changes::same_future(world, start));

    MALLOY_CHECK_TRUE(world.add(at(5.0, 1.0)) == StepStatus::Ok);
    MALLOY_CHECK_TRUE(world.set_network(dangling) == StepStatus::Ok); // no longer dangling
    MALLOY_CHECK_TRUE(world.step().ok());
    MALLOY_CHECK_TRUE(world.set_network(world.network()) == StepStatus::Ok);
    MALLOY_CHECK_EQ(world.network().size(), std::size_t{6});
    MALLOY_CHECK_TRUE(world.set_network(SpringNetwork{}) == StepStatus::Ok);
    MALLOY_CHECK_TRUE(world.replace(1, at(1.3, 1e-4)) == StepStatus::Ok);
    MALLOY_CHECK_TRUE(world.step().ok());

    // A world that starts with too stiff a network runs once it has a softer one.
    World unstable{sim, stiff, four};
    MALLOY_CHECK_FALSE(unstable.step().ok());
    MALLOY_CHECK_TRUE(unstable.set_network(network) == StepStatus::Ok);
    MALLOY_CHECK_TRUE(unstable.step().ok());
    return 0;
}
} // namespace

int main()
{
    const auto along_x = [](Real value) { return Vec2{value, 0.0}; };
    const auto along_z = [](Real value) { return Vec3{0.0, 0.0, value}; };
    MALLOY_CHECK_EQ((test_network_stability<SpringWorld, SpringBody2D>(along_x)), 0);
    MALLOY_CHECK_EQ((test_network_stability<SpringWorld3D, SpringBody3D>(along_z)), 0);
    MALLOY_CHECK_EQ((test_stability_validation<SpringWorld, SpringBody2D>(along_x)), 0);
    MALLOY_CHECK_EQ((test_stability_validation<SpringWorld3D, SpringBody3D>(along_z)), 0);

    const Real eps = 1e-12;
    const Real inf = std::numeric_limits<Real>::infinity();
    const Real nan = std::numeric_limits<Real>::quiet_NaN();

    // --- Spring validation, including the self-spring case. ---
    {
        MALLOY_CHECK_TRUE(make_spring(0, 1, 1.0, 10.0, 0.5).is_valid());
        MALLOY_CHECK_TRUE(make_spring(0, 1, 0.0, 0.0, 0.0).is_valid()); // all zero is legal
        // A body cannot be sprung to itself: the axis would be undefined forever.
        MALLOY_CHECK_FALSE(make_spring(2, 2, 1.0, 10.0, 0.0).is_valid());
        MALLOY_CHECK_FALSE(make_spring(0, 1, -1.0, 10.0, 0.0).is_valid());
        MALLOY_CHECK_FALSE(make_spring(0, 1, 1.0, -10.0, 0.0).is_valid());
        MALLOY_CHECK_FALSE(make_spring(0, 1, 1.0, 10.0, -0.5).is_valid());
        MALLOY_CHECK_FALSE(make_spring(0, 1, nan, 10.0, 0.0).is_valid());
        MALLOY_CHECK_FALSE(make_spring(0, 1, 1.0, inf, 0.0).is_valid());
    }

    // --- Body validation. ---
    {
        MALLOY_CHECK_TRUE(body_at(Vec2{1.0, 2.0}, Vec2{3.0, 4.0}, 2.5).is_valid());
        MALLOY_CHECK_FALSE(body_at(Vec2{}, Vec2{}, 0.0).is_valid());
        MALLOY_CHECK_FALSE(body_at(Vec2{}, Vec2{}, -1.0).is_valid());
        MALLOY_CHECK_FALSE(body_at(Vec2{}, Vec2{}, inf).is_valid());
        MALLOY_CHECK_FALSE(body_at(Vec2{nan, 0.0}, Vec2{}, 1.0).is_valid());
    }

    // --- Network add/remove is deterministic, and remove preserves the
    //     relative order of everything else. ---
    {
        SpringNetwork n;
        MALLOY_CHECK_EQ(n.add(make_spring(0, 1, 1.0, 1.0, 0.0)), std::size_t{0});
        MALLOY_CHECK_EQ(n.add(make_spring(1, 2, 2.0, 2.0, 0.0)), std::size_t{1});
        MALLOY_CHECK_EQ(n.add(make_spring(2, 3, 3.0, 3.0, 0.0)), std::size_t{2});
        MALLOY_CHECK_EQ(n.size(), std::size_t{3});

        MALLOY_CHECK_TRUE(n.remove(1));
        MALLOY_CHECK_EQ(n.size(), std::size_t{2});
        // The survivors keep their relative order: rest lengths 1 then 3.
        MALLOY_CHECK_NEAR(n.springs()[0].rest_length, 1.0, eps);
        MALLOY_CHECK_NEAR(n.springs()[1].rest_length, 3.0, eps);

        MALLOY_CHECK_FALSE(n.remove(99)); // out of range changes nothing
        MALLOY_CHECK_EQ(n.size(), std::size_t{2});

        // Endpoint ids are checked against the world's body count.
        MALLOY_CHECK_TRUE(n.is_valid_for(4));
        MALLOY_CHECK_FALSE(n.is_valid_for(3)); // body 3 no longer exists
    }

    // --- Hooke's law, with exact hand-computed values. Bodies are 3 apart on a
    //     spring with rest length 2, so the extension is 1 and k = 10 gives a
    //     force of 10 pulling them together. ---
    {
        const std::vector<SpringBody2D> bodies = {
            body_at(Vec2{0.0, 0.0}, Vec2{}, 1.0),
            body_at(Vec2{3.0, 0.0}, Vec2{}, 1.0)};
        SpringNetwork n;
        n.add(make_spring(0, 1, 2.0, 10.0, 0.0));

        std::vector<Vec2> forces(2);
        accumulate_spring_forces(n, bodies, forces);
        // Stretched, so body 0 is pulled toward +x and body 1 toward -x.
        MALLOY_CHECK_VEC2_NEAR(forces[0], Vec2(10.0, 0.0), eps);
        MALLOY_CHECK_VEC2_NEAR(forces[1], Vec2(-10.0, 0.0), eps);
        // Equal and opposite, exactly.
        MALLOY_CHECK_VEC2_NEAR(forces[0] + forces[1], Vec2(0.0, 0.0), 0.0);
    }

    // --- Compression pushes apart: the opposite direction from extension. ---
    {
        const std::vector<SpringBody2D> bodies = {
            body_at(Vec2{0.0, 0.0}, Vec2{}, 1.0),
            body_at(Vec2{1.0, 0.0}, Vec2{}, 1.0)};
        SpringNetwork n;
        n.add(make_spring(0, 1, 3.0, 10.0, 0.0)); // rest 3, actual 1: compressed by 2

        std::vector<Vec2> forces(2);
        accumulate_spring_forces(n, bodies, forces);
        MALLOY_CHECK_VEC2_NEAR(forces[0], Vec2(-20.0, 0.0), eps); // pushed away from b
        MALLOY_CHECK_VEC2_NEAR(forces[1], Vec2(20.0, 0.0), eps);
    }

    // --- A spring at exactly its rest length with no relative motion produces
    //     no force at all. ---
    {
        const std::vector<SpringBody2D> bodies = {
            body_at(Vec2{0.0, 0.0}, Vec2{1.0, 1.0}, 1.0),
            body_at(Vec2{2.0, 0.0}, Vec2{1.0, 1.0}, 1.0)}; // same velocity
        SpringNetwork n;
        n.add(make_spring(0, 1, 2.0, 100.0, 5.0));

        std::vector<Vec2> forces(2);
        accumulate_spring_forces(n, bodies, forces);
        MALLOY_CHECK_VEC2_NEAR(forces[0], Vec2(0.0, 0.0), eps);
        MALLOY_CHECK_VEC2_NEAR(forces[1], Vec2(0.0, 0.0), eps);
    }

    // --- Zero stiffness produces no elastic force however stretched. ---
    {
        const std::vector<SpringBody2D> bodies = {
            body_at(Vec2{0.0, 0.0}, Vec2{}, 1.0),
            body_at(Vec2{50.0, 0.0}, Vec2{}, 1.0)};
        SpringNetwork n;
        n.add(make_spring(0, 1, 1.0, 0.0, 0.0));

        std::vector<Vec2> forces(2);
        accumulate_spring_forces(n, bodies, forces);
        MALLOY_CHECK_VEC2_NEAR(forces[0], Vec2(0.0, 0.0), eps);
    }

    // --- Damping uses the AXIAL relative velocity, not the full relative
    //     speed. The perpendicular component must contribute nothing. ---
    {
        // At rest length, so the elastic term is zero and only damping acts.
        // Relative velocity is (3, 4): axial component along +x is 3.
        const std::vector<SpringBody2D> bodies = {
            body_at(Vec2{0.0, 0.0}, Vec2{0.0, 0.0}, 1.0),
            body_at(Vec2{2.0, 0.0}, Vec2{3.0, 4.0}, 1.0)};
        SpringNetwork n;
        n.add(make_spring(0, 1, 2.0, 100.0, 2.0));

        std::vector<Vec2> forces(2);
        accumulate_spring_forces(n, bodies, forces);
        // c * v_axial = 2 * 3 = 6, along the axis only. Using |v_rel| = 5 would
        // give 10, and a perpendicular leak would give a nonzero y.
        MALLOY_CHECK_VEC2_NEAR(forces[0], Vec2(6.0, 0.0), eps);
        MALLOY_CHECK_VEC2_NEAR(forces[1], Vec2(-6.0, 0.0), eps);
    }

    // --- Damping opposes relative axial motion, in both directions. ---
    {
        SpringNetwork n;
        n.add(make_spring(0, 1, 2.0, 0.0, 3.0)); // damper only

        // Separating: the force must pull them back together.
        const std::vector<SpringBody2D> apart = {
            body_at(Vec2{0.0, 0.0}, Vec2{-1.0, 0.0}, 1.0),
            body_at(Vec2{2.0, 0.0}, Vec2{1.0, 0.0}, 1.0)};
        std::vector<Vec2> f_apart(2);
        accumulate_spring_forces(n, apart, f_apart);
        MALLOY_CHECK_TRUE(f_apart[0].x > 0.0); // body 0 pulled toward +x
        MALLOY_CHECK_TRUE(f_apart[1].x < 0.0);

        // Approaching: the force must push them apart.
        const std::vector<SpringBody2D> closing = {
            body_at(Vec2{0.0, 0.0}, Vec2{1.0, 0.0}, 1.0),
            body_at(Vec2{2.0, 0.0}, Vec2{-1.0, 0.0}, 1.0)};
        std::vector<Vec2> f_close(2);
        accumulate_spring_forces(n, closing, f_close);
        MALLOY_CHECK_TRUE(f_close[0].x < 0.0);
        MALLOY_CHECK_TRUE(f_close[1].x > 0.0);
    }

    // --- MANY-TO-ONE: several springs incident on one body must ACCUMULATE.
    //     An implementation that assigns instead of adding, or that stops after
    //     the first incident spring, gives a different answer here. ---
    {
        // Body 1 in the middle, pulled by two stretched springs from opposite
        // sides with DIFFERENT stiffnesses, so the two contributions cannot
        // cancel and neither can be mistaken for the total.
        const std::vector<SpringBody2D> bodies = {
            body_at(Vec2{-3.0, 0.0}, Vec2{}, 1.0),
            body_at(Vec2{0.0, 0.0}, Vec2{}, 1.0),
            body_at(Vec2{4.0, 0.0}, Vec2{}, 1.0)};
        SpringNetwork n;
        n.add(make_spring(0, 1, 1.0, 2.0, 0.0)); // length 3, ext 2, k 2 -> 4
        n.add(make_spring(1, 2, 1.0, 5.0, 0.0)); // length 4, ext 3, k 5 -> 15

        std::vector<Vec2> forces(3);
        accumulate_spring_forces(n, bodies, forces);
        // Spring 0 pulls body 1 toward body 0, i.e. -x by 4.
        // Spring 1 pulls body 1 toward body 2, i.e. +x by 15.
        MALLOY_CHECK_VEC2_NEAR(forces[1], Vec2(11.0, 0.0), eps);
        MALLOY_CHECK_VEC2_NEAR(forces[0], Vec2(4.0, 0.0), eps);
        MALLOY_CHECK_VEC2_NEAR(forces[2], Vec2(-15.0, 0.0), eps);
        // Every spring being equal and opposite means the whole network sums to
        // zero, whatever its topology.
        MALLOY_CHECK_VEC2_NEAR(forces[0] + forces[1] + forces[2], Vec2(0.0, 0.0), 1e-14);
    }

    // --- accumulate_spring_forces ADDS into the buffer rather than assigning,
    //     which is what makes the many-to-one case work at all. ---
    {
        const std::vector<SpringBody2D> bodies = {
            body_at(Vec2{0.0, 0.0}, Vec2{}, 1.0),
            body_at(Vec2{3.0, 0.0}, Vec2{}, 1.0)};
        SpringNetwork n;
        n.add(make_spring(0, 1, 2.0, 10.0, 0.0));

        std::vector<Vec2> forces = {Vec2{100.0, 7.0}, Vec2{-100.0, -7.0}};
        accumulate_spring_forces(n, bodies, forces);
        MALLOY_CHECK_VEC2_NEAR(forces[0], Vec2(110.0, 7.0), eps);
        MALLOY_CHECK_VEC2_NEAR(forces[1], Vec2(-110.0, -7.0), eps);
    }

    // --- Removing one spring changes only that spring's contribution. ---
    {
        const std::vector<SpringBody2D> bodies = {
            body_at(Vec2{-3.0, 0.0}, Vec2{}, 1.0),
            body_at(Vec2{0.0, 0.0}, Vec2{}, 1.0),
            body_at(Vec2{4.0, 0.0}, Vec2{}, 1.0)};
        SpringNetwork n;
        n.add(make_spring(0, 1, 1.0, 2.0, 0.0));
        n.add(make_spring(1, 2, 1.0, 5.0, 0.0));

        std::vector<Vec2> both(3);
        accumulate_spring_forces(n, bodies, both);

        MALLOY_CHECK_TRUE(n.remove(0)); // drop the first spring
        std::vector<Vec2> one(3);
        accumulate_spring_forces(n, bodies, one);

        // Body 2 only ever touched the surviving spring, so it is unchanged.
        MALLOY_CHECK_VEC2_NEAR(one[2], both[2], 0.0);
        // Body 0 only touched the removed spring, so it now gets nothing.
        MALLOY_CHECK_VEC2_NEAR(one[0], Vec2(0.0, 0.0), eps);
        // Body 1 loses exactly the removed spring's contribution.
        MALLOY_CHECK_VEC2_NEAR(one[1], both[1] - Vec2(-4.0, 0.0), eps);
    }

    // --- Coincident endpoints have no axis, so they contribute nothing rather
    //     than producing NaN. ---
    {
        const std::vector<SpringBody2D> bodies = {
            body_at(Vec2{1.0, 1.0}, Vec2{}, 1.0),
            body_at(Vec2{1.0, 1.0}, Vec2{2.0, 0.0}, 1.0)};
        SpringNetwork n;
        n.add(make_spring(0, 1, 2.0, 100.0, 5.0));

        std::vector<Vec2> forces(2);
        accumulate_spring_forces(n, bodies, forces);
        MALLOY_CHECK_TRUE(malloy::math::is_finite(forces[0]));
        MALLOY_CHECK_TRUE(malloy::math::is_finite(forces[1]));
        MALLOY_CHECK_VEC2_NEAR(forces[0], Vec2(0.0, 0.0), eps);
        MALLOY_CHECK_VEC2_NEAR(forces[1], Vec2(0.0, 0.0), eps);
    }

    // --- A mismatched force buffer is a caller error and changes nothing. ---
    {
        const std::vector<SpringBody2D> bodies = {
            body_at(Vec2{0.0, 0.0}, Vec2{}, 1.0),
            body_at(Vec2{3.0, 0.0}, Vec2{}, 1.0)};
        SpringNetwork n;
        n.add(make_spring(0, 1, 2.0, 10.0, 0.0));

        std::vector<Vec2> wrong_size(5, Vec2{1.0, 1.0});
        accumulate_spring_forces(n, bodies, wrong_size);
        for (const Vec2& f : wrong_size)
        {
            MALLOY_CHECK_VEC2_NEAR(f, Vec2(1.0, 1.0), 0.0);
        }
    }

    // --- A spring referencing a body that does not exist makes the world
    //     invalid, rather than being silently skipped every step. ---
    {
        SpringNetwork n;
        n.add(make_spring(0, 5, 1.0, 10.0, 0.0));
        SpringWorld w{SimulationSettings{0.001}, n,
                      {body_at(Vec2{}, Vec2{}, 1.0), body_at(Vec2{1.0, 0.0}, Vec2{}, 1.0)}};
        MALLOY_CHECK_TRUE(w.validate() == StepStatus::InvalidState);
        MALLOY_CHECK_TRUE(w.step().status == StepStatus::InvalidState);
        MALLOY_CHECK_EQ(w.tick_count(), std::uint64_t{0});
    }
    {
        SpringNetwork n;
        n.add(make_spring(1, 1, 1.0, 10.0, 0.0)); // self-spring
        SpringWorld w{SimulationSettings{0.001}, n,
                      {body_at(Vec2{}, Vec2{}, 1.0), body_at(Vec2{1.0, 0.0}, Vec2{}, 1.0)}};
        MALLOY_CHECK_TRUE(w.validate() == StepStatus::InvalidState);
    }

    // --- Failed validation leaves the state untouched. ---
    {
        SpringNetwork n;
        n.add(make_spring(0, 1, 1.0, 10.0, 0.0));
        const std::vector<SpringBody2D> before = {
            body_at(Vec2{0.0, 0.0}, Vec2{1.0, 2.0}, 1.0),
            body_at(Vec2{3.0, 0.0}, Vec2{}, 1.0)};
        SpringWorld w{SimulationSettings{0.0}, n, before}; // dt invalid
        MALLOY_CHECK_TRUE(w.step().status == StepStatus::InvalidSettings);
        MALLOY_CHECK_EQ(w.tick_count(), std::uint64_t{0});
        MALLOY_CHECK_VEC2_NEAR(w.bodies()[0].position, before[0].position, 0.0);
        MALLOY_CHECK_VEC2_NEAR(w.bodies()[0].velocity, before[0].velocity, 0.0);
    }

    // --- A stretched spring pulls its endpoints together: the end-to-end
    //     behaviour a force-only library could not test. ---
    {
        SpringNetwork n;
        n.add(make_spring(0, 1, 1.0, 20.0, 0.0));
        SpringWorld w{SimulationSettings{0.001}, n,
                      {body_at(Vec2{-2.0, 0.0}, Vec2{}, 1.0),
                       body_at(Vec2{2.0, 0.0}, Vec2{}, 1.0)}};
        const Real start = malloy::math::distance(w.bodies()[1].position,
                                                  w.bodies()[0].position);
        for (int i = 0; i < 100; ++i)
        {
            MALLOY_CHECK_TRUE(w.step().ok());
        }
        const Real after = malloy::math::distance(w.bodies()[1].position,
                                                  w.bodies()[0].position);
        MALLOY_CHECK_TRUE(after < start); // it contracted
    }

    // --- INVARIANT: a spring network cannot change total momentum, at any
    //     stiffness and any damping, because every contribution is equal and
    //     opposite. ---
    {
        for (const Real damping : {0.0, 1.5})
        {
            SpringNetwork n;
            n.add(make_spring(0, 1, 1.0, 30.0, damping));
            n.add(make_spring(1, 2, 2.0, 12.0, damping));
            n.add(make_spring(0, 2, 4.0, 7.0, damping));
            const std::vector<SpringBody2D> start = {
                body_at(Vec2{-1.5, 0.3}, Vec2{0.4, -0.2}, 1.0),
                body_at(Vec2{0.7, -0.4}, Vec2{-0.1, 0.5}, 2.5),
                body_at(Vec2{1.9, 1.1}, Vec2{0.25, 0.15}, 0.75)};
            const Vec2 p0 = total_momentum(start);

            SpringWorld w{SimulationSettings{0.0005}, n, start};
            for (int i = 0; i < 4000; ++i)
            {
                MALLOY_CHECK_TRUE(w.step().ok());
            }
            MALLOY_CHECK_VEC2_NEAR(total_momentum(w.bodies()), p0, 1e-10);
        }
    }

    // --- Damping removes energy and an undamped network does not. Kinetic plus
    //     elastic is what a spring conserves, so both terms are needed. ---
    {
        SpringNetwork undamped;
        undamped.add(make_spring(0, 1, 1.0, 40.0, 0.0));
        SpringNetwork damped;
        damped.add(make_spring(0, 1, 1.0, 40.0, 2.0));

        const std::vector<SpringBody2D> start = {
            body_at(Vec2{-1.5, 0.0}, Vec2{}, 1.0),
            body_at(Vec2{1.5, 0.0}, Vec2{}, 1.0)};
        const Real e0 = total_kinetic_energy(start) + total_elastic_energy(undamped, start);

        SpringWorld a{SimulationSettings{0.0002}, undamped, start};
        SpringWorld b{SimulationSettings{0.0002}, damped, start};
        for (int i = 0; i < 5000; ++i)
        {
            MALLOY_CHECK_TRUE(a.step().ok());
            MALLOY_CHECK_TRUE(b.step().ok());
        }
        const Real ea = total_kinetic_energy(a.bodies()) +
                        total_elastic_energy(a.network(), a.bodies());
        const Real eb = total_kinetic_energy(b.bodies()) +
                        total_elastic_energy(b.network(), b.bodies());

        // Undamped: bounded by the integrator's own drift, not exactly equal.
        MALLOY_CHECK_NEAR(ea, e0, e0 * 0.01);
        // Damped: strictly and obviously less, not merely different.
        MALLOY_CHECK_TRUE(eb < e0 * 0.5);
    }

    // --- Elastic energy is zero at rest length and grows with the square of
    //     the extension. ---
    {
        SpringNetwork n;
        n.add(make_spring(0, 1, 2.0, 8.0, 0.0));
        const std::vector<SpringBody2D> at_rest = {
            body_at(Vec2{0.0, 0.0}, Vec2{}, 1.0), body_at(Vec2{2.0, 0.0}, Vec2{}, 1.0)};
        const std::vector<SpringBody2D> stretched = {
            body_at(Vec2{0.0, 0.0}, Vec2{}, 1.0), body_at(Vec2{5.0, 0.0}, Vec2{}, 1.0)};
        MALLOY_CHECK_NEAR(total_elastic_energy(n, at_rest), 0.0, eps);
        // (1/2) k e^2 = 0.5 * 8 * 9 = 36
        MALLOY_CHECK_NEAR(total_elastic_energy(n, stretched), 36.0, eps);
    }

    // --- With no springs at all, bodies coast unchanged: the guard that M13
    //     did not alter anything about free translational motion. ---
    {
        SpringWorld w{SimulationSettings{0.5}, SpringNetwork{},
                      {body_at(Vec2{1.0, 2.0}, Vec2{3.0, -4.0}, 2.0)}};
        MALLOY_CHECK_TRUE(w.step().ok());
        MALLOY_CHECK_VEC2_NEAR(w.bodies()[0].velocity, Vec2(3.0, -4.0), eps);
        MALLOY_CHECK_VEC2_NEAR(w.bodies()[0].position, Vec2(2.5, 0.0), eps);
        MALLOY_CHECK_EQ(w.tick_count(), std::uint64_t{1});
    }

    // --- The accumulator is cleared each step, so forces do not compound. ---
    {
        SpringNetwork n;
        n.add(make_spring(0, 1, 1.0, 10.0, 0.0));
        SpringWorld w{SimulationSettings{0.0001}, n,
                      {body_at(Vec2{0.0, 0.0}, Vec2{}, 1.0),
                       body_at(Vec2{2.0, 0.0}, Vec2{}, 1.0)}};
        MALLOY_CHECK_TRUE(w.step().ok());
        const Vec2 first = w.forces()[0];
        MALLOY_CHECK_TRUE(w.step().ok());
        const Vec2 second = w.forces()[0];
        // dt is tiny, so the geometry barely moved: without clearing, the second
        // reading would be roughly twice the first.
        MALLOY_CHECK_NEAR(second.x, first.x, first.x * 0.01);
    }

    // --- Determinism and elapsed time. ---
    {
        SpringNetwork n;
        n.add(make_spring(0, 1, 1.0, 25.0, 0.4));
        n.add(make_spring(1, 2, 1.5, 9.0, 0.2));
        const std::vector<SpringBody2D> start = {
            body_at(Vec2{-1.0, 0.2}, Vec2{0.3, 0.0}, 1.0),
            body_at(Vec2{0.4, -0.3}, Vec2{0.0, 0.2}, 2.0),
            body_at(Vec2{1.7, 0.6}, Vec2{-0.2, 0.1}, 0.5)};
        SpringWorld a{SimulationSettings{0.001}, n, start};
        SpringWorld b{SimulationSettings{0.001}, n, start};
        for (int i = 0; i < 500; ++i)
        {
            MALLOY_CHECK_TRUE(a.step().ok());
            MALLOY_CHECK_TRUE(b.step().ok());
        }
        for (std::size_t i = 0; i < start.size(); ++i)
        {
            MALLOY_CHECK_VEC2_NEAR(a.bodies()[i].position, b.bodies()[i].position, 0.0);
            MALLOY_CHECK_VEC2_NEAR(a.bodies()[i].velocity, b.bodies()[i].velocity, 0.0);
        }
    }
    {
        SpringWorld w{SimulationSettings{0.1}, SpringNetwork{},
                      {body_at(Vec2{}, Vec2{}, 1.0)}};
        for (int i = 0; i < 10; ++i)
        {
            MALLOY_CHECK_TRUE(w.step().ok());
        }
        MALLOY_CHECK_NEAR(w.elapsed_time(), 1.0, 1e-17);
        MALLOY_CHECK_NEAR(w.simulation_settings().dt, 0.1, eps);
    }

    // --- Empty world. ---
    {
        SpringWorld w{SimulationSettings{0.01}, SpringNetwork{}, {}};
        MALLOY_CHECK_TRUE(w.step().ok());
        MALLOY_CHECK_EQ(w.tick_count(), std::uint64_t{1});
        MALLOY_CHECK_VEC2_NEAR(total_momentum({}), Vec2(0.0, 0.0), eps);
        MALLOY_CHECK_NEAR(total_kinetic_energy({}), 0.0, eps);
        MALLOY_CHECK_NEAR(total_elastic_energy(SpringNetwork{}, {}), 0.0, eps);
    }

    // --- Every force-value assertion above uses a HORIZONTAL spring, so the
    //     y component of the separation is never exercised: replacing
    //     dot(delta, delta) with delta.x * delta.x passes all of them. That is
    //     the asymmetric-configuration rule in docs/05, and this is the case
    //     that enforces it.
    //
    //     Off-axis and off-origin. delta = (3, 4), so length is exactly 5 and
    //     the axis is exactly (0.6, 0.8) with no rounding. ---
    {
        const std::vector<SpringBody2D> bodies = {
            body_at(Vec2{1.0, 2.0}, Vec2{-1.0, 1.0}, 1.0),
            body_at(Vec2{4.0, 6.0}, Vec2{1.0, 2.0}, 1.0)};
        SpringNetwork n;
        n.add(make_spring(0, 1, 3.0, 10.0, 3.0));

        // extension = 5 - 3 = 2, so the spring term is 10 * 2 = 20.
        // relative velocity = (2, 1), axial speed = dot((2,1),(0.6,0.8)) = 2,
        // so the damper term is 3 * 2 = 6. Total 26 along (0.6, 0.8).
        std::vector<Vec2> forces = {Vec2{}, Vec2{}};
        accumulate_spring_forces(n, bodies, forces);
        MALLOY_CHECK_VEC2_NEAR(forces[0], Vec2(15.6, 20.8), eps);
        MALLOY_CHECK_VEC2_NEAR(forces[1], Vec2(-15.6, -20.8), eps);
    }
    {
        // A purely VERTICAL spring, where delta.x is zero. Under the horizontal
        // -only mistake this hits the coincident-endpoint guard and produces
        // exactly nothing, which is the failure that would be silent.
        const std::vector<SpringBody2D> bodies = {
            body_at(Vec2{-2.0, 1.0}, Vec2{}, 1.0),
            body_at(Vec2{-2.0, 4.0}, Vec2{}, 1.0)};
        SpringNetwork n;
        n.add(make_spring(0, 1, 1.0, 5.0, 0.0));

        std::vector<Vec2> forces = {Vec2{}, Vec2{}};
        accumulate_spring_forces(n, bodies, forces);
        MALLOY_CHECK_VEC2_NEAR(forces[0], Vec2(0.0, 10.0), eps); // 5 * (3 - 1)
        MALLOY_CHECK_VEC2_NEAR(forces[1], Vec2(0.0, -10.0), eps);
    }

    // --- Issue #15, first half: a separation whose SQUARE overflows is refused
    //     rather than silently deleting the spring.
    //
    //     The force kernel computes dot(delta, delta), which reaches infinity
    //     once the endpoints are more than sqrt(DBL_MAX) apart, about 1.34e154,
    //     while both positions are still perfectly finite. The kernel's guard
    //     then cannot distinguish that from coincident endpoints and skips the
    //     spring, so the spring stops existing and the bodies coast apart
    //     forever with every step reporting Ok. Measured before the fix: two
    //     bodies 2e154 apart with stiffness 1 reported kinetic energy of
    //     exactly 0.00000000e+00 for 2000 steps. ---
    {
        SpringNetwork n;
        n.add(make_spring(0, 1, 1.0, 1.0, 0.0));

        // 2e150 apart: the square is 4e300, still representable, so this runs.
        SpringWorld near{SimulationSettings{0.001}, n,
                         {body_at(Vec2{0.0, 0.0}, Vec2{}, 1.0),
                          body_at(Vec2{2.0e150, 0.0}, Vec2{}, 1.0)}};
        MALLOY_CHECK_TRUE(near.validate() == StepStatus::Ok);
        MALLOY_CHECK_TRUE(near.step().ok());
        // It really did feel the spring rather than being skipped.
        MALLOY_CHECK_TRUE(near.bodies()[0].velocity.x > 0.0);

        // 2e154 apart: the square overflows, and that is now reported.
        SpringWorld far{SimulationSettings{0.001}, n,
                        {body_at(Vec2{0.0, 0.0}, Vec2{}, 1.0),
                         body_at(Vec2{2.0e154, 0.0}, Vec2{}, 1.0)}};
        MALLOY_CHECK_TRUE(far.validate() == StepStatus::InvalidState);
        MALLOY_CHECK_FALSE(far.step().ok());
        // And the state is untouched by the refusal.
        MALLOY_CHECK_NEAR(far.bodies()[1].position.x, 2.0e154, 0.0);
    }

    // --- Issue #15, second half: a timestep past a spring's stability limit is
    //     refused. Symplectic Euler on a spring pair diverges geometrically
    //     past it, and until the separation reaches the range above, nothing
    //     reports that.
    //
    //     For two unit masses the reduced mass is 0.5, so omega^2 = 2k and the
    //     undamped bound dt < 2/omega becomes k < 2/dt^2. At dt = 5e-4 that is
    //     exactly k = 8.0e6, and the boundary is checked from both sides. ---
    {
        const Real dt = 5.0e-4;
        const auto pair_world = [&](Real stiffness, Real damping) {
            SpringNetwork n;
            n.add(make_spring(0, 1, 1.0, stiffness, damping));
            return SpringWorld{SimulationSettings{dt}, n,
                               {body_at(Vec2{0.0, 0.0}, Vec2{}, 1.0),
                                body_at(Vec2{1.0, 0.0}, Vec2{}, 1.0)}};
        };

        MALLOY_CHECK_TRUE(pair_world(7.9e6, 0.0).validate() == StepStatus::Ok);
        MALLOY_CHECK_TRUE(pair_world(8.1e6, 0.0).validate() ==
                          StepStatus::InvalidSettings);

        // Zero stiffness AND zero damping has no limit at all: nothing
        // oscillates and nothing decays, so nothing can overshoot. Zero
        // stiffness alone is not enough; a pure damper has a limit of its own
        // (issue #43, below).
        MALLOY_CHECK_TRUE(pair_world(0.0, 0.0).validate() == StepStatus::Ok);

        // Damping TIGHTENS the bound rather than helping, which is the part
        // that would be got wrong by using the undamped formula. With
        // k = 2e6, omega is 2000 and the undamped limit is dt < 1e-3. Adding
        // c = 1000 gives gamma = 1000 and a limit of
        // 2 (sqrt(1e6 + 4e6) - 1000) / 4e6 = 6.180e-4, so a timestep of 8e-4
        // is inside the undamped bound and outside the real one.
        SpringNetwork damped;
        damped.add(make_spring(0, 1, 1.0, 2.0e6, 1000.0));
        SpringWorld w{SimulationSettings{8.0e-4}, damped,
                      {body_at(Vec2{0.0, 0.0}, Vec2{}, 1.0),
                       body_at(Vec2{1.0, 0.0}, Vec2{}, 1.0)}};
        MALLOY_CHECK_TRUE(w.validate() == StepStatus::InvalidSettings);

        SpringNetwork undamped;
        undamped.add(make_spring(0, 1, 1.0, 2.0e6, 0.0));
        SpringWorld u{SimulationSettings{8.0e-4}, undamped,
                      {body_at(Vec2{0.0, 0.0}, Vec2{}, 1.0),
                       body_at(Vec2{1.0, 0.0}, Vec2{}, 1.0)}};
        MALLOY_CHECK_TRUE(u.validate() == StepStatus::Ok);
    }

    // --- Issue #43: a pure damper (stiffness 0, damping above 0) has a limit
    //     too, and the gate now checks it. Semi-implicit Euler multiplies a
    //     damper's axial relative velocity by (1 - 2 gamma dt) every step, with
    //     gamma = c / (2 mu), so it is stable only for dt < 1/gamma = 2 mu / c,
    //     the omega -> 0 limit of the spring's own bound. The gate ran only
    //     when the stiffness was positive, so a damper past that limit grew
    //     geometrically while every step reported Ok: c = 100 at dt = 0.1
    //     multiplied the relative velocity by -19 a step and reached a kinetic
    //     energy of 5e101 in 40 steps.
    //
    //     The bound is now evaluated as 2 / (gamma + hypot(gamma, omega)), the
    //     same quantity rationalised. It has neither the cancellation of
    //     sqrt(gamma^2 + omega^2) - gamma, which rounds to zero for a tiny
    //     stiffness and refused a stable world, nor the overflow of gamma^2 for
    //     a huge damping, which made the limit infinite and let the first step
    //     fail as InvalidState. Checked in 2D and 3D, which share the gate. ---
    {
        // Two unit masses moving apart at a relative speed of 1, so mu = 0.5.
        const auto pair2 = [](Real k, Real c, Real dt) {
            SpringNetwork n;
            n.add(make_spring(0, 1, 1.0, k, c));
            return SpringWorld{SimulationSettings{dt}, n,
                               {body_at(Vec2{0.0, 0.0}, Vec2{-0.5, 0.0}, 1.0),
                                body_at(Vec2{1.0, 0.0}, Vec2{0.5, 0.0}, 1.0)}};
        };
        const auto pair3 = [](Real k, Real c, Real dt) {
            SpringNetwork n;
            n.add(make_spring(0, 1, 1.0, k, c));
            SpringBody3D first;
            first.mass = 1.0;
            first.velocity = Vec3{0.0, 0.0, -0.5};
            SpringBody3D second;
            second.mass = 1.0;
            second.position = Vec3{0.0, 0.0, 1.0};
            second.velocity = Vec3{0.0, 0.0, 0.5};
            return SpringWorld3D{SimulationSettings{dt}, n, {first, second}};
        };

        // A pure damper with c = 100: the limit is 2 mu / c = 0.01 exactly,
        // checked from both sides.
        MALLOY_CHECK_TRUE(pair2(0.0, 100.0, 0.0099).validate() == StepStatus::Ok);
        MALLOY_CHECK_TRUE(pair2(0.0, 100.0, 0.0101).validate() == StepStatus::InvalidSettings);
        MALLOY_CHECK_TRUE(pair3(0.0, 100.0, 0.0099).validate() == StepStatus::Ok);
        MALLOY_CHECK_TRUE(pair3(0.0, 100.0, 0.0101).validate() == StepStatus::InvalidSettings);

        // The issue's reproduction, dt = 0.1, is refused at the first step and
        // leaves the state untouched.
        {
            SpringWorld w = pair2(0.0, 100.0, 0.1);
            MALLOY_CHECK_TRUE(w.step().status == StepStatus::InvalidSettings);
            MALLOY_CHECK_VEC2_NEAR(w.bodies()[1].velocity, Vec2(0.5, 0.0), 0.0);
            MALLOY_CHECK_EQ(w.tick_count(), std::uint64_t{0});

            SpringWorld3D w3 = pair3(0.0, 100.0, 0.1);
            MALLOY_CHECK_TRUE(w3.step().status == StepStatus::InvalidSettings);
            MALLOY_CHECK_EQ(w3.tick_count(), std::uint64_t{0});
        }

        // Just inside the limit the damper damps, by exactly the factor the
        // bound comes from: 1 - 2 gamma dt = 1 - 100 * 0.0099 / 0.5 = -0.98, so
        // the relative velocity alternates in sign and shrinks to 0.98^100 =
        // 0.133 of itself in 100 steps. Rounding on a velocity of order 1 over
        // 100 steps is far inside the tolerance.
        {
            SpringWorld w = pair2(0.0, 100.0, 0.0099);
            const Real factor = 1.0 - 100.0 * 0.0099 / 0.5;
            Real expected = 1.0; // 0.5 - (-0.5)
            for (int i = 0; i < 100; ++i)
            {
                MALLOY_CHECK_TRUE(w.step().ok());
                expected *= factor;
            }
            const Real relative = w.bodies()[1].velocity.x - w.bodies()[0].velocity.x;
            MALLOY_CHECK_NEAR(relative, expected, 1e-12);
            MALLOY_CHECK_TRUE(std::abs(relative) < 0.14);
        }

        // A nearly pure damper: k = 1e-17, c = 1, so gamma = 1 and
        // omega^2 = 2e-17, and the limit is 2 / (1 + hypot(1, 4.5e-9)), which
        // is 1 to double precision. The old form computed
        // sqrt(1 + 2e-17) - 1, which rounds to exactly 0, and so refused this
        // perfectly stable world at every timestep.
        MALLOY_CHECK_TRUE(pair2(1e-17, 1.0, 0.5).validate() == StepStatus::Ok);
        MALLOY_CHECK_TRUE(pair2(1e-17, 1.0, 1.01).validate() == StepStatus::InvalidSettings);
        MALLOY_CHECK_TRUE(pair3(1e-17, 1.0, 0.5).validate() == StepStatus::Ok);
        MALLOY_CHECK_TRUE(pair3(1e-17, 1.0, 1.01).validate() == StepStatus::InvalidSettings);

        // A huge damping: c = 1e160 gives gamma = 1e160, whose square overflows.
        // The old limit was then +inf, so validate() passed and the first step
        // failed as InvalidState. The limit is about 1/gamma = 1e-160, so a
        // timestep of 0.01 is a SETTING that is wrong, and is refused as one,
        // before anything moves...
        {
            SpringWorld w = pair2(1.0, 1e160, 0.01);
            MALLOY_CHECK_TRUE(w.validate() == StepStatus::InvalidSettings);
            MALLOY_CHECK_TRUE(w.step().status == StepStatus::InvalidSettings);
            MALLOY_CHECK_VEC2_NEAR(w.bodies()[1].velocity, Vec2(0.5, 0.0), 0.0);

            SpringWorld3D w3 = pair3(1.0, 1e160, 0.01);
            MALLOY_CHECK_TRUE(w3.validate() == StepStatus::InvalidSettings);
            MALLOY_CHECK_TRUE(w3.step().status == StepStatus::InvalidSettings);
        }
        // ...while a timestep inside it is accepted, so the gate is a bound and
        // not a blanket refusal of large damping.
        MALLOY_CHECK_TRUE(pair2(1.0, 1e160, 5e-161).validate() == StepStatus::Ok);
        MALLOY_CHECK_TRUE(pair3(1.0, 1e160, 5e-161).validate() == StepStatus::Ok);

        // And with neither stiffness nor damping there is still no limit, at
        // any timestep.
        MALLOY_CHECK_TRUE(pair2(0.0, 0.0, 1.0e3).validate() == StepStatus::Ok);
        MALLOY_CHECK_TRUE(pair3(0.0, 0.0, 1.0e3).validate() == StepStatus::Ok);
    }

    // --- Issue #16: a position or velocity whose SQUARE overflows is refused.
    //     Finite is not enough. Everything that squares a vector reaches
    //     infinity above about 1.34e154, so accepting state up to 1.8e308 left
    //     a window in which a world validated clean while every energy it
    //     reported was inf. ---
    {
        const Real too_big = 1.4e154; // finite, and its square is not
        MALLOY_CHECK_TRUE(body_at(Vec2{1.0, 2.0}, Vec2{}, 1.0).is_valid());
        MALLOY_CHECK_FALSE(body_at(Vec2{too_big, 0.0}, Vec2{}, 1.0).is_valid());
        MALLOY_CHECK_FALSE(body_at(Vec2{}, Vec2{0.0, too_big}, 1.0).is_valid());
    }

    // --- Issue #36: the stability check's reduced mass stays representable for
    //     every valid mass. Computed as (ma mb)/(ma + mb), the product overflowed
    //     to infinity near 1e160 and underflowed to zero near 1e-170, so two
    //     perfectly valid bodies were reported InvalidState. A soft spring keeps
    //     the timestep well inside the limit at both extremes (the limit only
    //     tightens as the mass falls, and 1e-170 with k = 1e-200 is still far
    //     inside dt = 0.01). In 2D and 3D. ---
    {
        for (const Real mass : {1e160, 1e-170, 1e300})
        {
            const Real stiffness = mass < 1.0 ? 1e-200 : 1.0;
            SpringNetwork n;
            n.add(make_spring(0, 1, 1.0, stiffness, 0.0));
            const SpringWorld w{SimulationSettings{0.01}, n,
                                {body_at(Vec2{0.0, 0.0}, Vec2{}, mass),
                                 body_at(Vec2{1.0, 0.0}, Vec2{}, mass)}};
            MALLOY_CHECK_TRUE(w.validate() == StepStatus::Ok);

            SpringBody3D a;
            a.mass = mass;
            SpringBody3D b;
            b.mass = mass;
            b.position = Vec3{0.0, 0.0, 1.0};
            const SpringWorld3D w3{SimulationSettings{0.01}, n, {a, b}};
            MALLOY_CHECK_TRUE(w3.validate() == StepStatus::Ok);
        }
    }

    // --- M31: spring networks in three dimensions. Spring and SpringNetwork
    //     are reused unchanged (they carry only scalars); only the body and the
    //     force gain a third component. The domain conserves momentum exactly
    //     and, undamped, energy up to the symplectic drift, the same as in 2D.
    //     A z = 0 run must match the 2D world step for step. ---
    {
        using malloy::math::approx_equal;
        const auto body3_at = [](Vec3 position, Vec3 velocity, Real mass) {
            SpringBody3D b;
            b.position = position;
            b.velocity = velocity;
            b.mass = mass;
            return b;
        };
        const Real inf3 = std::numeric_limits<Real>::infinity();
        const Real nan3 = std::numeric_limits<Real>::quiet_NaN();
        const Real too_big3 = 1.4e154;

        // --- Validation. ---
        {
            MALLOY_CHECK_TRUE(body3_at(Vec3{1.0, 2.0, 3.0}, Vec3{}, 1.0).is_valid());
            MALLOY_CHECK_FALSE(body3_at(Vec3{}, Vec3{}, 0.0).is_valid());   // mass 0
            MALLOY_CHECK_FALSE(body3_at(Vec3{}, Vec3{}, nan3).is_valid());
            MALLOY_CHECK_FALSE(body3_at(Vec3{0.0, 0.0, too_big3}, Vec3{}, 1.0).is_valid());
            MALLOY_CHECK_FALSE(body3_at(Vec3{}, Vec3{inf3, 0.0, 0.0}, 1.0).is_valid());
        }

        // --- The force kernel in 3D: a spring along z, stretched, pulls its
        //     endpoints together, equal and opposite. The third component is
        //     what 2D could not carry. ---
        {
            const std::vector<SpringBody3D> bodies = {
                body3_at(Vec3{0.0, 0.0, 0.0}, Vec3{}, 1.0),
                body3_at(Vec3{0.0, 0.0, 3.0}, Vec3{}, 1.0)};
            SpringNetwork network;
            network.add(make_spring(0, 1, 1.0, 2.0, 0.0)); // rest 1, k 2, length 3
            std::vector<Vec3> forces(2);
            accumulate_spring_forces(network, bodies, forces);
            // extension 2, force magnitude k*ext = 4 along the axis (+z on 0).
            MALLOY_CHECK_TRUE(approx_equal(forces[0], Vec3{0.0, 0.0, 4.0}, 1e-12));
            MALLOY_CHECK_TRUE(approx_equal(forces[1], Vec3{0.0, 0.0, -4.0}, 1e-12));
        }

        // --- Total momentum is conserved exactly, whatever the initial motion:
        //     every spring's endpoint forces are equal and opposite. Three
        //     unequal masses, arbitrary velocities, two springs. ---
        {
            std::vector<SpringBody3D> bodies = {
                body3_at(Vec3{0.0, 0.0, 0.0}, Vec3{0.5, 0.0, 0.0}, 1.0),
                body3_at(Vec3{1.5, 0.0, 0.0}, Vec3{0.0, 0.5, 0.0}, 2.0),
                body3_at(Vec3{1.5, 1.5, 0.5}, Vec3{0.0, 0.0, 0.5}, 3.0)};
            SpringNetwork network;
            network.add(make_spring(0, 1, 1.0, 1.0, 0.0));
            network.add(make_spring(1, 2, 1.0, 1.0, 0.1));
            const Vec3 p0 = total_momentum3d(bodies);
            // KE pins the 0.5 and the mass factor: 0.5 (1+2+3) * 0.25 = 0.75.
            MALLOY_CHECK_NEAR(total_kinetic_energy3d(bodies), 0.75, 1e-12);
            SpringWorld3D world{SimulationSettings{0.01}, network, bodies};
            for (int i = 0; i < 1000; ++i)
            {
                MALLOY_CHECK_TRUE(world.step().ok());
            }
            MALLOY_CHECK_TRUE(approx_equal(total_momentum3d(world.bodies()), p0, 1e-12));
        }

        // --- It reduces to the 2D domain: the same network in the z = 0 plane
        //     traces the same xy motion as SpringWorld and never leaves the
        //     plane. Includes damping, so that term is checked too. ---
        {
            const Real dt = 0.01;
            SpringNetwork net2;
            net2.add(make_spring(0, 1, 1.0, 3.0, 0.1));
            net2.add(make_spring(1, 2, 1.0, 3.0, 0.1));
            net2.add(make_spring(0, 2, 1.0, 3.0, 0.1));
            SpringNetwork net3 = net2; // Spring is dimension-agnostic
            // A non-unit mass on the middle body, so the divide-by-mass in the
            // integrator is exercised (a match with 2D would hide it otherwise).
            SpringWorld w2{SimulationSettings{dt}, net2,
                           {body_at(Vec2{0.0, 0.0}, Vec2{0.0, 0.2}, 1.0),
                            body_at(Vec2{1.5, 0.0}, Vec2{-0.1, 0.0}, 2.0),
                            body_at(Vec2{0.75, 1.0}, Vec2{0.0, 0.0}, 1.0)}};
            SpringWorld3D w3{SimulationSettings{dt}, net3,
                             {body3_at(Vec3{0.0, 0.0, 0.0}, Vec3{0.0, 0.2, 0.0}, 1.0),
                              body3_at(Vec3{1.5, 0.0, 0.0}, Vec3{-0.1, 0.0, 0.0}, 2.0),
                              body3_at(Vec3{0.75, 1.0, 0.0}, Vec3{0.0, 0.0, 0.0}, 1.0)}};
            for (int i = 0; i < 500; ++i)
            {
                MALLOY_CHECK_TRUE(w2.step().ok());
                MALLOY_CHECK_TRUE(w3.step().ok());
                for (std::size_t k = 0; k < 3; ++k)
                {
                    const auto& a = w2.bodies()[k];
                    const auto& c = w3.bodies()[k];
                    MALLOY_CHECK_TRUE(approx_equal(c.position, Vec3{a.position.x, a.position.y, 0.0}, 1e-10));
                    MALLOY_CHECK_TRUE(approx_equal(c.velocity, Vec3{a.velocity.x, a.velocity.y, 0.0}, 1e-10));
                }
            }
        }

        // --- Undamped, energy (kinetic plus elastic) is conserved up to the
        //     symplectic drift; with damping it strictly falls. Two masses on a
        //     spring along a 3D diagonal, stretched and released. ---
        {
            SpringNetwork network;
            network.add(make_spring(0, 1, 1.0, 4.0, 0.0)); // undamped
            const std::vector<SpringBody3D> start = {
                body3_at(Vec3{0.0, 0.0, 0.0}, Vec3{}, 1.0),
                body3_at(Vec3{1.0, 1.0, 1.0}, Vec3{}, 1.0)}; // length sqrt(3) > rest 1
            SpringWorld3D undamped{SimulationSettings{0.005}, network, start};
            const Real e0 = total_kinetic_energy3d(undamped.bodies()) +
                            total_elastic_energy3d(undamped.network(), undamped.bodies());
            // Released from rest, so all elastic: 0.5 k (sqrt(3) - 1)^2 with
            // k = 4, pinning the 0.5, the stiffness and the extension.
            const Real root3 = std::sqrt(3.0);
            MALLOY_CHECK_NEAR(e0, 2.0 * (root3 - 1.0) * (root3 - 1.0), 1e-12);
            Real worst = 0.0;
            for (int i = 0; i < 2000; ++i)
            {
                MALLOY_CHECK_TRUE(undamped.step().ok());
                const Real e = total_kinetic_energy3d(undamped.bodies()) +
                               total_elastic_energy3d(undamped.network(), undamped.bodies());
                worst = std::fmax(worst, std::abs(e - e0));
            }
            MALLOY_CHECK_TRUE(worst < 1e-2); // bounded symplectic drift

            SpringNetwork damped_network;
            damped_network.add(make_spring(0, 1, 1.0, 4.0, 0.5)); // damping > 0
            SpringWorld3D damped{SimulationSettings{0.005}, damped_network, start};
            for (int i = 0; i < 2000; ++i)
            {
                MALLOY_CHECK_TRUE(damped.step().ok());
            }
            const Real e_end = total_kinetic_energy3d(damped.bodies()) +
                               total_elastic_energy3d(damped.network(), damped.bodies());
            MALLOY_CHECK_TRUE(e_end < e0 - 0.1); // damping removed energy
        }
    }

    if (check_changes<SpringWorld, SpringBody2D>([](Real x, Real mass) {
            return SpringBody2D{Vec2{x, 0.1 * x}, Vec2{0.0, 0.2}, mass};
        }) != 0 ||
        check_changes<malloy::springs::SpringWorld3D, malloy::springs::SpringBody3D>(
            [](Real x, Real mass) {
                return malloy::springs::SpringBody3D{malloy::math::Vec3{x, 0.1 * x, 0.0},
                                                     malloy::math::Vec3{0.0, 0.2, -0.1}, mass};
            }) != 0)
    {
        return 1;
    }

    std::cout << "malloy_springs_tests passed\n";
    return 0;
}
