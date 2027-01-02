#include <test_check.hpp>

#include <array>
#include <cmath>
#include <cstdint>
#include <deque>
#include <filesystem>
#include <initializer_list>
#include <iostream>
#include <limits>
#include <sstream>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

#include <malloy/scenario/load.hpp>
#include <malloy/scenario/rounding.hpp>
#include <malloy/scenario/run.hpp>
#include <malloy/scenario/scenario.hpp>

// Things that are too far out to be calculated well (issue #109, ADR 0029): which worlds
// get a mark and when, and that no ordinary one does.
int rounding_tests(); // called by main() in scenario_tests.cpp

namespace
{
using namespace malloy::scenario;
using malloy::math::Real;
using malloy::math::Vec2;
using malloy::math::Vec3;

constexpr long never = -1;

struct Start
{
    Vec3 at;
    Vec3 velocity;
    Real mass{80.0};
};

// Worlds of points on which nothing acts but each other's gravity.
malloy::nbody::NBody3DWorld space(Real dt, const std::vector<Start>& starts, Real g = 0.0)
{
    std::vector<malloy::nbody::Body3D> bodies;
    for (const Start& s : starts)
    {
        malloy::nbody::Body3D body;
        body.position = s.at;
        body.velocity = s.velocity;
        body.mass = s.mass;
        bodies.push_back(body);
    }
    malloy::nbody::NBodySettings settings;
    settings.g = g;
    return {{dt}, settings, bodies};
}

struct Ran
{
    Rounding rounding;
    bool ok{true};
    // The step of the mark of a thing, or never.
    long step(std::size_t i) const
    {
        return rounding.mark(i) ? static_cast<long>(rounding.mark(i)->tick) : never;
    }
};

template <class World>
Ran run(World& world, long steps)
{
    Ran out{Rounding(world)};
    for (long i = 0; i < steps && out.ok; ++i)
    {
        out.ok = world.step().ok();
        if (out.ok)
        {
            out.rounding.add_step(world);
        }
    }
    return out;
}

// The same scene turned so that what was along x is along another axis and direction.
Vec3 turned(const Vec3& v, int axis, Real side)
{
    const std::array<Real, 3> from{v.x * side, v.y * side, v.z * side};
    const auto at = [&](int k) { return from[static_cast<std::size_t>((k + axis) % 3)]; };
    return {at(0), at(1), at(2)};
}

std::vector<Start> turned(std::vector<Start> starts, int axis, Real side)
{
    for (Start& s : starts)
    {
        s.at = turned(s.at, axis, side);
        s.velocity = turned(s.velocity, axis, side);
    }
    return starts;
}

// Neptune is 4.5e12 m out, where positions are 1 mm apart. Somebody who should walk 1 m in
// steps of 1 ms walks 1.95 m, and nobody else says so.
int test_walkers()
{
    for (int axis = 0; axis < 3; ++axis)
    {
        for (const Real side : {1.0, -1.0})
        {
            for (const Real carried : {0.0, 5430.0, 1e6, 1e8}) // with the planet, or in a ship
            {
                const std::vector<Start> starts = turned(
                    {{{4.5e12, 10, 0}, {0, carried, 0}}, {{4.5e12, 0, 0}, {1, carried, 0}}},
                    axis, side);
                auto world = space(1e-3, starts);
                const Ran ran = run(world, 1000);
                MALLOY_CHECK_TRUE(ran.ok);
                const Vec3 moved = world.bodies()[1].position - starts[1].at;
                const Real along = axis == 0 ? moved.x : axis == 1 ? moved.z : moved.y;
                MALLOY_CHECK_NEAR(along * side, 1.953125, 1e-9);
                MALLOY_CHECK_EQ(ran.step(0), never);
                MALLOY_CHECK_EQ(ran.step(1), 20L); // 11 steps, seen at the next tenth
                MALLOY_CHECK_NEAR(ran.rounding.lost(1), 0.9766, 1e-3);
            }
        }
    }

    // Two people on Earth, which takes them round the Sun at 29.78 km/s. One walks for a
    // minute and comes 1.4 m short.
    auto earth = space(1e-3, {{{1.496e11, 10, 0}, {0, 29780, 0}},
                              {{1.496e11, 0, 0}, {1, 29780, 0}}});
    const Ran ran = run(earth, 60000);
    MALLOY_CHECK_NEAR(earth.bodies()[1].position.x - 1.496e11, 58.59375, 1e-4);
    MALLOY_CHECK_EQ(ran.step(1), 330L);
    MALLOY_CHECK_EQ(ran.step(0), never);
    return 0;
}

int test_lone_and_still_things()
{
    // One thing alone at 1e17 never moves (the case of issue #109). It is said once it
    // has had a thousand steps to.
    auto alone = space(1e-3, {{{1e17, 0, 0}, {1, 0, 0}}});
    Ran ran = run(alone, 999);
    MALLOY_CHECK_EQ(ran.step(0), never);
    alone = space(1e-3, {{{1e17, 0, 0}, {1, 0, 0}}});
    ran = run(alone, 1100);
    MALLOY_CHECK_EQ(ran.step(0), 1000L);
    MALLOY_CHECK_EQ(alone.bodies()[0].position.x, 1e17);

    // Two that were made 7 m apart and stand on one spot, and one on which a neighbor is
    // near enough: said before the first step.
    const auto still = space(1e-3, {{{1e17, 0, 0}, {}}, {{1e17, 7, 0}, {}}, {{0, 0, 0}, {}}});
    const Rounding placed(still);
    MALLOY_CHECK_TRUE(placed.marked() == (std::vector<std::size_t>{0, 1}));
    MALLOY_CHECK_EQ(placed.mark(0)->tick, 0U);
    MALLOY_CHECK_EQ(placed.mark(0)->spacing, 16.0);

    // Two on exactly one spot are nothing to say at the middle, and far out they are once
    // one of them should have moved.
    const auto same = space(1e-3, {{{1, 1, 0}, {}}, {{1, 1, 0}, {}}});
    MALLOY_CHECK_TRUE(Rounding(same).marked().empty());
    Rounding set(same);
    set.placed(same, 1);
    MALLOY_CHECK_TRUE(set.marked().empty());
    auto stuck = space(1e-3, {{{1e17, 0, 0}, {}}, {{1e17, 0, 0}, {1, 0, 0}}});
    ran = run(stuck, 20);
    MALLOY_CHECK_EQ(ran.step(0), never);
    MALLOY_CHECK_EQ(ran.step(1), 10L);
    return 0;
}

// A box that creeps at 1 mm/s where a place is 8 micrometers wide stands still.
int test_sizes()
{
    for (const bool flat : {false, true})
    {
        const std::string text =
            flat ? "type rigid\ndt 0.001\nsteps 1000\n"
                   "rigid_box 1 0.5 0.7 5e10 0 0 0.001 0 0\n"
                 : "type rigid3d\ndt 0.001\nsteps 1000\ngravity3 0 0 0\n"
                   "rigid_box3d 1 0.7 0.5 0.6 5e10 0 0 0 0 1 0 0.001 0 0 0 0 0\n";
        std::istringstream in(text);
        const ScenarioParseResult parsed = parse_scenario(in);
        MALLOY_CHECK_TRUE(parsed.ok);
        const auto check = [](auto world) {
            const Ran ran = run(world, 1000);
            // A thousandth of 0.5 m is passed after 500 steps of a micrometer.
            MALLOY_CHECK_TRUE(ran.step(0) == 500 || ran.step(0) == 510);
            MALLOY_CHECK_NEAR(ran.rounding.lost(0), 1e-3, 1e-12);
            return 0;
        };
        MALLOY_CHECK_EQ(flat ? check(make_rigid_world(parsed.scenario))
                             : check(make_rigid3d_world(parsed.scenario)),
                        0);
    }

    // A small ball is marked where it is made, and a wall that cannot move never is.
    malloy::rigid::RigidBody2D ball;
    ball.radius = 1e-3;
    ball.position = Vec2{5e10, 0};
    malloy::rigid::RigidBody2D wall = ball;
    wall.position = Vec2{5e10, 1};
    wall.mass = wall.inertia = std::numeric_limits<Real>::infinity();
    const malloy::rigid::RigidWorld world{{1e-3}, {ball, wall}, {}};
    MALLOY_CHECK_TRUE(world.validate() == malloy::sim_core::StepStatus::Ok);
    MALLOY_CHECK_TRUE(Rounding(world).marked() == std::vector<std::size_t>{0});
    return 0;
}

// Each of the eleven worlds, with one thing in it that walks at 1e13 and one that stands
// next to it, along each of its axes.
template <class World, class Body>
int test_world(Real moves, auto make)
{
    constexpr int axes = requires(Body b) { b.position.z; }   ? 3
                         : requires(Body b) { b.position.x; } ? 2
                                                              : 1;
    for (int axis = 0; axis < axes; ++axis)
    {
        const auto along = [&](Real value, Real aside) {
            if constexpr (axes == 3)
            {
                Vec3 v{aside, aside, aside};
                (axis == 0 ? v.x : axis == 1 ? v.y : v.z) = value;
                return v;
            }
            else if constexpr (axes == 2)
            {
                Vec2 v{aside, aside};
                (axis == 0 ? v.x : v.y) = value;
                return v;
            }
            else
            {
                return value + aside;
            }
        };
        Body walker;
        walker.mass = 1.0;
        if constexpr (requires { walker.radius; })
        {
            walker.radius = 0.0;
        }
        walker.position = along(1e13, 0);
        walker.velocity = along(1, 0);
        Body other = walker;
        other.position = along(1e13, 10);
        other.velocity = along(0, 0);
        World world = make(std::vector<Body>{other, walker});
        MALLOY_CHECK_TRUE(world.validate() == malloy::sim_core::StepStatus::Ok);
        const Ran ran = run(world, 100);
        MALLOY_CHECK_TRUE(ran.ok);
        // Positions are 2 mm apart and a step is 1 mm. A step that is made in two halves
        // loses both, and one that is made at once as much as all of it.
        MALLOY_CHECK_NEAR(ran.rounding.lost(1), 0.1 * std::min(1.0, 1.953125 / 2 * moves), 1e-9);
        MALLOY_CHECK_EQ(ran.rounding.lost(0), 0.0);
        MALLOY_CHECK_EQ(ran.step(0), never);
        MALLOY_CHECK_TRUE(ran.step(1) == 20 || ran.step(1) == 10);
        const std::string said = rounding_warning(ran.rounding, world);
        MALLOY_CHECK_TRUE(said.starts_with("warning: ") &&
                          said.find(" 1 has lost up to 0.") != std::string::npos &&
                          said.ends_with(" First seen in step " + std::to_string(ran.step(1)) +
                                         "."));

        // And at the middle, where it is the same but for the place, nothing is said.
        walker.position = along(1, 0);
        other.position = along(1, 10);
        World near = make(std::vector<Body>{other, walker});
        const Ran fine = run(near, 100);
        MALLOY_CHECK_TRUE(fine.ok && fine.rounding.marked().empty());
        MALLOY_CHECK_TRUE(rounding_warning(fine.rounding, near).empty());
    }
    return 0;
}

int test_every_world()
{
    using namespace malloy;
    const sim_core::SimulationSettings time{1e-3};
    nbody::NBodySettings no_pull;
    no_pull.g = 0;
    particles::ParticleSettings wide;
    wide.bounds = {{-1e14, -1e14}, {1e14, 1e14}};
    particles::ParticleSettings3D wide3;
    wide3.bounds = {{-1e14, -1e14, -1e14}, {1e14, 1e14, 1e14}};
    charges::ChargeSettings no_charge;
    no_charge.k = 0;
    charges::Charge3DSettings no_charge3;
    no_charge3.k = 0;
    cars::RoadSettings road;
    const int failed =
        test_world<nbody::NBodyWorld, nbody::Body2D>(
            2, [&](auto b) { return nbody::NBodyWorld{time, no_pull, b}; }) +
        test_world<nbody::NBody3DWorld, nbody::Body3D>(
            2, [&](auto b) { return nbody::NBody3DWorld{time, no_pull, b}; }) +
        test_world<particles::ParticleWorld, particles::Particle2D>(
            1, [&](auto b) { return particles::ParticleWorld{time, wide, b}; }) +
        test_world<particles::ParticleWorld3D, particles::Particle3D>(
            1, [&](auto b) { return particles::ParticleWorld3D{time, wide3, b}; }) +
        test_world<rigid::RigidWorld, rigid::RigidBody2D>(
            1, [&](auto b) { return rigid::RigidWorld{time, b, {}}; }) +
        test_world<rigid::Rigid3DWorld, rigid::RigidBody3D>(
            1, [&](auto b) { return rigid::Rigid3DWorld{time, b, {}}; }) +
        test_world<springs::SpringWorld, springs::SpringBody2D>(
            1, [&](auto b) { return springs::SpringWorld{time, {}, b}; }) +
        test_world<springs::SpringWorld3D, springs::SpringBody3D>(
            1, [&](auto b) { return springs::SpringWorld3D{time, {}, b}; }) +
        test_world<charges::ChargeWorld, charges::ChargedParticle2D>(
            2, [&](auto b) { return charges::ChargeWorld{time, no_charge, b}; }) +
        test_world<charges::Charge3DWorld, charges::ChargedParticle3D>(
            2, [&](auto b) { return charges::Charge3DWorld{time, no_charge3, b}; });
    MALLOY_CHECK_EQ(failed, 0);

    // A car, along its road.
    cars::Car parked;
    parked.position = 1e13 + 10;
    cars::Car driven;
    driven.position = 1e13;
    driven.velocity = 1;
    driven.drag_constant = driven.drag_linear = driven.drag_square = 0;
    cars::CarWorld world{time, road, {parked, driven}};
    MALLOY_CHECK_TRUE(world.validate() == sim_core::StepStatus::Ok);
    const Ran ran = run(world, 100);
    MALLOY_CHECK_TRUE(ran.ok && ran.step(0) == never && ran.step(1) == 20);
    MALLOY_CHECK_TRUE(rounding_warning(ran.rounding, world)
                          .find("so far from the start of its road that") != std::string::npos);
    return 0;
}

// Ordinary scenes near the middle that a simpler rule was wrong about.
int test_ordinary_scenes()
{
    const Real g = 6.6743e-11;
    const auto silent = [](auto world, long steps) {
        const Ran ran = run(world, steps);
        return ran.ok && ran.rounding.marked().empty();
    };
    // Two weights that start at rest in empty space and hardly move.
    MALLOY_CHECK_TRUE(silent(space(1e-3, {{{-1, 0, 0}, {}, 1}, {{1, 0, 0}, {}, 1}}, g), 3000));
    // A planet at rest off the middle, with a satellite.
    MALLOY_CHECK_TRUE(silent(
        space(1, {{{1e7, 0, 0}, {}, 5.97e24}, {{2e7, 0, 0}, {0, 6310, 0}, 1000}}, g), 6000));
    // Atoms, and things a micrometer wide step moves.
    MALLOY_CHECK_TRUE(silent(
        space(1e-15, {{{0, 0, 0}, {300, 0, 0}, 1e-26}, {{1e-10, 0, 0}, {-200, 0, 0}, 1e-26}}),
        5000));
    MALLOY_CHECK_TRUE(silent(space(1e-6, {{{1000, 0, 0}, {1e-3, 0, 0}}}), 3000));
    // Two dropped on one spot, which stay there.
    MALLOY_CHECK_TRUE(silent(space(1e-3, {{{1, 1, 0}, {0, 1, 0}}, {{1, 1, 0}, {0, 1, 0}}}), 3000));
    // A slow one beside a fast one.
    MALLOY_CHECK_TRUE(
        silent(space(1e-3, {{{0, 0, 0}, {1, 0, 0}}, {{1e6, 5, 0}, {1e-9, 0, 0}}}), 1000));
    // Sun, Earth and Moon for a year.
    MALLOY_CHECK_TRUE(silent(space(600,
                                   {{{0, 0, 0}, {}, 1.989e30},
                                    {{1.496e11, 0, 0}, {0, 29780, 0}, 5.97e24},
                                    {{1.49984e11, 0, 0}, {0, 30802, 0}, 7.35e22}},
                                   g),
                             52560));
    // The largest numbers there are end in nothing worse than a mark.
    const Real most = std::numeric_limits<Real>::max();
    auto wide = space(1e-3, {{{most, -most, most}, {}}, {{-most, most, most}, {}}});
    MALLOY_CHECK_EQ(Rounding(wide).size(), 2U);
    return 0;
}

// Every shipped template from start to end, and started again at twenty of its moments,
// as somebody does who saves it there. A run that has come to rest is the hard one: two
// stacks of boxes and one that slid were marked by the rule that issue #109 proposed.
int test_templates()
{
    std::size_t seen = 0;
    for (const auto& entry : std::filesystem::directory_iterator(MALLOY_SCENARIO_DIR))
    {
        if (entry.path().extension() != ".scn")
        {
            continue;
        }
        const Scenario s = parse_scenario_file(entry.path().string()).scenario;
        const auto quiet = [&](auto world) {
            struct Again
            {
                int end;
                Rounding rounding;
            };
            const Rounding start(world);
            Rounding all = start;
            std::deque<Again> again;
            const int every = std::max(1, s.steps / 20);
            bool marked = !all.marked().empty();
            for (int i = 0; i < s.steps && !marked; ++i)
            {
                if (i % every == 0)
                {
                    again.push_back({i + 400, Rounding(world)});
                    marked = !again.back().rounding.marked().empty();
                }
                if (!world.step().ok())
                {
                    return false;
                }
                all.add_step(world);
                for (Again& a : again)
                {
                    a.rounding.add_step(world);
                }
                if (!again.empty() && again.front().end == i)
                {
                    marked = marked || !again.front().rounding.marked().empty();
                    again.pop_front();
                }
            }
            for (const Again& a : again)
            {
                marked = marked || !a.rounding.marked().empty();
            }
            return !marked && all.marked().empty();
        };
        const auto is_quiet = [&] {
            switch (s.type)
            {
            case ScenarioType::NBody:
                return quiet(make_nbody_world(s));
            case ScenarioType::NBody3D:
                return quiet(make_nbody3d_world(s));
            case ScenarioType::Particles:
                return quiet(make_particle_world(s));
            case ScenarioType::Particles3D:
                return quiet(make_particle3d_world(s));
            case ScenarioType::Rigid:
                return quiet(make_rigid_world(s));
            case ScenarioType::Rigid3D:
                return quiet(make_rigid3d_world(s));
            case ScenarioType::Springs:
                return quiet(make_spring_world(s));
            case ScenarioType::Springs3D:
                return quiet(make_spring3d_world(s));
            case ScenarioType::Charges:
                return quiet(make_charge_world(s));
            case ScenarioType::Charges3D:
                return quiet(make_charge3d_world(s));
            case ScenarioType::Cars:
            case ScenarioType::Pipes:
                break;
            }
            return false;
        };
        if (!is_quiet())
        {
            std::cerr << "a mark in " << entry.path() << '\n';
            return 1;
        }
        ++seen;
    }
    MALLOY_CHECK_TRUE(seen >= 33);
    return 0;
}

// A 2D body is where its center of mass is, and not where its own middle is, which goes
// round that as it turns.
int test_offset_center()
{
    malloy::rigid::RigidBody2D turning;
    turning.radius = 0;
    turning.position = Vec2{5e10, 0};
    turning.local_center_of_mass = Vec2{-5e10, 0};
    malloy::rigid::RigidBody2D walker = turning;
    walker.position = Vec2{0, 1};
    walker.local_center_of_mass = Vec2{5e10, 0};
    for (auto* const body : {&turning, &walker})
    {
        body->velocity = Vec2{1e-3, 0};
    }
    malloy::rigid::RigidWorld world{{1e-3}, {turning, walker}, {}};
    const Ran ran = run(world, 1000);
    MALLOY_CHECK_TRUE(ran.ok);
    MALLOY_CHECK_TRUE(ran.rounding.lost(0) < 1e-12);
    MALLOY_CHECK_NEAR(ran.rounding.lost(1), 1e-3, 1e-9);
    return 0;
}

// What the changes of a running world do to the sums.
int test_changes()
{
    const auto world = space(1e-3, {{{4.5e12, 10, 0}, {}}, {{4.5e12, 0, 0}, {1, 0, 0}}});
    auto moving = world;
    Ran ran = run(moving, 100);
    const Real lost = ran.rounding.lost(1);
    MALLOY_CHECK_TRUE(ran.rounding.mark(1).has_value());
    ran.rounding.pushed(1, 100);
    MALLOY_CHECK_EQ(ran.rounding.lost(1), lost);
    MALLOY_CHECK_TRUE(ran.rounding.mark(1).has_value());
    ran.rounding.placed(moving, 1);
    MALLOY_CHECK_EQ(ran.rounding.lost(1), 0.0);
    MALLOY_CHECK_FALSE(ran.rounding.mark(1).has_value());
    ran.rounding.removed(0);
    MALLOY_CHECK_EQ(ran.rounding.size(), 1U);

    // The way starts again at a push. One that came from far, 4.5e9 km in 10,000 steps, and
    // was stopped to creep beside another would have a billion times its loss behind it.
    const auto creep = [](bool tell) {
        auto flown = space(1, {{{0, 0, 0}, {4.5e8, 0, 0}, 1}, {{4.5e12, 10, 0}, {}, 1}});
        Ran there = run(flown, 10000);
        if (!flown.apply_impulse(0, {-4.5e8 + 1e-3, 0, 0}))
        {
            return never;
        }
        if (tell)
        {
            there.rounding.pushed(0, 10000);
        }
        for (int i = 0; i < 200; ++i)
        {
            there.ok = there.ok && flown.step().ok();
            there.rounding.add_step(flown);
        }
        return there.step(0);
    };
    MALLOY_CHECK_EQ(creep(false), never);
    MALLOY_CHECK_TRUE(creep(true) > 10000);
    return 0;
}

int test_words()
{
    Rounding::Mark mark{12, 0.0};
    MALLOY_CHECK_EQ(rounding_text(mark, 0.9766, "0, 0, 0", "m"),
                    "has lost up to 0.98 m to rounding. It is so far from 0, 0, 0 that small "
                    "moves do not come out right. Build it nearer.");
    mark.spacing = 16;
    MALLOY_CHECK_EQ(rounding_text(mark, 0.0, "0, 0", {}),
                    "is so far from 0, 0 that it can only be at places 16 apart. Build it "
                    "nearer.");
    // The first that was seen is named, and not the first in the list.
    auto later = space(1e-3, {{{4.5e12, 0, 0}, {0.1, 0, 0}}, {{4.5e12, 10, 0}, {1, 0, 0}}});
    const Ran ran = run(later, 300);
    MALLOY_CHECK_TRUE(ran.step(0) > ran.step(1) && ran.step(1) > 0);
    MALLOY_CHECK_TRUE(rounding_warning(ran.rounding, later).starts_with("warning: Body 1 "));
    auto two = space(1e-3, {{{1e17, 0, 0}, {}}, {{1e17, 7, 0}, {}}, {{1e17, 9, 0}, {}}});
    MALLOY_CHECK_EQ(rounding_warning(Rounding(two), two),
                    "warning: Body 0 is so far from 0, 0, 0 that it can only be at places 16 "
                    "apart. Build it nearer. First seen in step 0. The same goes for 2 more.");
    return 0;
}

// The quick search for a neighbor says what comparing with every other one says.
int test_neighbors()
{
    std::uint32_t state = 7;
    const auto next = [&](Real width) {
        state = state * 1664525U + 1013904223U;
        return width * (static_cast<Real>(state) / 4294967296.0);
    };
    int marked = 0;
    int clear = 0;
    for (int cloud = 0; cloud < 60; ++cloud)
    {
        // A cloud around a place where the positions are about as far apart as a thousandth
        // of what is between its points.
        const Real width = std::pow(10.0, next(1.5)) / 2;
        const Real out = 1e12 * (1 + next(3.0));
        std::vector<Start> starts;
        for (int i = 0; i < 60; ++i)
        {
            starts.push_back({{out + next(width), next(width) - out, next(width)}, {}});
        }
        const auto world = space(1e-3, starts);
        const Rounding quick(world);
        for (std::size_t i = 0; i < starts.size(); ++i)
        {
            Rounding slow(world);
            slow.placed(world, i);
            MALLOY_CHECK_EQ(quick.mark(i).has_value(), slow.mark(i).has_value());
            (quick.mark(i) ? marked : clear) += 1;
        }
    }
    MALLOY_CHECK_TRUE(marked > 500 && clear > 500);
    return 0;
}
} // namespace

int rounding_tests()
{
    return test_walkers() != 0 || test_lone_and_still_things() != 0 || test_sizes() != 0 ||
                   test_every_world() != 0 || test_ordinary_scenes() != 0 ||
                   test_templates() != 0 || test_changes() != 0 || test_words() != 0 ||
                   test_neighbors() != 0 || test_offset_center() != 0
               ? 1
               : 0;
}
