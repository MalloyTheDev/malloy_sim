// The ready-made things: every one can be added to every scene of its science, where it does
// what it is for. A box stands, a world goes round, a car is on the road.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <initializer_list>
#include <limits>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <vector>

#include <malloy/cars/real_cars.hpp>
#include <malloy/nbody/orbit.hpp>
#include <malloy/scene/forecast.hpp>
#include <malloy/scene/ready.hpp>

#include "../test_check.hpp"
#include "scenes.hpp"

namespace
{
using namespace scene_tests;
using malloy::math::distance;
using malloy::math::length;

// Adds one and returns its Id, or no_id and says why not.
Id put(Timeline& run, std::string_view what, const Spot& spot = {})
{
    const Making made = make_ready(run, what, spot);
    const std::vector<Problem> problems = run.change(made.changes);
    if (!problems.empty() || made.first == no_id)
    {
        std::cerr << what << ": " << (problems.empty() ? "nothing" : describe(problems.front()))
                  << '\n';
        return no_id;
    }
    return made.first;
}

std::vector<double> value(const Timeline& run, Id id, std::string_view field)
{
    const std::optional<Object> object = run.worlds().object(id);
    const auto at = object ? malloy::scenario::values_of(*object, field) : std::span<const double>{};
    return {at.begin(), at.end()};
}
Vec3 place(const Timeline& run, Id id) { return motion_of(run.worlds(), id)->position; }

int test_every_one_in_every_scene()
{
    for (const ScenarioType type : sciences)
    {
        std::vector<Scene> scenes{blank_scene(type, Units::None), blank_scene(type, Units::SI),
                                  busy(type)};
        for (std::size_t i = 0; i < scenes.size(); ++i)
        {
            Timeline run = begun(scenes[i]);
            const std::vector<Ready> all = ready_things(run.worlds());
            MALLOY_CHECK_TRUE(all.size() >= 3);
            std::set<std::string> ids;
            std::string group;
            std::set<std::string> groups;
            for (const Ready& one : all)
            {
                MALLOY_CHECK_TRUE(ids.insert(one.id).second);
                MALLOY_CHECK_TRUE(!one.name.empty() && !one.note.empty());
                if (one.group != group)
                {
                    group = one.group;
                    MALLOY_CHECK_TRUE(groups.insert(group).second); // each stands together
                }

                // Near the middle, where it was put by hand, and beside something.
                const Id beside = run.worlds().ids(EntityKind::Body).empty()
                                      ? no_id
                                      : run.worlds().ids(EntityKind::Body).back();
                for (const Spot& spot :
                     {Spot{}, Spot{{0.31, -0.2, 0.4}, true, no_id}, Spot{{}, false, beside}})
                {
                    const std::uint64_t before = run.worlds().print();
                    const std::size_t many = run.worlds().things().size();
                    const Id id = put(run, one.id, spot);
                    MALLOY_CHECK_TRUE(id != no_id && run.worlds().has(id));
                    MALLOY_CHECK_TRUE(run.undo() == malloy::sim_core::StepStatus::Ok);
                    MALLOY_CHECK_EQ(run.worlds().print(), before);
                    MALLOY_CHECK_EQ(run.worlds().things().size(), many);
                    run.redo();
                }
                for (int step = 0; step < 20; ++step)
                {
                    MALLOY_CHECK_TRUE(run.step().ok());
                }
            }
        }
    }

    // What cannot be: no such thing, and no such place. Neither takes a number.
    Timeline run = begun(busy(ScenarioType::Rigid3D));
    MALLOY_CHECK_TRUE(make_ready(run, "car", {}).changes.empty());
    MALLOY_CHECK_TRUE(make_ready(run, "", {}).first == no_id);
    const double nan = std::numeric_limits<double>::quiet_NaN();
    MALLOY_CHECK_TRUE(make_ready(run, "box", Spot{{nan, 0, 0}}).changes.empty());
    return 0;
}

int test_names()
{
    Timeline run = begun(blank_scene(ScenarioType::Rigid3D));
    const Id first = put(run, "box");
    const Id second = put(run, "box");
    run.remove(first);
    const Id third = put(run, "box");
    MALLOY_CHECK_EQ(run.label(second), "Box 2");
    MALLOY_CHECK_EQ(run.label(third), "Box 3"); // undoing brings the first one back
    return 0;
}

int test_solid_bodies_rest()
{
    // In meters a box is 1 m and weighs as much as wood does.
    Timeline run = begun(blank_scene(ScenarioType::Rigid3D, Units::SI));
    const Id box = put(run, "box", Spot{{2, 3, 7}});
    MALLOY_CHECK_TRUE(value(run, box, "hx") == (std::vector<double>{0.5, 0.5, 0.5}));
    MALLOY_CHECK_TRUE(value(run, box, "mass") == std::vector<double>{500});
    MALLOY_CHECK_NEAR(distance(place(run, box), Vec3{2, 3, 0.5}), 0.0, 1e-12);

    // Another at the same place stands on it, and one that is put into its side too.
    const Id ball = put(run, "ball", Spot{{2, 3, 7}});
    MALLOY_CHECK_NEAR(distance(place(run, ball), Vec3{2, 3, 1.5}), 0.0, 1e-9);
    const Id plank = put(run, "plank", Spot{{1.4, 3, 0.2}, true});
    MALLOY_CHECK_NEAR(place(run, plank).z, 2.05, 1e-9);
    // Beside it there is room on the floor, and high up in the air a hand can leave it.
    const Id beside = put(run, "small_box", Spot{{2.9, 3.0, 0.0}, true});
    MALLOY_CHECK_NEAR(place(run, beside).z, 0.25, 1e-12);
    const Id high = put(run, "small_box", Spot{{20, 3.0, 4.0}, true});
    MALLOY_CHECK_NEAR(place(run, high).z, 4.0, 1e-12);

    // A tower stands for as long as one looks at it.
    Timeline town = begun(blank_scene(ScenarioType::Rigid3D, Units::SI));
    const Id tower = put(town, "tower");
    put(town, "ball", Spot{{3, 0, 0}});
    const std::vector<Id>& boxes = town.worlds().ids(EntityKind::Body);
    MALLOY_CHECK_EQ(boxes.size(), std::size_t{6});
    MALLOY_CHECK_TRUE(boxes.front() == tower);
    const Vec3 top = place(town, boxes[4]);
    MALLOY_CHECK_NEAR(top.z, 4.5, 1e-9);
    town.go_to(static_cast<std::uint64_t>(4.0 / town.worlds().dt()));
    MALLOY_CHECK_NEAR(distance(place(town, boxes[4]), top), 0.0, 0.02);
    MALLOY_CHECK_NEAR(length(motion_of(town.worlds(), boxes[5])->velocity), 0.0, 0.01);

    // All of it stands above what hangs over its place, and where gravity leans none of it is in
    // the one below.
    Timeline under = begun(blank_scene(ScenarioType::Rigid3D, Units::SI));
    put(under, "ball", Spot{{0, 0, 3}, true});
    put(under, "tower");
    const std::vector<Id>& stack = under.worlds().ids(EntityKind::Body);
    MALLOY_CHECK_EQ(stack.size(), std::size_t{6});
    MALLOY_CHECK_NEAR(place(under, stack[1]).z, 4.0, 1e-9);
    MALLOY_CHECK_NEAR(place(under, stack[5]).z, 8.0, 1e-9);
    for (const Vec3& pull : {Vec3{-5, -6, -6}, Vec3{-2, 0, -9.6}, Vec3{0, 0, 9.8}})
    {
        Scene leaning = blank_scene(ScenarioType::Rigid3D, Units::SI);
        leaning.things.clear();
        leaning.science.settings.rigid3d_settings.gravity = pull;
        Timeline lean = begun(leaning);
        put(lean, "tower");
        const std::vector<Id>& five = lean.worlds().ids(EntityKind::Body);
        for (std::size_t i = 1; i < five.size(); ++i)
        {
            const Vec3 apart = place(lean, five[i]) - place(lean, five[i - 1]);
            MALLOY_CHECK_NEAR(
                std::max({std::abs(apart.x), std::abs(apart.y), std::abs(apart.z)}), 1.0, 1e-9);
        }
    }

    // Gravity that points along x, a floor to go with it, and a wall through the middle.
    Scene aside = blank_scene(ScenarioType::Rigid3D, Units::None);
    aside.things.clear();
    aside.science.settings.rigid3d_settings.gravity = Vec3{9.8, 0, 0};
    add(aside, made(ObjectKind::Plane3, {{"nx", {-1, 0, 0}}, {"offset", {-5}}}));
    add(aside, made(ObjectKind::Plane3, {{"nx", {0, 1, 0}}, {"offset", {0}}}));
    Timeline sideways = begun(aside);
    MALLOY_CHECK_NEAR(distance(up_in(sideways.worlds()), Vec3{-1, 0, 0}), 0.0, 1e-15);
    MALLOY_CHECK_NEAR(distance(on_floor(sideways.worlds(), Vec3{9, 2, 1}), Vec3{5, 2, 1}), 0.0,
                      1e-12);
    const Id lower = put(sideways, "box");
    MALLOY_CHECK_NEAR(distance(place(sideways, lower), Vec3{4.5, 0.5, 0}), 0.0, 1e-9);
    const Id upper = put(sideways, "box");
    MALLOY_CHECK_NEAR(distance(place(sideways, upper), Vec3{3.5, 0.5, 0}), 0.0, 1e-9);
    sideways.go_to(300);
    MALLOY_CHECK_NEAR(place(sideways, upper).x, 3.5, 0.02);

    // Far from the origin, where a place is good to a few tenths of a micrometer, and with a
    // slant: one on the other, and it ends.
    Scene globe = blank_scene(ScenarioType::Rigid3D, Units::SI);
    globe.things.clear();
    globe.science.settings.rigid3d_settings.gravity = Vec3{-5, -6, -6};
    Timeline away = begun(globe);
    const Vec3 outward = up_in(away.worlds());
    for (const double far : {6.4e6, 1.3e7, 1e9})
    {
        const Vec3 surface = outward * far;
        double highest = 0.0;
        for (int i = 0; i < 12; ++i)
        {
            const Id id = put(away, i % 3 == 0 ? "ball" : i % 3 == 1 ? "small_box" : "plank",
                              Spot{surface, true});
            MALLOY_CHECK_TRUE(id != no_id);
            const double raised_to = malloy::math::dot(place(away, id) - surface, outward);
            MALLOY_CHECK_TRUE(i == 0 || raised_to > highest);
            highest = raised_to;
        }
        MALLOY_CHECK_TRUE(highest < 60.0);
    }

    // Nothing falls where nothing pulls, so a thing stays where it was put.
    Scene weightless = blank_scene(ScenarioType::Rigid3D, Units::None);
    weightless.things.clear();
    weightless.science.settings.rigid3d_settings.gravity = Vec3{};
    Timeline floating = begun(weightless);
    MALLOY_CHECK_NEAR(distance(place(floating, put(floating, "box", Spot{{1, 2, 3}})), Vec3{1, 2, 3}),
                      0.0, 1e-12);
    return 0;
}

int test_sizes_without_units()
{
    // Things as large and as dense as those that are there: boxes 0.2 wide, of 8000.
    Scene scene = blank_scene(ScenarioType::Rigid3D, Units::None);
    for (const double x : {0.0, 1.0, 2.0})
    {
        add(scene, made(ObjectKind::Box3,
                        {{"mass", {64}}, {"hx", {0.1, 0.1, 0.1}}, {"px", {x, 0, 0.1}}}));
    }
    Timeline run = begun(scene);
    const Id box = put(run, "box", Spot{{5, 0, 0}});
    MALLOY_CHECK_NEAR(value(run, box, "hx")[0], 0.1, 1e-12);
    MALLOY_CHECK_NEAR(value(run, box, "mass")[0], 64.0, 1e-9);
    const Id heavy = put(run, "heavy_ball", Spot{{6, 0, 0}});
    const double r = value(run, heavy, "radius")[0];
    MALLOY_CHECK_NEAR(r, 0.06, 1e-12);
    MALLOY_CHECK_NEAR(value(run, heavy, "mass")[0] / (4.0 / 3.0 * 3.14159265 * r * r * r), 128000.0,
                      700.0);
    return 0;
}

int test_ground_is_under_everything()
{
    Scene scene = blank_scene(ScenarioType::Rigid3D, Units::SI);
    scene.things.clear(); // no floor
    Timeline run = begun(scene);
    const Id box = put(run, "box", Spot{{0, 0, 3}});
    put(run, "ball", Spot{{4, 0, 6}});
    const Id floor = put(run, "floor");
    MALLOY_CHECK_NEAR(value(run, floor, "offset")[0], 2.5, 1e-9);
    const Id slope = put(run, "slope");
    const std::vector<double> n = value(run, slope, "nx");
    MALLOY_CHECK_NEAR(std::acos(n[2]), 3.14159265358979 / 12, 1e-9);
    const Id wall = put(run, "wall");
    MALLOY_CHECK_NEAR(value(run, wall, "nx")[2], 0.0, 1e-12);
    for (const auto& plane : run.worlds().rigid()->settings().ground)
    {
        for (const auto& body : run.worlds().rigid()->bodies())
        {
            // The corners of a box, or a ball.
            const bool ball = body.half_extents.x == 0.0;
            const double reach = ball ? body.radius
                                      : std::abs(plane.normal.x) * body.half_extents.x +
                                            std::abs(plane.normal.y) * body.half_extents.y +
                                            std::abs(plane.normal.z) * body.half_extents.z;
            MALLOY_CHECK_TRUE(malloy::math::dot(plane.normal, body.position) - reach >=
                              plane.offset - 1e-5);
        }
    }
    MALLOY_CHECK_TRUE(run.worlds().has(box));

    // Where a floor takes more digits than a person would type, it is still no higher.
    for (const double z : {1234567.0, 99999.94, -1234567.0, 0.1234567, 0.5})
    {
        Scene one = blank_scene(ScenarioType::Rigid3D, Units::SI);
        one.things.clear();
        add(one, made(ObjectKind::Box3, {{"mass", {1}}, {"hx", {0.5, 0.5, 0.5}}, {"px", {0, 0, z}}}));
        Timeline high = begun(one);
        const double offset = value(high, put(high, "floor"), "offset")[0];
        MALLOY_CHECK_TRUE(offset <= z - 0.5);
        MALLOY_CHECK_TRUE(offset >= z - 0.5 - 2e-5 * std::abs(z));
    }
    return 0;
}

// The least and the most that one body is away from another over some steps.
std::pair<double, double> range(Timeline& run, Id one, Id other, std::uint64_t steps)
{
    double least = std::numeric_limits<double>::infinity();
    double most = 0.0;
    for (std::uint64_t i = 0; i < steps; ++i)
    {
        run.step();
        const double d = distance(place(run, one), place(run, other));
        least = std::min(least, d);
        most = std::max(most, d);
    }
    return {least, most};
}

int test_worlds_go_round()
{
    Scene scene = blank_scene(ScenarioType::NBody3D, Units::None);
    scene.science.settings.simulation.dt = 0.0005;
    add(scene, made(ObjectKind::Body3, {{"mass", {1.0}}, {"vx", {0.2, 0, 0.1}}}), "Sun");
    Timeline run = begun(scene);
    const Id sun = run.worlds().ids(EntityKind::Body).front();

    // By hand at 2 away: it stays 2 away, about z since nothing says otherwise. A star that
    // moves takes it along.
    const Id world = put(run, "ocean_world", Spot{{2, 0, 0}, true});
    MALLOY_CHECK_NEAR(value(run, world, "mass")[0], 3e-6, 1e-12);
    const Vec3 v = motion_of(run.worlds(), world)->velocity - Vec3{0.2, 0, 0.1};
    MALLOY_CHECK_NEAR(distance(v, Vec3{0, std::sqrt(0.5), 0}), 0.0, 1e-5);
    const double year = 2 * 3.14159265358979 * std::sqrt(8.0);
    auto [least, most] = range(run, sun, world, static_cast<std::uint64_t>(year / 0.0005));
    MALLOY_CHECK_TRUE(least > 1.999 && most < 2.001);

    // The next one goes the same way round, in the same plane, at another distance.
    const Id giant = put(run, "ringed_giant");
    const Vec3 away = place(run, giant) - place(run, sun);
    const Vec3 going = motion_of(run.worlds(), giant)->velocity -
                       motion_of(run.worlds(), sun)->velocity;
    MALLOY_CHECK_NEAR(away.z, 0.0, 1e-5);
    MALLOY_CHECK_TRUE(malloy::math::cross(away, going).z > 0.0);
    MALLOY_CHECK_TRUE(std::abs(length(away) - 2.0) > 0.2);

    // A moon goes round the selected one, and stays with it for a year of it.
    const Making round_it = make_ready(run, "moon", Spot{{}, false, giant});
    const Id moon = round_it.first;
    const Vec3 there = [&] {
        Object made = std::get<Add>(round_it.changes.front()).thing.object;
        const auto at = malloy::scenario::values_of(made, "px");
        return Vec3{at[0], at[1], at[2]};
    }();
    MALLOY_CHECK_TRUE(held_by(run.worlds(), there) == giant);
    MALLOY_CHECK_TRUE(held_by(run.worlds(), place(run, giant) * 1.5) == sun);
    MALLOY_CHECK_TRUE(run.change(round_it.changes).empty());
    const double hill = length(away) * std::cbrt(2.9e-4 / 3.0);
    const double far = distance(place(run, moon), place(run, giant));
    MALLOY_CHECK_TRUE(far < 0.5 * hill);
    std::tie(least, most) =
        range(run, giant, moon,
              static_cast<std::uint64_t>(2 * 3.14159265 * std::pow(length(away), 1.5) / 0.0005));
    MALLOY_CHECK_TRUE(least > 0.6 * far && most < 1.5 * far);

    // A comet falls in and comes back. Half the speed of a round path is the far end of one
    // that is 1/7 as far at its near end.
    Timeline lone = begun(scene);
    const Id only = lone.worlds().ids(EntityKind::Body).front();
    const Id comet = put(lone, "comet", Spot{{2, 0, 0}, true});
    std::tie(least, most) =
        range(lone, only, comet,
              static_cast<std::uint64_t>(year * std::pow(1.0 / 1.75, 1.5) / 0.0005));
    MALLOY_CHECK_NEAR(least, 2.0 / 7.0, 0.002);
    MALLOY_CHECK_NEAR(most, 2.0, 0.002);
    MALLOY_CHECK_NEAR(distance(place(lone, only), place(lone, comet)), 2.0, 0.01);

    // One that is put on the star itself has no path to take.
    const Id fallen = put(lone, "moon", Spot{place(lone, only), true});
    MALLOY_CHECK_NEAR(distance(motion_of(lone.worlds(), fallen)->velocity,
                               motion_of(lone.worlds(), only)->velocity),
                      0.0, 1e-15);

    // Round the Earth alone, what is put there takes a year as well.
    Scene earth = blank_scene(ScenarioType::NBody3D, Units::SI);
    earth.things.clear();
    add(earth, made(ObjectKind::Body3, {{"mass", {5.97e24}}}));
    Timeline lonely = begun(earth);
    const Id rock = put(lonely, "comet", Spot{});
    MALLOY_CHECK_NEAR(length(place(lonely, rock)) / 1.49597870700e11,
                      std::cbrt(5.97e24 / 1.988e30), 1e-3);

    // A second star: the two share the speed, and what is between them stays where it was.
    Scene still = scene;
    malloy::scenario::values_of(still.things.front().object, "vx")[0] = 0.0;
    malloy::scenario::values_of(still.things.front().object, "vx")[2] = 0.0;
    Timeline twins = begun(still);
    const Id old = twins.worlds().ids(EntityKind::Body).front();
    const Id other = put(twins, "star", Spot{{2, 0, 0}, true});
    std::tie(least, most) = range(twins, old, other, 20000);
    MALLOY_CHECK_TRUE(least > 1.999 && most < 2.001);
    MALLOY_CHECK_NEAR(distance((place(twins, old) + place(twins, other)) * 0.5, Vec3{1, 0, 0}), 0.0,
                      1e-9);
    twins.undo();
    MALLOY_CHECK_NEAR(length(motion_of(twins.worlds(), old)->velocity), 0.0, 0.0);

    // A moon in a crowd takes no longer than one look at each of them.
    Scene ring = scene;
    for (int i = 0; i < 4000; ++i)
    {
        const double a = 0.001571 * i;
        add(ring, made(ObjectKind::Body3, {{"mass", {1e-9}},
                                           {"px", {3 * std::cos(a), 3 * std::sin(a), 0}}}));
    }
    Timeline rings = begun(ring);
    const auto started = std::chrono::steady_clock::now();
    MALLOY_CHECK_TRUE(make_ready(rings, "moon", Spot{{}, false, 2}).first != no_id);
    MALLOY_CHECK_TRUE(std::chrono::steady_clock::now() - started < std::chrono::seconds{2});

    // Many of them, each where no other is.
    Timeline crowd = begun(scene);
    for (int i = 0; i < 30; ++i)
    {
        MALLOY_CHECK_TRUE(put(crowd, i % 3 == 0 ? "red_world" : "cloud_world") != no_id);
    }
    const auto& bodies = crowd.worlds().nbody()->bodies();
    for (std::size_t a = 1; a < bodies.size(); ++a)
    {
        for (std::size_t b = a + 1; b < bodies.size(); ++b)
        {
            const double ra = distance(bodies[a].position, bodies[0].position);
            const double rb = distance(bodies[b].position, bodies[0].position);
            MALLOY_CHECK_TRUE(std::abs(ra - rb) > 0.1 * std::min(ra, rb));
        }
    }
    return 0;
}

// The library's own formula, against the force that the world works out.
int test_circular_velocity()
{
    using malloy::nbody::Body3D;
    const Body3D center{Vec3{1, -2, 0.5}, Vec3{0.1, 0.2, -0.3}, 4.0};
    for (const double softening : {0.0, 0.7})
    {
        const malloy::nbody::NBodySettings settings{1.5, softening};
        for (const Vec3& axis : {Vec3{0, 0, 1}, Vec3{0, 0, -2}, Vec3{1, 1, 1}, Vec3{}, Vec3{2, 1, 2}})
        {
            const Vec3 at = center.position + Vec3{2, 1, 2};
            const Body3D other{at, malloy::nbody::circular_velocity(center, 0.5, at, axis, settings),
                               0.5};
            const malloy::nbody::NBody3DWorld world{
                malloy::sim_core::SimulationSettings{0.01}, settings, {center, other}};
            const std::vector<Vec3> pull = world.compute_accelerations();
            const Vec3 away = at - center.position;
            const Vec3 v = other.velocity - center.velocity;
            // The pull toward each other is what a circle of 3 needs at this speed.
            MALLOY_CHECK_NEAR(length(pull[0] - pull[1]), malloy::math::dot(v, v) / 3.0, 1e-12);
            MALLOY_CHECK_NEAR(malloy::math::dot(v, away), 0.0, 1e-12);
            MALLOY_CHECK_TRUE(malloy::math::dot(malloy::math::cross(away, v), axis) >= -1e-12);
        }
    }
    MALLOY_CHECK_NEAR(distance(malloy::nbody::circular_velocity(center, 1.0, center.position,
                                                                Vec3{0, 0, 1}, {1.0, 0.0}),
                               center.velocity),
                      0.0, 0.0);
    return 0;
}

int test_particles_have_room()
{
    Timeline run = begun(blank_scene(ScenarioType::Particles3D, Units::None));
    for (int i = 0; i < 25; ++i)
    {
        const char* const kind = i < 4 ? "big_ball" : i % 5 == 0 ? "fast_ball" : "ball";
        MALLOY_CHECK_TRUE(put(run, kind, Spot{{i * 0.3, 5.0, -9.0}}) != no_id);
    }
    const auto& walls = run.worlds().particles()->particle_settings().bounds;
    const auto& all = run.worlds().particles()->particles();
    for (std::size_t a = 0; a < all.size(); ++a)
    {
        const Vec3& p = all[a].position;
        const double r = all[a].radius * (1 - 1e-9);
        MALLOY_CHECK_TRUE(p.x - r >= walls.min.x && p.x + r <= walls.max.x);
        MALLOY_CHECK_TRUE(p.y - r >= walls.min.y && p.y + r <= walls.max.y);
        MALLOY_CHECK_TRUE(p.z - r >= walls.min.z && p.z + r <= walls.max.z);
        for (std::size_t b = a + 1; b < all.size(); ++b)
        {
            MALLOY_CHECK_TRUE(distance(p, all[b].position) >= r + all[b].radius * (1 - 1e-9));
        }
    }
    return 0;
}

// The walls may need more digits than a place has.
int test_particles_far_out()
{
    Scene scene = blank_scene(ScenarioType::Particles3D, Units::None);
    scene.science.settings.particle3d_settings.bounds = {Vec3{12345, 12345, 12345},
                                                         Vec3{12346, 12346, 12346}};
    Timeline run = begun(scene);
    for (const double x : {0.0, 12345.5, 99999.0})
    {
        const Id ball = put(run, "ball", Spot{{x, x, x}, true});
        const Vec3 at = place(run, ball);
        MALLOY_CHECK_TRUE(at.x >= 12345.05 - 1e-9 && at.x <= 12345.95 + 1e-9);
    }
    return 0;
}

int test_springs_hold_on()
{
    Timeline run = begun(busy(ScenarioType::Springs3D));
    const auto ends = [&] {
        const auto& spring = run.worlds().springs()->network().springs().back();
        return std::pair{run.worlds().ids(EntityKind::Body)[spring.a],
                         run.worlds().ids(EntityKind::Body)[spring.b]};
    };
    // To the selected one, or the nearest, and at rest.
    const Id left = put(run, "sprung_ball", Spot{{}, false, 1});
    MALLOY_CHECK_TRUE(ends() == (std::pair<Id, Id>{1, left}));
    const Id right = put(run, "sprung_ball", Spot{{1.5, 1.2, 0.0}, true});
    MALLOY_CHECK_TRUE(ends() == (std::pair<Id, Id>{3, right}));
    const auto& spring = run.worlds().springs()->network().springs().back();
    MALLOY_CHECK_NEAR(spring.rest_length, std::hypot(0.3, 0.2), 1e-9);
    MALLOY_CHECK_NEAR(spring.stiffness, 20.0, 0.0);

    const std::size_t nodes = run.worlds().count(EntityKind::Body);
    const std::size_t springs = run.worlds().count(EntityKind::Spring);
    put(run, "chain");
    MALLOY_CHECK_EQ(run.worlds().count(EntityKind::Body), nodes + 5);
    MALLOY_CHECK_EQ(run.worlds().count(EntityKind::Spring), springs + 4);

    // No ball of a chain is where another one is.
    Timeline above = begun(blank_scene(ScenarioType::Springs3D));
    const Id high = put(above, "ball", Spot{{0, 0, 2}, true});
    put(above, "chain");
    for (const Id one : above.worlds().ids(EntityKind::Body))
    {
        MALLOY_CHECK_TRUE(one == high || distance(place(above, one), place(above, high)) > 0.999);
    }

    // Where there is nothing to hold on to, two of them.
    Timeline empty = begun(blank_scene(ScenarioType::Springs3D));
    put(empty, "sprung_ball");
    MALLOY_CHECK_EQ(empty.worlds().count(EntityKind::Body), std::size_t{2});
    MALLOY_CHECK_EQ(empty.worlds().count(EntityKind::Spring), std::size_t{1});
    return 0;
}

int test_cars_and_roads()
{
    Timeline run = begun(blank_scene(ScenarioType::Cars));
    const Id car = put(run, "car", Spot{{12, 3, 4}});
    MALLOY_CHECK_NEAR(value(run, car, "position")[0], 12.0, 1e-9);
    for (const malloy::cars::RealCar& listed : malloy::cars::real_cars())
    {
        const Id id = put(run, listed.id, Spot{{12, 0, 0}});
        MALLOY_CHECK_EQ(run.label(id), std::string{listed.name});
        const malloy::cars::Car expected = malloy::cars::make_car(listed);
        malloy::cars::Car found =
            run.worlds().cars()->cars()[run.worlds().seat(id)->index];
        MALLOY_CHECK_EQ(found.mass, expected.mass);
        MALLOY_CHECK_EQ(found.power, expected.power);
        MALLOY_CHECK_EQ(found.drag_square, expected.drag_square);
        MALLOY_CHECK_EQ(found.drag_linear, expected.drag_linear);
        MALLOY_CHECK_EQ(found.drag_constant, expected.drag_constant);
        MALLOY_CHECK_EQ(found.turning_mass, expected.turning_mass);
        MALLOY_CHECK_EQ(found.drive_force, expected.drive_force);
        MALLOY_CHECK_EQ(found.grip, expected.grip);
    }
    std::vector<double> places;
    for (const auto& one : run.worlds().cars()->cars())
    {
        places.push_back(one.position);
    }
    std::sort(places.begin(), places.end());
    for (std::size_t i = 1; i < places.size(); ++i)
    {
        MALLOY_CHECK_TRUE(places[i] - places[i - 1] >= 7.0 - 1e-6);
    }
    put(run, "uphill");
    put(run, "downhill");
    MALLOY_CHECK_NEAR(run.worlds().cars()->road().height(100.0), 5.0, 0.01);
    MALLOY_CHECK_NEAR(run.worlds().cars()->road().height(300.0), 0.0, 0.01);

    // Every car says what about it is a guess.
    for (const Ready& one : ready_things(run.worlds()))
    {
        MALLOY_CHECK_TRUE(one.group != "Cars" || one.note.find("guesses") != std::string::npos);
    }
    return 0;
}
} // namespace

int ready_tests();
int ready_tests()
{
    if (test_every_one_in_every_scene() != 0 || test_names() != 0 ||
        test_solid_bodies_rest() != 0 || test_sizes_without_units() != 0 ||
        test_ground_is_under_everything() != 0 || test_worlds_go_round() != 0 ||
        test_circular_velocity() != 0 || test_particles_have_room() != 0 ||
        test_particles_far_out() != 0 ||
        test_springs_hold_on() != 0 || test_cars_and_roads() != 0)
    {
        return 1;
    }
    return 0;
}
