#include <bit>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <limits>
#include <map>
#include <numbers>
#include <set>
#include <string>
#include <vector>

#include <malloy/scene/file.hpp>
#include <malloy/scene/try_many.hpp>

#include "../test_check.hpp"
#include "scenes.hpp"

namespace
{
using namespace scene_tests;
using State = Tried::State;
using What = Vary::What;
using When = Wanted::When;
constexpr double pi = std::numbers::pi;
constexpr double nan = std::numeric_limits<double>::quiet_NaN();

Vary field(Id id, std::string name, std::size_t part = 0)
{
    return {What::Field, id, std::move(name), part};
}

ManyRuns runs_of(Record record, Plan plan)
{
    ManyRuns::Begun begun = ManyRuns::begin(std::move(record), std::move(plan));
    for (const Problem& problem : begun.problems)
    {
        std::cerr << "nothing could be tried: " << describe(problem) << '\n';
    }
    return std::move(begun.runs).value();
}
ManyRuns done(Record record, Plan plan)
{
    ManyRuns out = runs_of(std::move(record), std::move(plan));
    while (out.go_on(1000))
    {
    }
    return out;
}
std::vector<Tried> tried(Record record, Plan plan)
{
    return done(std::move(record), std::move(plan)).tried();
}
std::string why_not(Record record, Plan plan)
{
    return first(ManyRuns::begin(std::move(record), std::move(plan)).problems);
}

// A ball in the air over nothing, in SI: no floor that it could touch.
Scene throw_of(Vec3 velocity, double dt = 0.01)
{
    Scene scene = blank_scene(ScenarioType::Rigid3D);
    scene.things.clear();
    scene.science.settings.simulation.dt = dt;
    add(scene,
        made(ObjectKind::Sphere3,
             {{"mass", {0.5}}, {"radius", {0.1}}, {"vx", {velocity.x, velocity.y, velocity.z}}}),
        "Ball");
    return scene;
}

// When a throw from a height comes through 0. A step gives a rigid body its new speed and then
// moves it with that, so after a time t it is at z + v t - g t (t + dt) / 2, which is the parabola of
// a throw that is slower by g dt / 2. The other way, `rising`, is the earlier one of the two.
double through_zero(double z, double v, double g, double dt, bool rising = false)
{
    const double slower = v - g * dt / 2;
    const double root = std::sqrt(slower * slower + 2 * g * z);
    return (slower + (rising ? -root : root)) / g;
}

// A throw goes as far as its speed over the ground takes it in the time it is up, and the
// farthest is the one at 45 degrees.
int test_throws()
{
    const Scene scene = throw_of({12, 9, 20}); // 25 m/s, and aside as well as ahead
    const Id ball = scene.things.front().id;
    const double g = -scene.science.settings.rigid3d_settings.gravity.z;
    const double v = 25;
    const double dt = scene.science.settings.simulation.dt;
    Plan plan;
    plan.what = Vary{What::ThrowAngle, ball, {}, 0};
    plan.values = evenly(20, 70, 51);
    plan.steps = 1000;
    plan.ending = Ending{{ball, "position_z"}, 0, false};
    plan.wanted = {{{ball, "position_x"}, When::AtTheEnd},
                   {{ball, "position_y"}, When::AtTheEnd},
                   {{ball, "position_z"}, When::Largest},
                   {{no_id, time_reading}, When::AtTheEnd},
                   {{ball, "velocity_z"}, When::Smallest}};
    plan.follow = ball;
    const ManyRuns runs = done({scene, {}}, plan);
    MALLOY_CHECK_EQ(runs.finished(), std::size_t{51});
    std::size_t best = 0;
    for (std::size_t i = 0; i < 51; ++i)
    {
        const Tried& one = runs.tried()[i];
        const double a = (20.0 + static_cast<double>(i)) * pi / 180;
        MALLOY_CHECK_TRUE(one.state == State::Done && one.problem.empty() && one.warning.empty());
        MALLOY_CHECK_NEAR(one.value, 20.0 + static_cast<double>(i), 1e-12);
        // On a straight line between two steps it is down early by up to g dt^2 / 8 of height.
        const double early = g * dt * dt / 8 / (v * std::sin(a) - g * dt);
        const double up = v * std::sin(a);
        const double t = through_zero(0, up, g, dt);
        const double far = v * std::cos(a) * t;
        MALLOY_CHECK_NEAR(one.results[0], 0.8 * far, v * early + 1e-9); // 12 and 9 of 15
        MALLOY_CHECK_NEAR(one.results[1], 0.6 * far, v * early + 1e-9);
        MALLOY_CHECK_NEAR(one.results[2], g * t * t / 8,
                          g * dt * dt / 8 + 1e-9); // the top is between two steps
        MALLOY_CHECK_NEAR(one.results[3], t, early + 1e-9);
        MALLOY_CHECK_NEAR(one.results[4], up - g * t, g * early + 1e-9);
        MALLOY_CHECK_EQ(one.time, one.results[3]);
        MALLOY_CHECK_TRUE(one.steps < 1000 && one.steps == static_cast<std::uint64_t>(
                                                               std::ceil(one.time / dt - 1e-9)));
        MALLOY_CHECK_TRUE(one.path.size() <= max_path && one.path.size() > 20);
        MALLOY_CHECK_TRUE(one.path.front().x == 0 && one.path.front().z == 0);
        MALLOY_CHECK_NEAR(one.path.back().x, one.results[0], 1e-12);
        MALLOY_CHECK_NEAR(one.path.back().z, 0, 1e-12);
        best = one.results[0] > runs.tried()[best].results[0] ? i : best;
    }
    MALLOY_CHECK_EQ(runs.tried()[best].value, 45.0);
    MALLOY_CHECK_EQ(runs.steps_done(), runs.most_steps());
    MALLOY_CHECK_EQ(runs.most_steps(), std::uint64_t{51000});

    // However many steps there are, the path has its most and begins and ends where it should.
    for (const std::uint64_t steps : {1U, 197U, 198U, 199U, 200U, 395U, 397U, 1000U})
    {
        Plan path;
        path.what = field(ball, "mass");
        path.values = {1};
        path.steps = steps;
        path.wanted = {{{ball, "position_x"}}};
        path.follow = ball;
        const Tried one = tried({scene, {}}, path)[0];
        MALLOY_CHECK_TRUE(one.path.size() <= max_path);
        MALLOY_CHECK_TRUE(one.path.size() >= std::min<std::uint64_t>(steps + 1, max_path / 2));
        MALLOY_CHECK_EQ(one.path.back().x, one.results[0]);
    }

    // The speed in place of the angle, which stays where it was: 12, 9 and 20 of 25.
    plan.what = Vary{What::ThrowSpeed, ball, {}, 0};
    plan.values = by_factors(5, 80, 5);
    plan.steps = 2000;
    const ManyRuns speeds = done({scene, {}}, plan);
    for (std::size_t i = 0; i < 5; ++i)
    {
        const double speed = 5 * std::pow(2.0, static_cast<double>(i));
        MALLOY_CHECK_NEAR(speeds.tried()[i].value, speed, 1e-12 * speed);
        MALLOY_CHECK_NEAR(speeds.tried()[i].results[0],
                          0.48 * speed * through_zero(0, 0.8 * speed, g, dt),
                          g * dt * dt / 8 * 0.75 + 1e-9); // times cos / sin of the angle
    }
    return 0;
}

// A car that rolls for a second and then brakes, as in scenes/car_braking.mscene. The brakes are
// a change on the way, which each run makes as well: v x 1 s + v^2 / (2 x grip x g).
int test_braking()
{
    const OpenedScene opened =
        open_scene_file(std::string{MALLOY_SCENE_DIR} + "/car_braking.mscene");
    MALLOY_CHECK_TRUE(opened.run.has_value());
    const Record record = opened.run->record();
    Plan plan;
    plan.what = field(2, "velocity");
    plan.values = evenly(5, 50, 10);
    plan.steps = 1000;
    plan.ending = Ending{{2, "speed"}, 0, false};
    plan.wanted = {{{2, "position"}}, {{no_id, time_reading}}, {{3, "position"}}};
    const ManyRuns runs = done(record, plan);
    for (const Tried& one : runs.tried())
    {
        const double v = one.value;
        MALLOY_CHECK_TRUE(one.state == State::Done);
        MALLOY_CHECK_NEAR(one.results[0], v + v * v / (2 * 0.9 * 9.80665), 1e-9);
        // It stands from somewhere inside the last step on.
        const double stands = 1 + v / (0.9 * 9.80665);
        MALLOY_CHECK_TRUE(one.time >= stands - 1e-9 && one.time <= stands + 0.01 + 1e-9);
        MALLOY_CHECK_TRUE(one.results[2] > 20); // and the other car had its own speed
    }
    MALLOY_CHECK_FALSE(runs.set_again().has_value());

    // The grip, and the whole drive at once. What is set again on the way is told.
    plan.what = field(2, "grip");
    plan.values = {0.3, 0.6, 0.9, 1.2};
    for (const Tried& one : tried(record, plan))
    {
        const double v = 80 / 3.6;
        MALLOY_CHECK_TRUE(one.state == State::Done);
        MALLOY_CHECK_NEAR(one.results[0], v + v * v / (2 * one.value * 9.80665), 1e-9);
    }
    plan.what = field(2, "brake");
    MALLOY_CHECK_TRUE(runs_of(record, plan).set_again() == std::optional<std::uint64_t>{100});
    Record one_brakes = record;
    std::erase_if(one_brakes.changes,
                  [](const TimedChange& c) { return subject(c.change) == 2; });
    MALLOY_CHECK_FALSE(runs_of(one_brakes, plan).set_again().has_value()); // another car
    Plan pull = plan;
    pull.what = Vary{What::Setting, record.start.science.id, "gravity", 0};
    MALLOY_CHECK_FALSE(runs_of(record, pull).set_again().has_value());
    one_brakes.changes.push_back({200, 9, SetSetting{record.start.science.id, "gravity", {9}}});
    MALLOY_CHECK_TRUE(runs_of(one_brakes, pull).set_again() == std::optional<std::uint64_t>{200});
    plan.from = 100;
    MALLOY_CHECK_FALSE(runs_of(record, plan).set_again().has_value());
    plan.values = {0.5, 0.25};
    plan.steps = 1100;
    for (const Tried& one : tried(record, plan))
    {
        const double v = 80 / 3.6;
        MALLOY_CHECK_TRUE(one.state == State::Done);
        MALLOY_CHECK_NEAR(one.results[0], v + v * v / (2 * 0.9 * one.value * 9.80665), 1e-9);
        // The time counts from the moment when it was set.
        MALLOY_CHECK_NEAR(one.results[1], v / (0.9 * one.value * 9.80665), 0.01 + 1e-9);
        MALLOY_CHECK_EQ(one.time, one.results[1]);
    }
    return 0;
}

// Half the timestep makes the error of an orbit a quarter: the steps are more and the time is
// the same.
int test_timesteps()
{
    Scene scene = blank_scene(ScenarioType::NBody3D, Units::None);
    scene.science.settings.simulation.dt = 0.01;
    add(scene, made(ObjectKind::Body3, {{"mass", {1.0}}}), "Star");
    const Id planet =
        add(scene,
            made(ObjectKind::Body3, {{"mass", {1e-9}}, {"px", {1, 0, 0}}, {"vx", {0, 1.2, 0}}}),
            "Planet");
    Plan plan;
    plan.what = Vary{What::Setting, scene.science.id, "dt", 0};
    plan.values = {0.01, 0.005, 0.0025, 0.00125};
    plan.steps = 1000;
    plan.wanted = {{{planet, "position_x"}}, {{no_id, time_reading}}};
    const ManyRuns runs = done({scene, {}}, plan);
    std::vector<double> x;
    for (std::size_t i = 0; i < 4; ++i)
    {
        const Tried& one = runs.tried()[i];
        MALLOY_CHECK_TRUE(one.state == State::Done);
        MALLOY_CHECK_EQ(one.steps, std::uint64_t{1000} << i);
        MALLOY_CHECK_NEAR(one.results[1], 10, 1e-9);
        x.push_back(one.results[0]);
    }
    MALLOY_CHECK_EQ(runs.most_steps(), std::uint64_t{15000});
    MALLOY_CHECK_TRUE(std::abs(x[0] - x[1]) > 1e-6);
    MALLOY_CHECK_NEAR((x[0] - x[1]) / (x[1] - x[2]), 4, 0.1);
    MALLOY_CHECK_NEAR((x[1] - x[2]) / (x[2] - x[3]), 4, 0.05);

    // One that no run can have is told, and the others go on.
    plan.values = {0.01, 0, -1, nan, 1e-300, 50};
    plan.steps = 1;
    MALLOY_CHECK_TRUE(why_not({scene, {}}, plan).ends_with("are the most there can be"));
    plan.values = {1e-300}; // and by itself
    MALLOY_CHECK_TRUE(why_not({scene, {}}, plan).ends_with("are the most there can be"));
    plan.values = {0.01, 0, -1, nan, 50};
    const ManyRuns some = done({scene, {}}, plan);
    MALLOY_CHECK_TRUE(some.tried()[0].state == State::Done);
    for (const std::size_t i : {1U, 2U, 3U})
    {
        MALLOY_CHECK_TRUE(some.tried()[i].state == State::Failed);
        MALLOY_CHECK_TRUE(some.tried()[i].problem.find("dt") != std::string::npos);
    }
    MALLOY_CHECK_EQ(some.tried()[4].steps, std::uint64_t{1}); // never none
    MALLOY_CHECK_EQ(some.steps_done(), some.most_steps());

    // The steps of a change on the way would come at another time.
    const Record pushed{scene, {{5, 1, Push{planet, {1e-9, 0, 0}}}}};
    MALLOY_CHECK_TRUE(why_not(pushed, plan).starts_with("another timestep would move"));
    plan.from = 3;
    MALLOY_CHECK_TRUE(why_not({scene, {}}, plan).starts_with("the timestep and the seed belong"));
    return 0;
}

int test_seeds()
{
    const Scene scene = busy(ScenarioType::Particles3D);
    Plan plan;
    plan.what = Vary{What::Setting, scene.science.id, "seed", 0};
    plan.values = {7, 8, 7, 0.5, -1, 1e16, nan};
    plan.steps = 400;
    plan.wanted = {{{1, "position_x"}}, {{no_id, "gas_temperature"}}};
    Record record{scene, {{50, 1, Push{2, {0.1, 0, 0}}}}}; // here one on the way is fine
    const ManyRuns runs = done(record, plan);
    const std::vector<Tried>& all = runs.tried();
    MALLOY_CHECK_EQ(all[0].problem + all[1].problem, std::string{});
    MALLOY_CHECK_TRUE(all[0].results == all[2].results);
    MALLOY_CHECK_TRUE(all[0].results != all[1].results);
    for (const std::size_t i : {3U, 4U, 5U, 6U})
    {
        MALLOY_CHECK_EQ(all[i].problem,
                        std::string{"Seed must be a whole number from 0 to 9007199254740991"});
        MALLOY_CHECK_EQ(first(runs.record_of(i).problems), all[i].problem);
    }
    Timeline own = begun(record);
    own.go_to(400);
    MALLOY_CHECK_EQ(all[0].results[0], *measure(own, 1, "position_x")); // 7 is its own
    return 0;
}

// Every science, a number of an object and a setting, from the start and from later, with
// changes before and after: what a run gives is what its record gives when it is opened, to
// the last bit, and not a matter of how many steps are asked for at once.
int test_the_same_when_opened()
{
    for (const ScenarioType type : sciences)
    {
        Timeline t = begun(busy(type));
        const Id body = t.worlds().ids(EntityKind::Body)[1];
        const std::string place = place_of(type);
        const bool pipes = type == ScenarioType::Pipes;
        const auto hit = [&](double much) -> Change {
            return pipes ? Change{Pour{body, 0.001 * much}}
                         : Change{Push{body, {much, 0, 0}, {}}};
        };
        MALLOY_CHECK_EQ(first(t.change(hit(0.1))), std::string{});
        t.go_to(30);
        MALLOY_CHECK_EQ(first(t.change(hit(0.2))), std::string{});
        t.go_to(60);
        MALLOY_CHECK_EQ(first(t.change(hit(0.3))), std::string{});
        t.go_to(90);
        MALLOY_CHECK_EQ(first(t.change(hit(-0.2))), std::string{});
        const Record record = t.record();

        const std::string number = type == ScenarioType::Cars ? "position"
                                   : pipes                    ? "depth"
                                                              : "position_x";
        const std::vector<std::string> names = measurable(t, body);
        const std::string reading =
            std::find(names.begin(), names.end(), number) != names.end() ? number : names.back();
        const double now = malloy::scenario::values_of(*t.worlds().object(body), place)[0];
        for (const std::uint64_t from : {0U, 30U, 45U, 200U})
        {
            for (const bool whole : {false, true})
            {
                Plan plan;
                plan.from = from;
                plan.steps = 120;
                plan.wanted = {{{body, reading}, When::AtTheEnd},
                               {{body, reading}, When::Largest}};
                plan.follow = body;
                if (whole)
                {
                    const Id science = t.worlds().science();
                    const auto all = can_vary(t, science);
                    const auto at =
                        std::find_if(all.begin(), all.end(), [&](const Varied& v)
                                     { return v.vary.name != "dt" && v.vary.name != "seed"; });
                    if (at == all.end())
                    {
                        MALLOY_CHECK_TRUE(type == ScenarioType::Springs3D); // it has none
                        continue;
                    }
                    plan.what = at->vary;
                    plan.values = {at->now == 0 ? 0.5 : at->now * 1.1,
                                   at->now == 0 ? 1 : at->now};
                }
                else
                {
                    plan.what = field(body, place);
                    plan.values = {now * 1.01 + 0.01, now, now * 0.99 - 0.01};
                }
                ManyRuns runs = runs_of(record, plan);
                MALLOY_CHECK_EQ(runs.steps_done(), std::uint64_t{0});
                const Record early = runs.record_of(0).record; // before anything was stepped
                while (runs.go_on(7))
                {
                }
                const ManyRuns other = done(record, plan);
                MALLOY_CHECK_EQ(runs.steps_done(), runs.most_steps());
                MALLOY_CHECK_TRUE(runs.record_of(0).record.changes == early.changes);
                for (std::size_t i = 0; i < plan.values.size(); ++i)
                {
                    const Tried& one = runs.tried()[i];
                    MALLOY_CHECK_TRUE(one.state == State::Done && one.warning.empty());
                    MALLOY_CHECK_TRUE(one.results == other.tried()[i].results);
                    const ManyRuns::Opened opened = runs.record_of(i);
                    MALLOY_CHECK_TRUE(opened.ok());
                    Timeline own = begun(opened.record);
                    double most = -std::numeric_limits<double>::infinity();
                    own.go_to(from);
                    for (std::uint64_t k = 0; k <= plan.steps; ++k)
                    {
                        most = std::max(most, *measure(own, body, reading));
                        k == plan.steps ? own.go_to(own.tick()) : own.step().status;
                    }
                    MALLOY_CHECK_EQ(own.tick(), from + plan.steps);
                    MALLOY_CHECK_FALSE(own.refused().has_value());
                    MALLOY_CHECK_EQ(one.results[0], *measure(own, body, reading));
                    MALLOY_CHECK_EQ(one.results[1], most);
                    // Undo takes out what was tried and leaves the rest.
                    const std::size_t count = own.record().changes.size();
                    MALLOY_CHECK_EQ(count, record.changes.size() + 1);
                    std::map<std::uint64_t, std::size_t> groups;
                    for (const TimedChange& c : opened.record.changes)
                    {
                        ++groups[c.group];
                    }
                    MALLOY_CHECK_EQ(groups.size(), count); // one each, as it was
                }
                if (!whole && !pipes)
                {
                    MALLOY_CHECK_TRUE(runs.tried()[0].results != runs.tried()[2].results);
                }
            }
        }
        MALLOY_CHECK_TRUE(bits(t.worlds()) == bits(begun(t.record()).worlds()) ||
                          t.tick() == 90); // the run itself stood still
    }
    return 0;
}

// Every number that is offered can be tried, and with the value it has the run is the same.
int test_what_can_be_tried()
{
    for (const ScenarioType type : sciences)
    {
        const Timeline t = begun(busy(type));
        std::vector<Id> ids{t.worlds().science()};
        for (const Thing& thing : t.worlds().things())
        {
            ids.push_back(thing.id);
        }
        for (const Id id : ids)
        {
            std::set<std::string> labels;
            for (const Varied& one : can_vary(t, id))
            {
                MALLOY_CHECK_TRUE(labels.insert(one.label).second);
                MALLOY_CHECK_TRUE(one.label.find("radians") == std::string::npos);
                const std::optional<Varied> again = varied(t, one.vary);
                MALLOY_CHECK_TRUE(again && again->label == one.label && again->now == one.now);
                Plan plan;
                plan.what = one.vary;
                plan.values = {one.now};
                plan.steps = 20;
                const Id body = t.worlds().ids(EntityKind::Body).front();
                plan.wanted = {{{body, measurable(t, body).front()}}};
                const ManyRuns runs = done({t.start(), {}}, plan);
                if (runs.tried()[0].state != State::Done)
                {
                    std::cerr << one.label << ": " << runs.tried()[0].problem << '\n';
                }
                MALLOY_CHECK_TRUE(runs.tried()[0].state == State::Done);
                Timeline own = begun(t.start());
                own.go_to(20);
                const double known = *measure(own, body, measurable(t, body).front());
                MALLOY_CHECK_NEAR(runs.tried()[0].results[0], known,
                                  1e-12 * (1 + std::abs(known)));
            }
        }
        MALLOY_CHECK_TRUE(can_vary(t, 999).empty());
    }

    // By name, in the words for a person.
    const auto labels = [](const Timeline& t, Id id)
    {
        std::string out;
        for (const Varied& one : can_vary(t, id))
        {
            out += one.label + (one.unit.empty() ? "" : " in " + one.unit) + ", ";
        }
        return out;
    };
    Timeline space = begun(busy(ScenarioType::NBody3D));
    MALLOY_CHECK_EQ(
        labels(space, 1),
        std::string{"Mass, Position (world) X, Position (world) Y, Position (world) Z, "
                    "Velocity (world) X, Velocity (world) Y, Velocity (world) Z, "});
    MALLOY_CHECK_TRUE(labels(space, 2).ends_with("Throw angle in degrees, Throw speed, "));
    MALLOY_CHECK_EQ(labels(space, 4),
                    std::string{"Fixed timestep, Gravitational constant, Softening length, "});
    Timeline springs = begun(busy(ScenarioType::Springs3D));
    MALLOY_CHECK_EQ(labels(springs, 4), std::string{"Rest length, Stiffness, Damping, "});
    Timeline gas = begun(busy(ScenarioType::Particles3D));
    MALLOY_CHECK_TRUE(labels(gas, 4).find("Seed, ") != std::string::npos);
    gas.change(setting(gas.worlds(), "wall_temperature", {0, 0, 0, 0, 0, 0}));
    MALLOY_CHECK_TRUE(labels(gas, 4).find("Seed, ") == std::string::npos);

    // A throw points where it points, whichever way is up.
    Scene scene = throw_of({3, 0, -4});
    const Id ball = scene.things.front().id;
    MALLOY_CHECK_NEAR(varied(begun(scene), {What::ThrowAngle, ball, {}, 0}).value().now,
                      -std::atan2(4, 3) * 180 / pi, 1e-9);
    MALLOY_CHECK_NEAR(varied(begun(scene), {What::ThrowSpeed, ball, "x", 5}).value().now, 5,
                      1e-12);
    scene.science.settings.rigid3d_settings.gravity = {-9.8, 0, 0};
    MALLOY_CHECK_NEAR(varied(begun(scene), {What::ThrowAngle, ball, {}, 0}).value().now,
                      std::atan2(3, 4) * 180 / pi, 1e-9);
    // One that goes straight up is turned toward x, or toward y where x is up.
    for (const bool x_is_up : {false, true})
    {
        Scene steep = throw_of(x_is_up ? Vec3{5, 0, 0} : Vec3{0, 0, 5});
        steep.science.settings.rigid3d_settings.gravity =
            x_is_up ? Vec3{-9.8, 0, 0} : Vec3{0, 0, -9.8};
        Plan plan;
        plan.what = Vary{What::ThrowAngle, ball, {}, 0};
        plan.values = {0};
        plan.steps = 1;
        plan.wanted = {{{ball, x_is_up ? "velocity_y" : "velocity_x"}}};
        MALLOY_CHECK_NEAR(tried({steep, {}}, plan)[0].results[0], 5, 1e-12);
    }
    Scene air = busy(ScenarioType::Particles3D); // the first goes at 2, 0.1, 0
    air.science.settings.particle3d_settings.gravity = {0, -9.8, 0};
    MALLOY_CHECK_NEAR(varied(begun(air), {What::ThrowAngle, 1, {}, 0}).value().now,
                      std::atan2(0.1, 2) * 180 / pi, 1e-9);
    return 0;
}

// A turn is typed in degrees, and its axis stays.
int test_turns()
{
    Scene scene = blank_scene(ScenarioType::Rigid3D);
    const Id box = add(scene,
                       made(ObjectKind::Box3, {{"mass", {1}},
                                               {"hx", {0.5, 0.4, 0.3}},
                                               {"px", {0, 0, 5}},
                                               {"axisx", {0, 1, 0}},
                                               {"angle", {0.5}}}),
                       "Box");
    Timeline t = begun(scene);
    MALLOY_CHECK_NEAR(varied(t, field(box, "angle"))->now, 0.5 * 180 / pi, 1e-9);
    Plan plan;
    plan.what = field(box, "angle");
    plan.values = {30, 90};
    plan.steps = 1;
    plan.wanted = {{{box, "position_z"}}};
    const ManyRuns runs = done({scene, {}}, plan);
    for (const std::size_t i : {0U, 1U})
    {
        const Timeline own = begun(runs.record_of(i).record);
        const Object now = *own.worlds().object(box);
        MALLOY_CHECK_NEAR(malloy::scenario::values_of(now, "angle")[0], plan.values[i] * pi / 180,
                          1e-12);
        MALLOY_CHECK_NEAR(malloy::scenario::values_of(now, "axisx")[1], 1, 1e-12);
    }
    // About the axis that it was given, also while it is not turned or is turned backward. Once it
    // stands another way, about the one that it came to.
    for (const double typed : {0.0, -0.5, 4.0})
    {
        Scene other = scene;
        malloy::scenario::values_of(other.things.back().object, "angle")[0] = typed;
        MALLOY_CHECK_NEAR(varied(begun(other), field(box, "angle")).value().now, typed * 180 / pi,
                          1e-9);
        const Timeline own = begun(runs_of({other, {}}, plan).record_of(0).record);
        const auto& q = own.worlds().rigid()->bodies()[0].orientation;
        MALLOY_CHECK_NEAR(q.v.y / q.w, std::tan(pi / 12), 1e-12);
        MALLOY_CHECK_NEAR(std::hypot(q.v.x, q.v.z), 0, 1e-12);
    }
    Scene empty = scene;
    Thing put = empty.things.back();
    empty.things.pop_back();
    malloy::scenario::values_of(put.object, "angle")[0] = 0;
    const Timeline added = begun(runs_of({empty, {{0, 1, Add{put}}}}, plan).record_of(0).record);
    MALLOY_CHECK_NEAR(added.worlds().rigid()->bodies()[0].orientation.v.y, std::sin(pi / 12),
                      1e-12);
    const Record turned{scene, {{0, 1, Set{box, "turn", {1, 0, 0, 0}}}}};
    const Timeline about_x = begun(runs_of(turned, plan).record_of(0).record);
    MALLOY_CHECK_NEAR(about_x.worlds().rigid()->bodies()[0].orientation.v.x, std::sin(pi / 12),
                      1e-12);
    Scene spinning = scene;
    malloy::scenario::values_of(spinning.things.back().object, "angle")[0] = 0;
    malloy::scenario::values_of(spinning.things.back().object, "wx")[2] = 1;
    plan.from = 50;
    Timeline later = begun(runs_of({spinning, {}}, plan).record_of(0).record);
    later.go_to(50);
    MALLOY_CHECK_NEAR(later.worlds().rigid()->bodies()[0].orientation.v.z, std::sin(pi / 12),
                      1e-12);
    plan.from = 0;

    plan.what = field(box, "axisx");
    MALLOY_CHECK_EQ(why_not({scene, {}}, plan), std::string{"Box: has no such number to try"});
    return 0;
}

// What cannot be tried, and what one run says while the others go on.
int test_refusals()
{
    const Scene scene = throw_of({10, 0, 10});
    const Id ball = scene.things.front().id;
    const Record record{scene, {}};
    Plan good;
    good.what = field(ball, "mass");
    good.values = {1, 2};
    good.steps = 10;
    good.wanted = {{{ball, "position_x"}}};
    MALLOY_CHECK_EQ(why_not(record, good), std::string{});

    const auto with = [&](auto&& change)
    {
        Plan plan = good;
        change(plan);
        return why_not(record, plan);
    };
    MALLOY_CHECK_EQ(with([](Plan& p) { p.values.clear(); }),
                    std::string{"there can be 1 to 1000 runs, and this is 0"});
    MALLOY_CHECK_EQ(with([](Plan& p) { p.values.assign(1001, 1.0); }),
                    std::string{"there can be 1 to 1000 runs, and this is 1001"});
    MALLOY_CHECK_EQ(with([](Plan& p) { p.values.assign(1000, 1.0); }), std::string{});
    MALLOY_CHECK_TRUE(
        with([](Plan& p) { p.wanted.clear(); }).starts_with("there can be 1 to 20"));
    MALLOY_CHECK_TRUE(with([](Plan& p) { p.wanted.assign(21, p.wanted[0]); })
                          .starts_with("there can be 1 to 20"));
    MALLOY_CHECK_TRUE(with([](Plan& p) { p.steps = 0; }).starts_with("a run needs 1 step"));
    for (const std::uint64_t many : {max_all_steps + 1, ~std::uint64_t{0}})
    {
        MALLOY_CHECK_TRUE(
            with([&](Plan& p) { p.steps = many; }).starts_with("a run needs 1 step"));
        MALLOY_CHECK_TRUE(
            with([&](Plan& p) { p.from = many; }).starts_with("a run needs 1 step"));
    }
    MALLOY_CHECK_TRUE(with([](Plan& p) { p.steps = max_all_steps; })
                          .starts_with("that is 2000000000000 steps"));
    MALLOY_CHECK_TRUE(with([&](Plan& p) { p.ending = Ending{{ball, "position_z"}, nan, true}; })
                          .starts_with("the value at which"));
    MALLOY_CHECK_EQ(with([](Plan& p) { p.what = std::vector<std::vector<Change>>(3); }),
                    std::string{"there are not as many changes as values"});
    MALLOY_CHECK_EQ(with([&](Plan& p) { p.what = field(ball, "weight"); }),
                    std::string{"Ball: has no such number to try"});
    MALLOY_CHECK_EQ(with([&](Plan& p) { p.what = field(ball, "px", 3); }),
                    std::string{"Ball: has no such number to try"});
    MALLOY_CHECK_TRUE(
        with([](Plan& p) { p.what = field(77, "mass"); }).ends_with("is not there"));
    const auto of_science = [&](std::string name, std::size_t part) {
        return with([&](Plan& p) { p.what = Vary{What::Setting, scene.science.id, name, part}; });
    };
    MALLOY_CHECK_EQ(of_science("gravity", 2), std::string{});
    MALLOY_CHECK_TRUE(of_science("gravity", 3).ends_with("has no such setting to try"));
    MALLOY_CHECK_TRUE(of_science("steps", 0).ends_with("has no such setting to try"));
    MALLOY_CHECK_TRUE(of_science("seed", 0).ends_with("has no such setting to try"));
    Scene broken = scene;
    broken.things[0].object.values[0] = -1;
    MALLOY_CHECK_TRUE(why_not({broken, {}}, good).starts_with("Ball: "));

    // One that is refused, one that gives no such number, and one that never comes down.
    good.values = {1, -1, 2, nan};
    const ManyRuns some = done(record, good);
    MALLOY_CHECK_TRUE(some.tried()[0].state == State::Done &&
                      some.tried()[2].state == State::Done);
    MALLOY_CHECK_TRUE(some.tried()[0].results == some.tried()[2].results); // mass is not in it
    for (const std::size_t i : {1U, 3U})
    {
        MALLOY_CHECK_TRUE(some.tried()[i].state == State::Failed);
        MALLOY_CHECK_TRUE(some.tried()[i].problem.starts_with("Ball: "));
        MALLOY_CHECK_TRUE(some.tried()[i].results.empty() && some.tried()[i].steps == 0);
    }
    MALLOY_CHECK_EQ(some.steps_done(), std::uint64_t{40});

    Plan plan = good;
    plan.values = {1};
    plan.wanted = {{{ball, "height"}}};
    MALLOY_CHECK_EQ(tried(record, plan)[0].problem,
                    std::string{"Ball gives no height at the end"});
    plan.wanted = {{{no_id, "height"}, When::Smallest}};
    MALLOY_CHECK_EQ(tried(record, plan)[0].problem,
                    std::string{"the run gives no height at any step"});
    plan.wanted = {{{ball, "position_x"}}};
    plan.ending = Ending{{ball, "position_z"}, -2.5, false};
    const Tried never = tried(record, plan)[0];
    MALLOY_CHECK_EQ(never.problem,
                    std::string{"Ball: position_z did not fall to -2.5 in 10 steps"});
    MALLOY_CHECK_TRUE(never.steps == 10 && never.results.empty());
    MALLOY_CHECK_NEAR(never.time, 0.1, 1e-12);
    plan.steps = 1;
    plan.ending = Ending{{no_id, time_reading}, 2, true};
    MALLOY_CHECK_EQ(tried(record, plan)[0].problem,
                    std::string{"the run: time did not rise to 2 in 1 step"});

    plan.steps = 10;
    plan.ending = Ending{{ball, "postion_z"}, 2, true};
    MALLOY_CHECK_EQ(tried(record, plan)[0].problem,
                    std::string{"Ball gives no postion_z at any step"});
    plan.ending = Ending{{ball, "position_z"}, 2, true};
    MALLOY_CHECK_EQ(tried({scene, {{4, 1, Remove{ball}}}}, plan)[0].problem,
                    std::string{"Ball gives no position_z any more"});

    // No record either of a run that is refused.
    for (const std::size_t i : {1U, 3U})
    {
        MALLOY_CHECK_EQ(first(some.record_of(i).problems), some.tried()[i].problem);
    }
    plan = good;
    plan.what = Vary{What::ThrowSpeed, ball, {}, 0};
    plan.values = {0, -5};
    const std::vector<Tried> slow = tried(record, plan);
    MALLOY_CHECK_TRUE(slow[0].state == State::Done);
    MALLOY_CHECK_EQ(slow[1].problem, std::string{"Ball: needs a throw speed of 0 or more"});

    // A body at rest has no throw, and neither has a car.
    plan = good;
    plan.what = Vary{What::ThrowAngle, ball, {}, 0};
    MALLOY_CHECK_TRUE(
        why_not({throw_of({}), {}}, plan).ends_with("so it has no throw to change"));
    plan.what = Vary{What::ThrowSpeed, 2, {}, 0};
    MALLOY_CHECK_TRUE(
        why_not({busy(ScenarioType::Cars), {}}, plan).ends_with("so it has no throw to change"));
    MALLOY_CHECK_FALSE(some.record_of(4).ok());
    return 0;
}

// An end is a passing from the other side, and is found between two steps.
int test_endings()
{
    const Scene scene = throw_of({0, 0, 10}, 0.05);
    const Id ball = scene.things.front().id;
    const double g = -scene.science.settings.rigid3d_settings.gravity.z;
    Plan plan;
    plan.what = field(ball, "px", 2);
    plan.values = {0, -1, 3}; // on the line, under it and over it
    plan.steps = 200;
    plan.wanted = {{{ball, "velocity_z"}}, {{ball, "position_z"}}};
    plan.ending = Ending{{ball, "position_z"}, 0, false};
    const ManyRuns falling = done({scene, {}}, plan);
    for (const Tried& one : falling.tried())
    {
        MALLOY_CHECK_NEAR(one.results[0], 10 - g * through_zero(one.value, 10, g, 0.05),
                          g * 0.05 * 0.05); // of the speed: g times how early it is
        MALLOY_CHECK_NEAR(one.results[1], 0, 1e-12);
    }
    // One that begins at the value and goes on down has not come to it from above.
    const Scene down = throw_of({0, 0, -1}, 0.05);
    plan.values = {0};
    MALLOY_CHECK_TRUE(tried({down, {}}, plan)[0].state == State::Failed);
    plan.values = {0, -1, 3};
    plan.ending->rising = true;
    const ManyRuns rising = done({scene, {}}, plan);
    MALLOY_CHECK_TRUE(rising.tried()[0].state == State::Failed); // it began there
    MALLOY_CHECK_NEAR(rising.tried()[1].results[0], 10 - g * through_zero(-1, 10, g, 0.05, true),
                      g * 0.05 * 0.05);
    MALLOY_CHECK_TRUE(rising.tried()[2].state == State::Failed);

    // The largest and the smallest count the start, and nothing after the end.
    plan.values = {3};
    plan.ending = Ending{{ball, "position_z"}, 3.5, true};
    plan.wanted = {{{ball, "position_z"}, When::Largest},
                   {{ball, "position_z"}, When::Smallest},
                   {{ball, "velocity_z"}, When::Largest}};
    const Tried up = tried({scene, {}}, plan)[0];
    MALLOY_CHECK_NEAR(up.results[0], 3.5, 1e-12);
    MALLOY_CHECK_EQ(up.results[1], 3.0);
    MALLOY_CHECK_EQ(up.results[2], 10.0);

    // A change at a step is no way to somewhere: it ends the run there and then, and one that is due
    // when the run has come to its end is not waited for.
    plan.values = {0};
    plan.wanted = {{{ball, "position_z"}}, {{no_id, time_reading}}};
    plan.ending = Ending{{ball, "position_z"}, 0, false};
    const Tried put = tried({scene, {{5, 1, Set{ball, "px", {0, 0, -100}}}}}, plan)[0];
    MALLOY_CHECK_TRUE(put.results[0] == -100 && put.steps == 5);
    MALLOY_CHECK_NEAR(put.results[1], 0.25, 1e-12);
    const Tried whole = tried({scene, {}}, plan)[0];
    const Tried late = tried({scene, {{whole.steps, 1, Set{ball, "px", {0, 0, 50}}}}}, plan)[0];
    MALLOY_CHECK_TRUE(late.results == whole.results);
    return 0;
}

// Changes in place of a number, a run that is stopped, and warnings.
int test_the_rest()
{
    Scene scene = throw_of({10, 0, 10});
    const Id ball = scene.things.front().id;
    Plan plan;
    plan.what = std::vector<std::vector<Change>>{
        {}, {Set{ball, "mass", {3}}, Push{ball, {3, 0, 0}, {}}}, {Push{77, {1, 0, 0}, {}}}};
    plan.values = {1, 2, 3};
    plan.steps = 100;
    plan.wanted = {{{ball, "position_x"}}};
    ManyRuns runs = done({scene, {}}, plan);
    MALLOY_CHECK_NEAR(runs.tried()[0].results[0], 10, 1e-9);
    MALLOY_CHECK_NEAR(runs.tried()[1].results[0], 11, 1e-9);
    MALLOY_CHECK_TRUE(runs.tried()[2].state == State::Failed);
    // They are one group of their own, and a new thing has a number the run can take.
    const Timeline opened = begun(runs.record_of(1).record);
    MALLOY_CHECK_EQ(opened.changes().size(), std::size_t{2});
    MALLOY_CHECK_EQ(opened.changes()[0].group, opened.changes()[1].group);
    plan.what = std::vector<std::vector<Change>>{
        {Add{Thing{scene.last_id + 4, "New",
                   made(ObjectKind::Sphere3, {{"radius", {0.1}}, {"px", {5, 5, 5}}})}}}};
    plan.values = {1};
    runs = done({scene, {}}, plan);
    MALLOY_CHECK_TRUE(runs.tried()[0].state == State::Done);
    MALLOY_CHECK_TRUE(begun(runs.record_of(0).record).worlds().has(scene.last_id + 4));
    // One that a record could not hold is refused, though the worlds would take it.
    const Thing twin{ball, "Twin",
                     made(ObjectKind::Sphere3, {{"radius", {0.1}}, {"px", {5, 5, 5}}})};
    plan.what = std::vector<std::vector<Change>>{{Remove{ball}, Add{twin}}};
    MALLOY_CHECK_EQ(tried({scene, {}}, plan)[0].problem,
                    std::string{"Twin: is added without a number of its own"});

    // Stopped in the middle, what is finished stays, and a copy goes on from there.
    plan.what = field(ball, "mass");
    plan.values = {1, 2, 3};
    plan.from = 50;
    runs = runs_of({scene, {}}, plan);
    MALLOY_CHECK_TRUE(runs.go_on(0));
    MALLOY_CHECK_TRUE(runs.go_on(50) && runs.finished() == 0 && runs.steps_done() == 50);
    MALLOY_CHECK_TRUE(runs.go_on(150) && runs.finished() == 1 && runs.steps_done() == 200);
    MALLOY_CHECK_TRUE(runs.tried()[1].state == State::Waiting && runs.tried()[1].steps == 50);
    ManyRuns copy = runs;
    MALLOY_CHECK_FALSE(copy.go_on(1000));
    MALLOY_CHECK_TRUE(copy.finished() == 3 && runs.finished() == 1);
    MALLOY_CHECK_EQ(copy.steps_done(), std::uint64_t{350});
    MALLOY_CHECK_FALSE(copy.go_on(1));

    // A run that fails before the number is set fails them all, and says where.
    Scene water = blank_scene(ScenarioType::Pipes);
    const Id meter = add(water, made(ObjectKind::Junction, {}), "Meter");
    const Record stuck{water, {{2, 1, Set{meter, "inflow", {0.001}}}}};
    plan.what = field(meter, "elevation");
    plan.wanted = {{{meter, "pressure"}}};
    runs = done(stuck, plan);
    for (const Tried& each : runs.tried())
    {
        MALLOY_CHECK_EQ(each.problem,
                        std::string{"the run fails at step 3, before the number is set"});
    }
    MALLOY_CHECK_EQ(runs.steps_done(), runs.most_steps());
    MALLOY_CHECK_FALSE(runs.record_of(0).ok());
    plan.from = 1;
    runs = done(stuck, plan);
    for (const Tried& each : runs.tried())
    {
        MALLOY_CHECK_EQ(each.problem,
                        std::string{"step 3 failed: Meter gets more water than can leave it"});
        MALLOY_CHECK_TRUE(each.state == State::Failed && each.steps == 1);
    }
    MALLOY_CHECK_EQ(runs.steps_done(), std::uint64_t{301});
    plan.from = 0;

    // A change of the run itself that is not taken is left out, and told.
    plan.what = field(ball, "mass");
    plan.wanted = {{{ball, "position_x"}}};
    for (const std::uint64_t tick : {0U, 20U})
    {
        runs = done({scene, {{tick, 1, Push{77, {1, 0, 0}, {}}}}}, plan);
        MALLOY_CHECK_TRUE(runs.tried()[0].state == State::Done);
        MALLOY_CHECK_TRUE(runs.tried()[0].warning.starts_with(
            "a change at step " + std::to_string(tick) + " was not taken: "));
    }
    // And so is a thing that went too far out for its numbers (ADR 0029).
    const Scene far = throw_of({1, 0, 0}, 0.01);
    plan.what = field(ball, "px");
    plan.values = {1, 1e13};
    plan.steps = 5000;
    runs = done({far, {}}, plan);
    MALLOY_CHECK_TRUE(runs.tried()[0].warning.empty());
    MALLOY_CHECK_EQ(runs.tried()[1].problem, std::string{});
    MALLOY_CHECK_EQ(runs.tried()[1].warning.substr(0, 14), std::string{"Ball is so far"});
    // Also when it was put back in the end.
    runs = done({far, {{5000, 1, Set{ball, "px", {0, 0, 0}}}}}, plan);
    MALLOY_CHECK_EQ(runs.tried()[1].warning.substr(0, 14), std::string{"Ball is so far"});
    return 0;
}

int test_rows_of_values()
{
    MALLOY_CHECK_TRUE(evenly(0, 1, 0).empty() && by_factors(1, 2, 0).empty());
    MALLOY_CHECK_TRUE(evenly(0.1, 0.7, 1) == std::vector<double>{0.1});
    MALLOY_CHECK_TRUE(by_factors(0.1, 0.7, 1) == std::vector<double>{0.1});
    const std::vector<double> even = evenly(0.1, 0.7, 7);
    const std::vector<double> times = by_factors(-1e-300, -1e300, 7);
    MALLOY_CHECK_TRUE(even.size() == 7 && even.front() == 0.1 && even.back() == 0.7);
    MALLOY_CHECK_TRUE(times.size() == 7 && times.front() == -1e-300 && times.back() == -1e300);
    for (std::size_t i = 0; i < 7; ++i)
    {
        const double k = static_cast<double>(i);
        MALLOY_CHECK_NEAR(even[i], 0.1 + 0.1 * k, 1e-15);
        MALLOY_CHECK_NEAR(times[i] / -std::pow(10.0, 100 * k - 300), 1, 1e-11);
    }
    MALLOY_CHECK_EQ(evenly(-1.7e308, 1.7e308, 3)[1], 0.0); // no overflow
    MALLOY_CHECK_TRUE(by_factors(-1, 1, 3).empty() && by_factors(0, 1, 3).empty());
    MALLOY_CHECK_TRUE(evenly(nan, 1, 3).empty() && by_factors(1, INFINITY, 3).empty());
    MALLOY_CHECK_TRUE(evenly(0, 1, 1001).empty() && by_factors(1, 2, 1001).empty());
    return 0;
}
} // namespace

int try_many_tests()
{
    return test_throws() != 0 || test_braking() != 0 || test_timesteps() != 0 ||
                   test_seeds() != 0 || test_the_same_when_opened() != 0 ||
                   test_what_can_be_tried() != 0 || test_turns() != 0 || test_refusals() != 0 ||
                   test_endings() != 0 || test_the_rest() != 0 || test_rows_of_values() != 0
               ? 1
               : 0;
}
