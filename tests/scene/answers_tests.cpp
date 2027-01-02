#include <test_check.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <optional>

#include <malloy/charges/charges.hpp>
#include <malloy/nbody/orbit.hpp>
#include <malloy/particles/thermo.hpp>
#include <malloy/scene/answers.hpp>
#include <malloy/scene/file.hpp>
#include <malloy/scene/starts.hpp>

#include "scenes.hpp"

using namespace scene_tests;

namespace
{
using malloy::math::length;
using malloy::nbody::RelativeMotion;
using malloy::nbody::two_body_motion;
constexpr double pi = std::numbers::pi;

// The same motion by many small steps of Runge and Kutta's fourth order method.
template <typename Pull>
RelativeMotion stepped(RelativeMotion m, double time, int steps, const Pull& pull)
{
    const double h = time / steps;
    for (int i = 0; i < steps; ++i)
    {
        const Vec3 v1 = m.velocity;
        const Vec3 a1 = pull(m.position, v1);
        const Vec3 v2 = m.velocity + a1 * (h / 2);
        const Vec3 a2 = pull(m.position + v1 * (h / 2), v2);
        const Vec3 v3 = m.velocity + a2 * (h / 2);
        const Vec3 a3 = pull(m.position + v2 * (h / 2), v3);
        const Vec3 v4 = m.velocity + a3 * h;
        const Vec3 a4 = pull(m.position + v3 * h, v4);
        m.position += (v1 + v2 * 2 + v3 * 2 + v4) * (h / 6);
        m.velocity += (a1 + a2 * 2 + a3 * 2 + a4) * (h / 6);
    }
    return m;
}

int test_two_body_motion()
{
    struct Path
    {
        RelativeMotion start;
        double strength;
        double time;
    };
    const Path paths[] = {
        {{{1, 0, 0}, {0, 1, 0}}, 1.0, 1.0},                 // a circle
        {{{1, 0, 0}, {0.1, 1.2, 0.3}}, 1.0, 7.0},           // an ellipse
        {{{1, 0, 0}, {0, std::sqrt(2.0), 0}}, 1.0, 5.0},    // a parabola
        {{{1, 0, 0}, {-0.5, 1.9, 0.4}}, 1.0, 9.0},          // a hyperbola
        {{{2, 1, 0}, {-1, 0.1, 0}}, -1.5, 4.0},             // two that push each other away
        {{{1, 0, 0}, {-2, 0, 0}}, -1.0, 3.0},               // and head on
        {{{1, 2, 3}, {0.5, 0, 0}}, 0.0, 4.0},               // nothing between them
        {{{1, 0, 0}, {0, 2, 0}}, 1.0, 300.0},               // and the open ones for a long time
        {{{1, 0, 0}, {0, 2, 0}}, 1.0, 1000.0},
        {{{1, 0, 0}, {0, 1, 0}}, 0.0, 800.0},
        {{{0.51, 0, 0}, {0, 0, 0}}, -2.0, 100.0},
        {{{1, 0, 0}, {0, 1.5, 0}}, 1.0, 1e3},
    };
    for (const Path& p : paths)
    {
        const auto pull = [&p](const Vec3& r, const Vec3&) {
            return r * (-p.strength / std::pow(length(r), 3));
        };
        for (const double time : {p.time, -p.time})
        {
            const auto there = two_body_motion(p.start, p.strength, time);
            MALLOY_CHECK_TRUE(there.has_value());
            const RelativeMotion same = stepped(p.start, time, std::max(40000, static_cast<int>(p.time * 400)), pull);
            MALLOY_CHECK_NEAR(length(there->position - same.position) /
                                  (1.0 + length(same.position)),
                              0.0, 1e-9);
            MALLOY_CHECK_NEAR(length(there->velocity - same.velocity), 0.0, 1e-9);
        }
        MALLOY_CHECK_NEAR(
            length(two_body_motion(p.start, p.strength, 0.0)->position - p.start.position), 0.0,
            1e-15);
    }

    // Half a round from the near end of a long ellipse is its far end, and a million rounds
    // change nothing. In numbers of the size that planets have.
    const double sun = 1.32712440018e20;
    const double a = 2.0e11;
    const double e = 0.9;
    const RelativeMotion near{{a * (1 - e), 0, 0}, {0, std::sqrt(sun / a * (1 + e) / (1 - e)), 0}};
    const double round = 2 * pi * std::sqrt(a * a * a / sun);
    const auto far = two_body_motion(near, sun, round / 2);
    MALLOY_CHECK_TRUE(far.has_value());
    MALLOY_CHECK_NEAR(far->position.x / (-a * (1 + e)), 1.0, 1e-12);
    MALLOY_CHECK_NEAR(far->position.y / a, 0.0, 1e-7);
    MALLOY_CHECK_NEAR(two_body_motion(near, sun, round * 1e6)->position.x / near.position.x, 1.0,
                      1e-6);

    // No answer for two that meet, for no distance and for numbers that are none.
    MALLOY_CHECK_FALSE(two_body_motion({{1, 0, 0}, {}}, 1.0, 1.0).has_value());
    MALLOY_CHECK_FALSE(two_body_motion({{1, 0, 0}, {-3, 0, 0}}, 1.0, 1.0).has_value());
    MALLOY_CHECK_FALSE(two_body_motion({{}, {1, 0, 0}}, 1.0, 1.0).has_value());
    const double inf = std::numeric_limits<double>::infinity();
    MALLOY_CHECK_FALSE(two_body_motion({{1, 0, 0}, {0, 1, 0}}, 1.0, inf).has_value());
    MALLOY_CHECK_FALSE(two_body_motion({{1, 0, 0}, {0, 1, 0}}, inf, 1.0).has_value());
    return 0;
}

int test_in_uniform_fields()
{
    using malloy::charges::ChargedParticle3D;
    ChargedParticle3D one;
    one.position = {0.3, -0.2, 1.0};
    one.velocity = {1.0, 0.5, -0.4};
    one.mass = 2.0;
    one.charge = -3.0;
    malloy::charges::Charge3DSettings fields;
    for (const Vec3& magnetic : {Vec3{}, Vec3{0.5, -1.0, 2.0}, Vec3{0, 0, 1e-12}})
    {
        for (const Vec3& electric : {Vec3{}, Vec3{0.2, 0.7, -0.3}})
        {
            fields.magnetic = magnetic;
            fields.electric = electric;
            for (const double time : {4.0, -1.5})
            {
                const auto exact = malloy::charges::in_uniform_fields(one, fields, time);
                const RelativeMotion same = stepped(
                    {one.position, one.velocity}, time, 20000, [&](const Vec3&, const Vec3& v) {
                        return (electric + malloy::math::cross(v, magnetic)) *
                               (one.charge / one.mass);
                    });
                MALLOY_CHECK_NEAR(length(exact.position - same.position), 0.0, 1e-9);
                MALLOY_CHECK_NEAR(length(exact.velocity - same.velocity), 0.0, 1e-9);
            }
        }
    }
    return 0;
}

int test_gas_formulas()
{
    using namespace malloy::particles;
    const malloy::collide::Aabb3 box{{0, 0, 0}, {10, 5, 2}};
    // Points: N T / V.
    MALLOY_CHECK_NEAR(*settled_pressure3d(50, 0.0, box, 2.0), 1.0, 1e-14);
    // In a large box the walls do not count, and a tenth of it filled is the published
    // factor 1.5171 for 0.1 (Carnahan and Starling: 1.109 / 0.729 = 1.52126).
    const malloy::collide::Aabb3 large{{0, 0, 0}, {1e5, 1e5, 1e5}};
    const double ball = 4.0 / 3.0 * pi * 125.0;
    const auto count = static_cast<std::size_t>(0.1 * 1e15 / ball);
    const double alone = static_cast<double>(count) / 1e15;
    MALLOY_CHECK_NEAR(*settled_pressure3d(count, 5.0, large, 1.0) / alone, 1.109 / 0.729, 1e-3);
    // None where they do not fit.
    MALLOY_CHECK_FALSE(settled_pressure3d(10, 1.0, box, 1.0).has_value());
    MALLOY_CHECK_FALSE(settled_pressure3d(5000, 0.25, box, 1.0).has_value());

    MALLOY_CHECK_NEAR(mean_free_time3d(100, 2.0, 0.1, box, 1.0),
                      1.0 / (std::sqrt(2.0) * pi * 0.04 * 1.0 * std::sqrt(8.0 / (2.0 * pi))), 1e-12);
    MALLOY_CHECK_TRUE(std::isinf(mean_free_time3d(100, 2.0, 0.0, box, 1.0)));

    // The curve has an area of 1, the mean square speed of its temperature, and its share
    // below the root of that is the constant.
    double area = 0;
    double square = 0;
    double slow = 0;
    const double mass = 2.0;
    const double temperature = 0.7;
    const double rms = std::sqrt(3 * temperature / mass);
    const int parts = 200000;
    const double h = 8 * rms / parts;
    for (int i = 0; i < parts; ++i)
    {
        const double v = (i + 0.5) * h;
        const double share = settled_speeds3d(v, mass, temperature) * h;
        area += share;
        square += share * v * v;
        slow += v < rms ? share : 0.0;
    }
    MALLOY_CHECK_NEAR(area, 1.0, 1e-9);
    MALLOY_CHECK_NEAR(square, rms * rms, 1e-9);
    MALLOY_CHECK_NEAR(slow, settled_slow_fraction3d, 1e-5);

    std::vector<Particle3D> some(4);
    some[1].velocity = {0.3, 0.4, 0};
    some[2].velocity = {0, 1, 0};
    some[3].velocity = {0, 0, std::numeric_limits<double>::infinity()};
    MALLOY_CHECK_TRUE((count_speeds3d(some, 1.0, 4) == std::vector<std::size_t>{1, 0, 1, 0, 2}));
    MALLOY_CHECK_TRUE(count_speeds3d(some, 0.0, 4).empty());
    MALLOY_CHECK_TRUE(count_speeds3d(some, 1.0, 0).empty());
    return 0;
}

// The answers of a run after so many steps, from its start.
std::vector<Answer> after(const Scene& scene, std::uint64_t steps)
{
    Timeline run = begun(scene);
    const Worlds first = run.worlds();
    const auto rows = first.readouts();
    if (run.go_to(steps) != malloy::sim_core::StepStatus::Ok)
    {
        return {};
    }
    const auto now = run.readouts();
    return known_answers({first, rows}, {run.worlds(), now});
}

const Answer* named(const std::vector<Answer>& answers, const std::string& label)
{
    for (const Answer& a : answers)
    {
        if (a.label == label)
        {
            return &a;
        }
    }
    return nullptr;
}

// Nothing but the last digits apart, if those.
bool same(const Answer& a)
{
    const std::string apart = apart_text(a);
    return apart == "0" || apart == "rounding";
}

double off(const Answer& a)
{
    return std::abs(a.apart() / a.known);
}

int test_answers_for_paths()
{
    Scene orbit = blank_scene(ScenarioType::NBody3D, Units::None);
    auto& settings = orbit.science.settings;
    settings.simulation.dt = 0.01;
    add(orbit, made(ObjectKind::Body3, {{"mass", {3.0}}, {"px", {0, 0, 0}}, {"vx", {0, 0.1, 0}}}));
    add(orbit, made(ObjectKind::Body3, {{"mass", {1.0}}, {"px", {1, 0, 0}}, {"vx", {0, 2.4, 0.2}}}));
    std::vector<Answer> all = after(orbit, 1000);
    MALLOY_CHECK_EQ(all.size(), std::size_t{3});
    MALLOY_CHECK_EQ(all[0].label, std::string{"Distance between the two"});
    MALLOY_CHECK_TRUE(off(all[0]) < 2e-2);
    MALLOY_CHECK_TRUE(off(all[1]) < 1e-3);
    MALLOY_CHECK_TRUE(same(all[2]));
    MALLOY_CHECK_EQ(all[2].channel,
                    std::string{"Angular momentum (world, about origin) magnitude"});
    // A tenth of the step size is a hundredth of the error.
    const double coarse = off(all[0]);
    settings.simulation.dt = 0.001;
    all = after(orbit, 10000);
    MALLOY_CHECK_NEAR(off(all[0]) / coarse, 0.01, 0.002);
    // Softened, or with a third one, nobody knows the path.
    settings.nbody_settings.softening = 0.1;
    MALLOY_CHECK_TRUE(named(after(orbit, 10), "Distance between the two") == nullptr);
    settings.nbody_settings.softening = 0.0;
    add(orbit, made(ObjectKind::Body3, {{"mass", {1.0}}, {"px", {9, 0, 0}}}));
    all = after(orbit, 10);
    MALLOY_CHECK_TRUE(named(all, "Distance between the two") == nullptr);
    MALLOY_CHECK_EQ(all.size(), std::size_t{2});

    Scene pair = blank_scene(ScenarioType::Charges3D, Units::None);
    auto& fields = pair.science.settings;
    fields.simulation.dt = 0.002;
    add(pair, made(ObjectKind::Charge3, {{"mass", {1.0}}, {"q", {1.0}}, {"px", {0, 0, 0}}}));
    fields.charge3d_settings.electric = {0.1, 0, 0};
    fields.charge3d_settings.magnetic = {0, 0, 2};
    fields.simulation.dt = 0.01;
    all = after(pair, 500);
    const Answer* way = named(all, "How far it has come");
    MALLOY_CHECK_TRUE(way != nullptr);
    MALLOY_CHECK_TRUE(off(*way) < 1e-3);
    add(pair, made(ObjectKind::Charge3, {{"mass", {2.0}}, {"q", {1.5}}, {"px", {1, 0.2, 0}}}));
    MALLOY_CHECK_TRUE(named(after(pair, 5), "Distance between the two") == nullptr);
    fields.charge3d_settings.electric = {};
    fields.charge3d_settings.magnetic = {};
    all = after(pair, 500);
    way = named(all, "Distance between the two");
    MALLOY_CHECK_TRUE(way != nullptr);
    MALLOY_CHECK_TRUE(off(*way) < 1e-4);
    return 0;
}

Scene gas_scene(int wide)
{
    Scene gas = blank_scene(ScenarioType::Particles3D, Units::None);
    auto& settings = gas.science.settings;
    settings.simulation.dt = 0.01;
    settings.particle3d_settings = {};
    settings.particle3d_settings.bounds = {{0, 0, 0}, {6, 6, 6}};
    settings.particle3d_settings.restitution = 1.0;
    for (int i = 0; i < wide * wide * wide; ++i)
    {
        const auto at = [&](int k) { return (k % wide + 0.5) * 6.0 / wide; };
        const double turn = 2.399963 * i;
        const double up = 2.0 * std::fmod(0.618034 * i, 1.0) - 1.0;
        const double flat = std::sqrt(1.0 - up * up);
        add(gas, made(ObjectKind::Particle3,
                      {{"mass", {1.0}},
                       {"radius", {0.25}},
                       {"px", {at(i), at(i / wide), at(i / wide / wide)}},
                       {"vx", {flat * std::cos(turn), flat * std::sin(turn), up}}}));
    }
    return gas;
}

int test_answers_for_a_gas()
{
    Scene gas = gas_scene(5);
    std::vector<Answer> all = after(gas, 5000);
    MALLOY_CHECK_EQ(all.size(), std::size_t{3});
    for (const Answer& a : all)
    {
        // Twice as far as the words allow: balls go other ways on another machine.
        MALLOY_CHECK_TRUE(std::abs(a.apart()) <= std::max(2 * a.chance, 1e-9));
    }
    const Answer* pressure = named(all, "Wall pressure, average so far");
    MALLOY_CHECK_TRUE(pressure != nullptr && pressure->chance < 0.06 * pressure->known);
    // More than points would press with.
    MALLOY_CHECK_TRUE(pressure->known > 1.05 * 125.0 / 3.0 / 216.0);
    // The speeds need time to spread out.
    MALLOY_CHECK_TRUE(named(after(gas, 10), "Slower than the rms speed") == nullptr);

    // What is lost at each bounce is no more than there was.
    auto& settings = gas.science.settings.particle3d_settings;
    settings.restitution = 0.9;
    all = after(gas, 500);
    MALLOY_CHECK_EQ(all.size(), std::size_t{1});
    MALLOY_CHECK_TRUE(all[0].at_most);
    MALLOY_CHECK_EQ(apart_text(all[0]), std::string{"below it"});
    settings.restitution = 1.0;
    settings.gravity = {0, 0, -1};
    MALLOY_CHECK_TRUE(after(gas, 10).empty());
    settings.gravity = {};
    settings.wall_temperature.min_x = 2.0;
    MALLOY_CHECK_TRUE(after(gas, 10).empty());
    settings.wall_temperature.min_x = 0.0;

    // Points never meet, and balls that all go one way may not. A crowded or a flat box is
    // beyond the formula. What stays is the energy.
    const auto only_energy = [](const Scene& scene, std::uint64_t steps) {
        const std::vector<Answer> answers = after(scene, steps);
        return answers.size() == 1 && answers[0].label == "Total energy" &&
               !SpeedRecord{begun(scene).worlds()}.counts();
    };
    const auto each = [](Scene scene, const auto& change) {
        for (Thing& t : scene.things)
        {
            change(t.object);
        }
        return scene;
    };
    const auto set = [](Object& o, const char* name, std::initializer_list<double> values) {
        std::copy(values.begin(), values.end(), malloy::scenario::values_of(o, name).begin());
    };
    const auto points = each(gas, [&set](Object& o) { set(o, "radius", {0.0}); });
    MALLOY_CHECK_TRUE(only_energy(points, 2000));
    MALLOY_CHECK_TRUE(
        only_energy(each(gas, [&set](Object& o) { set(o, "vx", {1.0, 0.0, 0.0}); }), 2000));
    const auto large = after(each(gas, [&set](Object& o) { set(o, "radius", {0.4}); }), 2000);
    MALLOY_CHECK_TRUE(named(large, "Wall pressure, average so far") == nullptr);
    MALLOY_CHECK_TRUE(named(large, "Slower than the rms speed") != nullptr);

    // Few balls are no gas, and none have no answers.
    MALLOY_CHECK_EQ(after(gas_scene(2), 100).size(), std::size_t{1});
    MALLOY_CHECK_TRUE(after(gas_scene(0), 100).empty());
    return 0;
}

int test_speed_record()
{
    Timeline run = begun(gas_scene(5));
    SpeedRecord record{run.worlds()};
    MALLOY_CHECK_TRUE(record.counts());
    MALLOY_CHECK_FALSE(record.at(0).has_value());
    record.record(0, run.worlds());
    // All of them begin with speed 1.
    const auto first = record.at(0);
    MALLOY_CHECK_TRUE(first.has_value());
    MALLOY_CHECK_EQ(first->measured[static_cast<std::size_t>(1.0 / first->width)], 1.0);
    MALLOY_CHECK_EQ(first->measured.size(), SpeedRecord::bars);
    MALLOY_CHECK_EQ(first->known.size(), SpeedRecord::bars * SpeedRecord::finer + 1);
    for (int i = 1; i <= 6000; ++i)
    {
        MALLOY_CHECK_TRUE(run.step().ok());
        record.record(run.tick(), run.worlds());
        record.record(run.tick(), run.worlds()); // once is enough
    }
    const auto spread = record.at(6000);
    MALLOY_CHECK_TRUE(spread->first >= 2000 && spread->first <= 2004);
    MALLOY_CHECK_TRUE(spread->last >= 5996);
    double sum = 0;
    for (std::size_t i = 0; i < SpeedRecord::bars; ++i)
    {
        sum += spread->measured[i];
        const double known = spread->known[i * SpeedRecord::finer + SpeedRecord::finer / 2];
        MALLOY_CHECK_NEAR(spread->measured[i], known, 0.03);
    }
    MALLOY_CHECK_NEAR(sum, 1.0, 1e-3);
    // The past is as it was, and what comes after a change is another run.
    MALLOY_CHECK_TRUE(record.at(30)->last <= 30);
    record.forget_after(100);
    MALLOY_CHECK_TRUE(record.at(6000)->last <= 100);
    MALLOY_CHECK_FALSE(SpeedRecord{begun(gas_scene(2)).worlds()}.counts());
    MALLOY_CHECK_FALSE(SpeedRecord{}.counts());
    MALLOY_CHECK_FALSE(SpeedRecord{begun(blank_scene(ScenarioType::NBody3D)).worlds()}.counts());
    return 0;
}

int test_answers_for_solids_and_springs()
{
    Scene solids = blank_scene(ScenarioType::Rigid3D); // with a floor and gravity
    add(solids, made(ObjectKind::Sphere3,
                     {{"mass", {2.0}}, {"radius", {0.5}}, {"px", {0, 0, 2}}, {"vx", {1, 0, 0}}}));
    std::vector<Answer> all = after(solids, 300);
    MALLOY_CHECK_EQ(all.size(), std::size_t{1});
    MALLOY_CHECK_TRUE(all[0].at_most);

    std::erase_if(solids.things, [](const Thing& t) { return t.object.kind == ObjectKind::Plane3; });
    all = after(solids, 300);
    MALLOY_CHECK_EQ(all.size(), std::size_t{2});
    MALLOY_CHECK_FALSE(all[0].at_most);
    MALLOY_CHECK_TRUE(off(all[0]) < 1e-2);
    MALLOY_CHECK_TRUE(same(all[1]));
    const double time = 300 * solids.science.settings.simulation.dt;
    const double down = 2.0 * length(solids.science.settings.rigid3d_settings.gravity) * time;
    MALLOY_CHECK_NEAR(all[1].known, std::hypot(2.0, down), 1e-9);

    auto& settings = solids.science.settings.rigid3d_settings;
    settings.gravity = {};
    settings.torque = {0, 0, 0.5};
    add(solids, made(ObjectKind::Sphere3,
                     {{"mass", {2.0}}, {"radius", {0.5}}, {"px", {9, 2, 0}}}));
    all = after(solids, 300);
    MALLOY_CHECK_EQ(all.size(), std::size_t{2});
    MALLOY_CHECK_EQ(all[1].label, std::string{"Angular momentum"});
    MALLOY_CHECK_TRUE(same(all[1]));
    MALLOY_CHECK_NEAR(all[1].known, std::hypot(4.0, 2 * 0.5 * time), 1e-9);

    Scene sprung = blank_scene(ScenarioType::Springs3D);
    sprung.science.settings.simulation.dt = 0.001;
    const Id a = add(sprung, made(ObjectKind::SpringNode3, {{"mass", {1.0}}, {"px", {0, 0, 0}}}));
    const Id b = add(sprung, made(ObjectKind::SpringNode3, {{"mass", {1.0}}, {"px", {2, 0, 0}}}));
    for (const double damping : {0.0, 0.5})
    {
        Scene one = sprung;
        add(one, made(ObjectKind::Spring, {{"a", {static_cast<double>(a)}},
                                           {"b", {static_cast<double>(b)}},
                                           {"stiffness", {10.0}},
                                           {"damping", {damping}},
                                           {"rest_length", {1.0}}}));
        all = after(one, 1000);
        MALLOY_CHECK_EQ(all.size(), std::size_t{2});
        MALLOY_CHECK_EQ(all[0].at_most, damping > 0.0);
        MALLOY_CHECK_NEAR(all[1].measured, 0.0, 1e-12);
        MALLOY_CHECK_EQ(all[1].known, 0.0);
        MALLOY_CHECK_TRUE(same(all[1]));
    }
    // Nothing in the scene, nothing to know.
    for (const ScenarioType type : sciences)
    {
        MALLOY_CHECK_TRUE(after(blank_scene(type), 5).empty());
    }
    // Two sciences have nothing to say to each other.
    const Worlds other = begun(blank_scene(ScenarioType::NBody3D)).worlds();
    const Worlds mine = begun(solids).worlds();
    MALLOY_CHECK_TRUE(known_answers({other, other.readouts()}, {mine, mine.readouts()}).empty());
    return 0;
}

int test_words_and_rows()
{
    Answer a;
    a.label = "Total energy";
    a.channel = a.label;
    a.dimension = malloy::scenario::dimension::energy;
    a.known = -2.0;
    a.measured = -2.0;
    const auto words = [&a] { return apart_text(a); };
    MALLOY_CHECK_EQ(words(), std::string{"0"});
    a.measured = -2.0 - 1e-12;
    MALLOY_CHECK_EQ(words(), std::string{"rounding"});
    a.measured = -1.98;
    MALLOY_CHECK_EQ(words(), std::string{"+1 %"});
    a.measured = -2.05;
    MALLOY_CHECK_EQ(words(), std::string{"-2.5 %"});
    a.chance = 0.1;
    MALLOY_CHECK_EQ(words(), std::string{"within chance"});
    a.chance = 2.0;
    MALLOY_CHECK_EQ(words(), std::string{"too early"});
    a.chance = 0.0;
    a.at_most = true;
    MALLOY_CHECK_EQ(words(), std::string{"below it"});
    a.measured = -1.98; // more than there can be
    MALLOY_CHECK_EQ(words(), std::string{"+1 %"});
    a.at_most = false;
    a.known = 0.0;
    a.measured = 0.25;
    MALLOY_CHECK_EQ(words(), std::string{"+0.25"});
    a.size = 1e12;
    MALLOY_CHECK_EQ(words(), std::string{"rounding"});
    a.size = 100.0; // a percentage of next to nothing says nothing
    a.known = 1e-9;
    MALLOY_CHECK_EQ(words(), std::string{"+0.25"});
    a.size = 0.0;
    a.known = 0.0;

    // A readout that is there already gets only its known value beside it.
    Answer way;
    way.label = way.channel = "Distance between the two";
    Answer turning;
    turning.channel = "Angular momentum magnitude";
    const auto rows = with_answers({malloy::scenario::scalar("Total energy", {}, 5.0),
                                    malloy::scenario::vector("Angular momentum", {}, {1, 2, 3})},
                                   {a, way, turning});
    MALLOY_CHECK_EQ(rows.size(), std::size_t{9});
    MALLOY_CHECK_EQ(rows[2].label, std::string{"Total energy, known"});
    MALLOY_CHECK_EQ(rows[3].label, std::string{"Total energy, apart"});
    MALLOY_CHECK_EQ(rows[3].components[0].value, 0.25);
    MALLOY_CHECK_EQ(rows[4].label, std::string{"Distance between the two"});
    MALLOY_CHECK_EQ(rows[5].label, known_channel(way.channel));
    MALLOY_CHECK_EQ(rows[7].label, std::string{"Angular momentum magnitude, known"});
    // How far from a limit, or from an average, says nothing.
    a.at_most = true;
    way.chance = 1.0;
    MALLOY_CHECK_EQ(with_answers({}, {a, way}).size(), std::size_t{4});
    return 0;
}

// What is not lost stays within what its steps are known to cost.
bool agrees(const std::string& name, const std::vector<Answer>& answers)
{
    for (const Answer& a : answers)
    {
        const std::string apart = apart_text(a);
        if (!same(a) && apart != "below it" && std::abs(a.apart()) >= 2 * a.chance &&
            std::abs(a.apart()) >= 0.02 * std::max(std::abs(a.known), a.size))
        {
            std::cerr << name << ": " << a.label << ' ' << apart << '\n';
            return false;
        }
    }
    return true;
}

// Every scene that comes with the app, in either kind of file, and every new one.
int test_gallery()
{
    int files = 0;
    for (const auto& file : std::filesystem::directory_iterator(MALLOY_SCENARIO_DIR))
    {
        const auto loaded = malloy::scenario::load_scenario_file(file.path().string());
        MALLOY_CHECK_TRUE(loaded.ok());
        if (malloy::scenario::is_3d(loaded.scenario.type))
        {
            ++files;
            MALLOY_CHECK_TRUE(
                agrees(file.path().filename().string(),
                       after(open_draft(malloy::scenario::make_draft(loaded.scenario)), 1000)));
        }
    }
    MALLOY_CHECK_TRUE(files > 10);
    for (const auto& file : std::filesystem::directory_iterator(MALLOY_SCENE_DIR))
    {
        const OpenedScene opened = open_scene_file(file.path().string());
        MALLOY_CHECK_TRUE(opened.run.has_value());
        const std::vector<Answer> all = after(opened.run->start(), 500);
        MALLOY_CHECK_FALSE(all.empty());
        MALLOY_CHECK_TRUE(agrees(file.path().filename().string(), all));
        if (opened.run->start().science.settings.type == ScenarioType::Cars)
        {
            MALLOY_CHECK_TRUE(all.size() == 1 && same(all[0]) && !all[0].at_most);
        }
        if (opened.run->start().science.settings.type == ScenarioType::Pipes)
        {
            // The two books, and before them the depth of a tank that empties through a hole.
            const bool barrel = file.path().filename() == "water_rain_barrel.mscene";
            MALLOY_CHECK_EQ(all.size(), barrel ? std::size_t{3} : std::size_t{2});
            MALLOY_CHECK_TRUE(same(all[all.size() - 2]) && same(all.back()));
        }
    }
    for (const Beginning& beginning : beginnings())
    {
        const std::optional<Scene> scene = begin_with(beginning.id);
        MALLOY_CHECK_TRUE(scene && agrees(std::string{beginning.id}, after(*scene, 500)));
    }
    return 0;
}

// A tank with a hole, beside the numbers that were worked out by hand for the barrel.
std::optional<Answer> depth_of(const Worlds& from, const Worlds& to)
{
    const auto all = known_answers({from, from.readouts()}, {to, to.readouts()});
    return all.size() == 3 ? std::optional{all.front()} : std::nullopt;
}

int test_emptying()
{
    OpenedScene opened = open_scene_file(std::string{MALLOY_SCENE_DIR} + "/water_rain_barrel.mscene");
    MALLOY_CHECK_TRUE(opened.run.has_value());
    Timeline& run = *opened.run;
    const Worlds start = run.worlds();
    run.go_to(52679);
    const std::optional<Answer> late = depth_of(start, run.worlds());
    MALLOY_CHECK_TRUE(late.has_value());
    MALLOY_CHECK_NEAR(late->known, 0.2249687, 1e-6);
    MALLOY_CHECK_TRUE(late->apart() != 0.0 && std::abs(late->apart()) < 2e-6);
    // Empty, with the 50 liters that were poured in, and the run goes on.
    run.go_to(52680);
    const Worlds poured = run.worlds();
    MALLOY_CHECK_TRUE(run.go_to(140000) == malloy::sim_core::StepStatus::Ok);
    const std::optional<Answer> empty = depth_of(poured, run.worlds());
    MALLOY_CHECK_TRUE(empty && empty->known == 0.0 && empty->measured == 0.0);

    // The same for other holes, each in a narrow tank until it is well down.
    using Values = std::vector<std::pair<const char*, double>>;
    const auto tank = [](double floor, double level, const Values& hole, double inflow = 0.0) {
        Scene scene = blank_scene(ScenarioType::Pipes, Units::SI);
        scene.science.settings.simulation.dt = 1.0 / 60.0;
        add(scene, made(ObjectKind::Tank, {{"area", {0.05}}, {"height", {1.0}}, {"level", {level}},
                                           {"elevation", {floor}}, {"inflow", {inflow}}}));
        Object pipe = made(ObjectKind::Pipe, {{"from", {2}}, {"to", {0}}, {"wall_friction", {0}}});
        for (const auto& [field, value] : hole)
        {
            malloy::scenario::values_of(pipe, field)[0] = value;
        }
        add(scene, std::move(pipe));
        return scene;
    };
    const Values plain{{"length", 0.01}, {"diameter", 0.012}};
    for (const Scene& scene : {
             tank(0, 0.9, plain),
             tank(0, 0.9, {{"length", 0.01}, {"diameter", 0.012}, {"loss", 1.7}}),
             tank(0, 0.9, {{"length", 0.01}, {"diameter", 0.014}, {"loss", 3.0},
                           {"jet_diameter", 0.012}}),
             tank(0, 0.9, {{"length", 0.01}, {"diameter", 0.012}, {"to_height", -0.4}}),
             tank(5, 0.9, {{"length", 0.01}, {"diameter", 0.012}, {"from_height", 0.3},
                           {"to_height", 5.3}}),
             tank(0, 1.05, plain), // over its rim, which runs over in the first step
         })
    {
        Timeline other = begun(scene);
        const Worlds first = other.worlds();
        other.go_to(3000);
        const std::optional<Answer> half = depth_of(first, other.worlds());
        MALLOY_CHECK_TRUE(half && half->known < 0.85 && half->known > 0.3);
        MALLOY_CHECK_TRUE(std::abs(half->apart()) < 3e-4);
        MALLOY_CHECK_EQ(apart_text(*half).back(), '%');
    }

    // Nothing is known of a valve, a wall that holds the water back, a hole that is long or wide
    // beside its tank, a pump, water that comes, a shallow tank or a second way out.
    const auto known = [](const Scene& scene, bool second = false) {
        Timeline other = begun(scene);
        if (second)
        {
            Object pipe = *other.worlds().object(3);
            other.change(Add{{other.new_id(), {}, std::move(pipe)}});
        }
        const Worlds first = other.worlds();
        other.go_to(60);
        return depth_of(first, other.worlds()).has_value();
    };
    MALLOY_CHECK_TRUE(known(tank(0, 0.9, plain)));
    MALLOY_CHECK_FALSE(known(tank(0, 0.9, plain), true));
    MALLOY_CHECK_FALSE(known(tank(0, 0.9, plain, 1e-4)));
    for (const Values& hole : {
             Values{{"length", 0.01}, {"diameter", 0.012}, {"opening", 0.5}},
             Values{{"length", 3.0}, {"diameter", 0.04}},
             Values{{"length", 0.1}, {"diameter", 0.12}},
             Values{{"length", 0.01}, {"diameter", 0.012}, {"pump_head", 1.0},
                    {"pump_flow", 0.001}, {"pump_best_flow", 0.0005}},
             Values{{"length", 0.01}, {"diameter", 0.012}, {"to_height", 0.95}},
         })
    {
        MALLOY_CHECK_FALSE(known(tank(0, 0.9, hole)));
    }
    return 0;
}

// What a graph can show of each thing goes by its number, and a person reads its name.
int test_lines_of_things()
{
    Scene scene = blank_scene(ScenarioType::Pipes, Units::SI);
    const auto put = [&scene](ObjectKind kind, const char* name) { add(scene, made(kind, {}), name); };
    put(ObjectKind::Tank, "");
    put(ObjectKind::Tank, "Tank 2");
    put(ObjectKind::Junction, "Meter");
    for (int i = 0; i < 70; ++i)
    {
        put(ObjectKind::Tank, "Barrel");
    }
    add(scene, made(ObjectKind::Pipe, {{"from", {2}}, {"to", {3}}}), "Pipe, \"old\"");
    Timeline run = begun(scene);
    const auto lines = of_things(run.worlds());
    MALLOY_CHECK_EQ(lines.size(), most_lines + 1);
    MALLOY_CHECK_EQ(lines[0].label, "#2: Water depth");
    MALLOY_CHECK_EQ(lines.back().label, "#75: Flow");
    // Three things could be called Tank 2 or Barrel.
    MALLOY_CHECK_EQ(channel_name(lines[1].label, run), "Tank 2 (Tank 3): Water depth");
    MALLOY_CHECK_EQ(channel_name(lines[2].label, run), "Barrel (Tank 5): Water depth");
    MALLOY_CHECK_EQ(channel_name(known_channel(lines.back().label), run),
                    "Pipe, \"old\": Flow, known");
    MALLOY_CHECK_TRUE(run.change(SetName{3, "Butt: 1"}).empty());
    MALLOY_CHECK_EQ(channel_name(lines[1].label, run), "Butt: 1: Water depth");
    for (const char* const other : {"Water in tanks", "", "#", "#x: y", "#2", "Speed: #2"})
    {
        MALLOY_CHECK_EQ(channel_name(other, run), other);
    }
    MALLOY_CHECK_TRUE(of_things(begun(busy(ScenarioType::Rigid3D)).worlds()).empty());
    return 0;
}
} // namespace

int answers_tests()
{
    return test_two_body_motion() != 0 || test_in_uniform_fields() != 0 ||
                   test_gas_formulas() != 0 || test_answers_for_paths() != 0 ||
                   test_answers_for_a_gas() != 0 || test_speed_record() != 0 ||
                   test_answers_for_solids_and_springs() != 0 || test_words_and_rows() != 0 ||
                   test_gallery() != 0 || test_emptying() != 0 ||
                   test_lines_of_things() != 0
               ? 1
               : 0;
}
