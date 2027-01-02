#include <test_check.hpp>

#include <cmath>
#include <sstream>
#include <string>

#include <malloy/scenario/run.hpp>

#include "scenes.hpp"

using namespace scene_tests;

namespace
{
int test_blank_scenes_run()
{
    for (const ScenarioType type : sciences)
    {
        for (const Units units : {Units::SI, Units::None})
        {
            const Scene scene = blank_scene(type, units);
            MALLOY_CHECK_TRUE(scene.units == units);
            MALLOY_CHECK_EQ(first(problems(scene)), std::string{});
            MALLOY_CHECK_TRUE(warnings(scene).empty());
            for (const Constant& constant : constants(type))
            {
                const auto& s = scene.science.settings;
                const double used =
                    type == ScenarioType::NBody3D ? s.nbody_settings.g : s.charge3d_settings.k;
                MALLOY_CHECK_EQ(used, units == Units::SI ? constant.value : 1.0);
            }
            Timeline run = begun(scene);
            MALLOY_CHECK_TRUE(run.go_to(100) == malloy::sim_core::StepStatus::Ok);
            MALLOY_CHECK_EQ(run.tick(), std::uint64_t{100});
            MALLOY_CHECK_EQ(run.now().things.size(), scene.things.size());
        }
    }
    MALLOY_CHECK_FALSE(Timeline::begin(blank_scene(ScenarioType::Rigid)).run.has_value());
    MALLOY_CHECK_EQ(first(problems(blank_scene(ScenarioType::NBody))),
                    std::string{"a scene needs one of the 3D types, cars or pipes"});
    return 0;
}

// Two masses of 1 kg a meter apart pull with G newtons, and two charges of 1 C push
// with k. Both are measured here as the speed given in one short step.
int test_constants()
{
    Scene gravity = blank_scene(ScenarioType::NBody3D);
    gravity.science.settings.simulation.dt = 1e-3;
    add(gravity, made(ObjectKind::Body3, {{"mass", {1.0}}, {"px", {0, 0, 0}}}));
    add(gravity, made(ObjectKind::Body3, {{"mass", {1.0}}, {"px", {1, 0, 0}}}));
    MALLOY_CHECK_TRUE(warnings(gravity).empty());
    Timeline run = begun(gravity);
    MALLOY_CHECK_TRUE(run.step().ok());
    MALLOY_CHECK_NEAR(run.worlds().nbody()->bodies()[0].velocity.x / 1e-3, 6.67430e-11, 1e-16);

    Scene charges = blank_scene(ScenarioType::Charges3D);
    charges.science.settings.simulation.dt = 1e-9;
    add(charges, made(ObjectKind::Charge3, {{"mass", {1.0}}, {"q", {1.0}}, {"px", {0, 0, 0}}}));
    add(charges, made(ObjectKind::Charge3, {{"mass", {1.0}}, {"q", {1.0}}, {"px", {1, 0, 0}}}));
    Timeline other = begun(charges);
    MALLOY_CHECK_TRUE(other.step().ok());
    MALLOY_CHECK_NEAR(other.worlds().charges()->particles()[0].velocity.x / -1e-9 / 8.9875517862e9,
                      1.0, 1e-6);
    // k is made of the electric constant.
    MALLOY_CHECK_NEAR(constants(ScenarioType::Charges3D)[0].value * 4 * std::acos(-1.0) *
                          8.8541878188e-12,
                      1.0, 1e-10);

    // A constant that is not the measured one is allowed and said, in SI only.
    gravity.science.settings.nbody_settings.g = 1.0;
    MALLOY_CHECK_TRUE(problems(gravity).empty());
    MALLOY_CHECK_EQ(first(warnings(gravity)),
                    std::string{"the gravitational constant is 1, and measured it is 6.6743e-11"});
    MALLOY_CHECK_EQ(warnings(gravity).front().field, std::string{"g"});
    gravity.units = Units::None;
    MALLOY_CHECK_TRUE(warnings(gravity).empty());
    return 0;
}

int test_names()
{
    const Object box = made(ObjectKind::Box3, {});
    MALLOY_CHECK_EQ(label({12, "", box}), std::string{"Box 12"});
    MALLOY_CHECK_EQ(label({12, "Moon", box}), std::string{"Moon"});
    for (const char* good : {"", "Moon", "a \"quoted\" name\\", "\xC2\xA0", "\xE0\xA4\x85",
                             "\xE0\xA0\x80", "\xF0\x90\x80\x80", "\xF4\x8F\xBF\xBF",
                             "B\xC3\xBCrste", "\xE6\x9C\x88", "\xF0\x9F\x8C\x99"})
    {
        MALLOY_CHECK_EQ(name_error(good), std::string{});
    }
    MALLOY_CHECK_EQ(name_error(std::string(200, 'x')), std::string{});
    for (const std::string& bad : {std::string(201, 'x'),
                                   std::string{"two\nlines"},
                                   std::string{"tab\t"},
                                   std::string{"\x7F"},
                                   std::string{"zero\0", 5},
                                   std::string{"\x1F"},
                                   std::string{"\xC2\x85"},
                                   std::string{"\xE2\x80\xA8"},
                                   std::string{"\xE2\x80\xA9"}, // other ends of a line
                                   std::string{"\xC3"},
                                   std::string{"\x80"},
                                   std::string{"\xFF"},
                                   std::string{"\xC0\xAF"}, // not UTF-8
                                   std::string{"\xC3\xC3"},
                                   std::string{"\xE0\x80\xAF"},
                                   std::string{"\xE0\x9F\xBF"},
                                   std::string{"\xED\xBF\xBF"},
                                   std::string{"\xF5\x80\x80\x80"},
                                   std::string{"x\xF0\x9F"},
                                   std::string{"\xF0\x80\x80\xAF"},
                                   std::string{"\xED\xA0\x80"},
                                   std::string{"\xF4\x90\x80\x80"},
                                   std::string{"\xE6\x9C"
                                               "a"}})
    {
        MALLOY_CHECK_FALSE(name_error(bad).empty());
        Scene scene = blank_scene(ScenarioType::NBody3D);
        add(scene, made(ObjectKind::Body3, {}), bad);
        MALLOY_CHECK_EQ(problems(scene).size(), std::size_t{1});
        MALLOY_CHECK_EQ(problems(scene).front().field, std::string{"name"});
        MALLOY_CHECK_EQ(problems(scene).front().who, std::string{"Body 2"});
    }
    return 0;
}

// Opening a scenario file and saving it again loses nothing, and the scene runs to the
// same bits as the file does.
int test_templates_as_scenes()
{
    int count = 0;
    for (const auto& file : std::filesystem::directory_iterator{MALLOY_SCENARIO_DIR})
    {
        const malloy::scenario::LoadResult loaded =
            malloy::scenario::load_scenario_file(file.path().string());
        MALLOY_CHECK_TRUE(loaded.ok());
        const Scene scene =
            open_draft(malloy::scenario::make_draft(loaded.scenario, "A name", "Notes"));
        MALLOY_CHECK_TRUE(scene.units == Units::None);
        if (!malloy::scenario::is_3d(loaded.type))
        {
            MALLOY_CHECK_FALSE(problems(scene).empty());
            continue;
        }
        ++count;
        const SceneDraft back = to_draft(scene);
        MALLOY_CHECK_TRUE(back.problems.empty());
        MALLOY_CHECK_EQ(malloy::scenario::write_draft(back.draft),
                        malloy::scenario::write_scenario(loaded.scenario, "A name", "Notes"));
        Timeline run = begun(scene);
        MALLOY_CHECK_TRUE(run.go_to(40) == malloy::sim_core::StepStatus::Ok);
        // The world of the file as it is written, stepped by hand.
        std::istringstream text{malloy::scenario::write_scenario(loaded.scenario)};
        const malloy::scenario::Scenario s = malloy::scenario::parse_scenario(text).scenario;
        const auto stepped = [&](auto world) {
            for (int i = 0; i < 40; ++i)
            {
                world.step();
            }
            return malloy::scenario::write_scenario(malloy::scenario::moment(s, world));
        };
        malloy::scenario::Scenario mine = run.worlds().moment();
        mine.steps = s.steps;
        mine.output_every = s.output_every;
        const std::string by_hand =
            s.type == ScenarioType::NBody3D ? stepped(malloy::scenario::make_nbody3d_world(s))
            : s.type == ScenarioType::Particles3D
                ? stepped(malloy::scenario::make_particle3d_world(s))
            : s.type == ScenarioType::Rigid3D   ? stepped(malloy::scenario::make_rigid3d_world(s))
            : s.type == ScenarioType::Springs3D ? stepped(malloy::scenario::make_spring3d_world(s))
                                                : stepped(malloy::scenario::make_charge3d_world(s));
        MALLOY_CHECK_EQ(malloy::scenario::write_scenario(mine), by_hand);
    }
    MALLOY_CHECK_EQ(count, 15);
    return 0;
}

// What no run can hold is refused, and named.
int test_problems()
{
    const auto refused = [](const Scene& scene)
    {
        return Timeline::begin(scene).run.has_value() ? std::string{"it started"}
                                                      : first(problems(scene));
    };
    Scene scene = busy(ScenarioType::Springs3D);
    MALLOY_CHECK_TRUE(problems(scene).empty());
    MALLOY_CHECK_TRUE(scene.last_id == 6 && scene.science.id == 6);
    MALLOY_CHECK_EQ(scene.things[3].object.values[0], 1.0);
    MALLOY_CHECK_TRUE(find(scene, 5)->name == "Link" && find(scene, 9) == nullptr);

    Scene wrong = scene;
    wrong.things[1].id = 1;
    MALLOY_CHECK_EQ(refused(wrong), std::string{"Right bead: has the number of another object"});
    wrong = scene;
    wrong.things[0].id = 7;
    MALLOY_CHECK_EQ(refused(wrong), std::string{"Left bead: has no number of its own"});
    wrong = scene;
    wrong.things[2].id = no_id;
    MALLOY_CHECK_EQ(refused(wrong), std::string{"Node 0: has no number of its own"});
    wrong = scene;
    wrong.last_id = max_id + 1;
    wrong.things[0].id = max_id + 1;
    MALLOY_CHECK_EQ(refused(wrong), std::string{"Springs: has no number of its own"});

    // An end must be the number of a node: not a spring, a gap, a fraction or a NaN.
    for (const double end : {5.0, 4.0, 0.0, -1.0, 99.0, 1.5, std::nan(""), 1e300})
    {
        wrong = scene;
        malloy::scenario::values_of(wrong.things[4].object, "b")[0] = end;
        MALLOY_CHECK_EQ(refused(wrong), std::string{"Link: joins an object that is not there"});
        MALLOY_CHECK_EQ(problems(wrong).front().field, std::string{"b"});
        MALLOY_CHECK_EQ(problems(wrong).front().id, Id{5});
    }

    // What the parser and the world say, about the object by its label.
    wrong = scene;
    malloy::scenario::values_of(wrong.things[1].object, "mass")[0] = -1.0;
    MALLOY_CHECK_EQ(refused(wrong), std::string{"Right bead: mass must be above 0"});
    MALLOY_CHECK_EQ(problems(wrong).front().field, std::string{"mass"});
    wrong = scene;
    wrong.things[2].object.values.pop_back();
    MALLOY_CHECK_TRUE(refused(wrong).starts_with("Node 3: has 6 values"));
    wrong = scene;
    wrong.science.settings.simulation.dt = 0.0;
    MALLOY_CHECK_EQ(problems(wrong).front().field, std::string{"dt"});
    MALLOY_CHECK_EQ(problems(wrong).front().id, scene.science.id);
    wrong = scene;
    wrong.things.push_back({++wrong.last_id, "Odd", made(ObjectKind::Box3, {})});
    MALLOY_CHECK_FALSE(refused(wrong) == "it started" || refused(wrong).empty());

    wrong = scene;
    wrong.things[0].id = wrong.things[1].id = no_id;
    MALLOY_CHECK_TRUE(problems(wrong).size() >= 2);
    wrong = scene;
    wrong.things[4].object.values[0] = 3.0;
    MALLOY_CHECK_EQ(refused(wrong), std::string{"Link: joins an object to itself"});
    wrong = scene;
    malloy::scenario::values_of(wrong.things[4].object, "stiffness")[0] = -1.0;
    MALLOY_CHECK_TRUE(refused(wrong).starts_with("Link: ") && problems(wrong).front().id == 5);
    MALLOY_CHECK_EQ(problems(wrong).front().field, std::string{"stiffness"});
    Scene level = busy(ScenarioType::Rigid3D);
    for (double& x : malloy::scenario::values_of(level.things[0].object, "nx"))
    {
        x = 0.0;
    }
    MALLOY_CHECK_TRUE(refused(level).starts_with("Ground plane 1: ") &&
                      problems(level).front().field == "nx");
    level = busy(ScenarioType::Rigid3D);
    malloy::scenario::values_of(level.things[3].object, "radius")[0] = 1e200;
    MALLOY_CHECK_EQ(refused(level),
                    std::string{"Sphere 4: its values are too large or too small to work with"});

    // One reason is enough for an object without a number of its own.
    for (const Id id : {no_id, wrong.things[4].id})
    {
        wrong = scene;
        wrong.things[3].id = id;
        MALLOY_CHECK_EQ(problems(wrong).size(), std::size_t{1});
    }

    // The science has a number and a name too, which no object shares.
    wrong = scene;
    wrong.science.id = 2;
    MALLOY_CHECK_EQ(refused(wrong), std::string{"Right bead: has the number of another object"});
    for (const Id id : {no_id, scene.last_id + 1})
    {
        wrong = scene;
        wrong.science.id = id;
        MALLOY_CHECK_EQ(refused(wrong), std::string{"Springs: has no number of its own"});
    }
    wrong = scene;
    wrong.science.name = "two\nlines";
    MALLOY_CHECK_TRUE(problems(wrong).front().id == scene.science.id &&
                      problems(wrong).front().field == "name");

    // The highest number there is can be used, and none after it is given.
    wrong = scene;
    wrong.last_id = max_id;
    wrong.things[2].id = max_id;
    wrong.things[4].object.values[1] = static_cast<double>(max_id);
    MALLOY_CHECK_TRUE(problems(wrong).empty());
    MALLOY_CHECK_EQ(Worlds::make(wrong)->object(5)->values[1], static_cast<double>(max_id));
    MALLOY_CHECK_EQ(add(wrong, made(ObjectKind::SpringNode3, {})), no_id);
    MALLOY_CHECK_EQ(wrong.things.size(), scene.things.size());

    // How long a file's run would be is nothing to a scene.
    for (const int steps : {100000001, 5})
    {
        Scene longer = blank_scene(ScenarioType::NBody3D, Units::None);
        for (int i = 0; i < 60; ++i) // so many that a file could not ask for so many steps
        {
            add(longer, made(ObjectKind::Body3, {{"px", {i / 2 * 1.0, 0, 1}}}));
        }
        longer.science.settings.steps = steps;
        longer.science.settings.output_every = steps == 5 ? -1 : 1;
        MALLOY_CHECK_TRUE(problems(longer).empty() && !warnings(longer).empty());
        Timeline run = begun(longer);
        MALLOY_CHECK_TRUE(run.add(made(ObjectKind::Body3, {{"px", {4, 0, 0}}})).empty());
        MALLOY_CHECK_TRUE(run.change(setting(run.worlds(), "softening", {0.5})).empty());
    }

    // No more than a hundred are listed.
    wrong = blank_scene(ScenarioType::NBody3D);
    for (int i = 0; i < 150; ++i)
    {
        wrong.things.push_back({no_id, {}, made(ObjectKind::Body3, {})});
    }
    MALLOY_CHECK_EQ(problems(wrong).size(), std::size_t{100});

    // Warnings name their object too.
    Scene close = blank_scene(ScenarioType::NBody3D, Units::None);
    add(close, made(ObjectKind::Body3, {}), "One");
    add(close, made(ObjectKind::Body3, {}), "Two");
    MALLOY_CHECK_EQ(warnings(close).size(), std::size_t{1});
    MALLOY_CHECK_TRUE(warnings(close).front().who == "One" || warnings(close).front().who == "Two");
    return 0;
}
} // namespace

int worlds_tests();
int file_tests();
int timeline_tests();
int car_tests();
int pipe_tests();
int ready_tests();    // in ready_tests.cpp
int starts_tests();   // in starts_tests.cpp
int answers_tests();  // in answers_tests.cpp
int sizes_tests();    // in sizes_tests.cpp
int recipe_tests();   // in recipe_tests.cpp
int model_tests();    // in model_tests.cpp
int try_many_tests(); // in try_many_tests.cpp

int main()
{
    if (test_blank_scenes_run() != 0 || test_constants() != 0 || test_names() != 0 ||
        test_templates_as_scenes() != 0 || test_problems() != 0 || worlds_tests() != 0 ||
        timeline_tests() != 0 || file_tests() != 0 || car_tests() != 0 || pipe_tests() != 0 ||
        ready_tests() != 0 || starts_tests() != 0 || answers_tests() != 0 || sizes_tests() != 0 ||
        recipe_tests() != 0 || model_tests() != 0 ||
        try_many_tests() != 0)
    {
        return 1;
    }
    std::cout << "malloy_scene_tests passed\n";
    return 0;
}
