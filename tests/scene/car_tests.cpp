// Cars on a road as the science of a scene (ADR 0024): what its fields change and what they
// refuse, what the inspector reads, and that a scene runs as the library does.
#include <cmath>
#include <initializer_list>
#include <map>
#include <optional>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include <malloy/cars/cars.hpp>
#include <malloy/scenario/inspect.hpp>
#include <malloy/scenario/load.hpp>
#include <malloy/scenario/quantity.hpp>
#include <malloy/scenario/run.hpp>
#include <malloy/scenario/settings.hpp>
#include <malloy/scene/file.hpp>

#include "../test_check.hpp"
#include "scenes.hpp"

namespace
{
using namespace scene_tests;
using malloy::cars::Car;
using malloy::cars::CarWorld;

Worlds worlds_of(const Scene& scene) { return Worlds::make(scene).value(); }

// The field and the sentence of the first problem of a car with these values, if any.
std::string about_car(std::initializer_list<std::pair<const char*, std::vector<double>>> values)
{
    Scene scene = blank_scene(ScenarioType::Cars);
    add(scene, made(ObjectKind::Car, values), "It");
    const std::vector<Problem> found = problems(scene);
    return found.empty() ? "" : found.front().field + ": " + found.front().reason;
}

int test_what_is_refused()
{
    const auto needs = [](const char* field, double value)
    { return about_car({{field, {value}}}); };
    MALLOY_CHECK_EQ(about_car({}), std::string{});
    MALLOY_CHECK_EQ(needs("mass", 0), "mass: mass must be above 0");
    MALLOY_CHECK_EQ(needs("turning_mass", -1), "turning_mass: turning mass must be 0 or more");
    MALLOY_CHECK_EQ(needs("drag_constant", -1), "drag_constant: constant drag must be 0 or more");
    MALLOY_CHECK_EQ(needs("drag_square", -1),
                    "drag_square: drag with speed squared must be 0 or more");
    MALLOY_CHECK_EQ(needs("drive_force", -1), "drive_force: the most push must be 0 or more");
    MALLOY_CHECK_EQ(needs("power", -1), "power: power must be 0 or more");
    MALLOY_CHECK_EQ(needs("speed_limit", -1), "speed_limit: speed limit must be 0 or more");
    MALLOY_CHECK_EQ(needs("grip", -1), "grip: grip must be 0 or more");
    for (const double off : {-0.1, 1.1})
    {
        MALLOY_CHECK_EQ(needs("throttle", off), "throttle: throttle must be from 0 to 1");
        MALLOY_CHECK_EQ(needs("brake", off), "brake: brake must be from 0 to 1");
    }
    MALLOY_CHECK_EQ(needs("position", 1e200), "position: position is too far out");
    MALLOY_CHECK_EQ(needs("velocity", 1e200), "velocity: velocity is too large");
    // With A = 120 and C = 0.4 the lowest B is -13.86.
    MALLOY_CHECK_EQ(needs("drag_linear", -13.8), "");
    MALLOY_CHECK_TRUE(
        needs("drag_linear", -13.9)
            .starts_with("drag_linear: the three drags together would push the car at some speed"));
    MALLOY_CHECK_TRUE(about_car({{"mass", {1e300}}, {"velocity", {1e10}}})
                          .starts_with("velocity: at this speed the kinetic energy"));
    MALLOY_CHECK_TRUE(about_car({{"velocity", {1e9}}, {"mass", {1}}})
                          .starts_with("velocity: too fast for this timestep"));

    // What is wrong with the speed is not said of the drag, which is fine by itself.
    MALLOY_CHECK_TRUE(about_car({{"mass", {1e300}}, {"velocity", {1e10}}, {"drag_linear", {-5}}})
                          .starts_with("velocity: at this speed the kinetic energy"));

    // A road, a stretch at a time. The first that it cannot hold is the one named.
    Scene road = blank_scene(ScenarioType::Cars);
    for (const double length : {1e6, 5.0, 1e-12, 1e-12})
    {
        add(road, made(ObjectKind::Stretch, {{"length", {length}}}));
    }
    MALLOY_CHECK_EQ(problems(road).size(), std::size_t{1});
    MALLOY_CHECK_TRUE(problems(road).front().id == road.things[2].id &&
                      problems(road).front().field == "length");
    for (std::size_t i = 0; i < road.things.size(); ++i)
    {
        Scene one = road;
        for (Thing& thing : one.things)
        {
            thing.object.values[0] = 1e308;
        }
        one.things.resize(i + 1);
        MALLOY_CHECK_TRUE(i == 0 ? problems(one).empty()
                                 : problems(one).front().id == one.things[1].id);
    }
    const auto stretch = [](double length, double grade)
    {
        Scene one = blank_scene(ScenarioType::Cars);
        add(one, made(ObjectKind::Stretch, {{"length", {length}}, {"grade", {grade}}}));
        return first(problems(one));
    };
    MALLOY_CHECK_TRUE(stretch(0, 0).ends_with("length must be above 0"));
    MALLOY_CHECK_TRUE(stretch(1, 1e200).ends_with("grade is too steep for a number to hold"));
    MALLOY_CHECK_EQ(stretch(1, -3), std::string{});

    Scene pulled = blank_scene(ScenarioType::Cars);
    pulled.science.settings.road_settings.gravity = -1;
    MALLOY_CHECK_EQ(problems(pulled).front().field, std::string{"gravity"});

    // The most stretches, and one more.
    road.things.clear();
    for (int i = 0; i < 10000; ++i)
    {
        add(road, made(ObjectKind::Stretch, {}));
    }
    MALLOY_CHECK_TRUE(problems(road).empty());
    Worlds most = worlds_of(road);
    const Change one_more = Add{{20000, "", made(ObjectKind::Stretch, {})}};
    MALLOY_CHECK_TRUE(first(most.apply(one_more)).find("maximum count of stretches (10000)") !=
                      std::string::npos);
    add(road, made(ObjectKind::Stretch, {}));
    MALLOY_CHECK_TRUE(first(problems(road)).find("maximum count of stretches (10000)") !=
                      std::string::npos);
    return 0;
}

// An object of another science is refused by its name, before anything reads it as a car,
// and so is a car in another science.
int test_foreign_objects()
{
    for (const ScenarioType type : sciences)
    {
        for (const ScenarioType other : sciences)
        {
            for (const ObjectKind kind : malloy::scenario::kinds(other))
            {
                const auto has_a_file = [](ScenarioType t)
                { return t != ScenarioType::Cars && t != ScenarioType::Pipes; };
                if (type == other || (has_a_file(type) && has_a_file(other)))
                {
                    continue;
                }
                Scene scene = busy(type);
                // A spring and a pipe have two ends to join, and here they are there.
                add(scene, made(kind, {{"a", {2}}, {"b", {3}}, {"from", {2}}, {"to", {3}}}));
                const std::vector<Problem> found = problems(scene);
                MALLOY_CHECK_FALSE(found.empty());
                MALLOY_CHECK_TRUE(found.front().id == scene.last_id);
                MALLOY_CHECK_TRUE(found.front().reason.find(" has no ") != std::string::npos);
                MALLOY_CHECK_FALSE(Timeline::begin(scene).run.has_value());
            }
        }
    }

    // What the settings hold beside the settings is not a second list of objects.
    Scene twice = busy(ScenarioType::Cars);
    twice.science.settings.road_settings.stretches = {{7, 0}, {8, 0}};
    twice.science.settings.car_list.resize(3);
    const Worlds w = worlds_of(twice);
    MALLOY_CHECK_TRUE(bits(w) == bits(worlds_of(busy(ScenarioType::Cars))));
    Worlds more = w;
    MALLOY_CHECK_TRUE(more.apply(Set{1, "length", {12}}).empty());
    MALLOY_CHECK_EQ(more.cars()->road_settings().stretches[0].length, 12.0);
    MALLOY_CHECK_EQ(more.cars()->road_settings().stretches.size(), std::size_t{2});
    return 0;
}

// Every field of a car and of a stretch while it runs, and nothing but that field.
int test_every_field()
{
    Worlds w = worlds_of(busy(ScenarioType::Cars));
    for (int i = 0; i < 50; ++i)
    {
        MALLOY_CHECK_TRUE(w.step().ok());
    }
    double value = 0.11;
    for (const Id id : {Id{1}, Id{3}, Id{5}})
    {
        const ObjectKind kind = w.object(id)->kind;
        for (const malloy::scenario::Field& field : malloy::scenario::fields(kind))
        {
            std::map<Id, malloy::scenario::Object> expected;
            for (const Id other : {Id{1}, Id{2}, Id{3}, Id{4}, Id{5}})
            {
                expected.emplace(other, *w.object(other));
            }
            const std::vector<malloy::cars::CarTally> tallies = w.cars()->tallies();
            value += 0.01;
            malloy::scenario::values_of(expected.at(id), field.names)[0] = value;
            MALLOY_CHECK_EQ(first(w.apply(Set{id, field.names, {value}})), std::string{});
            for (const auto& [other, object] : expected)
            {
                MALLOY_CHECK_TRUE(*w.object(other) == object);
            }
            for (std::size_t i = 0; i < tallies.size(); ++i)
            {
                MALLOY_CHECK_EQ(w.cars()->tallies()[i].road_heat, tallies[i].road_heat);
            }
        }
    }
    // Each member by its own name.
    const Car& car = w.cars()->cars()[1];
    MALLOY_CHECK_TRUE(
        w.object(3)->values ==
        std::vector<double>({car.mass, car.turning_mass, car.drag_constant, car.drag_linear,
                             car.drag_square, car.drive_force, car.power, car.speed_limit, car.grip,
                             car.throttle, car.brake, car.position, car.velocity}));
    const malloy::cars::Stretch& last = w.cars()->road_settings().stretches[1];
    MALLOY_CHECK_TRUE(w.object(5)->values == std::vector<double>({last.length, last.grade}));
    MALLOY_CHECK_TRUE(w.apply(setting(w, "gravity", {1.62})).empty());
    MALLOY_CHECK_EQ(w.cars()->road_settings().gravity, 1.62);

    // A push along the road is (M + Mt) v, and none goes across it.
    const double before = car.velocity;
    MALLOY_CHECK_TRUE(w.apply(Push{3, {2 * car.moving_mass(), 0, 0}, {}}).empty());
    MALLOY_CHECK_NEAR(w.cars()->cars()[1].velocity - before, 2.0, 1e-12);
    for (const malloy::math::Vec3 across :
         {malloy::math::Vec3{1, 1e-9, 0}, malloy::math::Vec3{0, 0, -5}})
    {
        const auto now = bits(w);
        MALLOY_CHECK_EQ(first(w.apply(Push{3, across, {}})),
                        std::string{"Car 3: can only be pushed along its road, which is the x of a "
                                    "push"});
        MALLOY_CHECK_TRUE(bits(w) == now);
    }
    MALLOY_CHECK_FALSE(w.apply(Push{1, {1, 0, 0}, {}}).empty()); // a stretch stands still
    MALLOY_CHECK_FALSE(
        w.apply(Push{3, {1, 0, 0}, malloy::math::Vec3{1, 0, 0}}).empty()); // no point to hit

    // The speed of a car is in the print of a step.
    Worlds faster = w;
    MALLOY_CHECK_TRUE(faster.print() == w.print());
    MALLOY_CHECK_TRUE(faster.apply(Set{3, "velocity", {0.5}}).empty());
    MALLOY_CHECK_TRUE(faster.print() != w.print());

    // What a copy takes: a car and its tally twice, a stretch and its piece of the road.
    const std::size_t bytes = w.bytes();
    MALLOY_CHECK_TRUE(faster.apply(Add{{20, "", *w.object(3)}}).empty());
    MALLOY_CHECK_TRUE(faster.bytes() >=
                      bytes + 2 * (sizeof(Car) + sizeof(malloy::cars::CarTally)) + sizeof(Id));
    MALLOY_CHECK_TRUE(faster.apply(Remove{20}).empty() &&
                      faster.apply(Add{{20, "", *w.object(1)}}).empty());
    MALLOY_CHECK_EQ(faster.bytes(), bytes + sizeof(Id) + sizeof(malloy::cars::Stretch) +
                                        sizeof(malloy::cars::RoadProfile::Piece));

    // A stretch goes and comes at the end, and the cars stay where they are.
    const double at = w.cars()->cars()[0].position;
    MALLOY_CHECK_TRUE(w.apply(Remove{1}).empty());
    MALLOY_CHECK_EQ(w.cars()->road_settings().stretches.size(), std::size_t{1});
    MALLOY_CHECK_TRUE(w.at({EntityKind::Plane, 0}) == 5 && w.cars()->cars()[0].position == at);
    MALLOY_CHECK_TRUE(
        w.apply(Add{{20, "New", made(ObjectKind::Stretch, {{"length", {7}}})}}).empty());
    MALLOY_CHECK_TRUE(w.at({EntityKind::Plane, 1}) == 20 &&
                      w.cars()->road_settings().stretches[1].length == 7);
    return 0;
}

// The scene steps the same world that the library makes, bit for bit.
int test_runs_as_the_library_does()
{
    const Scene scene = busy(ScenarioType::Cars);
    Worlds w = worlds_of(scene);
    const auto car = [&](std::size_t i)
    {
        const std::vector<double>& v = scene.things[i].object.values;
        return Car{v[11], v[12], v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7], v[8], v[9], v[10]};
    };
    CarWorld direct{{scene.science.settings.simulation.dt},
                    {malloy::cars::kStandardGravity, {{40, 0.08}, {60, -0.05}}},
                    {car(1), car(2), car(3)}};
    for (int i = 0; i < 2000; ++i)
    {
        MALLOY_CHECK_TRUE(w.step().ok() && direct.step().ok());
    }
    for (std::size_t i = 0; i < 3; ++i)
    {
        MALLOY_CHECK_EQ(w.cars()->cars()[i].position, direct.cars()[i].position);
        MALLOY_CHECK_EQ(w.cars()->cars()[i].velocity, direct.cars()[i].velocity);
        MALLOY_CHECK_EQ(w.cars()->tallies()[i].road_heat, direct.tallies()[i].road_heat);
        MALLOY_CHECK_EQ(w.cars()->tallies()[i].brake_heat, direct.tallies()[i].brake_heat);
        MALLOY_CHECK_EQ(w.cars()->tallies()[i].drive_work, direct.tallies()[i].drive_work);
    }
    return 0;
}

// What is read of a car, a stretch and the whole road, against the formulas by hand.
int test_what_is_read()
{
    Scene scene = blank_scene(ScenarioType::Cars);
    add(scene, made(ObjectKind::Stretch, {{"length", {50}}}), "Level");
    add(scene, made(ObjectKind::Stretch, {{"length", {100}}, {"grade", {0.75}}}), "Ramp");
    // At 10 m/s the road load is 100 + 20 + 50 = 170 N.
    add(scene,
        made(ObjectKind::Car, {{"mass", {1000}},
                               {"turning_mass", {50}},
                               {"drag_constant", {100}},
                               {"drag_linear", {2}},
                               {"drag_square", {0.5}},
                               {"drive_force", {4000}},
                               {"power", {20000}},
                               {"grip", {0.5}},
                               {"throttle", {1}},
                               {"position", {100}},
                               {"velocity", {10}}}),
        "Car");
    add(scene, made(ObjectKind::Car, {{"position", {-5}}, {"velocity", {-2}}, {"brake", {0.5}}}),
        "Back");
    add(scene, made(ObjectKind::Car, {{"grip", {0.1}}, {"position", {60}}, {"velocity", {3}}}),
        "Slips");
    scene.science.settings.road_settings.gravity = 10;
    number_from_one(scene);
    Timeline run = begun(scene);
    const auto reads = [&](Id id, const char* name)
    {
        const std::optional<double> value = measure(run, id, name);
        return value ? *value : std::nan("");
    };
    MALLOY_CHECK_EQ(reads(1, "length"), 50.0);
    MALLOY_CHECK_EQ(reads(2, "grade"), 0.75);
    MALLOY_CHECK_EQ(reads(2, "start"), 50.0);
    MALLOY_CHECK_EQ(reads(2, "height_at_the_start"), 0.0);
    MALLOY_CHECK_EQ(reads(3, "position"), 100.0);
    MALLOY_CHECK_EQ(reads(3, "velocity"), 10.0);
    MALLOY_CHECK_EQ(reads(4, "velocity"), -2.0);
    MALLOY_CHECK_EQ(reads(4, "speed"), 2.0);
    MALLOY_CHECK_EQ(reads(3, "mass"), 1000.0);
    MALLOY_CHECK_NEAR(reads(3, "height"), 30.0, 1e-12); // 50 m of a 3-4-5 slope
    MALLOY_CHECK_EQ(reads(3, "grade"), 0.75);
    MALLOY_CHECK_NEAR(reads(3, "kinetic_energy"), 52500.0, 1e-9);
    MALLOY_CHECK_NEAR(reads(3, "drive_force"), 2000.0, 1e-9); // P / v, below the 4000
    MALLOY_CHECK_NEAR(reads(3, "hill_force"), -6000.0, 1e-9);
    MALLOY_CHECK_NEAR(reads(3, "road_load"), -170.0, 1e-9);
    MALLOY_CHECK_EQ(reads(3, "brake_force"), 0.0);
    MALLOY_CHECK_NEAR(reads(3, "net_force"), -4170.0, 1e-9);
    MALLOY_CHECK_NEAR(reads(4, "brake_force"), 0.5 * 0.9 * 1500 * 10 * 1545 / 1500, 1e-9);
    // Going up it stops by the hill as well: the library says how far.
    const malloy::cars::Car& car = run.worlds().cars()->cars()[0];
    MALLOY_CHECK_EQ(reads(3, "stopping_distance"),
                    *malloy::cars::stopping_distance(car, 10, 0.75, 10));
    MALLOY_CHECK_EQ(reads(3, "distance_driven"), 0.0);

    // In words where there is no number.
    const auto said = [&](std::size_t index)
    {
        for (const malloy::scenario::Quantity& row :
             malloy::scenario::inspect(*run.worlds().cars(), {EntityKind::Body, index}))
        {
            if (std::string{row.label} == "Stopping distance")
            {
                return row.text;
            }
        }
        return std::string{"no such row"};
    };
    MALLOY_CHECK_EQ(said(1), std::string{"Not worked out for a car that rolls back"});
    run.change(Set{2, "grade", {-0.75}});
    MALLOY_CHECK_EQ(said(2), std::string{"It does not stop on this slope"});
    MALLOY_CHECK_FALSE(measure(run, 4, "stopping_distance").has_value());
    run.change(Set{2, "grade", {0.75}});

    // The whole: sums over the three, and the balance that stays.
    const double balance = reads(no_id, "energy_balance");
    double kinetic = 0;
    for (const Id id : {Id{3}, Id{4}, Id{5}})
    {
        kinetic += reads(id, "kinetic_energy");
    }
    MALLOY_CHECK_NEAR(reads(no_id, "kinetic_energy"), kinetic, 1e-9);
    MALLOY_CHECK_NEAR(reads(no_id, "potential_energy"), 1000 * 10 * 30 + 1500 * 10 * 6.0, 1e-7);
    MALLOY_CHECK_EQ(reads(no_id, "total_energy"),
                    reads(no_id, "kinetic_energy") + reads(no_id, "potential_energy"));
    MALLOY_CHECK_EQ(balance, reads(no_id, "total_energy"));
    run.go_to(300);
    MALLOY_CHECK_NEAR(reads(no_id, "energy_balance"), balance, 1e-9 * balance);
    for (const char* const row : {"drive_work", "road_heat", "brake_heat"})
    {
        double sum = 0;
        for (const Id id : {Id{3}, Id{4}, Id{5}})
        {
            sum += reads(id, row);
        }
        MALLOY_CHECK_TRUE(sum > 0);
        MALLOY_CHECK_NEAR(reads(no_id, row), sum, 1e-9 * sum);
    }
    MALLOY_CHECK_TRUE(reads(3, "distance_driven") > 1);
    MALLOY_CHECK_EQ(reads(3, "distance_driven"), run.worlds().cars()->tallies()[0].distance);

    // A picture of it: along x and up z.
    const malloy::math::Vec3 at =
        malloy::scenario::place_on_road(run.worlds().cars()->road(), 100.0);
    MALLOY_CHECK_NEAR(at.x, 90.0, 1e-12);
    MALLOY_CHECK_EQ(at.y, 0.0);
    MALLOY_CHECK_NEAR(at.z, 30.0, 1e-12);
    MALLOY_CHECK_EQ(run.label(1), std::string{"Level"});
    const malloy::scenario::Scenario s =
        malloy::scenario::moment(run.start().science.settings, *run.worlds().cars());
    MALLOY_CHECK_EQ(s.road_settings.gravity, 10.0);
    MALLOY_CHECK_EQ(malloy::scenario::make_draft(s).settings.road_settings.gravity, 10.0);
    MALLOY_CHECK_EQ(malloy::scenario::entity_count(s), std::size_t{3});
    MALLOY_CHECK_EQ(malloy::scenario::step_work(s), 3 * (6.0 + 9.0 * 2)); // one step
    MALLOY_CHECK_EQ(malloy::scenario::count(s, EntityKind::Plane), std::size_t{2});
    MALLOY_CHECK_EQ(malloy::scenario::count(s, EntityKind::Body), std::size_t{3});
    MALLOY_CHECK_EQ(malloy::scenario::count(s, EntityKind::Spring), std::size_t{0});

    // The settings as text, and back with one of them changed.
    std::vector<malloy::scenario::Setting> texts = malloy::scenario::settings(s);
    MALLOY_CHECK_EQ(texts.size(), std::size_t{4});
    MALLOY_CHECK_EQ(texts[0].rule,
                    std::string{"more than 0, and short enough for the fastest of these cars"});
    MALLOY_CHECK_TRUE(texts[3].name == "gravity" && texts[3].values[0].text == "10");
    texts[3].values[0].text = "1.62";
    const auto moon = malloy::scenario::with_settings(s, texts);
    MALLOY_CHECK_TRUE(moon.ok() && moon.scenario.road_settings.gravity == 1.62);
    MALLOY_CHECK_TRUE(moon.scenario.car_list.size() == 3 &&
                      moon.scenario.road_settings.stretches.size() == 2);

    // One object read beside the settings of a whole scenario, and a draft of all of it.
    malloy::scenario::Scenario one;
    MALLOY_CHECK_TRUE(malloy::scenario::read_object(s, made(ObjectKind::Stretch, {{"length", {7}}}),
                                                    {EntityKind::Plane, 0}, one)
                          .empty());
    MALLOY_CHECK_TRUE(one.road_settings.stretches.size() == 1 && one.car_list.empty() &&
                      one.road_settings.stretches[0].length == 7);
    malloy::scenario::Scenario whole = s;
    whole.steps = 11;
    whole.output_every = 3;
    const auto back = malloy::scenario::check(malloy::scenario::make_draft(whole));
    MALLOY_CHECK_TRUE(back.can_run() && back.text.empty() && back.scenario->steps == 11 &&
                      back.scenario->output_every == 3 && back.scenario->car_list.size() == 3);

    // The words of a list of them.
    const auto plural = [](EntityKind kind)
    { return std::string{malloy::scenario::plural(ScenarioType::Cars, kind)}; };
    MALLOY_CHECK_EQ(plural(EntityKind::Body), std::string{"Cars"});
    MALLOY_CHECK_EQ(plural(EntityKind::Plane), std::string{"Road"});
    MALLOY_CHECK_EQ(malloy::scenario::name(ScenarioType::Cars, {EntityKind::Body, 1}),
                    std::string{"Car 1"});
    MALLOY_CHECK_EQ(malloy::scenario::name(ScenarioType::Cars, {EntityKind::Plane, 0}),
                    std::string{"Stretch 0"});
    MALLOY_CHECK_EQ(malloy::scenario::summary(s, {EntityKind::Plane, 1}), std::string{"75 %"});
    return 0;
}

// No scenario file holds a car, and none that says so is read as something else.
int test_no_scenario_file()
{
    std::istringstream text("type cars\ndt 0.01\n");
    const malloy::scenario::ScenarioParseResult parsed = malloy::scenario::parse_scenario(text);
    MALLOY_CHECK_TRUE(!parsed.ok && parsed.error.find("cars") != std::string::npos);
    MALLOY_CHECK_TRUE(
        malloy::scenario::write_draft(to_draft(busy(ScenarioType::Cars)).draft).empty());
    MALLOY_CHECK_TRUE(malloy::scenario::fits_a_scene(ScenarioType::Cars) &&
                      !malloy::scenario::is_3d(ScenarioType::Cars));
    for (const ScenarioType type : types_3d)
    {
        MALLOY_CHECK_TRUE(malloy::scenario::fits_a_scene(type));
    }
    MALLOY_CHECK_FALSE(malloy::scenario::fits_a_scene(ScenarioType::NBody));
    return 0;
}
} // namespace

int car_tests()
{
    return test_what_is_refused() != 0 || test_foreign_objects() != 0 || test_every_field() != 0 ||
                   test_runs_as_the_library_does() != 0 || test_what_is_read() != 0 ||
                   test_no_scenario_file() != 0
               ? 1
               : 0;
}
