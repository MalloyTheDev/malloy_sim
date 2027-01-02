#include <algorithm>
#include <cmath>
#include <cstddef>
#include <numbers>
#include <set>
#include <string>

#include <malloy/nbody/real_bodies.hpp>
#include <malloy/scenario/inspect.hpp>
#include <malloy/scene/file.hpp>
#include <malloy/scene/forecast.hpp>
#include <malloy/scene/ready.hpp>
#include <malloy/scene/starts.hpp>
#include <malloy/scene/timeline.hpp>

#include "../test_check.hpp"

namespace
{
using namespace malloy::scene;
using malloy::math::Vec3;
using malloy::scenario::EntityKind;
using malloy::scenario::Units;

constexpr double day = 86400.0;

Timeline begun(std::string_view id)
{
    return std::move(*Timeline::begin(*begin_with(id)).run);
}

Id called(const Timeline& run, const std::string& name)
{
    for (const auto& [id, given] : run.names())
    {
        if (given == name)
        {
            return id;
        }
    }
    return no_id;
}
Vec3 place(const Timeline& run, Id id) { return motion_of(run.worlds(), id)->position; }

int test_all_of_them_run()
{
    std::set<std::string_view> ids;
    std::set<World> worlds;
    World last = World::Space;
    for (const Beginning& one : beginnings())
    {
        MALLOY_CHECK_TRUE(ids.insert(one.id).second);
        MALLOY_CHECK_TRUE(one.world == last || worlds.count(one.world) == 0); // kept together
        worlds.insert(one.world);
        last = one.world;
        MALLOY_CHECK_FALSE(one.name.empty());
        MALLOY_CHECK_TRUE(one.note.back() == '.');

        const std::optional<Scene> scene = begin_with(one.id);
        MALLOY_CHECK_TRUE(scene.has_value());
        MALLOY_CHECK_TRUE(scene->units == Units::SI);
        MALLOY_CHECK_TRUE(problems(*scene).empty());
        MALLOY_CHECK_TRUE(scene->name == one.scene);
        MALLOY_CHECK_TRUE(warnings(*scene).empty());
        Timeline::Begun run = Timeline::begin(*scene);
        MALLOY_CHECK_TRUE(run.run.has_value());
        for (int i = 0; i < 1000; ++i)
        {
            MALLOY_CHECK_TRUE(run.run->step().ok());
        }
        // It can be saved and opened like any other, and the same one is the same again.
        const Timeline again = std::move(*Timeline::begin(*begin_with(one.id)).run);
        MALLOY_CHECK_EQ(write_scene(to_file(again)),
                        write_scene(to_file(*Timeline::begin(*scene).run)));
    }
    MALLOY_CHECK_EQ(worlds.size(), std::size_t{5});
    MALLOY_CHECK_FALSE(begin_with("").has_value());
    MALLOY_CHECK_FALSE(begin_with("mars").has_value());
    return 0;
}

// Each planet is back after its year, by Kepler's third law with the numbers that JPL prints,
// and stays as far out as it is.
int test_real_years()
{
    Timeline run = begun("inner_planets");
    const Id sun = called(run, "Sun");
    struct Planet
    {
        const char* name;
        double year; // days: 365.25 a^1.5 for a planet without mass
    };
    for (const Planet& planet : {Planet{"Mercury", 87.969}, Planet{"Venus", 224.701},
                                 Planet{"Earth", 365.257}, Planet{"Mars", 686.98}})
    {
        run.go_to(0);
        const Id id = called(run, planet.name);
        const Vec3 first = place(run, id) - place(run, sun);
        const double far = malloy::math::length(first);
        run.go_to(static_cast<std::uint64_t>(std::lround(planet.year * day / run.worlds().dt())));
        const Vec3 now = place(run, id) - place(run, sun);
        const double turned = std::acos(std::min(1.0, malloy::math::dot(first, now) / far /
                                                          malloy::math::length(now)));
        MALLOY_CHECK_TRUE(turned < 0.02); // radians. A step of Mercury is 0.018.
        MALLOY_CHECK_NEAR(malloy::math::length(now) / far, 1.0, 1e-3);
    }

    // The Moon goes once round in 27.3 days or so, and the two together stay in place.
    Timeline moon = begun("earth_and_moon");
    const Id earth = called(moon, "Earth");
    const Id other = called(moon, "Moon");
    const Vec3 start = place(moon, other) - place(moon, earth);
    moon.go_to(static_cast<std::uint64_t>(std::lround(27.28 * 24)));
    const Vec3 then = place(moon, other) - place(moon, earth);
    MALLOY_CHECK_TRUE(malloy::math::distance(start, then) < 0.02 * malloy::math::length(start));
    MALLOY_CHECK_TRUE(malloy::math::distance(place(moon, earth), Vec3{}) < 1.1e7);
    return 0;
}

// A planet that is added to the Sun goes where it belongs, and a moon to the Earth.
int test_adding_real_bodies()
{
    Timeline run = begun("sun");
    const auto put = [&run](const char* id, Id beside) {
        Making made = make_ready(run, id, Spot{{}, false, beside});
        const Id first = made.first;
        return run.change(std::move(made.changes)).empty() ? first : no_id;
    };
    const double au = malloy::nbody::astronomical_unit;
    const Id mars = put("mars", no_id);
    MALLOY_CHECK_NEAR(malloy::math::length(place(run, mars)) / au, 1.52371034, 1e-5);
    const Id earth = put("earth", no_id);
    MALLOY_CHECK_NEAR(malloy::math::length(place(run, earth)) / au, 1.00000261, 1e-5);
    MALLOY_CHECK_NEAR(malloy::scenario::values_of(*run.worlds().object(earth), "mass")[0] / 5.9722e24,
                      1.0, 1e-4);
    const Id moon = put("moon", earth);
    MALLOY_CHECK_NEAR(malloy::math::distance(place(run, moon), place(run, earth)) / 3.844e8, 1.0,
                      1e-3);
    // A second Earth has no room there.
    const Id second = put("earth", no_id);
    MALLOY_CHECK_TRUE(malloy::math::length(place(run, second)) / au > 1.12);
    // Nothing of a scene without units is here, and the other way round.
    MALLOY_CHECK_EQ(put("ocean_world", no_id), no_id);
    MALLOY_CHECK_TRUE(put("comet", no_id) != no_id);
    MALLOY_CHECK_TRUE(put("sun", no_id) != no_id);
    return 0;
}

// What its note says happens does happen.
int test_what_happens()
{
    Timeline tower = begun("tower");
    const Id top = tower.worlds().ids(EntityKind::Body)[4];
    const double high = place(tower, top).z;
    MALLOY_CHECK_NEAR(high, 4.5, 1e-9);
    tower.go_to(300); // the ball is still on its way
    MALLOY_CHECK_NEAR(place(tower, top).z, high, 0.01);
    tower.go_to(5000);
    MALLOY_CHECK_TRUE(malloy::math::distance(place(tower, top), Vec3{0, 0, high}) > 0.5);

    Timeline charged = begun("charged_balls");
    const Id heavy = charged.worlds().ids(EntityKind::Body).front();
    for (int i = 0; i < 20; ++i)
    {
        charged.go_to(static_cast<std::uint64_t>(i) * 1000);
        for (const Id id : charged.worlds().ids(EntityKind::Body))
        {
            const double far = malloy::math::distance(place(charged, id), place(charged, heavy));
            MALLOY_CHECK_TRUE(id == heavy || (far > 0.5 && far < 6.0)); // none flies away
        }
    }

    Timeline car = begun("car");
    const Id driver = car.worlds().ids(EntityKind::Body).front();
    car.go_to(6000);
    MALLOY_CHECK_TRUE(car.worlds().cars()->cars().front().velocity > 5.0);
    MALLOY_CHECK_TRUE(driver != no_id);
    MALLOY_CHECK_TRUE(begun("road").worlds().ids(EntityKind::Body).empty());
    return 0;
}

int test_water_runs()
{
    const auto read = [](const Timeline& run, const char* name, const char* row) {
        return *measure(run, called(run, name), row);
    };
    // The tap runs slower as the water goes down.
    Timeline tank = begun("tank");
    tank.go_to(120);
    const double first = read(tank, "Tap", "flow");
    const double full = read(tank, "Tank", "water_depth");
    tank.go_to(30000);
    MALLOY_CHECK_TRUE(first > 2e-4 && read(tank, "Tap", "flow") < 0.8 * first);
    MALLOY_CHECK_TRUE(read(tank, "Tank", "water_depth") < full - 0.05);

    // 2.1 m between two equal tanks is 1.05 m in each, after it has swung past that.
    Timeline two = begun("two_tanks");
    bool past = false;
    for (std::uint64_t at = 0; at < 2400; at += 10)
    {
        two.go_to(at);
        past = past || read(two, "Other tank", "water_depth") > 1.06;
    }
    MALLOY_CHECK_TRUE(past);
    two.go_to(36000);
    MALLOY_CHECK_NEAR(read(two, "Full tank", "water_depth"), 1.05, 0.01);
    MALLOY_CHECK_NEAR(read(two, "Other tank", "water_depth"), 1.05, 0.01);

    // The pump keeps the tank filling while the tap runs.
    Timeline tower = begun("water_tower");
    tower.go_to(3000);
    MALLOY_CHECK_TRUE(read(tower, "Pump", "flow") > 2.0 * read(tower, "Tap", "flow"));
    MALLOY_CHECK_TRUE(read(tower, "Tap", "flow") > 5e-4);
    MALLOY_CHECK_TRUE(read(tower, "Water tower", "water_depth") > 1.0);

    // 4 bar reaches both floors, and the upper one gets less of it.
    Timeline house = begun("town_mains");
    house.go_to(600);
    for (const char* const open : {"Shower", "Kitchen tap"}) // 6 to 18 L/min, as at home
    {
        MALLOY_CHECK_TRUE(read(house, open, "flow") > 1e-4 && read(house, open, "flow") < 3e-4);
        MALLOY_CHECK_TRUE(read(house, open, "speed_of_the_jet") < 5.0);
    }
    MALLOY_CHECK_TRUE(read(house, "Kitchen tap", "flow") > read(house, "Shower", "flow"));
    MALLOY_CHECK_TRUE(read(house, "Kitchen", "pressure") > read(house, "Bath", "pressure"));
    MALLOY_CHECK_TRUE(read(house, "Kitchen", "pressure") < 401000.0);
    MALLOY_CHECK_TRUE(begun("ground").worlds().ids(EntityKind::Body).empty());
    return 0;
}
} // namespace

int starts_tests()
{
    return test_all_of_them_run() != 0 || test_real_years() != 0 ||
                   test_adding_real_bodies() != 0 || test_what_happens() != 0 ||
                   test_water_runs() != 0
               ? 1
               : 0;
}
