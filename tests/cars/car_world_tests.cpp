#include <malloy/cars/cars.hpp>

#include "oracle.hpp"

#include <test_check.hpp>
#include <world_changes.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <iostream>
#include <limits>
#include <utility>
#include <vector>

using namespace malloy::cars;
using malloy::math::Real;
using malloy::sim_core::StepStatus;
using world_changes::same_bits;

namespace
{
constexpr Real kInf = std::numeric_limits<Real>::infinity();
constexpr Real kNan = std::numeric_limits<Real>::quiet_NaN();
constexpr Real kEps = std::numeric_limits<Real>::epsilon();
constexpr Real kHuge = std::numeric_limits<Real>::max();

Car sedan()
{
    Car car;
    car.mass = 1600;
    car.turning_mass = 50;
    car.drag_constant = 130;
    car.drag_linear = 2;
    car.drag_square = 0.42;
    car.drive_force = 5000;
    car.power = 90e3;
    car.grip = 0.9;
    return car;
}

RoadSettings hills()
{
    RoadSettings road;
    road.stretches = {{40, 0.0}, {60, 0.08}, {30, -0.05}, {50, 0.02}};
    return road;
}

std::vector<Car> traffic()
{
    Car cruising = sedan();
    cruising.velocity = 25;
    cruising.throttle = 0.4;
    Car braking = sedan();
    braking.position = 30;
    braking.velocity = 12;
    braking.brake = 0.5;
    Car rolling = sedan();
    rolling.position = 90;
    rolling.velocity = 1;
    Car starting = sedan();
    starting.position = 99;
    starting.throttle = 1;
    starting.speed_limit = 4;
    return {cruising, braking, rolling, starting};
}

// The promises of ADR 0020, and what a car's tally does when cars come and go.
int changes()
{
    const auto make = [](const std::vector<Car>& cars)
    { return CarWorld{{1.0 / 60}, hills(), cars}; };
    Car extra = sedan();
    extra.position = -7;
    extra.velocity = -3;
    Car refused = sedan();
    refused.mass = 0;
    MALLOY_CHECK_EQ(world_changes::check_object_changes(make, traffic(), extra, refused), "");
    // Valid alone, but too fast for this dt: 2 C v dt / M = 1.05.
    refused = sedan();
    refused.velocity = 1.05 * 1650 * 60 / (2 * 0.42);
    MALLOY_CHECK_TRUE(refused.is_valid());
    MALLOY_CHECK_EQ(world_changes::check_object_changes(make, traffic(), extra, refused), "");

    MALLOY_CHECK_EQ(world_changes::check_settings_change(
                        make(traffic()), &CarWorld::road_settings, &CarWorld::set_road_settings,
                        [](RoadSettings& s) { s.stretches[1].grade = 0.10; },
                        [](RoadSettings& s) { s.stretches[1].length = 0; }),
                    "");
    MALLOY_CHECK_EQ(world_changes::check_settings_change(
                        make(traffic()), &CarWorld::road_settings, &CarWorld::set_road_settings,
                        [](RoadSettings& s) { s.gravity = 1.62; },
                        [](RoadSettings& s) { s.gravity = -1; }),
                    "");

    CarWorld world = make(traffic());
    for (int i = 0; i < 20; ++i)
    {
        MALLOY_CHECK_TRUE(world.step().ok());
    }
    const CarWorld before = world;

    // A push that would leave the car too fast for dt is refused, like any other that is
    // no number, and then nothing has changed.
    for (Real impulse : {kInf, kNan, 1650.0 * 1.05 * 1650 * 60 / (2 * 0.42)})
    {
        MALLOY_CHECK_FALSE(world.apply_impulse(0, impulse));
    }
    MALLOY_CHECK_TRUE(world_changes::same_state(world, before));
    // 825 N s on 1650 kg, wheels included, and the tallies stay.
    MALLOY_CHECK_TRUE(world.apply_impulse(3, 825.0));
    MALLOY_CHECK_TRUE(world.cars()[3].velocity == before.cars()[3].velocity + 0.5);
    MALLOY_CHECK_TRUE(same_bits(world.tallies(), before.tallies()));

    // A tally stays with its car when an earlier one goes, and through replace(). A new
    // car starts from nothing.
    world = before;
    const std::vector<CarTally> tallies = world.tallies();
    MALLOY_CHECK_TRUE(tallies[0].distance > 0 && tallies[1].brake_heat > 0);
    MALLOY_CHECK_TRUE(world.remove(1) == StepStatus::Ok);
    MALLOY_CHECK_TRUE(same_bits(world.tallies(), std::vector{tallies[0], tallies[2], tallies[3]}));
    MALLOY_CHECK_TRUE(world.replace(0, extra) == StepStatus::Ok);
    MALLOY_CHECK_TRUE(same_bits(world.tallies()[0], tallies[0]));
    MALLOY_CHECK_TRUE(world.add(world.cars()[1]) == StepStatus::Ok);
    MALLOY_CHECK_TRUE(same_bits(world.tallies()[3], CarTally{}));

    // A wrong road is the settings' fault, a wrong car the state's, and dt comes first.
    CarWorld bad{{0.0}, hills(), traffic()};
    MALLOY_CHECK_TRUE(bad.set_road_settings(hills()) == StepStatus::InvalidSettings);
    MALLOY_CHECK_TRUE(bad.step().status == StepStatus::InvalidSettings);
    std::vector<Car> wrong = traffic();
    wrong[2].mass = -1;
    CarWorld with_wrong = make(wrong);
    RoadSettings flat;
    MALLOY_CHECK_TRUE(with_wrong.step().status == StepStatus::InvalidState);
    MALLOY_CHECK_TRUE(with_wrong.set_road_settings(flat) == StepStatus::InvalidState);
    MALLOY_CHECK_EQ(with_wrong.road_settings().stretches.size(), std::size_t{4});
    // And a world that began with a wrong road can be given a right one.
    CarWorld lost{{0.1}, RoadSettings{9.8, {{-1, 0.0}}}, {sedan()}};
    MALLOY_CHECK_TRUE(lost.validate() == StepStatus::InvalidSettings);
    MALLOY_CHECK_TRUE(lost.set_road_settings(flat) == StepStatus::Ok && lost.step().ok());

    // The same run twice, to the last bit.
    MALLOY_CHECK_TRUE(world_changes::same_future(make(traffic()), make(traffic()), 3000));
    // And each car runs as it would alone.
    CarWorld all = make(traffic());
    CarWorld one = make({traffic()[2]});
    for (int i = 0; i < 1000; ++i)
    {
        MALLOY_CHECK_TRUE(all.step().ok() && one.step().ok());
    }
    MALLOY_CHECK_TRUE(same_bits(all.cars()[2], one.cars()[0]));
    return 0;
}

// Both a car and the world it is in must refuse it.
bool refuses(const Car& car)
{
    CarWorld world{{1.0 / 60}, {}, {sedan()}};
    const CarWorld before = world;
    CarWorld started{{1.0 / 60}, {}, {sedan(), car}};
    const bool same = started.step().status == StepStatus::InvalidState &&
                      same_bits(started.cars()[1], car) && started.tick_count() == 0;
    return !car.is_valid() && world.add(car) == StepStatus::InvalidState &&
           world.replace(0, car) == StepStatus::InvalidState &&
           same_bits(world.cars(), before.cars()) && same_bits(world.tallies(), before.tallies()) &&
           started.validate() == StepStatus::InvalidState && same;
}

int malformed_cars()
{
    MALLOY_CHECK_TRUE(sedan().is_valid());
    MALLOY_CHECK_TRUE(Car{}.is_valid() && Stretch{}.is_valid() && RoadSettings{}.is_valid());

    const std::vector<Real Car::*> fields{
        &Car::position,    &Car::velocity,    &Car::mass,  &Car::turning_mass, &Car::drag_constant,
        &Car::drag_linear, &Car::drag_square, &Car::drive_force, &Car::power,  &Car::speed_limit,
        &Car::grip,        &Car::throttle,    &Car::brake};
    MALLOY_CHECK_EQ(fields.size() * sizeof(Real), sizeof(Car)); // none is left out
    for (Real Car::*field : fields)
    {
        Car car = sedan();
        for (Real value : {kNan, -kInf, kInf})
        {
            car.*field = value;
            MALLOY_CHECK_TRUE(refuses(car));
        }
        // Below 0: only where it is, and how it moves, and B within its bound.
        car.*field = -1e-3;
        const bool free =
            field == &Car::position || field == &Car::velocity || field == &Car::drag_linear;
        MALLOY_CHECK_TRUE(free ? car.is_valid() : refuses(car));
    }
    Car car = sedan();
    for (Real Car::*pedal : {&Car::throttle, &Car::brake})
    {
        car.*pedal = 1.0;
        MALLOY_CHECK_TRUE(car.is_valid());
        car.*pedal = 1.0 + kEps;
        MALLOY_CHECK_TRUE(refuses(car));
        car.*pedal = 0.0;
    }
    car.mass = 0;
    MALLOY_CHECK_TRUE(refuses(car));
    // Squares that are not finite (docs/04), and a kinetic energy and a drag that are not.
    for (Real Car::*field : {&Car::position, &Car::velocity})
    {
        car = sedan();
        car.*field = 1.35e154;
        MALLOY_CHECK_TRUE(refuses(car));
    }
    car = sedan();
    car.drag_linear = car.drag_square = 0;
    car.velocity = 1e153;
    car.mass = 1e10;
    MALLOY_CHECK_TRUE(refuses(car));
    car = sedan();
    car.mass = 1e-20;
    car.turning_mass = 0;
    car.velocity = 1e150;
    car.drag_square = 1e10;
    MALLOY_CHECK_TRUE(refuses(car));

    // B may be below 0, but not so far that the road load would push.
    car = sedan();
    car.drag_constant = 100;
    car.drag_square = 0.25;
    car.drag_linear = -10; // -2 sqrt(25), all exact
    MALLOY_CHECK_TRUE(car.is_valid());
    car.drag_linear = -10 * (1 + 2 * kEps);
    MALLOY_CHECK_TRUE(refuses(car));
    car.drag_square = 0;
    car.drag_linear = -1e-300;
    MALLOY_CHECK_TRUE(refuses(car));
    car.drag_linear = 0;
    MALLOY_CHECK_TRUE(car.is_valid());

    // Too fast for dt: refused at dt (|B| + 2 C v) = M, taken just below.
    car = sedan();
    car.mass = 90;
    car.turning_mass = 10;
    car.drag_linear = -20;
    car.drag_constant = 100;
    car.drag_square = 2;
    car.velocity = -95; // 20 + 4 * 95 = 400
    MALLOY_CHECK_TRUE((CarWorld{{0.25}, {}, {car}}).validate() == StepStatus::InvalidState);
    MALLOY_CHECK_TRUE((CarWorld{{0.25 * (1 - kEps)}, {}, {car}}).validate() == StepStatus::Ok);
    MALLOY_CHECK_TRUE(car.is_valid());

    // Huge but valid: a step that overflows is undone, cars and tallies, the good car too.
    car = Car{};
    car.mass = 1e-300;
    car.drive_force = kHuge;
    car.power = kHuge;
    car.grip = kHuge;
    car.throttle = 1;
    MALLOY_CHECK_TRUE(car.is_valid());
    Car good = sedan();
    good.velocity = 20;
    Car later = car;
    later.throttle = 0;
    CarWorld world{{0.1}, {}, {good, later}};
    MALLOY_CHECK_TRUE(world.step().ok());
    MALLOY_CHECK_TRUE(world.replace(1, car) == StepStatus::Ok);
    const CarWorld before = world;
    MALLOY_CHECK_TRUE(world.step().status == StepStatus::InvalidState);
    MALLOY_CHECK_TRUE(same_bits(world.cars(), before.cars()) &&
                      same_bits(world.tallies(), before.tallies()) && world.tick_count() == 1);
    // A car whose drive is faster than dt can follow fails its step, not the add().
    car = sedan();
    car.velocity = 0.9 * 1650 / (2 * 0.42 * 1e-4);
    car.power = 1e30;
    car.drive_force = 1e15;
    car.grip = 1e12;
    car.throttle = 1;
    CarWorld fast{{1e-4}, {}, {}};
    MALLOY_CHECK_TRUE(fast.add(car) == StepStatus::Ok);
    MALLOY_CHECK_TRUE(fast.step().status == StepStatus::InvalidState);
    MALLOY_CHECK_TRUE(same_bits(fast.cars()[0], car));
    return 0;
}

int malformed_roads()
{
    for (Real dt : {0.0, -1.0, kInf, kNan})
    {
        CarWorld world{{dt}, hills(), {sedan()}};
        MALLOY_CHECK_TRUE(world.validate() == StepStatus::InvalidSettings);
        MALLOY_CHECK_TRUE(world.step().status == StepStatus::InvalidSettings);
        MALLOY_CHECK_EQ(world.elapsed_time(), 0.0);
    }
    const auto refused = [](const RoadSettings& road)
    {
        CarWorld world{{0.1}, road, {sedan()}};
        CarWorld other{{0.1}, hills(), {sedan()}};
        return !road.is_valid() && world.step().status == StepStatus::InvalidSettings &&
               other.set_road_settings(road) == StepStatus::InvalidSettings &&
               other.road_settings().stretches.size() == 4 && other.road().height(100) > 4;
    };
    for (Real length : {0.0, -1.0, kInf, kNan})
    {
        MALLOY_CHECK_TRUE(refused({9.8, {{10, 0.0}, {length, 0.0}}}));
    }
    for (Real grade : {kInf, -kInf, kNan})
    {
        MALLOY_CHECK_TRUE(refused({9.8, {{10, grade}}}));
    }
    for (Real gravity : {-1e-300, kInf, kNan})
    {
        MALLOY_CHECK_TRUE(refused({gravity, {{10, 0.0}}}));
    }
    MALLOY_CHECK_TRUE(refused({9.8, {{kHuge, 0.0}, {kHuge, 0.0}}}));
    MALLOY_CHECK_TRUE(refused({9.8, {{1e6, 0.0}, {1e-12, 0.5}}})); // lost in the rounding of 1e6
    MALLOY_CHECK_FALSE(refused({9.8, {{1e6, 0.0}, {1e-6, 0.5}}}));

    // No gravity, no stretches, and a wall: a grade that is finite is a slope.
    RoadSettings space{0.0, {{10, 0.5}}};
    Car coin = sedan();
    coin.velocity = 3;
    coin.drag_constant = coin.drag_linear = coin.drag_square = 0;
    CarWorld world{{0.5}, space, {coin}};
    for (int i = 0; i < 20; ++i)
    {
        MALLOY_CHECK_TRUE(world.step().ok());
    }
    MALLOY_CHECK_TRUE(world.cars()[0].velocity == 3.0);
    MALLOY_CHECK_NEAR(world.cars()[0].position, 30.0, 40 * kEps * 30);
    RoadSettings wall{kStandardGravity, {{10, 1e150}}};
    MALLOY_CHECK_TRUE(wall.is_valid());
    MALLOY_CHECK_FALSE((Stretch{10, kHuge}).is_valid());
    CarWorld climbs{{0.01}, wall, {coin}};
    MALLOY_CHECK_TRUE(climbs.step().ok());
    // Straight up: 1600 of the 1650 kg are pulled down.
    MALLOY_CHECK_NEAR(climbs.cars()[0].velocity, 3 - 0.01 * kStandardGravity * 1600 / 1650,
                      4 * kEps * 3);

    // A long road: 100000 stretches, against a plain walk along it.
    RoadSettings longer;
    for (int k = 0; k < 100000; ++k)
    {
        longer.stretches.push_back({1.0 + (k % 7) * 0.25, 0.01 * ((k * 37) % 21 - 10)});
    }
    const RoadProfile road{longer.stretches};
    Real start = 0, height = 0, run = 0;
    for (std::size_t k = 0; k < longer.stretches.size(); ++k)
    {
        const Stretch& piece = longer.stretches[k];
        const Real angle = std::atan(piece.grade);
        if (k % 997 == 0)
        {
            // One sum for each stretch. The lengths are exact here.
            const Real tolerance = static_cast<Real>(k + 2) * kEps * (run + 2);
            MALLOY_CHECK_TRUE(road.grade(start) == piece.grade);
            MALLOY_CHECK_TRUE(road.grade(start + piece.length / 2) == piece.grade);
            MALLOY_CHECK_NEAR(road.height(start + 0.5), height + 0.5 * std::sin(angle), tolerance);
            MALLOY_CHECK_NEAR(road.run(start + 0.5), run + 0.5 * std::cos(angle), tolerance);
        }
        start += piece.length;
        height += piece.length * std::sin(angle);
        run += piece.length * std::cos(angle);
    }
    MALLOY_CHECK_NEAR(road.height(start + 1000), height, 1e5 * kEps * run);
    CarWorld far{{1.0 / 60}, longer, {sedan()}};
    Car driven = sedan();
    driven.position = start - 1;
    driven.velocity = 30;
    MALLOY_CHECK_TRUE(far.replace(0, driven) == StepStatus::Ok);
    MALLOY_CHECK_TRUE(far.step().ok() && far.step().ok());
    return 0;
}

int roads()
{
    const RoadProfile level;
    MALLOY_CHECK_TRUE(level.height(-5) == 0 && level.height(5) == 0 && level.grade(3) == 0);
    MALLOY_CHECK_TRUE(level.run(-5) == -5 && level.run(5) == 5);

    // 3-4-5 triangles: a climb of 3 in 4, then a fall of 4 in 3.
    const RoadProfile road{{{10, 0.75}, {5, -4.0 / 3.0}}};
    const Real tol = 20 * kEps * 10;
    for (const auto& [s, h, x, g] :
         std::vector<std::array<Real, 4>>{{-2, 0, -2, 0},
                                          {0, 0, 0, 0.75},
                                          {5, 3, 4, 0.75},
                                          {10, 6, 8, -4.0 / 3.0},
                                          {12.5, 4, 9.5, -4.0 / 3.0},
                                          {15, 2, 11, 0},
                                          {20, 2, 16, 0}})
    {
        MALLOY_CHECK_NEAR(road.height(s), h, tol);
        MALLOY_CHECK_NEAR(road.run(s), x, tol);
        MALLOY_CHECK_NEAR(road.position(x), s, tol * 2.0);
        MALLOY_CHECK_TRUE(road.grade(s) == g);
    }
    MALLOY_CHECK_TRUE(road.grade(std::nextafter(10.0, 0.0)) == 0.75);

    // At rest on a join. A car on a crest rolls forwards, one in a dip or at the foot of
    // a hill stays, without any friction to hold it.
    Car car;
    car.mass = 1000;
    const auto rolled = [&](Real before, Real after, Real position)
    {
        car.position = position;
        CarWorld world{{0.01}, RoadSettings{9.8, {{10, before}, {10, after}}}, {car}};
        for (int i = 0; i < 10; ++i)
        {
            if (!world.step().ok())
            {
                return kNan;
            }
        }
        return world.cars()[0].position - position;
    };
    MALLOY_CHECK_TRUE(rolled(0.1, -0.1, 10) > 0);
    MALLOY_CHECK_TRUE(rolled(-0.1, 0.1, 10) == 0);
    MALLOY_CHECK_TRUE(rolled(0, 0.1, 10) == 0);
    MALLOY_CHECK_TRUE(rolled(0.1, 0, 10) < 0); // the top of a climb: back down it
    MALLOY_CHECK_TRUE(rolled(0.1, 0.1, 10) < 0);
    // With a little throttle at the top of a hill that ends there, level road ahead: 50 N
    // do not move it against the 100 N of its road load, or against its brake, so the hill
    // behind takes it back.
    for (bool brake : {false, true})
    {
        Car pushed = car;
        pushed.drive_force = pushed.power = 1000;
        pushed.throttle = 0.05;
        (brake ? pushed.brake : pushed.drag_constant) = brake ? 0.01 : 100; // 98 N
        pushed.position = 10;
        CarWorld edge{{0.01}, RoadSettings{9.8, {{10, 0.1}}}, {pushed}};
        MALLOY_CHECK_TRUE(edge.step().ok() && edge.cars()[0].position < 10);
    }
    // It reaches a join with next to no speed left. The force of the shorter piece is a
    // little larger, and would stop it short of where it already is. The books must hold.
    {
        Car slow = sedan();
        const RoadSettings bump{9.8, {{1e-4, 0.1}, {1, -0.1}}};
        const auto after = [&](Real v)
        {
            slow.velocity = v;
            CarWorld world{{1.0 / 60}, bump, {slow}};
            return world.step().ok() ? world : CarWorld{{0.0}, bump, {}};
        };
        Real stays = 0.001, passes = 0.1; // bisected down to neighbours
        for (int i = 0; i < 100; ++i)
        {
            const Real middle = (stays + passes) / 2;
            (after(middle).cars()[0].position < 1e-4 ? stays : passes) = middle;
        }
        // The two forces differ by 2e-6 of them, so the case is this close above it.
        for (Real v : {stays, passes, passes * (1 + 1e-8), passes * (1 + 1e-6)})
        {
            const CarWorld world = after(v);
            const Real books = total_energy(world.cars(), world.road(), 9.8) +
                               world.tallies()[0].road_heat;
            MALLOY_CHECK_NEAR(books, 0.5 * 1650 * v * v, 10 * kEps * 0.5 * 1650 * v * v);
        }
    }
    // Without friction it swings in a dip for ever: 1 cm up each side, for 1000 s.
    car.position = 10 - 0.01 / std::sin(std::atan(0.1));
    CarWorld dip{{0.01}, RoadSettings{9.8, {{10, -0.1}, {10, 0.1}}}, {car}};
    const Real energy = total_energy(dip.cars(), dip.road(), 9.8);
    Real highest = 0;
    for (int i = 0; i < 100000; ++i)
    {
        MALLOY_CHECK_TRUE(dip.step().ok());
        highest = std::max(highest, std::abs(dip.cars()[0].position - 10));
    }
    // 1e5 steps, each rounding a height of 1 m once: 10 kJ
    MALLOY_CHECK_NEAR(total_energy(dip.cars(), dip.road(), 9.8), energy, 1e5 * kEps * 1e4);
    MALLOY_CHECK_TRUE(highest < 0.11 && highest > 0.09 && dip.tallies()[0].distance > 20);
    // A hair from the bottom: far more swings than a step can hold, and it still ends.
    car.position = 10 - 1e-9;
    CarWorld hair{{0.01}, RoadSettings{9.8, {{10, -0.1}, {10, 0.1}}}, {car}};
    for (int i = 0; i < 1000; ++i)
    {
        MALLOY_CHECK_TRUE(hair.step().ok());
        MALLOY_CHECK_NEAR(hair.cars()[0].position, 10.0, 1.1e-9);
    }
    return 0;
}

// The measures against the closed forms of oracle.hpp and against runs.
int measures()
{
    oracle::Auto a;
    a.m = 1500;
    a.mt = 60;
    a.A = 120;
    a.C = 0.4;
    a.mu = 0.8;
    Car car;
    car.mass = a.m;
    car.turning_mass = a.mt;
    car.drag_constant = a.A;
    car.drag_square = a.C;
    car.grip = a.mu;
    // 4AC - B^2 above and below 0, through 0 at B = 13.856..., and B below 0.
    for (Real b : {0.0, 3.0, 13.856406460551018, 13.9, 40.0, -3.0, -13.8})
    {
        a.B = car.drag_linear = b;
        for (Real grade : {0.0, 0.04, -0.005, -0.3})
        {
            const Real angle = std::atan(grade), hill = a.m * oracle::kG * std::sin(angle);
            for (const auto& [v0, v1] :
                 std::vector<std::pair<Real, Real>>{{30, 10}, {25, 0}, {55, 54.9}})
            {
                // Does anything slow it at every speed on the way? Asked at 1001 of them.
                bool gets_there = true;
                for (int k = 0; k <= 1000; ++k)
                {
                    gets_there = gets_there && a.R(v1 + (v0 - v1) * k / 1000) + hill > 0;
                }
                const auto t = coast_time(car, v0, v1, grade);
                const auto x = coast_distance(car, v0, v1, grade);
                MALLOY_CHECK_TRUE(t.has_value() == gets_there && x.has_value() == gets_there);
                if (gets_there)
                {
                    // Integrated, not the complex form: that one is 0/0 at B^2 = 4AC.
                    // Simpson with 20000 pieces, whose error is under 1e-12 here.
                    Real time = 0, way = 0;
                    const int n = 20000;
                    for (int k = 0; k <= n; ++k)
                    {
                        const Real v = v1 + (v0 - v1) * k / n;
                        const Real weight =
                            (k == 0 || k == n ? 1 : (k % 2 == 1 ? 4 : 2)) / (a.R(v) + hill);
                        time += weight;
                        way += weight * v;
                    }
                    const Real step = a.M() * (v0 - v1) / n / 3;
                    MALLOY_CHECK_NEAR(*t, time * step, 1e-9 * time * step);
                    MALLOY_CHECK_NEAR(*x, way * step, 1e-9 * way * step);
                }
            }
            // A full stop, and with half the brake. Down a 30 % hill that holds too: 0.4
            // of the weight against 0.29.
            for (Real brake : {1.0, 0.5})
            {
                const auto stop = stopping_distance(car, 30, grade, kStandardGravity, brake);
                // The brakes give mu M g cos, and turn the wheels' share of the hill back.
                const Real tires =
                    oracle::kG * (a.mu * a.M() * std::cos(angle) + a.mt * std::sin(angle));
                const Real most = a.A + hill + brake * tires;
                MALLOY_CHECK_TRUE(stop.has_value());
                if (std::abs(4 * most * a.C - b * b) > 1e-3)
                {
                    MALLOY_CHECK_NEAR(*stop, oracle::slow(a.M(), most, b, a.C, 30, 0).distance,
                                      1e-9 * *stop);
                }
            }
        }
    }
    // Too little brake for the hill: it never stops. And just enough: it does.
    MALLOY_CHECK_FALSE(stopping_distance(car, 30, -0.3, kStandardGravity, 0.3).has_value());
    MALLOY_CHECK_TRUE(stopping_distance(car, 30, -0.3, kStandardGravity, 0.4).has_value());

    // No C: B alone is an exponential, and A alone an even slowing.
    car.drag_square = 0;
    car.drag_linear = 5;
    const Real k = 1560.0 / 5;
    MALLOY_CHECK_NEAR(*coast_time(car, 20, 5), k * std::log((120 + 100.0) / (120 + 25.0)), 1e-10);
    MALLOY_CHECK_NEAR(*coast_distance(car, 20, 5), k * (15 - 120 * std::log(220.0 / 145.0) / 5),
                      1e-8);
    car.drag_linear = 0;
    MALLOY_CHECK_NEAR(*coast_time(car, 20, 5), 1560 * 15.0 / 120, 1e-11);
    MALLOY_CHECK_NEAR(*coast_distance(car, 20, 5), 1560 * 375.0 / 240, 1e-10);
    car.grip = 1;
    car.drag_constant = 0;
    MALLOY_CHECK_NEAR(*stopping_distance(car, 20), 200 / kStandardGravity, 1e-12);
    // A drag that hardly matters, at every size down to none: to first order it takes
    // the share (2/3) b v / F or (1/2) c v^2 / F off v^2 / 2a. The next order is a share
    // squared, and a share is at most 2e-6 here.
    for (Real small = 1e-4; small > 1e-30; small /= 10)
    {
        const Real force = 1560 * kStandardGravity, plain = 200 / kStandardGravity;
        car.drag_square = small;
        MALLOY_CHECK_NEAR(*stopping_distance(car, 20), plain * (1 - small * 400 / (2 * force)),
                          1e-9);
        car.drag_square = 0;
        car.drag_linear = small;
        MALLOY_CHECK_NEAR(*stopping_distance(car, 20), plain * (1 - 2 * small * 20 / (3 * force)),
                          1e-9);
        car.drag_linear = 0;
    }
    // And a small C beside a large B.
    car.drag_constant = 120;
    car.grip = 0;
    car.drag_linear = 40;
    const Real alone = *stopping_distance(car, 20);
    MALLOY_CHECK_NEAR(alone, 1560 * (20 - 3 * std::log(920.0 / 120)) / 40, 1e-9);
    car.drag_square = 1e-15;
    MALLOY_CHECK_NEAR(*stopping_distance(car, 20), alone, 1e-9);
    car.grip = 1;
    car.drag_constant = car.drag_linear = car.drag_square = 0;
    // Nothing slows it at all, or only until it is nearly at rest: never there.
    MALLOY_CHECK_FALSE(coast_time(car, 20, 5).has_value());
    car.drag_square = 0.4;
    MALLOY_CHECK_TRUE(coast_time(car, 20, 5).has_value());
    MALLOY_CHECK_FALSE(coast_time(car, 20, 0).has_value());
    MALLOY_CHECK_FALSE(coast_distance(car, 20, 0).has_value());
    // A B below 0 makes the force least between the two speeds. Here it is above 0 at both
    // ends and below 0 at 17 m/s, where the car keeps rolling.
    Car dips;
    dips.mass = 1500;
    dips.drag_constant = 120;
    dips.drag_linear = -13.8;
    dips.drag_square = 0.4;
    MALLOY_CHECK_TRUE(dips.is_valid());
    for (const Real grade : {-0.00005, -0.0001})
    {
        const auto at = [&](Real u)
        {
            return 120 - 13.8 * u + 0.4 * u * u +
                   1500 * oracle::kG * std::sin(std::atan(grade));
        };
        MALLOY_CHECK_TRUE(at(40) > 0 && at(34.5) > 0 && at(5) > 0);
        MALLOY_CHECK_TRUE((at(17.25) > 0) == (grade > -0.00007));
        MALLOY_CHECK_EQ(coast_time(dips, 40, 5, grade).has_value(), at(17.25) > 0);
        MALLOY_CHECK_EQ(coast_distance(dips, 40, 5, grade).has_value(), at(17.25) > 0);
    }
    // A slope that just balances the constant part: what rounding leaves of the two is no
    // force, and the car rolls on.
    Car even;
    even.mass = 1000;
    for (int i = 1; i <= 200; ++i)
    {
        const Real grade = -0.0005 * i;
        even.drag_constant = 1000 * kStandardGravity * -slope_of(grade).sine;
        for (const Real square : {0.0, 0.4})
        {
            even.drag_square = square;
            MALLOY_CHECK_FALSE(coast_time(even, 30, 0, grade).has_value());
            MALLOY_CHECK_FALSE(coast_distance(even, 30, 0, grade).has_value());
        }
    }
    // At the lowest B there is the force is nothing at one speed, give or take rounding, so
    // the car takes for ever to get past it. The answer must not.
    dips.drag_constant = 100;
    dips.drag_square = 0.25;
    for (const Real share : {0.0, 1e-15, 1e-14})
    {
        dips.drag_linear = -10 * (1 - share);
        MALLOY_CHECK_TRUE(dips.is_valid());
        MALLOY_CHECK_FALSE(coast_time(dips, 30, 10).has_value());
        MALLOY_CHECK_FALSE(coast_distance(dips, 30, 10).has_value());
    }
    // Questions that make no sense.
    for (const auto& [v0, v1] :
         std::vector<std::pair<Real, Real>>{{5, 10}, {5, -1}, {kNan, 1}, {5, kNan}, {kInf, 1}})
    {
        MALLOY_CHECK_FALSE(coast_time(car, v0, v1).has_value());
        MALLOY_CHECK_FALSE(coast_distance(car, v0, v1).has_value());
    }

    // Top speed: by force, by power, by grip, by the limit, down a hill, and none.
    car = sedan();
    const auto load = [&](Real v, Real grade)
    { return 130 + 2 * v + 0.42 * v * v + 1600 * oracle::kG * std::sin(std::atan(grade)); };
    for (Real grade : {0.0, 0.1, -0.1})
    {
        const Real v = oracle::root([&](double u) { return u * load(u, grade) - 90e3; }, 18, 200);
        MALLOY_CHECK_NEAR(*top_speed(car, grade), v, 1e-12 * v);
    }
    MALLOY_CHECK_NEAR(*top_speed(car, 0, kStandardGravity, 0.5),
                      oracle::root([&](double u) { return u * load(u, 0) - 45e3; }, 1, 200), 1e-10);
    car.power = 1e9;
    MALLOY_CHECK_NEAR(*top_speed(car),
                      oracle::root([&](double u) { return load(u, 0) - 5000; }, 1, 200), 1e-10);
    car.grip = 0.05;
    const Real tires = 0.05 * 1650 * oracle::kG;
    MALLOY_CHECK_NEAR(*top_speed(car),
                      oracle::root([&](double u) { return load(u, 0) - tires; }, 1, 200), 1e-10);
    car = sedan();
    car.speed_limit = 30;
    MALLOY_CHECK_TRUE(*top_speed(car) == 30);
    const Real rolls = oracle::root([&](double u) { return load(u, -0.1); }, 1, 200);
    MALLOY_CHECK_TRUE(rolls > 30);
    MALLOY_CHECK_NEAR(*top_speed(car, -0.1), rolls, 1e-10);                        // past its limit
    MALLOY_CHECK_NEAR(*top_speed(car, -0.1, kStandardGravity, 0.0), rolls, 1e-10); // and rolling
    MALLOY_CHECK_TRUE(*top_speed(car, -0.015) == 30); // the hill alone would not reach it
    // With a B below 0 a car can stand on a slope that carries it on once it is at its
    // limit. The answer is where the hill stops, not the standstill the hill begins with.
    car.mass = 1700;
    car.drag_constant = 290;
    car.drag_linear = -6;
    car.drag_square = 0.6;
    car.speed_limit = 5;
    const auto down = [&](Real u)
    { return 290 - 6 * u + 0.6 * u * u + 1700 * oracle::kG * std::sin(std::atan(-0.0168)); };
    MALLOY_CHECK_TRUE(down(0) > 0 && down(5) < 0);
    MALLOY_CHECK_NEAR(*top_speed(car, -0.0168), oracle::root(down, 5, 50), 1e-10);
    car = sedan();
    car.speed_limit = 30;
    MALLOY_CHECK_FALSE(top_speed(car, 0.5).has_value());
    MALLOY_CHECK_FALSE(top_speed(car, 0, kStandardGravity, 0.0).has_value());
    car = sedan();
    car.drag_constant = car.drag_linear = car.drag_square = 0;
    MALLOY_CHECK_TRUE(*top_speed(car) == kInf);

    // Forces and energies, in numbers that a person can check.
    car = sedan();
    car.velocity = -10;
    car.position = 5;
    const RoadProfile road{{{10, 0.75}}};
    MALLOY_CHECK_NEAR(road_load(car, 10), 130 + 20 + 42.0, 1e-12);
    MALLOY_CHECK_TRUE(drive_limit(car, 0) == 5000 && drive_limit(car, 30) == 3000);
    car.power = 0; // a push without power moves nothing
    MALLOY_CHECK_TRUE(drive_limit(car, 0) == 0 && drive_limit(car, 30) == 0);
    car.power = 90e3;
    // 0.9 * 1650 * 8 = 11880, and the 50 kg of turning parts are 300 N of the slope.
    MALLOY_CHECK_NEAR(grip_limit(car, {0.6, 0.8}, 10, 1), 11580.0, 1e-11);
    MALLOY_CHECK_NEAR(grip_limit(car, {0.6, 0.8}, 10, -1), 12180.0, 1e-11);
    car.grip = 0;
    MALLOY_CHECK_TRUE(grip_limit(car, {0.6, 0.8}, 10, 1) == 0); // never pulls
    car.grip = 0.9;
    MALLOY_CHECK_NEAR(holding_force(car, 10, 0.75, 10), 192 + 9600.0, 1e-11);
    MALLOY_CHECK_NEAR(tire_load(car, {0.6, 0.8}, 10), 12800.0, 1e-11);
    MALLOY_CHECK_NEAR(kinetic_energy(car), 82500.0, 1e-10);
    MALLOY_CHECK_NEAR(potential_energy(car, road, 10), 48000.0, 1e-10);
    MALLOY_CHECK_NEAR(total_energy({car, car}, road, 10), 261000.0, 1e-9);
    return 0;
}

// One step, worked out by hand for numbers that come out even.
int one_step()
{
    // M = 1000, A = 1000 N: 1 m/s^2. From 2 m/s at dt 0.5 it goes 2 -> 1.5.
    Car car;
    car.mass = 800;
    car.turning_mass = 200;
    car.drag_constant = 1000;
    car.velocity = 2;
    CarWorld world{{0.5}, {}, {car}};
    MALLOY_CHECK_TRUE(world.step().ok());
    MALLOY_CHECK_TRUE(world.cars()[0].velocity == 1.5 && world.cars()[0].position == 0.875);
    MALLOY_CHECK_TRUE(world.tallies()[0].road_heat == 875 && world.tallies()[0].distance == 0.875);
    MALLOY_CHECK_TRUE(world.tallies()[0].drive_work == 0 && world.tallies()[0].brake_heat == 0);
    MALLOY_CHECK_TRUE(world.tick_count() == 1 && world.elapsed_time() == 0.5);

    // Drive against drag, and the brake with it: 3000 - 1000 - 0.1 * 10000.
    car.drive_force = 3000;
    car.power = 1e6;
    car.throttle = 1;
    car.brake = 0.1;
    car.grip = 1;
    RoadSettings ten{10, {}};
    CarWorld pedals{{0.5}, ten, {car}};
    MALLOY_CHECK_TRUE(pedals.step().ok());
    MALLOY_CHECK_NEAR(pedals.cars()[0].velocity, 2.5, 4 * kEps);
    MALLOY_CHECK_NEAR(pedals.tallies()[0].drive_work, 3000 * 1.125, 1e-12);
    MALLOY_CHECK_NEAR(pedals.tallies()[0].brake_heat, 1000 * 1.125, 1e-12);

    // It stops a quarter of a second into the step, and stays.
    car.throttle = car.brake = 0;
    car.velocity = 0.25;
    CarWorld stops{{0.5}, {}, {car}};
    MALLOY_CHECK_TRUE(stops.step().ok());
    MALLOY_CHECK_TRUE(stops.cars()[0].velocity == 0 && stops.cars()[0].position == 0.03125);
    MALLOY_CHECK_TRUE(stops.step().ok() && stops.cars()[0].position == 0.03125);

    // Up a hill without friction it stops and rolls back in the same step: as if thrown.
    car = Car{};
    car.mass = 3;
    car.turning_mass = 1;
    car.velocity = 1;
    RoadSettings slope{10, {{1000, 0.75}}}; // 10 * 0.6 * 3/4 = 4.5 m/s^2
    car.position = 500;
    CarWorld thrown{{0.4}, slope, {car}};
    MALLOY_CHECK_TRUE(thrown.step().ok());
    MALLOY_CHECK_NEAR(thrown.cars()[0].velocity, 1 - 4.5 * 0.4, 1e-13);
    MALLOY_CHECK_NEAR(thrown.cars()[0].position, 500 + 0.4 - 2.25 * 0.16, 1e-12);
    // The odometer counts both ways: v^2 / 2a up, and back from rest for what is left.
    MALLOY_CHECK_NEAR(thrown.tallies()[0].distance, 1 / 9.0 + 2.25 * std::pow(0.4 - 1 / 4.5, 2),
                      1e-12);

    // Rolling back against a pressed throttle, the drive loses work.
    car.velocity = -5;
    car.drive_force = 8;
    car.power = 1e3;
    car.throttle = 1;
    car.grip = 10;
    CarWorld back{{0.1}, slope, {car}};
    MALLOY_CHECK_TRUE(back.step().ok());
    MALLOY_CHECK_NEAR(back.cars()[0].velocity, -5 - 0.1 * (4.5 - 2), 1e-13);
    MALLOY_CHECK_NEAR(back.tallies()[0].drive_work, -8 * 0.5125, 1e-12);

    // It starts up a hill when the drive beats the pull on the mass that is pulled, and no
    // drive beats it when the tires do not hold: 6000 N against 6300, and against 3800.
    Car truck;
    truck.mass = 1000;
    truck.turning_mass = 100;
    truck.drive_force = 6300;
    truck.power = 1e6;
    truck.throttle = 1;
    truck.grip = 2;
    truck.position = 500;
    CarWorld starts{{0.1}, slope, {truck}};
    MALLOY_CHECK_TRUE(starts.step().ok());
    MALLOY_CHECK_NEAR(starts.cars()[0].velocity, 0.1 * 300 / 1100, 1e-14);
    truck.drive_force = 9000;
    truck.grip = 0.5;
    CarWorld slides{{0.1}, slope, {truck}};
    MALLOY_CHECK_TRUE(slides.step().ok());
    MALLOY_CHECK_NEAR(slides.cars()[0].velocity, -0.1 * 2200 / 1100, 1e-14);
    // A car that stands before the middle of its step is stopped by the forces at rest, not
    // by the drag of a speed it never has.
    Car slow;
    slow.mass = 1000;
    slow.drag_constant = 100;
    slow.drag_linear = 300;
    slow.grip = 1;
    slow.brake = 1;
    slow.velocity = 0.1;
    CarWorld stands{{0.5}, {}, {slow}};
    MALLOY_CHECK_TRUE(stands.step().ok());
    MALLOY_CHECK_TRUE(stands.cars()[0].velocity == 0);
    MALLOY_CHECK_NEAR(stands.cars()[0].position, 0.1 * 0.1 * 1000 / (2 * (9806.65 + 100)), 1e-16);
    // And it is at its limit at the end of the step that would carry it past.
    truck.grip = 2;
    truck.velocity = 2.9;
    truck.speed_limit = 3;
    CarWorld reaches{{0.5}, slope, {truck}};
    MALLOY_CHECK_TRUE(reaches.step().ok());
    MALLOY_CHECK_NEAR(reaches.cars()[0].velocity, 3.0, 4 * kEps * 3);

    // Rolling back, it comes to rest before it goes forwards to its limit: two cuts in one
    // step. 11 m/s^2 back over 2/11 s, 9 forwards over 1/3 s, then the rest at 3 m/s.
    Car turns;
    turns.mass = 1000;
    turns.drag_constant = 1000;
    turns.drive_force = 1e4;
    turns.power = 1e7;
    turns.throttle = 1;
    turns.grip = 2;
    turns.speed_limit = 3;
    turns.velocity = -2;
    CarWorld turned{{1.0}, {}, {turns}};
    MALLOY_CHECK_TRUE(turned.step().ok());
    MALLOY_CHECK_TRUE(turned.cars()[0].velocity == 3);
    const Real held = 3 * (1 - 2.0 / 11 - 1.0 / 3);
    MALLOY_CHECK_NEAR(turned.cars()[0].position, -4.0 / 22 + 0.5 + held, 1e-14);
    MALLOY_CHECK_NEAR(turned.tallies()[0].drive_work, 1e4 * (-4.0 / 22 + 0.5) + 1e3 * held, 1e-10);
    // From above it slows down to the limit and is held there, not below it.
    turns.velocity = 3.25;
    CarWorld slows{{0.5}, {}, {turns}};
    MALLOY_CHECK_TRUE(slows.step().ok());
    MALLOY_CHECK_TRUE(slows.cars()[0].velocity == 3);
    MALLOY_CHECK_NEAR(slows.cars()[0].position, 3.125 * 0.25 + 3 * 0.25, 1e-14);
    MALLOY_CHECK_NEAR(slows.tallies()[0].drive_work, 1e3 * 3 * 0.25, 1e-10);
    // A join just before the limit: the force of the shorter piece is the larger one, and the
    // drive gives a little less of it, in the books too.
    turns.drag_constant = 0;
    turns.drive_force = 1e5;
    turns.power = 1e5;
    turns.grip = 20;
    turns.speed_limit = 14;
    turns.velocity = 10;
    CarWorld joined{{1.0}, {kStandardGravity, {{7, 0}, {100, 0}}}, {turns}};
    MALLOY_CHECK_TRUE(joined.step().ok());
    MALLOY_CHECK_NEAR(joined.cars()[0].velocity, 14, 4 * kEps * 14);
    MALLOY_CHECK_NEAR(joined.tallies()[0].drive_work, 500.0 * (196 - 100), 1e-9);

    // A limit of 0 is none: 100 N over 4 kg on tires that give it, less the hill.
    car.velocity = 0;
    car.drive_force = 100;
    car.power = 1e9;
    car.speed_limit = 0;
    CarWorld free{{0.1}, slope, {car}};
    MALLOY_CHECK_TRUE(free.step().ok());
    MALLOY_CHECK_NEAR(free.cars()[0].velocity, 0.1 * (100 - 18) / 4, 1e-13);
    // Faster than its limit it only rolls: the drive neither pushes nor brakes.
    car.speed_limit = 3;
    car.velocity = 20;
    CarWorld over{{0.1}, slope, {car}};
    MALLOY_CHECK_TRUE(over.step().ok());
    MALLOY_CHECK_NEAR(over.cars()[0].velocity, 20 - 0.45, 1e-13);
    MALLOY_CHECK_TRUE(over.tallies()[0].drive_work == 0);

    // A push without power is none: on a hill the car rolls back as one with its foot off.
    car = Car{};
    car.mass = 1000;
    car.drive_force = 1e5;
    car.grip = 100;
    car.position = 500;
    Car pressed = car;
    pressed.throttle = 1;
    CarWorld weak{{0.1}, slope, {car, pressed}};
    for (int i = 0; i < 10; ++i)
    {
        MALLOY_CHECK_TRUE(weak.step().ok());
    }
    MALLOY_CHECK_TRUE(weak.cars()[0].velocity < -1);
    MALLOY_CHECK_TRUE(weak.cars()[1].velocity == weak.cars()[0].velocity);
    MALLOY_CHECK_TRUE(weak.tallies()[1].drive_work == 0);
    return 0;
}

// The brakes hold a car on a slope up to a grade of exactly its grip, however heavy its
// wheels are, and a stop at the limit slows it by g (grip cos + sin).
int grip_on_a_slope()
{
    for (Real turning : {0.0, 40.0, 300.0})
    {
        for (Real side : {-1.0, 1.0})
        {
            for (Real near : {-1e-6, 1e-6})
            {
                Car car;
                car.mass = 1000;
                car.turning_mass = turning;
                car.grip = 0.8;
                car.brake = 1;
                car.position = 500;
                CarWorld world{{0.01}, {10, {{1000, side * 0.8 * (1 + near)}}}, {car}};
                for (int i = 0; i < 100; ++i)
                {
                    MALLOY_CHECK_TRUE(world.step().ok());
                }
                const Real moved = world.cars()[0].position - 500;
                MALLOY_CHECK_TRUE(near < 0 ? moved == 0 : moved * side < 0);
            }
            Car car;
            car.mass = 1000;
            car.turning_mass = turning;
            car.grip = 0.5;
            car.brake = 1;
            car.position = 500;
            car.velocity = 10;
            CarWorld world{{0.1}, {10, {{1000, side * 0.75}}}, {car}}; // sine 0.6, cosine 0.8
            MALLOY_CHECK_TRUE(world.step().ok());
            MALLOY_CHECK_NEAR(world.cars()[0].velocity, 10 - 0.1 * 10 * (0.4 + side * 0.6), 1e-13);
        }
    }
    return 0;
}

// The forces on a car now: by hand, and against what the next step does.
int forces_now()
{
    const RoadSettings slope{10, {{1000, 0.75}, {1000, -0.75}}};
    const auto now = [&](const Car& car) { return *CarWorld{{1e-6}, slope, {car}}.forces(0); };

    Car car = sedan(); // 1600 + 50 kg, 130 + 2 v + 0.42 v^2, 5000 N, 90 kW, grip 0.9
    car.position = 500;
    car.velocity = 30;
    car.throttle = 0.5;
    car.brake = 0.1;
    CarForces f = now(car);
    MALLOY_CHECK_NEAR(f.drive, 1500.0, 1e-9);
    MALLOY_CHECK_NEAR(f.hill, -9600.0, 1e-9);
    MALLOY_CHECK_NEAR(f.road(), -568.0, 1e-9);
    MALLOY_CHECK_TRUE(f.drag_constant == -130 && f.drag_linear == -60);
    MALLOY_CHECK_NEAR(f.drag_square, -378.0, 1e-9);
    MALLOY_CHECK_NEAR(f.brake, -1218.0, 1e-9);
    MALLOY_CHECK_NEAR(f.net(), -9886.0, 1e-9);
    car.velocity = -30; // rolling back: drag and brake turn round, and grip has less to give
    f = now(car);
    MALLOY_CHECK_TRUE(f.drive == 1500 && f.road() > 0);
    MALLOY_CHECK_NEAR(f.road(), 568.0, 1e-9);
    MALLOY_CHECK_NEAR(f.brake, 1158.0, 1e-9);

    // At its limit on the level the drive is the road load, and the sum is nothing.
    car = sedan();
    car.position = -50;
    car.velocity = car.speed_limit = 20;
    car.throttle = 1;
    f = now(car);
    MALLOY_CHECK_NEAR(f.drive, 338.0, 1e-9);
    MALLOY_CHECK_TRUE(f.hill == 0 && std::abs(f.net()) < 1e-9);

    // At rest: held by the road load alone, by the brake too, and not held.
    car = Car{};
    car.mass = 100; // 600 N down the slope
    car.drag_constant = 700;
    car.grip = 2;
    car.position = 500;
    f = now(car);
    MALLOY_CHECK_TRUE(f.net() == 0 && f.brake == 0);
    MALLOY_CHECK_NEAR(f.road(), 600.0, 1e-12);
    car.drag_constant = 100;
    car.brake = 0.5;
    f = now(car);
    MALLOY_CHECK_TRUE(f.road() == 100 && f.net() == 0);
    MALLOY_CHECK_NEAR(f.brake, 500.0, 1e-12);
    car.brake = 0;
    f = now(car);
    MALLOY_CHECK_NEAR(f.net(), -500.0, 1e-12); // it starts to roll, and the road resists
    car.position = 1000; // the crest: it leaves forwards, as the step does
    f = now(car);
    MALLOY_CHECK_NEAR(f.net(), 500.0, 1e-12);
    car.position = 0; // the foot of the hill: level behind, so it stays
    f = now(car);
    MALLOY_CHECK_TRUE(f.net() == 0 && f.hill == 0);
    car.drive_force = car.power = 250; // and with a little throttle the slope holds the rest
    car.throttle = 1;
    f = now(car);
    MALLOY_CHECK_TRUE(f.net() == 0 && f.drive == 250 && f.hill == -250 && f.road() == 0);
    car.throttle = 0;

    // Whatever the car does, the sum is M times what a very short step changes.
    for (Real position : {-10.0, 0.0, 300.0, 1000.0, 1500.0, 2000.0, 2500.0})
    {
        for (Real velocity : {-15.0, 0.0, 12.0})
        {
            for (Real throttle : {0.0, 0.2, 1.0})
            {
                for (Real brake : {0.0, 0.3})
                {
                    Car any = sedan();
                    any.position = position;
                    any.velocity = velocity;
                    any.throttle = throttle;
                    any.brake = brake;
                    any.power = 9e9; // no fast change of the force at a crawl
                    CarWorld world{{1e-6}, slope, {any}};
                    const Real force = world.forces(0)->net();
                    MALLOY_CHECK_TRUE(world.step().ok());
                    // First order in dt: 1e-6 s times a rate below 1 per second and 2e4 N,
                    // and a rounding of eps 15 m/s over 1e-6 s times 1650 kg.
                    MALLOY_CHECK_NEAR(1650 * (world.cars()[0].velocity - velocity) / 1e-6, force,
                                      0.03);
                }
            }
        }
    }
    CarWorld world{{0.1}, slope, {car}};
    MALLOY_CHECK_FALSE(world.forces(1).has_value());
    MALLOY_CHECK_FALSE((CarWorld{{0.0}, slope, {car}}).forces(0).has_value());
    MALLOY_CHECK_FALSE((CarWorld{{0.1}, {-1, {}}, {car}}).forces(0).has_value());
    // Only the car itself has to be valid, or asking for all of them would take the
    // square of their number.
    Car broken = car;
    broken.mass = 0;
    const CarWorld beside{{0.1}, slope, {broken, car}};
    MALLOY_CHECK_TRUE(!beside.forces(0).has_value() && beside.forces(1).has_value());
    return 0;
}
} // namespace

int car_accuracy_tests(); // in car_accuracy_tests.cpp
int real_cars_tests();    // in real_cars_tests.cpp

int main()
{
    if (one_step() != 0 || forces_now() != 0 || grip_on_a_slope() != 0 || roads() != 0 ||
        measures() != 0 || changes() != 0 || malformed_cars() != 0 || malformed_roads() != 0 ||
        car_accuracy_tests() != 0 || real_cars_tests() != 0)
    {
        return 1;
    }
    std::cout << "malloy_cars_tests passed\n";
    return 0;
}
