// A car on a road against laws that the library did not work out itself (oracle.hpp).
//
// How the tolerances are made. Nothing here is fitted to a run.
//
// SMOOTH ERROR. Explicit midpoint for v' = a(v) misses by
//     dt^3 (a'' a^2 / 24 + a'^2 a / 6)
// in one step. While a' <= 0 an old error never grows, so after a time t the speed is
// off by at most t dt^2 K, with K the largest of |a'' a^2|/24 + |a'^2 a|/6. The mean of
// the two speeds misses the distance of one step by dt^3 |a' a| / 12, and the speed
// error adds t times itself: t dt^2 |a' a| / 12 + t (t dt^2 K). See bound().
//
// ROUNDING. N steps each round a sum of size x once or twice: N eps x.

#include <malloy/cars/cars.hpp>

#include "oracle.hpp"

#include <test_check.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <utility>
#include <vector>

using namespace malloy::cars;
using oracle::Auto;
using oracle::from_epa;
using oracle::kG;
using oracle::kMph;
using Roads = std::vector<std::pair<double, double>>;

namespace
{
constexpr double kEps = std::numeric_limits<double>::epsilon();
constexpr std::array<double, 3> kSteps{1.0 / 60.0, 1.0 / 240.0, 1.0 / 1000.0};

// From EPA's lists: the 2005 Ford Mustang 4.0, the 2007 Ford Focus and Explorer, and the
// 2008 Jeep Compass, whose printed B is below 0.
const Auto kMustang = from_epa(3750, 0.015, 26.630, 0.32100, 0.018940);
const Auto kFocus = from_epa(3000, 0.03, 27.660, 0.28920, 0.01723);
const Auto kExplorer = from_epa(5000, 0.03, 31.450, 0.90330, 0.02631);
const Auto kCompass = from_epa(3625, 0.015, 59.800, -0.58180, 0.036020);
// MADE UP: B at 95 % of the lowest that is valid, where 4AC - B^2 nearly vanishes.
const Auto kMadeUp = from_epa(3000, 0.03, 30.0, -0.95 * 2 * std::sqrt(30.0 * 0.03), 0.03);

const std::array<Auto, 5> kCars{kMustang, kFocus, kExplorer, kCompass, kMadeUp};

Car to_car(const Auto& a, double s, double v)
{
    Car car;
    car.position = s;
    car.velocity = v;
    car.mass = a.m;
    car.turning_mass = a.mt;
    car.drag_constant = a.A;
    car.drag_linear = a.B;
    car.drag_square = a.C;
    car.drive_force = a.Fmax;
    car.power = a.P;
    car.speed_limit = std::isinf(a.vL) ? 0 : a.vL;
    car.grip = a.mu;
    car.throttle = a.pd;
    car.brake = a.pb;
    return car;
}

CarWorld make_world(double dt, const Roads& road, const std::vector<Car>& cars)
{
    RoadSettings settings;
    settings.gravity = kG;
    for (const auto& [length, grade] : road)
    {
        settings.stretches.push_back({length, grade});
    }
    return CarWorld{{dt}, settings, cars};
}

// Runs for a time. False when a step is refused.
bool run(CarWorld& world, double seconds)
{
    const double dt = world.simulation_settings().dt;
    for (long n = std::lround(seconds / dt); n > 0; --n)
    {
        if (!world.step().ok())
        {
            return false;
        }
    }
    return true;
}

// The order of an error that shrinks from the first of kSteps to the second, a quarter.
double order(double coarse, double fine)
{
    return std::log2(std::abs(coarse / fine)) / 2;
}

struct Bound
{
    double speed{0}, distance{0};
};
// From the largest |a|, |a'| and |a''| on the way. `grow` is the largest a' above 0.
Bound bound(double a, double a1, double a2, double t, double dt, double grow = 0)
{
    const double k = (a2 * a * a / 24 + a1 * a1 * a / 6) * std::exp(grow * t);
    const double speed = t * dt * dt * k;
    return {speed, t * dt * dt * a1 * a / 12 + t * speed};
}
// For a car slowed by R(v) + extra from v0 down.
Bound slowing_bound(const Auto& c, double extra, double v0, double t, double dt)
{
    const double most = (std::max(c.R(0), c.R(v0)) + std::abs(extra)) / c.M();
    const double a1 = (std::abs(c.B) + 2 * c.C * v0) / c.M();
    return bound(most, a1, 2 * c.C / c.M(), t, dt, std::max(0.0, -c.B / c.M()));
}

// Rolling free from 60 mph for two minutes, against the closed form.
int coast_down()
{
    const double v0 = 60 * kMph, end = 120;
    for (const Auto& c : kCars)
    {
        const auto to_rest = oracle::slow(c.M(), c.A, c.B, c.C, v0, 0);
        const bool rests = to_rest.time < end;
        const double v = rests ? 0 : oracle::slow_speed(c.M(), c.A, c.B, c.C, v0, end);
        const double x =
            rests ? to_rest.distance : oracle::slow(c.M(), c.A, c.B, c.C, v0, v).distance;
        std::array<double, 3> ev{}, ex{};
        for (std::size_t i = 0; i < 3; ++i)
        {
            const double dt = kSteps[i];
            CarWorld world = make_world(dt, {}, {to_car(c, 0, v0)});
            MALLOY_CHECK_TRUE(run(world, end));
            ev[i] = world.cars()[0].velocity - v;
            ex[i] = world.cars()[0].position - x;
            const Bound b = slowing_bound(c, 0, v0, std::min(end, to_rest.time), dt);
            const double steps = end / dt;
            MALLOY_CHECK_NEAR(ev[i], 0.0, b.speed + steps * kEps * v0);
            // The step that holds the stop adds |a'| a dt^3 / 4 at most, which is under
            // 1/t of the bound times dt: covered by a factor of 1 + 3 dt / t.
            MALLOY_CHECK_NEAR(ex[i], 0.0, b.distance * (1 + 3 * dt) + steps * kEps * x);
            // The same moment: a lag of half a step would show as v dt / 2.
            MALLOY_CHECK_TRUE(std::abs(ex[i]) < 1e-2 * v0 * dt / 2);
        }
        // The next term of the error is dt |a'| as large as the first, under 1e-3.
        MALLOY_CHECK_NEAR(order(ex[0], ex[1]), 2.0, 0.01);
        if (!rests)
        {
            MALLOY_CHECK_NEAR(order(ev[0], ev[1]), 2.0, 0.01);
        }
    }
    return 0;
}

// Full brakes at grip 0.9, from speeds whose stop does not fall on a step.
int stopping()
{
    for (double grade : {0.0, 0.06, -0.06, -0.20})
    {
        const double angle = std::atan(grade);
        for (bool drag : {false, true})
        {
            Auto c = kFocus;
            c.mu = 0.9;
            c.pb = 1;
            if (!drag)
            {
                c.A = c.B = c.C = 0;
            }
            // All that the tires can do slows the car by g (mu cos + sin), wheels and all.
            const double extra = c.M() * kG * (c.mu * std::cos(angle) + std::sin(angle));
            for (double dt : kSteps)
            {
                for (double v0 : {100 / 3.6, 60 * kMph, 22.345, 13.777, 0.0777})
                {
                    // Without drag the car slows evenly: v^2 / 2a, and a step is exact.
                    const auto stop = [&]
                    {
                        return drag ? oracle::slow(c.M(), c.A + extra, c.B, c.C, v0, 0)
                                    : oracle::Trip{v0 * c.M() / extra,
                                                   v0 * v0 * c.M() / (2 * extra)};
                    };
                    oracle::Trip trip = stop();
                    while (std::abs(trip.time / dt - std::round(trip.time / dt)) < 0.01)
                    {
                        v0 *= 1.0001; // it would end on a step
                        trip = stop();
                    }
                    CarWorld world = make_world(dt, {{1e5, grade}}, {to_car(c, 5e4, v0)});
                    MALLOY_CHECK_TRUE(run(world, trip.time + 1));
                    const double off = world.cars()[0].position - 5e4 - trip.distance;
                    const double steps = (trip.time + 1) / dt;
                    const Bound b = slowing_bound(c, extra, v0, trip.time, dt);
                    const double a1 = (std::abs(c.B) + 2 * c.C * v0) / c.M();
                    const double stop_step = a1 * extra / c.M() * dt * dt * dt / 4;
                    const double rounding = steps * kEps * 5e4;
                    MALLOY_CHECK_NEAR(off, 0.0,
                                      (drag ? 1.1 * b.distance + 1.1 * stop_step : 0) + rounding);
                    MALLOY_CHECK_TRUE(world.cars()[0].velocity == 0.0);
                }
            }
        }
    }
    return 0;
}

// Without drag the power goes into the motion: v^2 = v0^2 + 2 P t / M.
int constant_power()
{
    Auto c = kFocus;
    c.A = c.B = c.C = 0;
    c.Fmax = 1e5;
    c.mu = 10; // neither force nor grip is the limit here
    c.P = 80e3;
    c.pd = 1;
    const double v0 = 15, t = 10, k = c.P / c.M();
    const double v = std::sqrt(v0 * v0 + 2 * k * t);
    const double x = (v * v * v - v0 * v0 * v0) / (3 * k);
    std::array<double, 3> ev{}, ex{};
    for (std::size_t i = 0; i < 3; ++i)
    {
        const double dt = kSteps[i];
        CarWorld world = make_world(dt, {}, {to_car(c, 0, v0)});
        MALLOY_CHECK_TRUE(run(world, t));
        ev[i] = world.cars()[0].velocity - v;
        ex[i] = world.cars()[0].position - x;
        // a = k/v, a' = -k/v^2, a'' = 2k/v^3, all largest at v0.
        const Bound b = bound(k / v0, k / (v0 * v0), 2 * k / (v0 * v0 * v0), t, dt);
        MALLOY_CHECK_NEAR(ev[i], 0.0, b.speed);
        MALLOY_CHECK_NEAR(ex[i], 0.0, b.distance);
    }
    // The next term is dt |a'| = dt k / v0^2 = 0.0035 of the first at 1/60: an order off by
    // 0.0035 / ln 4 times a factor of a few.
    MALLOY_CHECK_NEAR(order(ev[0], ev[1]), 2.0, 0.02);
    MALLOY_CHECK_NEAR(order(ex[0], ex[1]), 2.0, 0.02);
    return 0;
}

// How near a run comes to a speed where the force is 0. The distance to it dies away
// as exp(-rate t), until one step changes the speed by less than half of its last digit:
// eps v / (rate dt). Nothing else is left, because a midpoint step from a speed
// of no force goes nowhere.
double settled(double v, double rate, double dt, double t, double v0)
{
    return std::abs(v0 - v) * std::exp(-rate * t) + 2 * kEps * std::abs(v) / (rate * dt);
}

// Where a car settles, and what holds it still.
int steady_speeds()
{
    // The top speed, where P = v R(v) + m g v sin.
    for (double grade : {0.0, 0.03, 0.06})
    {
        Auto c = kFocus;
        c.P = 80e3;
        c.Fmax = 5000;
        c.pd = 1;
        const double hill = c.m * kG * std::sin(std::atan(grade));
        const double v = oracle::root([&](double u) { return u * (c.R(u) + hill) - c.P; }, 1, 200);
        // Once near it, and with d(P/v)/dv counted in.
        const double rate = (c.P / (v * v) + c.B + 2 * c.C * v) / c.M();
        for (double dt : kSteps)
        {
            CarWorld world = make_world(dt, {{1e6, grade}}, {to_car(c, 1, v - 5)});
            const double t = 40 / rate; // exp(-40) is 4e-18
            MALLOY_CHECK_TRUE(run(world, t));
            const double off = world.cars()[0].velocity - v;
            MALLOY_CHECK_NEAR(off, 0.0, settled(v, 0.9 * rate, dt, t, v - 5));
        }
    }

    // Rolling down a 6 % grade, where the hill pulls as hard as the road load holds.
    for (const Auto& c : kCars)
    {
        const double hill = c.m * kG * std::sin(std::atan(0.06));
        const double v = oracle::root([&](double u) { return c.R(u) - hill; }, 5, 300);
        const double rate = (c.B + 2 * c.C * v) / c.M();
        // Down a hill that falls ahead, and back down one that rises ahead: from rest.
        for (double side : {-1.0, 1.0})
        {
            const double dt = kSteps[0], t = 80 / rate;
            CarWorld world = make_world(dt, {{2e6, 0.06 * side}}, {to_car(c, 1e6, 0)});
            MALLOY_CHECK_TRUE(run(world, t));
            const double off = world.cars()[0].velocity + side * v;
            // From rest the rate is less than at the end, never below half of it here.
            MALLOY_CHECK_NEAR(off, 0.0, settled(v, rate / 2, dt, t, 0));
        }
    }

    for (double side : {-1.0, 1.0})
    {
        // The road load alone: A = m g sin at the limit.
        for (double near : {-1e-6, 1e-6})
        {
            const Auto& c = kMustang;
            const double grade = std::tan(std::asin(c.A * (1 + near) / (c.m * kG)));
            CarWorld world = make_world(1.0 / 60, {{2e3, side * grade}}, {to_car(c, 1e3, 0)});
            MALLOY_CHECK_TRUE(run(world, 1));
            const double moved = world.cars()[0].position - 1e3;
            if (near < 0)
            {
                MALLOY_CHECK_TRUE(moved == 0.0 && world.cars()[0].velocity == 0.0);
            }
            else
            {
                // (1/2) a t^2, less B v: that is B t / (3 M) = 6e-4 of it. The position
                // is known to eps 1e3 per step.
                const double a = near * c.A / c.M();
                MALLOY_CHECK_NEAR(moved, -side * a / 2, 1e-3 * a + 60 * kEps * 1e3);
            }
        }
        // The US brake rule for cars, FMVSS 135: parked on a 20 % grade, up or down, for
        // 5 minutes.
        Auto c = kFocus;
        c.mu = 0.9;
        const double angle = std::atan(0.20);
        const double pedal =
            (c.m * kG * std::sin(angle) - c.A) /
            (c.mu * c.M() * kG * std::cos(angle) - c.mt * kG * std::sin(angle));
        for (double near : {-1e-6, 1e-6})
        {
            c.pb = pedal * (1 + near);
            CarWorld world = make_world(1.0 / 60, {{2e3, side * 0.20}}, {to_car(c, 1e3, 0)});
            MALLOY_CHECK_TRUE(run(world, 300));
            const double moved = world.cars()[0].position - 1e3;
            MALLOY_CHECK_TRUE(near > 0 ? moved == 0.0 : moved * side < 0);
        }
    }
    return 0;
}

// Held at 70 mph over level, +3 %, -3 % and level road.
int speed_limit()
{
    Auto c = kFocus;
    c.P = 80e3;
    c.Fmax = 5000;
    c.pd = 1;
    c.vL = 70 * kMph;
    const Roads road{{3000, 0.0}, {700, 0.03}, {700, -0.03}};
    for (double dt : kSteps)
    {
        CarWorld world = make_world(dt, road, {to_car(c, 0, 60 * kMph)});
        double highest = 0;
        for (long n = std::lround(60 / dt); n > 0; --n)
        {
            MALLOY_CHECK_TRUE(world.step().ok());
            highest = std::max(highest, world.cars()[0].velocity);
        }
        // The speed is the sum of two numbers, each rounded once: an eps or two.
        MALLOY_CHECK_TRUE(highest <= c.vL * (1 + 2 * kEps));
        MALLOY_CHECK_NEAR(world.cars()[0].velocity, c.vL, 2 * kEps * c.vL);
        const CarTally before = world.tallies()[0];
        const double s0 = world.cars()[0].position;
        MALLOY_CHECK_TRUE(s0 < 3000);
        const long steps = std::lround(90 / dt);
        for (long n = 0; n < steps; ++n)
        {
            MALLOY_CHECK_TRUE(world.step().ok());
            MALLOY_CHECK_NEAR(world.cars()[0].velocity, c.vL, 2 * kEps * c.vL);
        }
        MALLOY_CHECK_TRUE(world.cars()[0].position > 4400);
        // Up and down again: no height is left, and the speed never changed, so the work
        // of the drive is the road load times the distance.
        const double distance = world.cars()[0].position - s0;
        const double work = world.tallies()[0].drive_work - before.drive_work;
        const double rounding =
            static_cast<double>(steps) * kEps * 4 * world.tallies()[0].drive_work;
        MALLOY_CHECK_NEAR(work, c.R(c.vL) * distance, rounding);
        MALLOY_CHECK_NEAR(world.tallies()[0].distance - before.distance, distance,
                          static_cast<double>(steps) * kEps * 4400 * 2);
    }
    return 0;
}

// A hill that carries a car past its limit, by the closed form: without drag each part of
// the way has one push. The drive brings it to the limit in the middle of a step and then
// lets go. Losing the rest of that step is an error of first order.
int carried_past_the_limit()
{
    for (double first : {3000.0, 1200.0})
    {
        const double m = 1500, M = 1545, limit = 20, from = 10, seconds = 60;
        const double hill = m * kG * std::sin(std::atan(0.06)) / M;
        const double both = first / M + hill;
        const double reached = (limit - from) / both;
        const double rest = seconds - reached;
        for (double dt : kSteps)
        {
            Car car;
            car.mass = m;
            car.turning_mass = M - m;
            car.drive_force = first;
            car.power = 1e9;
            car.speed_limit = limit;
            car.throttle = 1;
            car.velocity = from;
            CarWorld world = make_world(dt, {{1e5, -0.06}}, {car});
            MALLOY_CHECK_TRUE(run(world, seconds));
            const double rounding = seconds / dt * kEps * 8;
            MALLOY_CHECK_NEAR(world.cars()[0].velocity, limit + hill * rest, 60 * rounding);
            MALLOY_CHECK_NEAR(world.cars()[0].position,
                              (limit * limit - from * from) / (2 * both) + limit * rest +
                                  0.5 * hill * rest * rest,
                              2500 * rounding);
            MALLOY_CHECK_NEAR(world.tallies()[0].drive_work,
                              first * (limit * limit - from * from) / (2 * both),
                              1e6 * rounding);
        }
    }
    return 0;
}

// Kinetic energy and height, and the heat less the work of the drive. It never changes.
double books(const CarWorld& world, std::size_t i)
{
    const Car& c = world.cars()[i];
    const CarTally& t = world.tallies()[i];
    // Written here again, height aside.
    return 0.5 * (c.mass + c.turning_mass) * c.velocity * c.velocity +
           c.mass * kG * world.road().height(c.position) + t.road_heat + t.brake_heat -
           t.drive_work;
}

int energy()
{
    // The sum closes whatever dt is, so the finest of kSteps would only take time here.
    //
    // On one slope, any mix of pedals: new ones every half second from a fixed row
    // of random numbers, with stops, holds and rolling back on the way.
    for (double grade : {0.0, 0.08, -0.05})
    {
        for (double dt : {kSteps[0], kSteps[1]})
        {
            Auto c = kFocus;
            c.m = 1650; // with a load, so that the hill stops it now and then
            c.mt = 66;
            c.P = 80e3;
            c.Fmax = 5000;
            c.mu = 0.9;
            c.vL = 25;
            const double s0 = 1e4;
            CarWorld world = make_world(dt, {{1e5, grade}}, {to_car(c, s0, 10)});
            const double start = books(world, 0);
            std::uint64_t seed = 12345;
            double worst = 0, terms = 0;
            int stops = 0, back = 0;
            const long steps = std::lround(600 / dt), change = std::lround(0.5 / dt);
            for (long n = 0; n < steps; ++n)
            {
                if (n % change == 0)
                {
                    seed = seed * 6364136223846793005ULL + 1442695040888963407ULL;
                    const auto part = [&](int shift)
                    { return static_cast<double>((seed >> shift) & 0xFF) / 255.0; };
                    Car car = world.cars()[0];
                    const double mode = part(56);
                    car.throttle = mode < 0.5 ? part(48) : 0;
                    car.brake = mode > 0.35 && mode < 0.75 ? part(40) * part(32) : 0;
                    MALLOY_CHECK_TRUE(world.replace(0, car) ==
                                      malloy::sim_core::StepStatus::Ok);
                }
                const double before = world.cars()[0].velocity;
                MALLOY_CHECK_TRUE(world.step().ok());
                const Car& car = world.cars()[0];
                stops += before != 0 && car.velocity * before <= 0 ? 1 : 0;
                back += car.velocity < 0 ? 1 : 0;
                const CarTally& t = world.tallies()[0];
                // Each step rounds each of these a few times.
                terms = std::max(terms, 0.5 * c.M() * car.velocity * car.velocity +
                                            c.m * kG * std::abs(grade) * car.position +
                                            t.road_heat + t.brake_heat + std::abs(t.drive_work));
                worst = std::max(worst, std::abs(books(world, 0) - start));
            }
            MALLOY_CHECK_TRUE(stops > 5 && (grade <= 0 || back > 10));
            MALLOY_CHECK_TRUE(worst <= static_cast<double>(steps) * kEps * terms);
        }
    }

    // Across joins as well, because a step is cut there.
    const Roads over{{200, 0.0}, {300, 0.06}, {100, 0.02}, {300, -0.06}};
    for (const Auto& c : kCars)
    {
        for (double dt : {kSteps[0], kSteps[1]})
        {
            std::vector<Car> cars;
            for (int k = 0; k < 16; ++k)
            {
                cars.push_back(to_car(c, 0.044 * k, 32));
            }
            CarWorld world = make_world(dt, over, cars);
            std::vector<double> start(16);
            for (std::size_t k = 0; k < 16; ++k)
            {
                start[k] = books(world, k);
            }
            MALLOY_CHECK_TRUE(run(world, 45));
            for (std::size_t k = 0; k < 16; ++k)
            {
                MALLOY_CHECK_TRUE(world.cars()[k].position > 900);
                // No part of the sum is below 0, so none is larger than the whole. Each
                // step rounds the large ones once or twice.
                MALLOY_CHECK_NEAR(books(world, k), start[k], 45 / dt * kEps * 2 * start[k]);
            }
        }
    }
    return 0;
}

// Whole trips with every limit in play, against the small-step driver.
int trips()
{
    // The driver first, against the closed form, so that it is worth comparing with.
    {
        oracle::Driver driver(kMustang, {});
        const auto r = driver.ride(0, 60 * kMph, 100, 1e-2);
        const double v = oracle::slow_speed(kMustang.M(), kMustang.A, kMustang.B, kMustang.C,
                                            60 * kMph, 100);
        // (dt |a'|)^4 is 1e-15 of the speed in each step: rounding is all that is left.
        MALLOY_CHECK_NEAR(r.v, v, 1e4 * kEps * 27);
    }
    struct Scene
    {
        Auto car;
        Roads road;
        double v0, seconds;
    };
    std::vector<Scene> scenes;
    // Full throttle from rest to the speed limit, over a hill.
    Auto a = kFocus;
    a.P = 80e3;
    a.Fmax = 5000;
    a.pd = 1;
    a.vL = 28;
    a.mu = 0.9;
    scenes.push_back({a, {{200, 0.0}, {300, 0.06}, {100, 0.02}, {300, -0.06}}, 0, 50});
    // The same down a hill that carries it past the limit, and up one that slows it to the
    // limit again. The step that passes the limit must not lose what is left of it.
    a.vL = 30 * kMph;
    scenes.push_back({a, {{400, -0.06}, {900, 0.01}}, 5, 60});
    // 30 % throttle from rest, without a limit.
    a.pd = 0.3;
    a.vL = std::numeric_limits<double>::infinity();
    scenes.push_back({a, {{200, 0.0}, {300, 0.06}, {500, -0.04}}, 0, 60});
    // Up a 10 % hill until it stops and rolls back into the dip, and with a little brake.
    a.pd = 0;
    scenes.push_back({a, {{200, -0.03}, {300, 0.10}}, 22, 90});
    a.pb = 0.05;
    scenes.push_back({a, {{200, -0.03}, {300, 0.10}}, 22, 90});
    // A road read from a list of heights: a join every metre, several in a second.
    Roads rough;
    for (int k = 0; k < 1500; ++k)
    {
        rough.emplace_back(1.0, 0.05 * std::sin(0.01 * k) + 0.03 * std::sin(1.7 * k));
    }
    a = kFocus;
    a.mu = 0.9;
    scenes.push_back({a, rough, 30, 40});
    // On ice the grip is the limit. The push and the power are made up.
    a = kCompass;
    a.Fmax = 2500;
    a.P = 30e3;
    a.pd = 1;
    a.mu = 0.15;
    scenes.push_back({a, {{100, 0.0}, {400, 0.08}}, 0, 50});
    for (const Scene& scene : scenes)
    {
        oracle::Driver driver(scene.car, scene.road);
        const auto want = driver.ride(1, scene.v0, scene.seconds, 1e-2);
        const auto again = driver.ride(1, scene.v0, scene.seconds, 5e-3);
        // The driver agrees with itself, so its own step is not what is measured.
        MALLOY_CHECK_NEAR(want.s, again.s, 1e-8);
        // The smooth error of bound() with the drive in it: a' is largest where power takes
        // over, F^2 / P M there. The step that reaches the speed limit, or that corner, adds
        // at most a dt^2 / 2 of way.
        const Auto& c = scene.car;
        const double brake = c.pb * c.mu * c.M() * kG;
        const double push = c.pd * std::min(c.Fmax, c.mu * c.M() * kG);
        const double fastest = 33;
        const double acc =
            (std::max({c.R(0), c.R(fastest), push}) + brake + c.m * kG * 0.1) / c.M();
        const double corner = push > 0 ? c.pd * c.P / push : 1;
        const double acc1 = ((std::abs(c.B) + 2 * c.C * fastest) + push / corner) / c.M();
        const double acc2 = (2 * c.C + 2 * push / (corner * corner)) / c.M();
        for (double dt : kSteps)
        {
            CarWorld world = make_world(dt, scene.road, {to_car(scene.car, 1, scene.v0)});
            const double start = books(world, 0);
            MALLOY_CHECK_TRUE(run(world, scene.seconds));
            const Car& car = world.cars()[0];
            const CarTally& t = world.tallies()[0];
            Bound b = bound(acc, acc1, acc2, scene.seconds, dt, std::max(0.0, -c.B / c.M()));
            const double rounding = scene.seconds / dt * kEps * 2e3 + 1e-9;
            b.distance += acc * dt * dt + rounding;
            b.speed += rounding;
            MALLOY_CHECK_NEAR(car.position, want.s, b.distance);
            MALLOY_CHECK_NEAR(car.velocity, want.v, b.speed);
            // Each work is a force times a way, and the force moves with the speed.
            const double work = push * b.distance + 1500 * push / corner * b.speed + 1e-4;
            MALLOY_CHECK_NEAR(t.drive_work, want.drive, work);
            const double heat = c.R(fastest) * b.distance +
                                1500 * (std::abs(c.B) + 2 * c.C * fastest) * b.speed + 1e-4;
            MALLOY_CHECK_NEAR(t.road_heat, want.road, heat);
            MALLOY_CHECK_NEAR(t.brake_heat, want.brake, brake * b.distance + 1e-4);
            MALLOY_CHECK_NEAR(books(world, 0), start, scene.seconds / dt * kEps * 3e6);
        }
    }
    return 0;
}

// Up a 30 % hill on next to no power. P/v changes fast with v there.
int crawling()
{
    for (double watts : {10000.0, 1000.0, 200.0, 100.0, 60.0, 20.0})
    {
        Auto c;
        c.m = 1500;
        c.mt = 45;
        c.A = 100;
        c.Fmax = 6000;
        c.P = watts;
        c.pd = 1;
        const double load = c.A + c.m * kG * std::sin(std::atan(0.30));
        const double v = watts / load, rate = watts / (v * v) / c.M();
        for (double dt : kSteps)
        {
            CarWorld world = make_world(dt, {{1e5, 0.30}}, {to_car(c, 1, 0)});
            MALLOY_CHECK_TRUE(run(world, 30));
            double low = 1e9, high = -1e9;
            for (int n = 0; n < 200; ++n)
            {
                MALLOY_CHECK_TRUE(world.step().ok());
                low = std::min(low, world.cars()[0].velocity);
                high = std::max(high, world.cars()[0].velocity);
            }
            // A midpoint step is stable while dt x rate < 2. Past that the force is still
            // between 0 and Fmax, so the speed never gets past one step of Fmax.
            if (rate * dt < 1)
            {
                MALLOY_CHECK_NEAR(low, v, 1e-9);
                MALLOY_CHECK_NEAR(high, v, 1e-9);
            }
            MALLOY_CHECK_TRUE(high <= v + c.Fmax / c.M() * dt && low >= 0);
        }
    }
    return 0;
}
} // namespace

int car_accuracy_tests(); // called by main() in car_world_tests.cpp

int car_accuracy_tests()
{
    if (coast_down() != 0 || stopping() != 0 || constant_power() != 0 || steady_speeds() != 0 ||
        speed_limit() != 0 || carried_past_the_limit() != 0 || energy() != 0 ||
        trips() != 0 || crawling() != 0)
    {
        return 1;
    }
    return 0;
}
