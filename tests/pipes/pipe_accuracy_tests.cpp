// The pipes against answers known from elsewhere, with tables. Every answer is worked out here.
//
// What the step owes. It is the implicit midpoint, which solves exactly an equation that is off
// by dt^2: y' = f + dt^2 (f' f' f / 12 - f'' f f / 24) (Hairer, Lubich and Wanner 2006, IX).
// The bounds below follow from that, case by case. What the textbook leaves out and the model
// has (the water of the pipe has to be set moving, the way out costs a speed head) is added as
// `left_out`.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <string>
#include <utility>
#include <vector>

#include "pipes/oracle.hpp"
#include "test_check.hpp"
#include <malloy/pipes/pipes.hpp>

namespace
{
using namespace malloy::pipes;
using malloy::sim_core::SimulationSettings;
using oracle::area;
using oracle::kPi;

const PipeSettings kWater{};
const double g = kWater.gravity;
constexpr std::array<double, 3> kSteps{1.0 / 60, 1.0 / 240, 1.0 / 1000};
int failures = 0;

Vessel lake(double head)
{
    return {VesselKind::Lake, head};
}
Vessel tank(double floor, double ground, double height, double level)
{
    return {VesselKind::Tank, floor, ground, height, level};
}
Vessel junction(double elevation, double inflow = 0)
{
    Vessel vessel{VesselKind::Junction, elevation};
    vessel.inflow = inflow;
    return vessel;
}
Pipe plain(std::size_t from, std::size_t to, double length, double diameter, double loss = 0)
{
    Pipe p;
    p.from.vessel = from;
    p.to.vessel = to;
    p.length = length;
    p.diameter = diameter;
    p.wall_friction = 0;
    p.loss = loss;
    return p;
}

void check(bool good, const char* what)
{
    if (!good)
    {
        ++failures;
        std::printf("   FAILED: %s\n", what);
    }
}

struct Run
{
    double error;    // over the size of the thing
    double bound;    // the same
    double rounding; // or what the textbook leaves out: no order can be seen
                     // below it
};

// One row: the errors at the three steps, what they may be, and how fast they fall.
template <class F> void table(const char* name, F&& at_step)
{
    std::array<Run, 3> r{};
    for (std::size_t i = 0; i < 3; ++i)
    {
        r[i] = at_step(kSteps[i]);
    }
    std::printf("%-46s", name);
    for (const Run& one : r)
    {
        std::printf(" %9.2e (%8.1e)", one.error, one.bound + one.rounding);
    }
    const double order = std::log(r[0].error / r[1].error) / std::log(4.0);
    const bool visible = r[0].error > 20 * r[0].rounding && r[1].error > 20 * r[1].rounding;
    if (visible)
    {
        std::printf("  order %.2f", order);
    }
    std::printf("\n");
    for (const Run& one : r)
    {
        check(one.error <= one.bound + one.rounding, name);
    }
    check(!visible || (order > 1.9 && order < 2.1), "order");
}

PipeWorld world(double dt, std::vector<Vessel> vessels, std::vector<Pipe> pipes,
                PipeSettings water = kWater)
{
    return PipeWorld{SimulationSettings{dt}, water, std::move(vessels), std::move(pipes)};
}

void run(PipeWorld& w, long steps)
{
    for (long i = 0; i < steps; ++i)
    {
        if (!w.step().ok())
        {
            check(false, "a step failed");
            return;
        }
    }
}

// --- Motion ---

void motion()
{
    std::printf("MOTION: error over the size of the thing (what it may be), at "
                "dt 1/60, 1/240, 1/1000 s\n");

    table("tank empties through a hole (Torricelli)",
          [](double dt)
          {
              // d sqrt(h) / dt = -(Cd a / A) sqrt(g/2).
              const double d = 0.0113;
              PipeWorld w = world(dt, {tank(0, 1, 1.2, 1)}, {hole({0, 0}, {kOutside, 0}, d)});
              const double t = 300;
              run(w, std::lround(t / dt));
              const double rate = 0.61 * area(d) * std::sqrt(g / 2);
              const double root = 1 - rate * t;
              // The stream needs about its length over its speed to start, and is that much late.
              const double late = 2 * 0.85 * d / std::sqrt(2 * g) * rate * 2;
              return Run{std::abs(w.vessels()[0].level - root * root), dt * dt * rate * rate,
                         2 * late};
          });

    table("water swings in a U-tube",
          [](double dt)
          {
              const double L = 2;
              const double a = area(0.1);
              const double x0 = 1e-6;
              PipeWorld w = world(dt, {tank(0, a, 1, 0.5 + x0), tank(0, a, 1, 0.5 - x0)},
                                  {plain(0, 1, L, 0.1)});
              const double omega = std::sqrt(2 * g / L);
              const long n = std::lround(5.0 / dt);
              run(w, n);
              const double phase = omega * static_cast<double>(n) * dt;
              const double x = (w.vessels()[0].level - 0.5) / x0;
              // Each swing of x0 loses about 4/3 (x0 / L) of itself to the way out.
              return Run{std::abs(x - std::cos(phase)), phase * std::pow(omega * dt, 2) / 12,
                         4.0 / 3 * x0 / L * phase / kPi * 1.2 +
                             1e-16 * static_cast<double>(n) / x0};
          });

    table("the same, against the phase that the step owes",
          [](double dt)
          {
              const double L = 2;
              const double a = area(0.1);
              const double x0 = 1e-7;
              PipeWorld w = world(dt, {tank(0, a, 1, 0.5 + x0), tank(0, a, 1, 0.5 - x0)},
                                  {plain(0, 1, L, 0.1)});
              const double omega = 2 / dt * std::atan(std::sqrt(2 * g / L) * dt / 2);
              const long n = std::lround(5.0 / dt);
              run(w, n);
              const double phase = omega * static_cast<double>(n) * dt;
              return Run{std::abs((w.vessels()[0].level - 0.5) / x0 - std::cos(phase)), 0,
                         4.0 / 3 * x0 / L * phase / kPi * 1.2 +
                             1e-16 * static_cast<double>(n) / x0};
          });

    table("U-tube, first swing with losses (v^2)",
          [](double dt)
          {
              // x'' + c x'|x'| + w^2 x = 0 has the first swing's end x1 in closed form:
              // (1 - 2 c x1) exp(2 c x1) = (1 + 2 c x0) exp(-2 c x0).
              const double L = 2;
              const double loss = 9;
              const double a = area(0.1);
              const double x0 = 0.3;
              PipeWorld w = world(dt, {tank(0, a, 2, 1 + x0), tank(0, a, 2, 1 - x0)},
                                  {plain(0, 1, L, 0.1, loss)});
              const double c = (1 + loss) / (2 * L);
              const double left = (1 + 2 * c * x0) * std::exp(-2 * c * x0);
              const double x1 = oracle::zero_of(
                  [&](double x) { return left - (1 - 2 * c * x) * std::exp(2 * c * x); }, 0,
                  1 / (2 * c));
              double before = w.vessels()[0].level;
              double here = before;
              double after = before;
              do
              {
                  before = here;
                  here = after;
                  run(w, 1);
                  after = w.vessels()[0].level;
              } while (after <= here && failures == 0);
              // The lowest point of the parabola through three.
              const double bend = after - 2 * here + before;
              const double lowest = here - std::pow(after - before, 2) / (8 * bend);
              const double omega = std::sqrt(2 * g / L);
              // f' is at most w^2-sized here and c v < w: a few terms of (w dt)^2 / 12.
              return Run{std::abs(1 - lowest - x1) / x0, std::pow(omega * dt, 2) / 4, 1e-12};
          });

    table("surge tank: highest level",
          [](double dt)
          {
              const double L = 500;
              const double d = 0.5;
              const double ground = 2;
              const double v = 1e-6;
              Pipe p = plain(0, 1, L, d);
              p.flow = v * area(d);
              PipeWorld w = world(dt, {lake(10), tank(0, ground, 20, 10)}, {p});
              const double omega = std::sqrt(g * area(d) / (L * ground));
              const double highest = p.flow / (ground * omega);
              const long n = std::lround(kPi / 2 / omega / dt);
              run(w, n);
              return Run{std::abs((w.vessels()[1].level - 10) / highest -
                                  std::sin(omega * static_cast<double>(n) * dt)),
                         kPi / 2 * std::pow(omega * dt, 2) / 12,
                         highest / L * 4 + 1e-16 * static_cast<double>(n) * 10 / highest};
          });

    table("surge tank: half a period later",
          [](double dt)
          {
              const double L = 500;
              const double d = 0.5;
              const double ground = 0.3;
              const double v = 1e-5;
              Pipe p = plain(0, 1, L, d);
              p.flow = v * area(d);
              PipeWorld w = world(dt, {lake(1), tank(0, ground, 20, 1)}, {p});
              const double omega = std::sqrt(g * area(d) / (L * ground));
              const double highest = p.flow / (ground * omega);
              const long n = std::lround(kPi / omega / dt);
              run(w, n);
              const double phase = omega * static_cast<double>(n) * dt;
              return Run{std::abs((w.vessels()[1].level - 1) / highest - std::sin(phase)),
                         phase * std::pow(omega * dt, 2) / 12,
                         highest / L * 8 + 1e-16 * static_cast<double>(n) / highest};
          });

    table("flow starts in a long pipe (tanh)",
          [](double dt)
          {
              const double L = 20;
              const double K = 4;
              const double H = 5;
              PipeWorld w = world(dt, {lake(H), lake(0)}, {plain(0, 1, L, 0.1, K)});
              const double v1 = std::sqrt(2 * g * H / (1 + K));
              const double tau = 2 * L / ((1 + K) * v1);
              const long n = std::lround(tau / dt);
              run(w, n);
              const double v = w.pipes()[0].flow / area(0.1);
              return Run{std::abs(v / v1 - std::tanh(static_cast<double>(n) * dt / tau)),
                         std::pow(dt / tau, 2) / 3, 1e-13};
          });

    table("thick oil starts (laminar, 1 - exp)",
          [](double dt)
          {
              PipeSettings oil = kWater;
              oil.density = 900;
              oil.viscosity = 0.5;
              const double d = 0.05;
              const double L = 50;
              const double H = 1e-3;
              Pipe p = plain(0, 1, L, d);
              p.wall_friction = 1;
              PipeWorld w = world(dt, {lake(H), lake(0)}, {p}, oil);
              const double v1 = H * oil.density * g * d * d / (32 * oil.viscosity * L);
              const double tau = oil.density * d * d / (32 * oil.viscosity);
              const long n = std::lround(2 * tau / dt);
              run(w, n);
              const double t = static_cast<double>(n) * dt / tau;
              const double v = w.pipes()[0].flow / area(d);
              return Run{std::abs(v / v1 - (1 - std::exp(-t))),
                         t * std::exp(-t) * std::pow(dt / tau, 2) / 12 * 1.05,
                         v1 * v1 / (2 * g) / H * 1.1};
          });

    table("two tanks level out (laminar)",
          [](double dt)
          {
              PipeSettings oil = kWater;
              oil.density = 900;
              oil.viscosity = 0.5;
              const double d = 0.05;
              const double L = 5;
              Pipe p = plain(0, 1, L, d);
              p.wall_friction = 1;
              const double x0 = 1e-4;
              PipeWorld w =
                  world(dt, {tank(0, 0.02, 1, 0.5 + x0), tank(0, 0.05, 1, 0.5)}, {p}, oil);
              // I q' = x - R q and x' = -q (1/A + 1/B): two exponentials.
              const double I = L / (g * area(d));
              const double R = 128 * oil.viscosity * L / (kPi * oil.density * g * std::pow(d, 4));
              const double per = 1 / 0.02 + 1 / 0.05;
              const double root = std::sqrt(R * R - 4 * I * per);
              const double fast = (-R - root) / (2 * I);
              const double slow = (-R + root) / (2 * I);
              const long n = std::lround(2 / dt);
              run(w, n);
              const double t = static_cast<double>(n) * dt;
              const double x =
                  (fast * std::exp(slow * t) - slow * std::exp(fast * t)) / (fast - slow);
              return Run{std::abs((w.vessels()[0].level - w.vessels()[1].level) / x0 - x),
                         std::abs(fast * slow) * dt * dt / 12 * 2, 1e-7};
          });

    table("two tanks level out (v^2)",
          [](double dt)
          {
              const double d = 0.02;
              const double K = 999;
              PipeWorld w =
                  world(dt, {tank(0, 0.1, 3, 2), tank(0, 0.1, 3, 1)}, {plain(0, 1, 0.1, d, K)});
              const long n = std::lround(60 / dt);
              run(w, n);
              const double per = area(d) * std::sqrt(2 * g / (1 + K)) / 0.05;
              const double root = 1 - per * static_cast<double>(n) * dt / 2;
              // The start takes L / v (1 + K) / 2 and nothing after it is late by more.
              const double late = 2 * 0.1 / (std::sqrt(2 * g * (1 + K))) * per;
              return Run{std::abs(w.vessels()[0].level - w.vessels()[1].level - root * root),
                         per * per * dt * dt, 2 * late};
          });
}

// --- At rest ---

void row(const char* name, double ours, double theirs, double tolerance)
{
    const double error = std::abs(ours - theirs) / std::abs(theirs);
    std::printf("%-46s %14.8g %14.8g %9.1e (%7.0e)\n", name, ours, theirs, error, tolerance);
    check(error <= tolerance, name);
}

void steady_flows()
{
    std::printf("\nSTEADY: ours, the answer, the error and what it may be\n");
    const double dt = 1;
    {
        // 50 mm to 25 mm at 1 m/s. What drives it is lost where it comes out at 4 m/s.
        const PipeWorld w = world(dt, {lake(16 / (2 * g)), junction(0), lake(0)},
                                  {plain(0, 1, 1, 0.05), plain(1, 2, 1, 0.025)});
        const Reading r = w.steady().value();
        row("venturi: pressure drop, Pa", r.pipes[0].pressure_to - r.pipes[1].pressure_from,
            0.5 * kWater.density * 15, 1e-9);
    }
    {
        Pipe p = plain(0, 1, 10, 0.01);
        p.wall_friction = 1;
        const PipeWorld w = world(dt, {lake(0.01), lake(0)}, {p});
        const double v = oracle::flow_at(kWater, p, 0.01, 1) / area(0.01);
        row("laminar pipe, m/s", w.steady()->pipes[0].speed, v, 1e-9);
        row("  and Hagen-Poiseuille, less the way out", w.steady()->pipes[0].wall_loss,
            32 * kWater.viscosity * 10 * v / (kWater.density * g * 1e-4), 1e-9);
    }
    {
        // Three lakes and one junction, by halving on its head.
        std::vector<Pipe> pipes{plain(0, 3, 1000, 0.3), plain(3, 1, 500, 0.25),
                                plain(3, 2, 800, 0.2)};
        for (Pipe& p : pipes)
        {
            p.wall_friction = 1;
            p.roughness = 1e-4;
        }
        const PipeWorld w = world(dt, {lake(50), lake(40), lake(20), junction(5)}, pipes);
        const double head = oracle::zero_of(
            [&](double h)
            {
                return -oracle::flow_at(kWater, pipes[0], 50 - h, h > 50 ? 1 : 0) +
                       oracle::flow_at(kWater, pipes[1], h - 40, h > 40 ? 1 : 0) +
                       oracle::flow_at(kWater, pipes[2], h - 20, 1);
            },
            20, 50);
        const Reading r = w.steady().value();
        row("three lakes: head where they meet, m", r.vessels[3].head, head, 1e-10);
        row("  flow into the middle lake, m3/s", r.pipes[1].flow,
            oracle::flow_at(kWater, pipes[1], head - 40, head > 40 ? 1 : 0), 1e-8);
    }
    {
        // A pump meets its pipe.
        Pipe p = plain(0, 1, 300, 0.1, 5);
        p.wall_friction = 1;
        p.roughness = 5e-5;
        fit_pump(p, 30, 0.01);
        p.pump_speed = 0.9;
        p.from.height = -2; // under the surface, or it would draw air
        const PipeWorld w = world(dt, {lake(0), lake(18)}, {p});
        const double q = oracle::zero_of(
            [&](double y)
            {
                const double v = y / area(0.1);
                return 18 + oracle::loss(kWater, p, y) + v * v / (2 * g) -
                       (0.81 * 40 - 40 / 4e-4 * y * y);
            },
            1e-9, 0.02);
        row("pump and its pipe: flow, m3/s", w.steady()->pipes[0].flow, q, 1e-10);
        row("  lift, m", w.steady()->pipes[0].pump_lift, 0.81 * 40 - 1e5 * q * q, 1e-10);
    }
    {
        // Two in a row add their losses, two side by side their flows.
        Pipe one = plain(0, 1, 100, 0.1);
        one.wall_friction = 1;
        Pipe two = plain(1, 2, 60, 0.07);
        two.wall_friction = 1;
        const PipeWorld w = world(dt, {lake(10), junction(0), lake(0)}, {one, two});
        const double q = oracle::zero_of(
            [&](double y)
            {
                const double v = y / area(0.07);
                return oracle::loss(kWater, one, y) + oracle::loss(kWater, two, y) +
                       v * v / (2 * g) - 10;
            },
            1e-9, 1);
        row("two pipes in a row: flow, m3/s", w.steady()->pipes[0].flow, q, 1e-10);
        two.from.vessel = 0;
        one.to.vessel = 2;
        const PipeWorld beside = world(dt, {lake(10), junction(0), lake(0)}, {one, two});
        const Reading r = beside.steady().value();
        row("two side by side: flow, m3/s", r.pipes[0].flow + r.pipes[1].flow,
            oracle::flow_at(kWater, one, 10, 1) + oracle::flow_at(kWater, two, 10, 1), 1e-10);
    }
    {
        // Two loops by the method of Hardy Cross (1936): keep what comes in at each vessel, and
        // correct each loop by its own gap.
        //   0 (lake) - 1 - 2
        //              |   |
        //              3 - 4      and 1 - 4
        std::vector<Pipe> pipes{plain(0, 1, 100, 0.3),  plain(1, 2, 300, 0.2),
                                plain(2, 4, 200, 0.15), plain(1, 3, 200, 0.2),
                                plain(3, 4, 300, 0.15), plain(1, 4, 350, 0.1)};
        for (Pipe& p : pipes)
        {
            p.wall_friction = 1;
            p.roughness = 1e-4;
        }
        const PipeWorld w = world(
            dt,
            {lake(60), junction(0), junction(0, -0.02), junction(0, -0.03), junction(0, -0.025)},
            pipes);
        std::array<double, 6> q{0.075, 0.03, 0.01, 0.035, 0.005, 0.01};
        const auto drop = [&](std::size_t p)
        {
            return q[p] >= 0 ? oracle::loss(kWater, pipes[p], std::max(q[p], 1e-12))
                             : -oracle::loss(kWater, pipes[p], -q[p]);
        };
        for (int i = 0; i < 200; ++i)
        {
            const auto correct = [&](std::array<std::size_t, 3> loop, std::array<double, 3> way)
            {
                double gap = 0;
                double slope = 0;
                for (std::size_t k = 0; k < 3; ++k)
                {
                    gap += way[k] * drop(loop[k]);
                    slope += 2 * std::abs(drop(loop[k]) / q[loop[k]]);
                }
                for (std::size_t k = 0; k < 3; ++k)
                {
                    q[loop[k]] -= way[k] * gap / slope;
                }
            };
            correct({1, 2, 5}, {1, 1, -1});
            correct({3, 4, 5}, {1, 1, -1});
        }
        const Reading r = w.steady().value();
        row("two loops (Hardy Cross): 1 to 2, m3/s", r.pipes[1].flow, q[1], 1e-9);
        row("  3 to 4, m3/s", r.pipes[4].flow, q[4], 1e-9);
        row("  1 to 4, m3/s", r.pipes[5].flow, q[5], 1e-9);
        row("  head at 4, m", r.vessels[4].head, 60 - drop(0) - drop(5), 1e-10);
    }
}

// --- Friction and water against measurements and standards ---

void published()
{
    std::printf("\nPUBLISHED NUMBERS\n");
    // Princeton Superpipe, smooth, the three rows of the water guide. Their own error is 1.1 %,
    // and Colebrook is known to be 1.7 to 2.2 % low there (McKeon and others 2004).
    row("Superpipe, Re 31,310", friction_factor(31310, 0), 0.02364, 0.03);
    row("Superpipe, Re 1.024e6", friction_factor(1.024e6, 0), 0.01183, 0.03);
    row("Superpipe, Re 1.031e7", friction_factor(1.031e7, 0), 0.00825, 0.03);
    row("Superpipe, Re 98,460", friction_factor(98460, 0), 0.01815, 0.03);
    row("Superpipe, Re 3.554e7 (may be rough)", friction_factor(3.554e7, 0), 0.00708, 0.045);
    row("Colebrook, Re 1e5, 1e-3 rough", friction_factor(1e5, 1e-3), 0.022175, 3e-5);
    row("Colebrook, Re 1e6, 1e-4 rough", friction_factor(1e6, 1e-4), 0.013441, 4e-5);
    const PipeSettings warm = water_at(25).value();
    row("IAPWS SR6-08, density at 25 C", warm.density, 997.047013, 1e-9);
    row("IAPWS SR6-08, viscosity at 25 C", warm.viscosity, 889.996774e-6, 1e-9);
    row("Wagner and Pruss, vapor at 0.01 C", water_at(0.01)->vapor_pressure, 611.657, 1e-5);
    row("Wagner and Pruss, vapor at 99.9743 C", water_at(99.9743)->vapor_pressure, 101325, 1e-5);
    // Weisbach's gates in a round pipe, by the share of the area that is open (Encyclopaedia
    // Britannica 1911). Only from 0.15 to 0.65 is the formula good.
    row("valve, 0.609 open", valve_loss(0.609), 2.06, 0.2);
    row("valve, 0.466 open", valve_loss(0.466), 5.52, 0.2);
    row("valve, 0.315 open", valve_loss(0.315), 17.0, 0.2);
    row("valve, 0.159 open", valve_loss(0.159), 97.8, 0.2);
    // A pump of the USDA's handbook (NEH 623, example 8-3), through three of its points: what is
    // left at the others. Feet, gallons a minute and horsepower.
    Pipe pump;
    const double gpm = 0.003785411784 / 60;
    const double foot = 0.3048;
    const double horse = 745.69987;
    check(fit_pump(pump, 350 * foot, {400 * gpm, 325 * foot}, {650 * gpm, 235 * foot}),
          "the pump of the USDA");
    pump.pump_efficiency = 0.73;
    pump.pump_best_flow = 500 * gpm;
    // How far off it is at each was seen before the limits were set. They keep it there: the
    // lift near the measured one everywhere, the power only where the pump is meant to run.
    struct Measured
    {
        double flow, head, power, slack;
    };
    const Measured table_of_usda[] = {
        {0, 350, 25, 0.25},   {100, 349, 30, 0.13}, {200, 347, 36, 0.05}, {300, 338, 42, 0.02},
        {400, 325, 47, 0.02}, {500, 300, 51, 0.02}, {600, 258, 53, 0.07}, {650, 235, 52, 0.13}};
    for (const Measured& at : table_of_usda)
    {
        const std::string name =
            "USDA pump at " + std::to_string(static_cast<int>(at.flow)) + " gal/min, ";
        row((name + "lift, ft").c_str(), pump_lift(pump, at.flow * gpm) / foot, at.head, 0.011);
        row((name + "shaft, hp").c_str(), pump_power(kWater, pump, at.flow * gpm) / horse, at.power,
            at.slack);
    }
    // The water guide's own example, with its g.
    PipeSettings guide = kWater;
    guide.gravity = 9.81;
    PipeWorld w = world(1.0 / 60, {tank(0, 1, 1.2, 1)},
                        {hole({0, 0}, {kOutside, 0}, std::sqrt(4e-4 / kPi))}, guide);
    double level = 1;
    while (level > 1e-4 && failures == 0)
    {
        run(w, 1);
        level = w.vessels()[0].level;
    }
    row("1 m2 tank, 1 m, 1 cm2: empty after, s", w.elapsed_time() / (1 - std::sqrt(1e-4)), 7402,
        1e-4);
}
} // namespace

int pipe_accuracy_tests(); // called by main() in pipe_world_tests.cpp

int pipe_accuracy_tests()
{
    motion();
    steady_flows();
    published();
    std::printf("%d failed\n", failures);
    return failures == 0 ? 0 : 1;
}
