// One step by hand, the measures, what happens at every limit, changes between steps, and
// malformed input. main() also calls the tests in the two files beside this one, which print
// what they found.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <utility>
#include <vector>

#include "pipes/books.hpp"
#include "pipes/oracle.hpp"
#include "test_check.hpp"
#include "world_changes.hpp"
#include <malloy/pipes/detail/law.hpp>
#include <malloy/pipes/pipes.hpp>

namespace
{
using namespace malloy::pipes;
using malloy::math::Real;
using malloy::sim_core::StepStatus;
using oracle::area;
using world_changes::same_bits;

constexpr Real kNan = std::numeric_limits<Real>::quiet_NaN();
constexpr Real kInfinity = std::numeric_limits<Real>::infinity();
const PipeSettings kWater{};
const Real g = kWater.gravity;

Vessel lake(Real head)
{
    return {VesselKind::Lake, head};
}
Vessel tank(Real floor, Real ground, Real height, Real level, Real inflow = 0)
{
    return {VesselKind::Tank, floor, ground, height, level, inflow};
}
Vessel junction(Real elevation, Real inflow = 0)
{
    return {VesselKind::Junction, elevation, 0, 0, 0, inflow};
}

Pipe join(std::size_t from, std::size_t to, Real length = 10, Real diameter = 0.1)
{
    Pipe pipe;
    pipe.from.vessel = from;
    pipe.to.vessel = to;
    pipe.length = length;
    pipe.diameter = diameter;
    return pipe;
}

bool same_vessels(const std::vector<Vessel>& a, const std::vector<Vessel>& b)
{
    bool same = a.size() == b.size();
    for (std::size_t i = 0; same && i < a.size(); ++i)
    {
        same = a[i].kind == b[i].kind && same_bits(a[i].elevation, b[i].elevation) &&
               same_bits(a[i].area, b[i].area) && same_bits(a[i].height, b[i].height) &&
               same_bits(a[i].level, b[i].level) && same_bits(a[i].inflow, b[i].inflow);
    }
    return same;
}

bool same_pipes(const std::vector<Pipe>& a, const std::vector<Pipe>& b)
{
    bool same = a.size() == b.size();
    for (std::size_t i = 0; same && i < a.size(); ++i)
    {
        const Pipe& p = a[i];
        const Pipe& q = b[i];
        same =
            p.from.vessel == q.from.vessel && p.to.vessel == q.to.vessel && p.one_way == q.one_way;
        const std::pair<Real, Real> fields[] = {{p.from.height, q.from.height},
                                                {p.to.height, q.to.height},
                                                {p.length, q.length},
                                                {p.diameter, q.diameter},
                                                {p.roughness, q.roughness},
                                                {p.wall_friction, q.wall_friction},
                                                {p.loss, q.loss},
                                                {p.opening, q.opening},
                                                {p.jet_diameter, q.jet_diameter},
                                                {p.pump_head, q.pump_head},
                                                {p.pump_flow, q.pump_flow},
                                                {p.pump_speed, q.pump_speed},
                                                {p.pump_efficiency, q.pump_efficiency},
                                                {p.pump_exponent, q.pump_exponent},
                                                {p.pump_best_flow, q.pump_best_flow},
                                                {p.flow, q.flow}};
        for (const auto& [x, y] : fields)
        {
            same = same && same_bits(x, y);
        }
    }
    return same;
}

bool same_world(const PipeWorld& a, const PipeWorld& b)
{
    return same_vessels(a.vessels(), b.vessels()) && same_pipes(a.pipes(), b.pipes()) &&
           same_bits(a.vessel_tallies(), b.vessel_tallies()) &&
           same_bits(a.pipe_tallies(), b.pipe_tallies()) && same_bits(a.heads(), b.heads()) &&
           a.tick_count() == b.tick_count() && same_bits(a.pipe_settings(), b.pipe_settings());
}

Real root(Real a, Real b, Real c) // of a x^2 + b x = c, above 0
{
    return 2 * c / (b + std::sqrt(b * b + 4 * a * c));
}

// --- The step ---

// A lake 3 m over another, one pipe without wall friction, from rest. Everything by hand.
int step_by_hand()
{
    const Real H = 3;
    const Real K = 4;
    Pipe pipe = join(0, 1);
    pipe.wall_friction = 0;
    pipe.loss = K;
    const Real inertia = pipe.length / (g * area(pipe.diameter));
    const Real square = (1 + K) / (2 * g * area(pipe.diameter) * area(pipe.diameter));
    for (const Real dt : {0.01, 0.1, 1.0, 100.0})
    {
        // First as at the end of the step, to see how fast the flow gives way there.
        const Real late = root(square, inertia / dt, H);
        const Real z = dt * 2 * square * late / inertia;
        const Real w = z > 2 ? 1 - 1 / z : 0.5;
        const Real middle = root(square, inertia / (w * dt), H);
        const Real end = middle / w;

        PipeWorld world{{dt}, kWater, {lake(H), lake(0)}, {pipe}};
        const Reading before = world.reading().value();
        MALLOY_CHECK_TRUE(world.step().ok());
        MALLOY_CHECK_NEAR(world.pipes()[0].flow, end, 1e-13 * end);
        MALLOY_CHECK_NEAR(before.pipes[0].flow, middle, 1e-13 * middle);
        const PipeTally& t = world.pipe_tallies()[0];
        const Real power = kWater.density * g * dt * middle;
        MALLOY_CHECK_NEAR(t.volume, dt * middle, 1e-13 * t.volume);
        MALLOY_CHECK_NEAR(t.fitting_heat, power * square * middle * middle, 1e-12 * t.fitting_heat);
        MALLOY_CHECK_NEAR(t.step_loss, kWater.density * g * inertia * (w - 0.5) * end * end,
                          1e-12 * power * H);
        MALLOY_CHECK_TRUE(t.wall_heat == 0 && t.pump_work == 0 && t.jet_energy == 0 &&
                          t.air_volume == 0);
        MALLOY_CHECK_NEAR(world.vessel_tallies()[0].lake_energy, -power * H, 1e-12 * power * H);
        MALLOY_CHECK_NEAR(world.vessel_tallies()[1].lake_volume, dt * middle, 1e-13 * t.volume);
        MALLOY_CHECK_NEAR(kinetic_energy(kWater, world.pipes()),
                          0.5 * kWater.density * 10 * end * end / area(0.1), 1e-12 * power * H);
        MALLOY_CHECK_EQ(world.tick_count(), std::uint64_t{1});
        MALLOY_CHECK_NEAR(world.elapsed_time(), dt, 1e-15 * dt);
    }

    // A tank over the air through the same pipe, in the middle of the step: two unknowns.
    const Real dt = 0.02;
    const Real ground = 0.5;
    Pipe out = pipe;
    out.to = {kOutside, -1};
    out.flow = 0.01;
    PipeWorld world{{dt}, kWater, {tank(0, ground, 3, 2, 0.003)}, {out}};
    // (I 2/dt + dt / 2A) x + k x^2 = level + 1 + I 2/dt q0 + dt / 2A inflow.
    const Real b = inertia * 2 / dt + dt / (2 * ground);
    const Real x = root(square, b, 3 + inertia * 2 / dt * 0.01 + dt / (2 * ground) * 0.003);
    MALLOY_CHECK_TRUE(world.step().ok());
    MALLOY_CHECK_NEAR(world.vessels()[0].level, 2 + dt / ground * (0.003 - x), 1e-14);
    MALLOY_CHECK_NEAR(world.pipes()[0].flow, 2 * x - 0.01, 1e-15);
    const Real middle = 2 + dt / (2 * ground) * (0.003 - x);
    const Real weight = kWater.density * g * dt;
    MALLOY_CHECK_NEAR(world.heads()[0], middle, 1e-14);
    MALLOY_CHECK_NEAR(world.pipe_tallies()[0].air_volume, dt * x, 1e-17);
    MALLOY_CHECK_NEAR(world.pipe_tallies()[0].air_energy, -weight * x, 1e-12);
    MALLOY_CHECK_NEAR(world.pipe_tallies()[0].jet_energy, weight * x * square * x * x / (1 + K),
                      1e-12);
    MALLOY_CHECK_NEAR(world.pipe_tallies()[0].fitting_heat,
                      weight * x * square * x * x * K / (1 + K), 1e-12);
    MALLOY_CHECK_TRUE(world.pipe_tallies()[0].step_loss == 0 &&
                      world.vessel_tallies()[0].step_loss == 0);
    MALLOY_CHECK_NEAR(world.vessel_tallies()[0].inflow_energy, weight * 0.003 * middle, 1e-12);
    return 0;
}

// What swings faster than the step can follow comes to rest, and the flow does not turn round
// at every step.
int never_rings()
{
    for (const Real dt : {1.0, 10.0, 1000.0, 1e7})
    {
        for (const Real loss : {0.0, 50.0})
        {
            Pipe pipe = join(0, 1, 1, 0.5); // swings in 0.45 s
            pipe.loss = loss;
            PipeWorld world{{dt}, kWater, {lake(1), tank(0, 0.01, 5, 0)}, {pipe}};
            for (int i = 0; i < 6; ++i)
            {
                MALLOY_CHECK_TRUE(world.step().ok());
                MALLOY_CHECK_NEAR(world.vessels()[1].level, 1.0, i < 2 ? 0.02 : 0.002);
            }
            MALLOY_CHECK_NEAR(world.vessels()[1].level, 1.0, 1e-5);
            MALLOY_CHECK_NEAR(world.pipes()[0].flow, 0.0, 1e-5);
        }
    }
    return 0;
}

// Flows that do not add up where pipes meet, because one was shut, a tap was turned or a pipe was
// put in: the next step sets them right, and the pressure there stays where it belongs.
int junctions_settle()
{
    for (const Real dt : {1e-3, 1.0 / 60, 0.1, 1.0})
    {
        Pipe main_pipe = join(0, 1, 20, 0.02);
        main_pipe.from.height = -9;
        Pipe hose{{1, 0}, {kOutside, 0}};
        hose.length = 10;
        hose.diameter = 0.02;
        PipeWorld world{{dt}, kWater, {lake(30), junction(0, 0)}, {main_pipe, hose, hose}};
        const auto run = [&](Real time)
        {
            for (int i = 0; i < std::max(20.0, time / dt); ++i)
            {
                if (!world.step().ok())
                {
                    return false;
                }
            }
            return true;
        };
        const auto is_settled = [&]
        {
            const Real want = world.steady()->vessels[1].pressure;
            for (int i = 0; i < 10; ++i)
            {
                const std::vector<Pipe>& pipes = world.pipes();
                const Real gap =
                    pipes[0].flow + world.vessels()[1].inflow - pipes[1].flow - pipes[2].flow;
                if (!world.step().ok() || !(std::abs(gap) < 1e-12) ||
                    !(std::abs(world.reading()->vessels[1].pressure - want) <
                      1e-3 * std::abs(want)))
                {
                    return false;
                }
            }
            return true;
        };
        MALLOY_CHECK_TRUE(run(10) && is_settled());
        Pipe shut = world.pipes()[2];
        shut.opening = 0;
        MALLOY_CHECK_TRUE(world.replace_pipe(2, shut) == StepStatus::Ok);
        const PipeTally still = world.pipe_tallies()[0];
        MALLOY_CHECK_TRUE(world.step().ok()); // the jolt of the shutting, which dt decides
        MALLOY_CHECK_TRUE(world.pipe_tallies()[0].stopped_energy > 0);
        MALLOY_CHECK_TRUE(world.pipe_tallies()[0].step_loss == still.step_loss);
        // At once, and not in the end only: the flow still grows, but nothing flickers.
        Real before = world.reading()->vessels[1].pressure;
        Real last = 0;
        for (int i = 0; i < 20; ++i)
        {
            MALLOY_CHECK_TRUE(world.step().ok());
            const Real now = world.reading()->vessels[1].pressure;
            MALLOY_CHECK_TRUE((now - before) * last >= -1e-6 * now * now);
            last = now - before;
            before = now;
        }
        MALLOY_CHECK_TRUE(run(10) && is_settled());
        Vessel taken = world.vessels()[1];
        taken.inflow = -3e-4;
        MALLOY_CHECK_TRUE(world.replace_vessel(1, taken) == StepStatus::Ok);
        const PipeTally untaken = world.pipe_tallies()[0];
        MALLOY_CHECK_TRUE(world.step().ok());
        // In a shorter step the pressure drops to where the demand is only partly met, and it
        // comes in over many steps.
        MALLOY_CHECK_TRUE(dt < 0.1 ||
                          world.pipe_tallies()[0].stopped_energy > untaken.stopped_energy);
        MALLOY_CHECK_TRUE(dt < 0.1 || world.pipe_tallies()[0].step_loss == untaken.step_loss);
        MALLOY_CHECK_TRUE(run(10) && is_settled());
        // A pipe that is joined on at rest.
        MALLOY_CHECK_TRUE(world.add_pipe(hose) == StepStatus::Ok);
        MALLOY_CHECK_TRUE(world.remove_pipe(2) == StepStatus::Ok);
        MALLOY_CHECK_TRUE(run(10) && is_settled());
    }
    return 0;
}

// Many junctions in a row with a drip at the far end, which is a stiff thing. All of them go by it,
// or the flows never add up again.
int a_row_settles()
{
    std::vector<Vessel> vessels{lake(30)};
    std::vector<Pipe> pipes;
    for (std::size_t n = 1; n <= 40; ++n)
    {
        vessels.push_back(junction(0));
        pipes.push_back(join(n - 1, n, 5, 0.05));
    }
    pipes[0].from.height = -9;
    pipes.push_back(hole({40, 0}, {kOutside, 0}, 0.001, 0.6));
    PipeWorld world{{1.0 / 60}, kWater, vessels, pipes};
    for (int i = 0; i < 200; ++i)
    {
        MALLOY_CHECK_TRUE(world.step().ok());
        for (std::size_t n = 1; n <= 40; ++n)
        {
            const Real through = world.pipes()[n].flow;
            MALLOY_CHECK_NEAR(world.pipes()[n - 1].flow, through, 1e-9 * std::abs(through) + 1e-15);
        }
    }
    return 0;
}

// A tank that fills in less than a step: what runs in its pipe does not jump to and fro.
int a_small_tank_settles()
{
    for (const Real dt : {1.0, 10.0, 1000.0})
    {
        for (const Real diameter : {0.1, 0.3})
        {
            Vessel bucket = tank(0, 0.00785, 3, 1);
            bucket.inflow = 1e-3;
            PipeWorld world{{dt}, kWater, {lake(1), bucket}, {join(0, 1, 2, diameter)}};
            for (const Real inflow : {1e-3, 1.5e-3, 3e-3})
            {
                bucket = world.vessels()[1];
                bucket.inflow = inflow;
                MALLOY_CHECK_TRUE(world.replace_vessel(1, bucket) == StepStatus::Ok);
                for (int i = 0; i < 200; ++i)
                {
                    MALLOY_CHECK_TRUE(world.step().ok());
                }
                for (int i = 0; i < 10; ++i)
                {
                    MALLOY_CHECK_TRUE(world.step().ok());
                    MALLOY_CHECK_NEAR(world.pipes()[0].flow, -inflow, 0.002 * inflow);
                }
            }
        }
    }
    return 0;
}

// A part that nothing ties to a surface: behind a pump or a check valve once the tap is shut.
int loose_parts_rest()
{
    const Real weight = kWater.density * g;
    for (const Real dt : {1e-3, 1.0 / 60, 0.1, 1.0, 10.0})
    {
        for (const bool has_pump : {false, true})
        {
            Pipe supply = join(0, 1, 20, 0.025);
            supply.from.height = -1;
            supply.one_way = true;
            if (has_pump)
            {
                fit_pump(supply, 30, 1e-3); // 40 m at no flow
            }
            Pipe tap{{1, 0}, {kOutside, 1}};
            tap.length = 1;
            tap.diameter = 0.015;
            PipeWorld world{{dt}, kWater, {lake(has_pump ? 0 : 40), junction(1)}, {supply, tap}};
            MALLOY_CHECK_TRUE(!world.reading()->vessels[1].jolted);
            const auto run = [&](int steps)
            {
                bool good = true;
                for (int i = 0; i < steps; ++i)
                {
                    good = good && world.step().ok();
                }
                return good;
            };
            MALLOY_CHECK_TRUE(run(300));
            MALLOY_CHECK_TRUE(world.set_opening(1, 0) == StepStatus::Ok);
            MALLOY_CHECK_TRUE(world.reading()->vessels[1].jolted &&
                              !world.reading()->pipes[0].boils);
            MALLOY_CHECK_TRUE(run(1));
            for (int i = 0; i < 3; ++i)
            {
                const VesselReading there = world.reading()->vessels[1];
                MALLOY_CHECK_TRUE(!there.jolted && !there.unknown);
                MALLOY_CHECK_NEAR(there.pressure, weight * 39, 1e-6 * weight);
                MALLOY_CHECK_NEAR(world.steady()->vessels[1].pressure, weight * 39, 1e-6 * weight);
                MALLOY_CHECK_TRUE(run(5));
            }
        }
        // The other way round: shut the supply, and what is ahead of the check valve stays at the
        // most that lets nothing through it.
        Pipe valve = join(1, 2);
        valve.one_way = true;
        PipeWorld below{{dt},
                        kWater,
                        {lake(40), junction(1), lake(30)},
                        {[]
                         {
                             Pipe p = join(0, 1);
                             p.from.height = -1;
                             return p;
                         }(),
                         [&]
                         {
                             Pipe p = valve;
                             p.to.height = -1;
                             return p;
                         }()}};
        for (int i = 0; i < 300; ++i)
        {
            MALLOY_CHECK_TRUE(below.step().ok());
        }
        MALLOY_CHECK_TRUE(below.set_opening(0, 0) == StepStatus::Ok && below.step().ok());
        MALLOY_CHECK_TRUE(below.step().ok());
        MALLOY_CHECK_NEAR(below.reading()->vessels[1].pressure, weight * 29, 1e-6 * weight);
    }
    { // Two pumps against each other: the stronger one counts. Through one more
        // valve too.
        Pipe weak = join(0, 1);
        fit_pump(weak, 30, 1e-3);
        weak.from.height = -1;
        Pipe strong = weak;
        fit_pump(strong, 40, 1e-3);
        Pipe on = join(1, 2);
        on.one_way = true;
        const PipeWorld world{{1}, kWater, {lake(0), junction(0), junction(5)}, {weak, strong, on}};
        MALLOY_CHECK_NEAR(world.steady()->vessels[1].head, 160.0 / 3, 1e-9);
        MALLOY_CHECK_NEAR(world.steady()->vessels[2].head, 160.0 / 3, 1e-9);
    }
    { // A tap that nothing comes to has no pressure. A dead pipe up to a mouth in
        // the air has what stands in it at the most.
        Pipe up = join(0, 1);
        up.to = {kOutside, 7};
        const PipeWorld world{{1}, kWater, {junction(2), junction(3, -0.001)}, {up}};
        MALLOY_CHECK_NEAR(world.steady()->vessels[0].head, 7.0, 1e-9);
        MALLOY_CHECK_TRUE(world.steady()->vessels[1].pressure == 0 &&
                          world.steady()->vessels[1].inflow == 0);
        MALLOY_CHECK_TRUE(!world.steady()->vessels[0].unknown &&
                          !world.steady()->vessels[1].unknown);
    }
    { // A check valve whose mouth is out of the water holds nothing up.
        Pipe dry = join(0, 1);
        dry.from.height = 3;
        dry.one_way = true;
        Pipe up = join(1, 0);
        up.to = {kOutside, 2};
        const PipeWorld world{{1}, kWater, {lake(0), junction(0)}, {dry, up}};
        MALLOY_CHECK_NEAR(world.steady()->vessels[1].head, 2.0, 1e-9);
    }
    { // A closed ring with a pump: it runs, and nobody knows at what pressure.
        Pipe pump = join(0, 1);
        fit_pump(pump, 5, 0.01);
        PipeWorld ring{{0.1}, kWater, {junction(0), junction(0), lake(4)}, {pump, join(1, 0)}};
        for (int i = 0; i < 200; ++i)
        {
            MALLOY_CHECK_TRUE(ring.step().ok());
        }
        const Reading now = *ring.reading();
        MALLOY_CHECK_TRUE(now.pipes[0].flow > 0.001 && now.vessels[0].unknown &&
                          now.vessels[1].unknown && !now.pipes[0].boils);
        MALLOY_CHECK_TRUE(std::abs(std::min(now.vessels[0].pressure, now.vessels[1].pressure)) <
                          1e-6);
        // Joined to a lake it is known again.
        Pipe filler = join(2, 0);
        filler.from.height = -1;
        MALLOY_CHECK_TRUE(ring.add_pipe(filler) == StepStatus::Ok && ring.step().ok());
        MALLOY_CHECK_TRUE(!ring.reading()->vessels[0].unknown);
        MALLOY_CHECK_NEAR(ring.steady()->vessels[0].head, 4.0, 1e-9);
    }
    { // A demand is met, met in part, or not at all, and a rim runs over.
        PipeWorld world{{1},
                        kWater,
                        {lake(10), junction(0, -1e-3), junction(0, -1e-3), tank(0, 1, 1, 1, 2e-3)},
                        {[]
                         {
                             Pipe p = join(0, 1);
                             p.from.height = -1;
                             return p;
                         }()}};
        for (int i = 0; i < 20; ++i)
        {
            MALLOY_CHECK_TRUE(world.step().ok());
        }
        const Reading now = *world.reading();
        MALLOY_CHECK_TRUE(now.vessels[1].inflow == -1e-3 && now.vessels[2].inflow == 0);
        MALLOY_CHECK_NEAR(now.vessels[3].spill, 2e-3, 1e-9);
    }
    { // A hole is drilled where two pipes meet. It is marked for one step, there
        // and at the next place along the pipe, and not when everything starts from rest.
        PipeWorld world{{0.1},
                        kWater,
                        {lake(10), junction(0), junction(0)},
                        {[]
                         {
                             Pipe p = join(0, 1);
                             p.from.height = -1;
                             return p;
                         }(),
                         join(1, 2),
                         []
                         {
                             Pipe p = join(2, 0);
                             p.to = {kOutside, 0};
                             p.jet_diameter = 0.03;
                             return p;
                         }()}};
        MALLOY_CHECK_TRUE(!world.reading()->vessels[1].jolted);
        for (int i = 0; i < 600; ++i)
        {
            MALLOY_CHECK_TRUE(world.step().ok());
        }
        MALLOY_CHECK_TRUE(!world.reading()->vessels[1].jolted);
        MALLOY_CHECK_TRUE(world.add_pipe(hole({1, 0}, {kOutside, 0}, 0.05)) == StepStatus::Ok);
        MALLOY_CHECK_TRUE(world.reading()->vessels[1].jolted && world.reading()->vessels[2].jolted);
        MALLOY_CHECK_TRUE(world.step().ok() && !world.reading()->vessels[1].jolted &&
                          !world.reading()->vessels[2].jolted);
    }
    { // A tank runs dry through a pipe: the one step in which the water in it
        // stops is marked.
        PipeWorld world{{1.0 / 60},
                        kWater,
                        {tank(5, 0.05, 1, 0.5), junction(2)},
                        {join(0, 1, 5, 0.03), []
                         {
                             Pipe p = join(1, 0, 20, 0.03);
                             p.to = {kOutside, 0};
                             return p;
                         }()}};
        int marked = 0;
        for (int i = 0; i < 60 * 60; ++i)
        {
            const Reading now = *world.reading();
            marked += now.vessels[1].jolted ? 1 : 0;
            MALLOY_CHECK_TRUE(now.vessels[1].jolted ||
                              std::abs(now.vessels[1].pressure) < weight * 10);
            MALLOY_CHECK_TRUE(world.step().ok());
        }
        MALLOY_CHECK_TRUE(marked >= 1 && marked <= 5);
    }
    return 0;
}

// --- At the limits ---

int limits()
{
    { // Shut: nothing at all, and what ran stops.
        Pipe pipe = join(0, 1);
        pipe.flow = 0.01;
        pipe.opening = 0;
        PipeWorld world{{0.01}, kWater, {lake(5), lake(0)}, {pipe}};
        MALLOY_CHECK_TRUE(world.step().ok());
        MALLOY_CHECK_TRUE(world.pipes()[0].flow == 0 && world.pipe_tallies()[0].volume == 0);
        const PipeReading shut = world.reading()->pipes[0];
        for (const Real number : {shut.flow, shut.speed, shut.reynolds, shut.friction,
                                  shut.wall_loss, shut.fitting_loss, shut.pump_lift})
        {
            MALLOY_CHECK_TRUE(number == 0);
        }
        MALLOY_CHECK_NEAR(shut.pressure_from, kWater.density * g * 5, 1e-6);
        // What it had has a line of its own, whatever dt is.
        MALLOY_CHECK_TRUE(world.pipe_tallies()[0].step_loss == 0);
        MALLOY_CHECK_NEAR(world.pipe_tallies()[0].stopped_energy,
                          0.5 * kWater.density * 10 * 1e-4 / area(0.1), 1e-9);
    }
    { // One way, against it: shut. And along it: as without.
        Pipe pipe = join(1, 0);
        pipe.from.height = pipe.to.height = -9;
        pipe.one_way = true;
        Pipe open = pipe;
        open.from.vessel = 0;
        open.to.vessel = 1;
        open.one_way = false;
        PipeWorld world{{0.01}, kWater, {lake(5), lake(0)}, {pipe, open}};
        pipe = open;
        pipe.one_way = true;
        MALLOY_CHECK_TRUE(world.add_pipe(pipe) == StepStatus::Ok);
        for (int i = 0; i < 50; ++i)
        {
            MALLOY_CHECK_TRUE(world.step().ok());
        }
        MALLOY_CHECK_TRUE(world.pipes()[0].flow == 0 && world.pipes()[1].flow > 0.01);
        MALLOY_CHECK_TRUE(same_bits(world.pipes()[1].flow, world.pipes()[2].flow));
        // It shuts on a flow that turns round.
        Vessel low = world.vessels()[0];
        low.elevation = -5;
        MALLOY_CHECK_TRUE(world.replace_vessel(0, low) == StepStatus::Ok);
        for (int i = 0; i < 300; ++i)
        {
            MALLOY_CHECK_TRUE(world.step().ok());
            MALLOY_CHECK_TRUE(world.pipes()[2].flow >= 0);
        }
        MALLOY_CHECK_TRUE(world.pipes()[2].flow == 0 && world.pipes()[1].flow < 0 &&
                          world.pipes()[0].flow > 0);
    }
    { // A pump that stands still is a check valve. One that runs lifts what its
        // curve says.
        Pipe pump = join(0, 1);
        fit_pump(pump, 12, 0.01, 0.5);
        pump.pump_speed = 0;
        pump.from.height = -1;
        PipeWorld world{{1000}, kWater, {lake(0), lake(5)}, {pump}};
        MALLOY_CHECK_TRUE(world.step().ok());
        MALLOY_CHECK_TRUE(world.pipes()[0].flow == 0);
        pump.pump_speed = 1;
        MALLOY_CHECK_TRUE(world.replace_pipe(0, pump) == StepStatus::Ok);
        for (int i = 0; i < 5; ++i)
        {
            MALLOY_CHECK_TRUE(world.step().ok());
        }
        const PipeReading r = world.reading()->pipes[0];
        MALLOY_CHECK_NEAR(r.pump_lift, 16 - 16 / 4e-4 * r.flow * r.flow, 1e-9);
        MALLOY_CHECK_NEAR(r.pump_lift, 5 + r.wall_loss + r.fitting_loss, 1e-9);
        MALLOY_CHECK_NEAR(pump_lift(pump, 0.01), 12.0, 1e-12);
        MALLOY_CHECK_NEAR(pump_lift(pump, 0.02), 0.0, 1e-12);
        // Half at the best flow of 10 L/s, and a parabola down to both sides.
        const Real efficiency = 0.5 * (1 - std::pow(r.flow / 0.01 - 1, 2));
        const Real power = kWater.density * g * r.flow * r.pump_lift;
        MALLOY_CHECK_NEAR(pump_power(kWater, pump, r.flow), power / efficiency, 1e-9 * power);
        const PipeTally before = world.pipe_tallies()[0];
        MALLOY_CHECK_TRUE(world.step().ok());
        const PipeTally& after = world.pipe_tallies()[0];
        MALLOY_CHECK_NEAR(after.pump_work - before.pump_work, 1000 * power, 1e-6 * power);
        MALLOY_CHECK_NEAR(after.pump_input - before.pump_input, 1000 * power / efficiency,
                          1e-6 * power);
        // Half the speed: a quarter of the lift is under 5 m, and it holds the water.
        pump.pump_speed = 0.5;
        MALLOY_CHECK_TRUE(world.replace_pipe(0, pump) == StepStatus::Ok);
        for (int i = 0; i < 5; ++i)
        {
            MALLOY_CHECK_TRUE(world.step().ok());
        }
        MALLOY_CHECK_TRUE(world.pipes()[0].flow == 0);
        // And it still takes power: what it gives the water at the best flow for it, at half
        // the slope of the parabola.
        const Real idle = kWater.density * g * 16 * 0.25 * 0.005 / (2 * 0.5);
        MALLOY_CHECK_NEAR(pump_power(kWater, pump, 0), idle, 1e-9 * idle);
        const Real input = world.pipe_tallies()[0].pump_input;
        MALLOY_CHECK_TRUE(world.step().ok());
        MALLOY_CHECK_NEAR(world.pipe_tallies()[0].pump_input - input, 1000 * idle, 1e-6 * idle);
        // Run faster than it can lift, the shaft goes on as it was at its last lift.
        const Real last = pump_power(kWater, pump, 0.01 * (1 - 1e-7));
        MALLOY_CHECK_NEAR(pump_power(kWater, pump, 0.01), last, 1e-6 * last);
        MALLOY_CHECK_NEAR(pump_power(kWater, pump, 0.05), last, 1e-6 * last);
        // Against a shut valve it turns all the same. Only its speed switches it off.
        MALLOY_CHECK_TRUE(world.set_opening(0, 0) == StepStatus::Ok);
        const Real total = world.pipe_tallies()[0].pump_input;
        MALLOY_CHECK_TRUE(world.step().ok());
        MALLOY_CHECK_NEAR(world.pipe_tallies()[0].pump_input - total, 1000 * idle, 1e-6 * idle);
        MALLOY_CHECK_TRUE(world.set_pump_speed(0, 0) == StepStatus::Ok);
        const Real off = world.pipe_tallies()[0].pump_input;
        MALLOY_CHECK_TRUE(world.step().ok() && world.pipe_tallies()[0].pump_input == off);
        // At rest it lets water through, and costs n/2 times 16 m at 20 L/s.
        Pipe still = pump;
        still.opening = 1;
        still.pump_speed = 0;
        still.pump_exponent = 3;
        still.from.height = -9;
        const PipeReading r0 =
            PipeWorld{{1}, kWater, {lake(2), lake(0)}, {still}}.steady()->pipes[0];
        MALLOY_CHECK_NEAR(r0.pump_lift, -24 * std::pow(r0.flow / 0.02, 2), 1e-9);
        MALLOY_CHECK_NEAR(2.0, -r0.pump_lift + r0.wall_loss + r0.fitting_loss, 1e-9);
        MALLOY_CHECK_TRUE(pump_power(kWater, still, r0.flow) == 0);
        // Slowing down to a stop changes nothing at a jump, and neither does the flow where it
        // stops lifting. Up to there it is the laws of likeness.
        for (const Real bend : {1.05, 2.0, 3.14})
        {
            Pipe slow = still;
            slow.pump_exponent = bend;
            slow.pump_speed = 1e-6;
            Pipe stopped = slow;
            stopped.pump_speed = 0;
            MALLOY_CHECK_NEAR(pump_lift(slow, 0.01), pump_lift(stopped, 0.01), 1e-9);
            slow.pump_speed = 0.5;
            MALLOY_CHECK_NEAR(pump_lift(slow, 0.01), 0.0, 1e-12);
            MALLOY_CHECK_NEAR(pump_lift(slow, 0.01 * (1 + 1e-7)) / 1e-7, -16 * 0.25 * bend, 1e-4);
            MALLOY_CHECK_NEAR(pump_lift(slow, 0.005), 16 * 0.25 * (1 - std::pow(0.5, bend)), 1e-12);
        }
    }
    { // A pump that the water drives past its curve costs, and gives no work.
        Pipe pump = join(0, 1);
        fit_pump(pump, 1, 0.001);
        PipeWorld world{{100}, kWater, {lake(20), lake(0)}, {pump}};
        MALLOY_CHECK_TRUE(world.step().ok());
        const PipeTally& t = world.pipe_tallies()[0];
        MALLOY_CHECK_TRUE(world.reading()->pipes[0].pump_lift < 0 && t.pump_work == 0 &&
                          t.fitting_heat > 0);
        // Twice the best flow is the last lift of 4/3 m: 998 g (4/3) 0.001 / 0.7.
        const Real last = kWater.density * g * 4 / 3 * 0.001 / pump.pump_efficiency;
        MALLOY_CHECK_NEAR(t.pump_input, 100 * last, 1e-9 * last * 100);
    }
    for (const Real dt :
         {0.01, 1.0, 1e4}) // A tank runs dry, and never below the floor or the mouth.
    {
        PipeWorld world{{dt}, kWater, {tank(5, 0.01, 1, 0.9), lake(0)}, {join(0, 1)}};
        Pipe high = join(0, 1);
        high.from.height = 0.5;
        PipeWorld half{{dt}, kWater, {tank(5, 0.01, 1, 0.9), lake(0)}, {high}};
        for (int i = 0; i < 1000; ++i)
        {
            MALLOY_CHECK_TRUE(world.step().ok() && half.step().ok());
            MALLOY_CHECK_TRUE(world.vessels()[0].level >= 0 && half.vessels()[0].level >= 0.5);
        }
        MALLOY_CHECK_NEAR(world.vessels()[0].level, 0.0, 1e-12);
        MALLOY_CHECK_NEAR(half.vessels()[0].level, 0.5, 1e-12);
        MALLOY_CHECK_TRUE(world.pipe_tallies()[0].starved_heat > 0 &&
                          world.reading()->pipes[0].starved);
    }
    { // It takes what is over 1/1001 of it when it could take it all at once.
        Pipe pipe = join(0, 1, 0.01, 1);
        PipeWorld world{{1000}, kWater, {tank(5, 0.01, 1, 0.9), lake(0)}, {pipe}};
        MALLOY_CHECK_TRUE(world.step().ok());
        MALLOY_CHECK_NEAR(world.vessels()[0].level, 0.9 / 1001, 1e-12);
    }
    { // Over the rim: what comes in goes over, at the height of the rim.
        PipeWorld world{{1}, kWater, {tank(2, 0.5, 1, 1, 0.01)}, {}};
        for (int i = 0; i < 100; ++i)
        {
            MALLOY_CHECK_TRUE(world.step().ok());
        }
        MALLOY_CHECK_NEAR(world.vessels()[0].level, 1.0, 1e-4);
        MALLOY_CHECK_NEAR(world.vessel_tallies()[0].spilled_volume,
                          1 - (world.vessels()[0].level - 1) * 0.5, 1e-12);
        MALLOY_CHECK_NEAR(world.vessel_tallies()[0].spilled_energy, kWater.density * g * 3 * 1,
                          20.0);
        const Real lost = world.vessel_tallies()[0].step_loss;
        // A lower rim lets the rest go in one step, down to 1/1001.
        Vessel cut = world.vessels()[0];
        cut.height = 0.4;
        cut.inflow = 0;
        MALLOY_CHECK_TRUE(world.replace_vessel(0, cut) == StepStatus::Ok);
        MALLOY_CHECK_TRUE(world.step().ok());
        MALLOY_CHECK_NEAR(world.vessels()[0].level, 0.4 + (cut.level - 0.4) / 1001, 1e-12);
        // It fell from where it stood, and not because dt was long.
        MALLOY_CHECK_TRUE(world.vessel_tallies()[0].step_loss == lost);
    }
    { // More is asked of a tank than it holds.
        PipeWorld world{{1}, kWater, {tank(0, 1, 1, 0.5, -0.2)}, {}};
        for (int i = 0; i < 4; ++i)
        {
            MALLOY_CHECK_TRUE(world.step().ok());
        }
        MALLOY_CHECK_NEAR(world.vessel_tallies()[0].inflow_volume, -0.5, 1e-3);
        MALLOY_CHECK_TRUE(world.vessels()[0].level >= 0);
    }
    { // A tap at a junction: all that it asks for from 0.1 m on, a share below,
        // nothing at 0.
        const auto taken = [&](Real head)
        {
            PipeWorld world{{1e9}, kWater, {lake(head), junction(0, -1e-6)}, {join(0, 1, 1, 0.3)}};
            return world.step().ok() ? -world.vessel_tallies()[1].inflow_volume / 1e9 : kNan;
        };
        MALLOY_CHECK_NEAR(taken(5), 1e-6, 1e-15);
        MALLOY_CHECK_NEAR(taken(0.05), 0.5e-6, 1e-12);
        MALLOY_CHECK_NEAR(taken(-1), 0.0, 1e-15);
    }
    { // The mouth over the water: it falls. What it falls is heat, and no water
        // comes back.
        Pipe pipe = join(0, 1);
        pipe.to.height = 3;
        PipeWorld world{{1e6}, kWater, {lake(5), lake(0)}, {pipe}};
        MALLOY_CHECK_TRUE(world.step().ok());
        const PipeTally& t = world.pipe_tallies()[0];
        MALLOY_CHECK_NEAR(t.fall_heat, kWater.density * g * 3 * t.volume, 1e-9 * t.fall_heat);
        const Real q = oracle::flow_at(kWater, pipe, 2, 1);
        MALLOY_CHECK_NEAR(t.volume / 1e6, q, 1e-5 * q);
        world.replace_vessel(0, lake(-5));
        MALLOY_CHECK_TRUE(world.step().ok());
        MALLOY_CHECK_TRUE(world.pipes()[0].flow == 0);
    }
    { // No pipe, no vessel, and a part that nothing is joined to.
        PipeWorld empty{{1}, kWater, {}, {}};
        MALLOY_CHECK_TRUE(empty.step().ok() && empty.reading() && empty.steady());
        PipeWorld alone{{1}, kWater, {junction(3), junction(0), junction(1, -1)}, {join(0, 1)}};
        MALLOY_CHECK_TRUE(alone.step().ok());
        MALLOY_CHECK_TRUE(alone.pipes()[0].flow == 0 &&
                          alone.vessel_tallies()[2].inflow_volume == 0);
    }
    { // A great rush in one place hides nothing in another: the rest of a tank
        // goes over its rim within a nanosecond, and a tap that is cut off still gets nothing.
        PipeWorld world{{1e-9}, kWater, {tank(0, 10, 1, 4), junction(0, -1e-5)}, {}};
        MALLOY_CHECK_TRUE(world.step().ok());
        MALLOY_CHECK_TRUE(world.vessel_tallies()[1].inflow_volume == 0);
        // So does one that had pressure until now.
        PipeWorld cut{{1e-9}, kWater, {lake(10), junction(0, -1e-12)}, {join(0, 1)}};
        MALLOY_CHECK_TRUE(cut.step().ok() && cut.vessel_tallies()[1].inflow_volume < 0);
        const Real taken = cut.vessel_tallies()[1].inflow_volume;
        Pipe shut = cut.pipes()[0];
        shut.opening = 0;
        MALLOY_CHECK_TRUE(cut.replace_pipe(0, shut) == StepStatus::Ok);
        MALLOY_CHECK_TRUE(cut.add_vessel(tank(0, 10, 1, 4)) == StepStatus::Ok);
        MALLOY_CHECK_TRUE(cut.step().ok());
        MALLOY_CHECK_TRUE(cut.vessel_tallies()[1].inflow_volume == taken);
    }
    { // Water is pressed into a dead end. There is no answer, and nothing has
        // changed.
        Pipe shut = join(0, 1);
        shut.opening = 0;
        PipeWorld world{{1}, kWater, {lake(0), junction(0, 0.001)}, {shut}};
        const PipeWorld before = world;
        MALLOY_CHECK_TRUE(world.step().status == StepStatus::InvalidState);
        MALLOY_CHECK_TRUE(same_world(world, before) && !world.reading() && !world.steady());
        MALLOY_CHECK_TRUE(world.trapped_junction() == std::size_t{1});
        // Two that would each fit, into one that cannot take both.
        Pipe there = join(0, 2);
        there.one_way = true;
        Pipe too = join(1, 2);
        too.one_way = true;
        PipeWorld full{{1},
                       kWater,
                       {junction(0, 0.001), junction(0, 0.0015), junction(0, -0.002)},
                       {there, too}};
        MALLOY_CHECK_TRUE(full.trapped_junction() &&
                          full.step().status == StepStatus::InvalidState);
        MALLOY_CHECK_TRUE(full.replace_vessel(2, junction(0, -0.0025)) == StepStatus::Ok);
        MALLOY_CHECK_TRUE(!full.trapped_junction() && full.step().ok());
        // The first has two ways out and the second has one. What the first sent into the only way
        // of the second has to be sent elsewhere.
        const auto one_way = [](std::size_t from, std::size_t to)
        {
            Pipe pipe = join(from, to);
            pipe.one_way = true;
            return pipe;
        };
        const Vessel gives = junction(0, 0.001);
        const Vessel takes = junction(0, -0.001);
        PipeWorld shared{{1},
                         kWater,
                         {gives, gives, takes, takes},
                         {one_way(0, 2), one_way(0, 3), one_way(1, 2)}};
        MALLOY_CHECK_TRUE(!shared.trapped_junction() && shared.step().ok());
        // But not twice: here a third wants it too.
        PipeWorld three{{1},
                        kWater,
                        {gives, gives, gives, takes, takes},
                        {one_way(0, 3), one_way(0, 4), one_way(1, 3), one_way(2, 3)}};
        MALLOY_CHECK_TRUE(three.trapped_junction() && !three.step().ok());
        // A crack is enough.
        shut.opening = 0.01;
        MALLOY_CHECK_TRUE(world.replace_pipe(0, shut) == StepStatus::Ok);
        MALLOY_CHECK_TRUE(world.step().ok());
        MALLOY_CHECK_NEAR(world.pipe_tallies()[0].volume, -0.001, 1e-15);
        MALLOY_CHECK_TRUE(!world.trapped_junction());
    }
    return 0;
}

// Where the law of a pipe changes from one kind to the next.
int corners()
{
    { // A valve half shut costs what Weisbach says, and a nozzle only narrows the
        // way out.
        Pipe valve = join(0, 1);
        valve.wall_friction = 0;
        valve.opening = 0.5;
        valve.jet_diameter = 0.05;
        const Real K = std::pow(1 / (0.5 * (0.63 + 0.37 * 0.125)) - 1, 2);
        for (const Real head : {3.0, -3.0})
        {
            const PipeWorld world{{1},
                                  kWater,
                                  {lake(head), lake(0)},
                                  {[&]
                                   {
                                       Pipe p = valve;
                                       p.from.height = p.to.height = -9;
                                       return p;
                                   }()}};
            const Real exits = K + (head > 0 ? 16 : 1);
            const Real q = std::copysign(area(0.1) * std::sqrt(2 * g * 3 / exits), head);
            MALLOY_CHECK_NEAR(world.steady()->pipes[0].flow, q, 1e-9 * std::abs(q));
        }
    }
    { // A cut-off pair with a trace of a flow between them, in a step of a day:
        // the valve has the same head on both sides, and has to be found shut.
        Pipe open = join(0, 1, 33, 0.08);
        open.flow = 4e-17;
        Pipe valve = join(0, 1, 7.5, 0.005);
        valve.one_way = true;
        valve.flow = 3e-21;
        PipeWorld world{{8e4}, kWater, {junction(16), junction(14)}, {open, valve}};
        MALLOY_CHECK_TRUE(world.step().ok());
        MALLOY_CHECK_NEAR(world.pipes()[0].flow, 0.0, 1e-17);
    }
    { // Flows too small for their square to be written down, with and without
        // viscosity.
        for (const Real viscosity : {0.0, 1e-3})
        {
            PipeSettings other = kWater;
            other.viscosity = viscosity;
            Pipe pipe = join(0, 1, 83, 0.037);
            pipe.flow = 7e-167;
            PipeWorld world{{0.005}, other, {tank(2.5, 1, 1, 0.5), tank(2.5, 1, 1, 0.5)}, {pipe}};
            for (int i = 0; i < 3; ++i)
            {
                MALLOY_CHECK_TRUE(world.step().ok() && std::abs(world.pipes()[0].flow) < 1e-15);
            }
        }
    }
    return 0;
}

// --- Measures ---

int measures()
{
    const Real weight = kWater.density * g;
    MALLOY_CHECK_NEAR(pressure_at_depth(kWater, 10), 998.2071 * 9.80665 * 10, 1e-9);
    MALLOY_CHECK_NEAR(suction_limit(kWater), (101325.0 - 2339) / weight, 1e-12);
    MALLOY_CHECK_NEAR(hoop_stress(5e5, 0.1, 0.002), 1.25e7, 1e-6);

    // An upright gate from the surface down: w g b h^2 / 2, two thirds of the way down.
    const WallPush gate = wall_push(kWater, 0, 3, 2).value();
    MALLOY_CHECK_NEAR(gate.force, weight * 2 * 9 / 2, 1e-9);
    MALLOY_CHECK_NEAR(gate.along, 2.0, 1e-14);
    // A leaning one, by adding up 100,000 strips.
    const WallPush leaning = wall_push(kWater, 1, 3, 2, 0.5).value();
    Real force = 0;
    Real turn = 0;
    for (int i = 0; i < 100000; ++i)
    {
        const Real along = 3 * (i + 0.5) / 100000;
        const Real push = weight * (1 + along * std::cos(0.5)) * 2 * 3 / 100000;
        force += push;
        turn += push * along;
    }
    MALLOY_CHECK_NEAR(leaning.force, force, 1e-9 * force);
    MALLOY_CHECK_NEAR(leaning.along, turn / force, 1e-9);
    // Lying flat under 2 m, then a lid that leans over, then out of the water.
    MALLOY_CHECK_NEAR(wall_push(kWater, 2, 1, 1, oracle::kPi / 2)->force, weight * 2, 1e-9);
    MALLOY_CHECK_NEAR(wall_push(kWater, 2, 1, 1, 2)->force, weight * (2 + std::cos(2.0) / 2), 1e-9);
    MALLOY_CHECK_FALSE(wall_push(kWater, 0.1, 1, 1, 3).has_value());
    for (const Real bad : {kNan, -1.0, kInfinity})
    {
        MALLOY_CHECK_FALSE(wall_push(kWater, bad, 1, 1).has_value());
        MALLOY_CHECK_FALSE(wall_push(kWater, 1, bad, 1).has_value());
        MALLOY_CHECK_FALSE(wall_push(kWater, 1, 1, bad).has_value());
    }
    MALLOY_CHECK_FALSE(wall_push(kWater, 1, 1, 1, kNan).has_value());

    Pipe pipe = join(0, 1, 10, 0.05);
    pipe.jet_diameter = 0.025;
    const Real q = area(0.05) * 1.5;
    MALLOY_CHECK_NEAR(pipe.bore(), area(0.05), 1e-17);
    MALLOY_CHECK_NEAR(flow_speed(pipe, -q), -1.5, 1e-14);
    MALLOY_CHECK_NEAR(jet_speed(pipe, q), 6.0, 1e-13);
    MALLOY_CHECK_NEAR(jet_force(kWater, q, 6), kWater.density * q * 6, 1e-12);
    MALLOY_CHECK_NEAR(reynolds_number(kWater, pipe, -q),
                      kWater.density * 1.5 * 0.05 / kWater.viscosity, 1e-9);
    MALLOY_CHECK_NEAR(hammer_pressure(kWater, 2), kWater.density * 2 * 1480, 1e-6);
    MALLOY_CHECK_NEAR(hammer_pressure(kWater, -2, 1000), -kWater.density * 2 * 1000, 1e-6);

    MALLOY_CHECK_EQ(valve_loss(1), 0.0);
    MALLOY_CHECK_TRUE(std::isinf(valve_loss(0)));
    // Weisbach: the stream through half the bore narrows to 0.63 + 0.37 / 8 of that.
    MALLOY_CHECK_NEAR(valve_loss(0.5), std::pow(1 / (0.5 * (0.63 + 0.37 * 0.125)) - 1, 2), 1e-13);

    Pipe pump = join(0, 1);
    fit_pump(pump, 30, 0.01);
    pump.pump_speed = 0.8;
    MALLOY_CHECK_NEAR(pump_lift(pump, 0.01), 0.64 * 40 - 10, 1e-12);
    // Three points: 40 m, then 35 m and 0 m at 10 and 20 L/s go with the cube.
    MALLOY_CHECK_TRUE(fit_pump(pump, 40, {0.01, 35}, {0.02, 0}));
    MALLOY_CHECK_NEAR(pump.pump_exponent, 3.0, 1e-12);
    MALLOY_CHECK_NEAR(pump.pump_flow, 0.02, 1e-15);
    MALLOY_CHECK_NEAR(pump_lift(pump, 0.01), 0.64 * 40 - 5 / 0.8,
                      1e-12); // by the laws of likeness
    MALLOY_CHECK_NEAR(pump_lift(pump, 0.008), 0.64 * 35, 1e-12);
    const Pipe fitted = pump;
    MALLOY_CHECK_FALSE(fit_pump(pump, 40, {0.01, 41}, {0.02, 0}));
    MALLOY_CHECK_FALSE(fit_pump(pump, 40, {0.01, 20}, {0.02, 10})); // bends up
    MALLOY_CHECK_FALSE(fit_pump(pump, 40, {0.02, 35}, {0.01, 0}));
    MALLOY_CHECK_FALSE(fit_pump(pump, kNan, {0.01, 35}, {0.02, 0}));
    MALLOY_CHECK_TRUE(same_pipes({pump}, {fitted}));
    MALLOY_CHECK_EQ(pump_lift(pipe, 0.01), 0.0);

    const std::vector<Vessel> vessels{tank(2, 0.5, 3, 1.5), lake(7), junction(3)};
    MALLOY_CHECK_NEAR(stored_volume(vessels), 0.75, 1e-15);
    MALLOY_CHECK_NEAR(potential_energy(kWater, vessels), weight * 0.5 * (3.5 * 3.5 - 2 * 2) / 2,
                      1e-9);

    const Pipe through = hole({0, 0}, {kOutside, 0}, 0.02, 0.6);
    PipeWorld world{{1e6}, kWater, {lake(2)}, {through}};
    MALLOY_CHECK_TRUE(world.step().ok());
    const PipeReading r = world.reading()->pipes[0];
    MALLOY_CHECK_NEAR(r.flow, 0.6 * area(0.02) * std::sqrt(2 * g * 2), 1e-8 * r.flow);
    MALLOY_CHECK_NEAR(jet_speed(through, r.flow), std::sqrt(2 * g * 2), 1e-7);
    // Between two waters it is the same hole from both sides.
    for (const bool forwards : {true, false})
    {
        const Pipe between = hole({0, 0}, {1, 0}, 0.02, 0.6);
        PipeWorld two{{1e6}, kWater, {lake(forwards ? 3 : 2), lake(forwards ? 2 : 3)}, {between}};
        const Real flow = two.steady()->pipes[0].flow;
        MALLOY_CHECK_NEAR(flow, (forwards ? 1 : -1) * 0.6 * area(0.02) * std::sqrt(2 * g),
                          1e-8 * r.flow);
    }
    MALLOY_CHECK_TRUE(!hole({0, 0}, {kOutside, 0}, 0.02, 0).is_valid() &&
                      !hole({0, 0}, {1, 0}, 0.02, 1.1).is_valid());
    const Pipe drilled = drill({lake(1), tank(10, 1, 3, 2)}, 1, 0.5, 0.01);
    MALLOY_CHECK_TRUE(drilled.from.vessel == 1 && drilled.from.height == 0.5 &&
                      drilled.to.vessel == kOutside && drilled.to.height == 10.5);
    // A new curve forgets where the old pump was at its best.
    Pipe twice;
    fit_pump(twice, 10, 0.001);
    MALLOY_CHECK_TRUE(fit_pump(twice, 50, {0.01, 40}, {0.02, 15}) && twice.is_valid());
    return 0;
}

int friction()
{
    for (const Real rough : {0.0, 1e-6, 1e-3, 0.05})
    {
        for (const Real re : {0.5, 100.0, 1999.0, 2001.0, 2500.0, 3999.0, 4001.0, 1e5, 1e7, 1e9})
        {
            const Real f = oracle::friction(re, rough);
            MALLOY_CHECK_NEAR(friction_factor(re, rough), f, 1e-9 * f);
            // Its slope, by taking the difference across a small piece.
            const detail::Curve curve = detail::friction(re, rough);
            const Real h = 1e-5 * re;
            const Real slope =
                (friction_factor(re + h, rough) - friction_factor(re - h, rough)) / (2 * h);
            MALLOY_CHECK_NEAR(curve.value, f, 1e-9 * f);
            MALLOY_CHECK_NEAR(curve.slope, slope, 2e-5 * std::abs(slope) + 1e-10 * f / re / 1e-5);
        }
        // No jump and no corner at 2000 and 4000.
        for (const Real re : {2000.0, 4000.0})
        {
            const detail::Curve below = detail::friction(re * (1 - 1e-12), rough);
            const detail::Curve above = detail::friction(re * (1 + 1e-12), rough);
            MALLOY_CHECK_NEAR(below.value, above.value, 1e-10 * above.value);
            MALLOY_CHECK_NEAR(below.slope, above.slope, 1e-8 * std::abs(above.slope));
        }
        // The loss always rises with the flow, so there is one answer.
        Pipe pipe = join(0, 1);
        pipe.roughness = rough * pipe.diameter;
        const detail::Resistance law{kWater, pipe, true, false};
        for (Real y = 1e-6; y < 10; y *= 1.02)
        {
            MALLOY_CHECK_TRUE(law.total(y).slope > 0);
            const Real push = 7 * y + law.total(y).value;
            MALLOY_CHECK_NEAR(law.flow_for(7, push, 0), y, 1e-14 * y);
            MALLOY_CHECK_NEAR(law.flow_for(7, push, 1000 * y), y, 1e-14 * y);
        }
    }
    // Without viscosity only the bumps are left. Smooth walls then cost nothing.
    MALLOY_CHECK_NEAR(friction_factor(kInfinity, 1e-3), std::pow(2 * std::log10(3700.0), -2),
                      1e-14);
    MALLOY_CHECK_EQ(friction_factor(kInfinity, 0), 0.0);
    return 0;
}

int water()
{
    for (const Real bad : {-0.1, 99.98, kNan, kInfinity})
    {
        MALLOY_CHECK_FALSE(water_at(bad).has_value());
    }
    Real last = kInfinity;
    for (int celsius = 0; celsius < 100; ++celsius)
    {
        const PipeSettings w = water_at(celsius).value();
        MALLOY_CHECK_TRUE(w.is_valid() && w.viscosity < last && w.gravity == g);
        last = w.viscosity;
    }
    MALLOY_CHECK_TRUE(water_at(4)->density > water_at(3)->density &&
                      water_at(4)->density > water_at(5)->density);
    // The defaults are those of 20 C.
    const PipeSettings w = water_at(20).value();
    MALLOY_CHECK_NEAR(w.density, kWater.density, 1e-3);
    MALLOY_CHECK_NEAR(w.viscosity, kWater.viscosity, 1e-7);
    MALLOY_CHECK_NEAR(w.vapor_pressure, kWater.vapor_pressure, 0.5);
    return 0;
}

// --- Reading ---

int reading()
{
    // A pipe over a hill, out of a tank: the pressures in it, by hand.
    Pipe up = join(0, 1, 30, 0.05);
    Pipe down = join(1, 2, 40, 0.05);
    up.from.height = 0.5;
    down.loss = 2;
    PipeWorld world{{0.01}, kWater, {tank(3, 100, 5, 1), junction(6), lake(0)}, {up, down}};
    for (int i = 0; i < 3000; ++i)
    {
        MALLOY_CHECK_TRUE(world.step().ok());
    }
    PipeWorld twin = world;
    const Reading r = world.reading().value();
    MALLOY_CHECK_TRUE(same_world(world, twin));
    const Real before = world.pipe_tallies()[0].volume;
    MALLOY_CHECK_TRUE(world.step().ok());
    MALLOY_CHECK_NEAR(world.pipe_tallies()[0].volume - before, r.pipes[0].flow * 0.01, 1e-13);
    MALLOY_CHECK_TRUE(same_bits(world.heads()[1], r.vessels[1].head));

    const Real weight = kWater.density * g;
    const Real q = r.pipes[0].flow;
    const Real v = q / area(0.05);
    const Real speed_head = v * v / (2 * g);
    MALLOY_CHECK_NEAR(r.pipes[1].flow, q, 1e-14);
    MALLOY_CHECK_NEAR(r.pipes[0].speed, v, 1e-12);
    MALLOY_CHECK_NEAR(r.pipes[0].reynolds, kWater.density * v * 0.05 / kWater.viscosity, 1e-6);
    MALLOY_CHECK_NEAR(r.pipes[0].friction, oracle::friction(r.pipes[0].reynolds, 0), 1e-10);
    MALLOY_CHECK_NEAR(r.pipes[0].wall_loss, oracle::loss(kWater, up, q), 1e-9);
    MALLOY_CHECK_NEAR(r.pipes[1].fitting_loss, 3 * speed_head, 1e-12);
    MALLOY_CHECK_NEAR(r.vessels[0].pressure, weight * (r.vessels[0].head - 3), 1e-6);
    MALLOY_CHECK_NEAR(r.vessels[1].pressure, weight * (r.vessels[1].head - 6), 1e-6);
    MALLOY_CHECK_NEAR(r.pipes[0].pressure_from, weight * (r.vessels[0].head - 3.5 - speed_head),
                      1e-6);
    MALLOY_CHECK_NEAR(r.pipes[0].pressure_to, weight * (r.vessels[1].head - 6 - speed_head), 1e-6);
    MALLOY_CHECK_NEAR(r.pipes[1].pressure_from, r.pipes[0].pressure_to, 1e-6);
    MALLOY_CHECK_NEAR(r.pipes[1].pressure_to, 0.0,
                      1e-6); // as in the lake where it comes out
    MALLOY_CHECK_TRUE(r.pipes[0].pressure_to < 0 && !r.pipes[0].boils && !r.pipes[0].starved);
    // At rest in the same place, as the tanks are now.
    const Reading rest = world.steady().value();
    MALLOY_CHECK_NEAR(rest.pipes[0].flow, q, 1e-5 * q);
    MALLOY_CHECK_NEAR(rest.vessels[0].pressure, weight * world.vessels()[0].level, 1e-6);
    MALLOY_CHECK_NEAR(rest.pipes[0].pressure_from, r.pipes[0].pressure_from, 1.0);

    // Higher than the air can push it: real water would tear.
    MALLOY_CHECK_TRUE(world.replace_vessel(1, junction(16)) == StepStatus::Ok);
    MALLOY_CHECK_TRUE(world.reading()->pipes[0].boils && world.reading()->pipes[1].boils);
    // It is the vapor that does it, a quarter of a meter before there is no pressure at all.
    const Real bare = kWater.air_pressure / weight;
    for (const Real over : {0.1, 0.3})
    {
        Pipe hanging = join(1, 0);
        hanging.to.height = -1;
        const PipeWorld still{{1}, kWater, {lake(0), junction(bare - over)}, {hanging}};
        MALLOY_CHECK_TRUE(still.steady()->pipes[0].boils == (over < 0.2));
    }
    return 0;
}

// --- Changes between steps (ADR 0020) ---

PipeWorld town()
{
    Pipe pump = join(0, 1, 20, 0.1);
    fit_pump(pump, 20, 0.01);
    pump.from.height = -1;
    return PipeWorld{{0.05},
                     kWater,
                     {lake(0), junction(1), tank(8, 2, 3, 1), junction(2, -0.001)},
                     {pump, join(1, 2), join(2, 3), hole({2, 0}, {kOutside, 8}, 0.01)}};
}

// Hands `change` something wrong and looks whether anything moved.
template <class Change> bool refuses(Change&& change)
{
    PipeWorld world = town();
    world.step();
    const PipeWorld before = world;
    const bool refused = !change(world);
    PipeWorld twin = before;
    return refused && same_world(world, before) && world.step().ok() && twin.step().ok() &&
           same_world(world, twin);
}

int changes()
{
    const auto ok = [](StepStatus status) { return status == StepStatus::Ok; };
    PipeWorld world = town();
    for (int i = 0; i < 20; ++i)
    {
        MALLOY_CHECK_TRUE(world.step().ok());
    }
    const PipeWorld before = world;

    // Nothing but the one thing changes, and the tallies and the tick go on.
    MALLOY_CHECK_TRUE(ok(world.add_vessel(tank(0, 1, 1, 0))));
    MALLOY_CHECK_TRUE(ok(world.add_pipe(join(4, 1))));
    MALLOY_CHECK_EQ(world.tick_count(), before.tick_count());
    MALLOY_CHECK_TRUE(world.pipe_tallies().size() == 5 &&
                      same_bits(world.pipe_tallies()[4], PipeTally{}));
    MALLOY_CHECK_TRUE(world.vessel_tallies().size() == 5 &&
                      same_bits(world.vessel_tallies()[4], VesselTally{}));
    MALLOY_CHECK_TRUE(same_bits(world.pipe_tallies()[0], before.pipe_tallies()[0]));
    MALLOY_CHECK_TRUE(ok(world.remove_pipe(4)) && ok(world.remove_vessel(4)));
    MALLOY_CHECK_TRUE(same_world(world, before));

    // The later ones move down, the ends of the pipes with them.
    MALLOY_CHECK_TRUE(ok(world.remove_pipe(0)) && ok(world.remove_vessel(0)));
    MALLOY_CHECK_TRUE(world.pipes()[0].from.vessel == 0 && world.pipes()[0].to.vessel == 1 &&
                      world.pipes()[2].to.vessel == kOutside);
    MALLOY_CHECK_TRUE(same_bits(world.pipe_tallies()[0], before.pipe_tallies()[1]));
    MALLOY_CHECK_TRUE(same_bits(world.vessel_tallies()[1], before.vessel_tallies()[2]));
    MALLOY_CHECK_TRUE(same_bits(world.heads()[1], before.heads()[2]));
    const Real emptied = world.pipe_tallies()[2].air_volume;
    for (int i = 0; i < 20; ++i)
    {
        MALLOY_CHECK_TRUE(world.step().ok());
    }
    MALLOY_CHECK_TRUE(world.pipe_tallies()[2].air_volume > emptied);

    // A world changed in steps does what one does that is made that way.
    world = before;
    Pipe slower = world.pipes()[0];
    slower.pump_speed = 0.8;
    Vessel open = world.vessels()[3];
    open.inflow = -0.002;
    PipeSettings warm = water_at(60).value();
    MALLOY_CHECK_TRUE(ok(world.replace_pipe(0, slower)) && ok(world.replace_vessel(3, open)) &&
                      ok(world.set_pipe_settings(warm)));
    std::vector<Vessel> vessels = before.vessels();
    std::vector<Pipe> pipes = before.pipes();
    vessels[3] = open;
    pipes[0] = slower;
    PipeWorld made{{0.05}, warm, vessels, pipes};
    for (int i = 0; i < 20; ++i)
    {
        MALLOY_CHECK_TRUE(world.step().ok() && made.step().ok());
        for (std::size_t p = 0; p < pipes.size(); ++p)
        {
            MALLOY_CHECK_NEAR(world.pipes()[p].flow, made.pipes()[p].flow, 1e-13);
        }
    }
    MALLOY_CHECK_TRUE(same_bits(world.pipe_settings(), warm));

    // A pipe is hung somewhere else, and a tank turns into a lake.
    Pipe moved = world.pipes()[2];
    moved.from.vessel = 1;
    Vessel sea = lake(9);
    MALLOY_CHECK_TRUE(world.step().ok() && ok(world.replace_pipe(2, moved)));
    made = PipeWorld{{0.05}, warm, world.vessels(), world.pipes()};
    MALLOY_CHECK_TRUE(world.step().ok() && made.step().ok());
    for (std::size_t p = 0; p < pipes.size(); ++p)
    {
        MALLOY_CHECK_NEAR(world.pipes()[p].flow, made.pipes()[p].flow, 1e-13);
    }
    MALLOY_CHECK_TRUE(ok(world.replace_vessel(2, sea)));
    for (int i = 0; i < 20; ++i)
    {
        MALLOY_CHECK_TRUE(world.step().ok());
    }
    MALLOY_CHECK_TRUE(world.heads()[2] == 9 &&
                      world.pipe_tallies()[2].volume > before.pipe_tallies()[2].volume);

    // A bucket.
    world = before;
    const Real level = world.vessels()[2].level;
    MALLOY_CHECK_TRUE(ok(world.pour(2, 0.5)));
    MALLOY_CHECK_NEAR(world.vessels()[2].level, level + 0.25, 1e-15);
    MALLOY_CHECK_NEAR(world.vessel_tallies()[2].inflow_volume, 0.5, 1e-15);
    const books::Books a = books::of(before);
    const books::Books b = books::of(world);
    MALLOY_CHECK_NEAR(b.energy.held - a.energy.held, b.energy.in - a.energy.in, 1e-9);
    MALLOY_CHECK_TRUE(ok(world.pour(2, -2 * world.vessels()[2].level)) &&
                      world.vessels()[2].level == 0);

    // One value at a time leaves the flow alone.
    world = before;
    const Real running = world.pipes()[0].flow;
    MALLOY_CHECK_TRUE(ok(world.set_opening(0, 0.5)) && ok(world.set_pump_speed(0, 0.7)) &&
                      ok(world.set_inflow(3, -0.001)));
    MALLOY_CHECK_TRUE(world.pipes()[0].opening == 0.5 && world.pipes()[0].pump_speed == 0.7 &&
                      world.pipes()[0].flow == running);
    MALLOY_CHECK_TRUE(world.vessels()[3].inflow == -0.001);

    // All that has to be refused, with nothing changed.
    const std::vector<std::pair<const char*, bool>> refused{
        {"vessel", refuses([&](PipeWorld& w) { return ok(w.add_vessel(tank(0, 0, 1, 0))); })},
        {"vessel",
         refuses([&](PipeWorld& w) { return ok(w.replace_vessel(2, tank(0, 1, 1, -1))); })},
        {"vessel index", refuses([&](PipeWorld& w) { return ok(w.replace_vessel(4, lake(0))); })},
        {"vessel in use", refuses([&](PipeWorld& w) { return ok(w.remove_vessel(1)); })},
        {"vessel index", refuses([&](PipeWorld& w) { return ok(w.remove_vessel(4)); })},
        {"lake to junction",
         refuses([&](PipeWorld& w) { return ok(w.replace_vessel(0, junction(0))); })},
        {"pipe", refuses([&](PipeWorld& w) { return ok(w.add_pipe(join(0, 1, 0))); })},
        {"pipe end", refuses([&](PipeWorld& w) { return ok(w.add_pipe(join(0, 4))); })},
        {"pipe end", refuses([&](PipeWorld& w) { return ok(w.replace_pipe(0, join(4, 0))); })},
        {"pipe index", refuses([&](PipeWorld& w) { return ok(w.replace_pipe(4, join(0, 1))); })},
        {"pipe index", refuses([&](PipeWorld& w) { return ok(w.remove_pipe(4)); })},
        {"settings", refuses([&](PipeWorld& w) { return ok(w.set_pipe_settings({0})); })},
        {"bucket", refuses([&](PipeWorld& w) { return ok(w.pour(1, 1)); })},
        {"bucket", refuses([&](PipeWorld& w) { return ok(w.pour(4, 1)); })},
        {"bucket", refuses([&](PipeWorld& w) { return ok(w.pour(2, -100)); })},
        {"bucket", refuses([&](PipeWorld& w) { return ok(w.pour(2, kNan)); })},
        {"valve", refuses([&](PipeWorld& w) { return ok(w.set_opening(0, 1.5)); })},
        {"valve index", refuses([&](PipeWorld& w) { return ok(w.set_opening(4, 1)); })},
        {"pump", refuses([&](PipeWorld& w) { return ok(w.set_pump_speed(0, -1)); })},
        {"pump index", refuses([&](PipeWorld& w) { return ok(w.set_pump_speed(4, 1)); })},
        {"demand on a lake", refuses([&](PipeWorld& w) { return ok(w.set_inflow(0, 1)); })},
        {"demand index", refuses([&](PipeWorld& w) { return ok(w.set_inflow(4, 1)); })},
    };
    for (const auto& [what, good] : refused)
    {
        if (!good)
        {
            std::cerr << "not refused, or not whole: " << what << '\n';
            return 1;
        }
    }
    return 0;
}

// --- Malformed ---

int malformed()
{
    const auto vessel_is_bad = [](auto&& spoil)
    {
        Vessel vessel = tank(0, 1, 2, 1);
        spoil(vessel);
        PipeWorld world{{0.01}, kWater, {vessel, lake(0)}, {}};
        return !vessel.is_valid() && world.validate() == StepStatus::InvalidState &&
               world.step().status == StepStatus::InvalidState && !world.reading() &&
               !world.steady() && world.tick_count() == 0;
    };
    for (const Real bad : {kNan, kInfinity, -kInfinity})
    {
        MALLOY_CHECK_TRUE(vessel_is_bad([&](Vessel& n) { n.elevation = bad; }));
        MALLOY_CHECK_TRUE(vessel_is_bad([&](Vessel& n) { n.inflow = bad; }));
        MALLOY_CHECK_TRUE(vessel_is_bad([&](Vessel& n) { n.area = bad; }));
        MALLOY_CHECK_TRUE(vessel_is_bad([&](Vessel& n) { n.height = bad; }));
        MALLOY_CHECK_TRUE(vessel_is_bad([&](Vessel& n) { n.level = bad; }));
    }
    MALLOY_CHECK_TRUE(vessel_is_bad([](Vessel& n) { n.area = 0; }));
    MALLOY_CHECK_TRUE(vessel_is_bad([](Vessel& n) { n.height = 0; }));
    MALLOY_CHECK_TRUE(vessel_is_bad([](Vessel& n) { n.level = -1e-9; }));
    MALLOY_CHECK_TRUE(vessel_is_bad([](Vessel& n) { n.kind = VesselKind::Junction; }));
    MALLOY_CHECK_TRUE(vessel_is_bad([](Vessel& n) { n = lake(0), n.inflow = 1; }));
    MALLOY_CHECK_TRUE(vessel_is_bad([](Vessel& n) { n = junction(0), n.level = 1; }));
    MALLOY_CHECK_TRUE(tank(0, 1, 2, 3).is_valid()); // it spills

    const auto pipe_is_bad = [](auto&& spoil)
    {
        Pipe pipe = join(0, 1);
        spoil(pipe);
        PipeWorld world{{0.01}, kWater, {tank(0, 1, 2, 1), lake(0), junction(0)}, {pipe}};
        return world.validate() == StepStatus::InvalidState &&
               world.step().status == StepStatus::InvalidState && !world.reading() &&
               !world.steady();
    };
    for (const Real bad : {kNan, kInfinity, -kInfinity, -1.0})
    {
        MALLOY_CHECK_TRUE(pipe_is_bad([&](Pipe& p) { p.length = bad; }));
        MALLOY_CHECK_TRUE(pipe_is_bad([&](Pipe& p) { p.diameter = bad; }));
        MALLOY_CHECK_TRUE(pipe_is_bad([&](Pipe& p) { p.roughness = bad; }));
        MALLOY_CHECK_TRUE(pipe_is_bad([&](Pipe& p) { p.wall_friction = bad; }));
        MALLOY_CHECK_TRUE(pipe_is_bad([&](Pipe& p) { p.loss = bad; }));
        MALLOY_CHECK_TRUE(pipe_is_bad([&](Pipe& p) { p.opening = bad; }));
        MALLOY_CHECK_TRUE(pipe_is_bad([&](Pipe& p) { p.jet_diameter = bad; }));
        MALLOY_CHECK_TRUE(pipe_is_bad([&](Pipe& p) { p.pump_head = bad; }));
        MALLOY_CHECK_TRUE(pipe_is_bad([&](Pipe& p) { p.pump_flow = bad; }));
        MALLOY_CHECK_TRUE(pipe_is_bad([&](Pipe& p) { p.pump_speed = bad; }));
        MALLOY_CHECK_TRUE(pipe_is_bad([&](Pipe& p) { p.pump_exponent = bad; }));
        MALLOY_CHECK_TRUE(pipe_is_bad([&](Pipe& p) { p.pump_best_flow = bad; }));
        MALLOY_CHECK_TRUE(pipe_is_bad([&](Pipe& p) { p.pump_efficiency = bad; }));
        MALLOY_CHECK_TRUE(pipe_is_bad([&](Pipe& p) { p.from.height = bad; }));
        MALLOY_CHECK_TRUE(bad == -1.0 || pipe_is_bad([&](Pipe& p) { p.to.height = bad; }));
        MALLOY_CHECK_TRUE(bad == -1.0 || pipe_is_bad([&](Pipe& p) { p.flow = bad; }));
    }
    MALLOY_CHECK_TRUE(pipe_is_bad([](Pipe& p) { p.length = 0; }));
    MALLOY_CHECK_TRUE(pipe_is_bad([](Pipe& p) { p.diameter = 1e-200; }));
    MALLOY_CHECK_TRUE(pipe_is_bad([](Pipe& p) { p.roughness = 0.0051; }));
    MALLOY_CHECK_TRUE(pipe_is_bad([](Pipe& p) { p.opening = 1.01; }));
    MALLOY_CHECK_TRUE(pipe_is_bad([](Pipe& p) { p.opening = 1e-200; }));
    MALLOY_CHECK_TRUE(pipe_is_bad([](Pipe& p) { p.jet_diameter = 0.11; }));
    MALLOY_CHECK_TRUE(pipe_is_bad([](Pipe& p) { p.pump_head = 1; })); // and no flow
    MALLOY_CHECK_TRUE(pipe_is_bad([](Pipe& p) { p.pump_efficiency = 0; }));
    MALLOY_CHECK_TRUE(pipe_is_bad([](Pipe& p) { p.pump_exponent = 0.9; }));
    MALLOY_CHECK_TRUE(pipe_is_bad([](Pipe& p) { fit_pump(p, 1, 1), p.pump_best_flow = 0.9; }));
    MALLOY_CHECK_TRUE(pipe_is_bad([](Pipe& p) { p.pump_efficiency = 1.1; }));
    MALLOY_CHECK_TRUE(pipe_is_bad([](Pipe& p) { p.one_way = true, p.flow = -1e-9; }));
    MALLOY_CHECK_TRUE(pipe_is_bad([](Pipe& p) { p.to.vessel = 0; })); // into itself
    MALLOY_CHECK_TRUE(pipe_is_bad([](Pipe& p) { p.from.vessel = p.to.vessel = kOutside; }));
    MALLOY_CHECK_TRUE(pipe_is_bad([](Pipe& p) { p.to.vessel = 3; })); // there is none
    MALLOY_CHECK_TRUE(pipe_is_bad([](Pipe& p) { p.to = {2, 0.1}; })); // a junction has no height
    MALLOY_CHECK_TRUE(pipe_is_bad([](Pipe& p) { p.to.vessel = 2, p.jet_diameter = 0.05; }));

    for (const Real bad : {kNan, kInfinity, -1.0})
    {
        for (const auto field :
             {&PipeSettings::gravity, &PipeSettings::density, &PipeSettings::viscosity,
              &PipeSettings::vapor_pressure, &PipeSettings::air_pressure})
        {
            PipeSettings other = kWater;
            other.*field = bad;
            MALLOY_CHECK_TRUE((PipeWorld{{0.01}, other, {lake(0)}, {}}.step().status) ==
                              StepStatus::InvalidSettings);
        }
        MALLOY_CHECK_TRUE((PipeWorld{{bad}, kWater, {lake(0)}, {}}.step().status) ==
                          StepStatus::InvalidSettings);
    }
    PipeWorld still{{0}, kWater, {lake(0)}, {}};
    MALLOY_CHECK_TRUE(still.step().status == StepStatus::InvalidSettings &&
                      still.tick_count() == 0 && still.elapsed_time() == 0);

    // Numbers that are fine one by one and too large together.
    PipeWorld huge{
        {1e-300}, kWater, {tank(1e150, 1e-9, 1e3, 1), lake(-1e150)}, {join(0, 1, 1e-3, 1)}};
    const PipeWorld before = huge;
    if (!huge.step().ok())
    {
        MALLOY_CHECK_TRUE(same_world(huge, before));
    }
    for (const Pipe& pipe : huge.pipes())
    {
        MALLOY_CHECK_TRUE(std::isfinite(pipe.flow));
    }
    return 0;
}

// What a step costs is counted, the same each time, and a hopeless liquid costs far more.
int work_is_counted()
{
    const auto two_tanks = [](const PipeSettings& liquid)
    {
        Vessel high;
        high.area = 1;
        high.height = 1;
        high.level = 0.7;
        Vessel low = high;
        low.level = 0.5;
        Pipe pipe;
        pipe.length = 2;
        pipe.diameter = 0.1;
        pipe.from = {0, 0.0};
        pipe.to = {1, 0.0};
        return PipeWorld{{1.0 / 60}, liquid, {high, low}, {pipe}};
    };
    PipeWorld world = two_tanks({});
    PipeWorld again = world;
    MALLOY_CHECK_EQ(world.last_work(), std::uint64_t{0});
    for (int i = 0; i < 100; ++i)
    {
        MALLOY_CHECK_TRUE(world.step().ok() && again.step().ok());
        MALLOY_CHECK_TRUE(world.last_work() > 100 && world.last_work() < 20000);
        MALLOY_CHECK_EQ(world.last_work(), again.last_work());
    }
    PipeSettings thick;
    thick.viscosity = 1e300;
    PipeWorld hopeless = two_tanks(thick);
    hopeless.step();
    MALLOY_CHECK_TRUE(hopeless.last_work() > 1000 * world.last_work());
    return 0;
}
} // namespace

int pipe_accuracy_tests();                            // in pipe_accuracy_tests.cpp
int pipe_books_tests(int worlds, std::uint64_t from); // in pipe_books_tests.cpp

// Arguments, both for a longer search of random networks: how many of each kind, and where the
// seeds begin.
int main(int argc, char** argv)
{
    int failed = 0;
    for (const auto test : {step_by_hand, never_rings, junctions_settle, a_row_settles,
                            a_small_tank_settles, loose_parts_rest, limits, corners, measures,
                            friction, water, reading, changes, malformed, work_is_counted,
                            pipe_accuracy_tests})
    {
        failed += test();
    }
    const int worlds = argc > 1 ? std::atoi(argv[1]) : 150;
    const std::uint64_t from = argc > 2 ? 1000000000 * std::strtoull(argv[2], nullptr, 10) : 0;
    failed += pipe_books_tests(worlds, from);
    if (failed == 0)
    {
        std::cout << "malloy_pipes_tests passed\n";
    }
    return failed == 0 ? 0 : 1;
}
