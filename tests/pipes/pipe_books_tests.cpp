// Thousands of random networks, each changed at random while it runs: with shut valves, mouths
// that fall dry, spills, one-way pipes, pumps, parts that are cut off, and steps from a
// nanosecond to thirty years.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <vector>

#include "pipes/books.hpp"
#include "pipes/random_worlds.hpp"
#include "test_check.hpp"
#include "world_changes.hpp"
#include <malloy/pipes/detail/solver.hpp>

namespace
{
using malloy::sim_core::StepStatus;
using namespace random_worlds;
using world_changes::same_bits;

constexpr Real kRounding = 1e-11; // of all that went through the books

struct Worst
{
    long steps{0};
    Real volume{0.0};
    Real energy{0.0};
    Real loss{0.0}; // the furthest below 0
};

Real off(const books::Account& before, const books::Account& after, Real least)
{
    const Real size = std::abs(before.held) + std::abs(after.held) + after.turned + least;
    return std::abs((after.held - before.held) - (after.in - before.in)) / size;
}

// What a step may never do, whatever the world.
int check_world(const PipeWorld& world, Real energy, Worst& worst)
{
    for (const Vessel& vessel : world.vessels())
    {
        MALLOY_CHECK_TRUE(vessel.level >= Real{0});
    }
    for (const Pipe& pipe : world.pipes())
    {
        MALLOY_CHECK_TRUE(!pipe.is_one_way() || pipe.flow >= Real{0});
        MALLOY_CHECK_TRUE(pipe.opening > Real{0} || pipe.flow == Real{0});
    }
    for (const PipeTally& t : world.pipe_tallies())
    {
        for (const Real loss :
             {t.pump_work, t.pump_input - t.pump_work, t.wall_heat, t.fitting_heat, t.fall_heat,
              t.starved_heat, t.jet_energy, t.stopped_energy, t.step_loss})
        {
            worst.loss = std::min(worst.loss, loss / energy);
        }
    }
    for (const VesselTally& t : world.vessel_tallies())
    {
        worst.loss = std::min(worst.loss, t.step_loss / energy);
        MALLOY_CHECK_TRUE(t.spilled_volume >= Real{0});
    }
    return 0;
}

// Whether what runs at the end of a step adds up at each junction. If it does not, it never will
// again, and the pressure there flickers.
bool adds_up(const PipeWorld& before, const PipeWorld& after)
{
    // In a step that was taken in halves the tally holds both, and the flows are of the second.
    const detail::Order order{before.vessels(), before.pipes()};
    detail::Solver solver{before.pipe_settings(), before.vessels(), before.pipes(), order,
                          before.simulation_settings().dt};
    detail::Solution answer;
    if (solver.solve(before.heads(), answer) == detail::Outcome::NotFound)
    {
        return true;
    }
    const Real dt = after.simulation_settings().dt;
    std::vector<Real> gap(after.vessels().size());
    std::vector<Real> size(after.vessels().size());
    for (std::size_t n = 0; n < gap.size(); ++n)
    {
        gap[n] =
            (after.vessel_tallies()[n].inflow_volume - before.vessel_tallies()[n].inflow_volume) /
            dt;
        size[n] = std::abs(gap[n]);
    }
    for (const Pipe& pipe : after.pipes())
    {
        if (pipe.from.vessel != kOutside)
        {
            gap[pipe.from.vessel] -= pipe.flow;
            size[pipe.from.vessel] += std::abs(pipe.flow);
        }
        if (pipe.to.vessel != kOutside)
        {
            gap[pipe.to.vessel] += pipe.flow;
            size[pipe.to.vessel] += std::abs(pipe.flow);
        }
    }
    for (std::size_t n = 0; n < gap.size(); ++n)
    {
        if (after.vessels()[n].kind == VesselKind::Junction &&
            std::abs(gap[n]) > 1e-7 * size[n] + 1e-12 +
                                   1e-14 * std::abs(after.vessel_tallies()[n].inflow_volume) / dt)
        {
            std::printf("junction %zu: %g m3/s too much of %g\n", n, gap[n], size[n]);
            return false;
        }
    }
    return true;
}

// Whether no pipe has drawn a tank down below its mouth.
bool is_above_mouths(const PipeWorld& before, const PipeWorld& after)
{
    for (std::size_t n = 0; n < after.vessels().size(); ++n)
    {
        const Vessel& tank = after.vessels()[n];
        if (tank.kind != VesselKind::Tank || tank.inflow < Real{0})
        {
            continue;
        }
        Real lowest = tank.height; // where the spill ends
        for (const Pipe& pipe : after.pipes())
        {
            for (const End* end : {&pipe.from, &pipe.to})
            {
                lowest = end->vessel == n ? std::min(lowest, end->height) : lowest;
            }
        }
        if (tank.level < std::min(before.vessels()[n].level, lowest) * (1 - 1e-12) - 1e-15)
        {
            std::printf("tank %zu: drawn down to %g, and its lowest mouth is at %g\n", n,
                        tank.level, lowest);
            return false;
        }
    }
    return true;
}

int fuzz(const char* name, std::uint64_t seed, int worlds, std::size_t vessels, Real shortest,
         Real longest)
{
    Worst worst;
    int refused = 0;
    for (int w = 0; w < worlds; ++w)
    {
        Dice dice{seed + static_cast<std::uint64_t>(w)};
        PipeWorld world =
            random_world(dice, vessels, vessels * 3 / 2, dice.scale(shortest, longest));
        for (int k = 0; k < 20; ++k)
        {
            for (std::size_t change = dice.below(3); change > 0; --change)
            {
                random_change(dice, world);
            }
            const std::size_t place = dice.below(world.vessels().size());
            if (world.vessels()[place].kind == VesselKind::Junction && dice.chance(0.2))
            {
                Vessel source = world.vessels()[place];
                source.inflow = dice.scale(1e-6, 1e-1);
                MALLOY_CHECK_TRUE(world.replace_vessel(place, source) == StepStatus::Ok);
            }
            // A way out can be shut or taken away later.
            while (const std::optional<std::size_t> trapped = world.trapped_junction())
            {
                Vessel mended = world.vessels()[*trapped];
                mended.inflow = 0;
                MALLOY_CHECK_TRUE(world.replace_vessel(*trapped, mended) == StepStatus::Ok);
            }
            MALLOY_CHECK_TRUE(world.validate() == StepStatus::Ok);
            const books::Books before = books::of(world);
            PipeWorld twin = world;
            if (!world.step().ok())
            {
                if (world.simulation_settings().dt > Real{600})
                {
                    ++refused; // at a step of hours or years, and a few at most
                    break;
                }
                std::printf("no answer: %s, world %d, step %d\n", name, w, k);
                return 1;
            }
            for (std::size_t n = 0; n < world.vessels().size(); ++n)
            {
                // What is poured in comes in full, for the whole of the step. A film of a millionth
                // of a millionth of a meter is beyond the digits of a height.
                const Real want = world.vessels()[n].inflow * world.simulation_settings().dt;
                const Real before_it = twin.vessel_tallies()[n].inflow_volume;
                const Real got = world.vessel_tallies()[n].inflow_volume - before_it;
                const Real rounding =
                    1e-9 * std::abs(want) + 1e-12 * (std::abs(before_it) + world.vessels()[n].area);
                MALLOY_CHECK_TRUE(want > Real{0} ? std::abs(got - want) <= rounding
                                                 : got <= rounding && got >= want - rounding);
            }
            if (!adds_up(twin, world) || !is_above_mouths(twin, world))
            {
                std::printf("in: %s, world %d, step %d\n", name, w, k);
                return 1;
            }
            const books::Books after = books::of(world);
            worst.volume = std::max(worst.volume, off(before.volume, after.volume, 1e-15));
            worst.energy = std::max(worst.energy, off(before.energy, after.energy, 1e-12));
            ++worst.steps;
            const Real energy = std::abs(after.energy.held) + after.energy.turned + 1e-12;
            if (check_world(world, energy, worst) != 0)
            {
                std::printf("in: %s, world %d, step %d\n", name, w, k);
                return 1;
            }
            if (k % 7 == 0)
            {
                MALLOY_CHECK_TRUE(twin.step().ok());
                MALLOY_CHECK_TRUE(same_bits(twin.heads(), world.heads()));
                MALLOY_CHECK_TRUE(same_bits(twin.vessel_tallies(), world.vessel_tallies()));
                MALLOY_CHECK_TRUE(same_bits(twin.pipe_tallies(), world.pipe_tallies()));
            }
        }
    }
    MALLOY_CHECK_TRUE(refused <= 1 + worst.steps / 10000);
    if (refused > 0)
    {
        std::printf("%-34s %8d steps were refused, though there may be an answer\n", name, refused);
    }
    if (worlds > 1)
    {
        std::printf("%-34s %8ld steps: water off by %8.1e, energy by %8.1e, a loss "
                    "below 0 by %8.1e\n",
                    name, worst.steps, worst.volume, worst.energy, worst.loss);
    }
    MALLOY_CHECK_TRUE(worst.volume < kRounding && worst.energy < kRounding &&
                      worst.loss > -kRounding);
    return 0;
}

// Steps that were once too hard to solve without cutting them in half: a valve with the same
// head on both sides, a mouth just at the surface, and a part that nothing leads out of.
struct Hard
{
    std::uint64_t seed;
    std::size_t vessels;
    int step;
};

int at_once()
{
    for (const Hard& hard :
         {Hard{1006789, 3, 12}, Hard{1017341, 3, 10}, Hard{1023747, 3, 9}, Hard{8015333, 3, 4},
          Hard{8021169, 3, 3}, Hard{1009158, 4, 2}, Hard{1010192, 4, 6}, Hard{5729, 8, 19},
          Hard{9387, 8, 3}, Hard{1659, 8, 7}, Hard{7002, 8, 3}, Hard{11868, 8, 7},
          Hard{14788, 8, 16}})
    {
        Dice dice{hard.seed};
        PipeWorld world =
            random_world(dice, hard.vessels, hard.vessels * 3 / 2, dice.scale(1e-4, 1e5));
        for (int k = 0; k <= hard.step; ++k)
        {
            for (std::size_t change = dice.below(3); change > 0; --change)
            {
                random_change(dice, world);
            }
            const detail::Order order{world.vessels(), world.pipes()};
            detail::Solver solver{world.pipe_settings(), world.vessels(), world.pipes(), order,
                                  world.simulation_settings().dt};
            detail::Solution answer;
            MALLOY_CHECK_TRUE(solver.solve(world.heads(), answer) == detail::Outcome::Found);
            MALLOY_CHECK_TRUE(world.step().ok());
        }
    }
    return 0;
}

// And steps of minutes that are still taken in halves: both halves count.
int in_halves()
{
    int poured = 0;
    for (const Hard& hard : {Hard{783, 8, 10}, Hard{3699, 8, 7}, Hard{262, 8, 1}, Hard{3340, 8, 6},
                             Hard{9554, 8, 0}, Hard{1003013, 4, 8}})
    {
        Dice dice{hard.seed};
        PipeWorld world =
            random_world(dice, hard.vessels, hard.vessels * 3 / 2, dice.scale(1e-4, 1e5));
        for (int k = 0; k <= hard.step; ++k)
        {
            for (std::size_t change = dice.below(3); change > 0; --change)
            {
                random_change(dice, world);
            }
            const std::vector<VesselTally> before = world.vessel_tallies();
            MALLOY_CHECK_TRUE(world.step().ok());
            for (std::size_t n = 0; n < before.size(); ++n)
            {
                const Real want = world.vessels()[n].inflow * world.simulation_settings().dt;
                if (want > Real{0})
                {
                    MALLOY_CHECK_NEAR(world.vessel_tallies()[n].inflow_volume -
                                          before[n].inflow_volume,
                                      want, 1e-9 * (want + before[n].inflow_volume));
                    poured += k == hard.step ? 1 : 0;
                }
            }
        }
    }
    MALLOY_CHECK_TRUE(poured > 0);
    return 0;
}

// Many junctions in a row with a drip at the far end, which is a stiff thing: one weight for all of
// them, and not the whole step as late as can be.
int a_row_shares()
{
    std::vector<Vessel> vessels(41, Vessel{VesselKind::Junction});
    vessels[0] = {VesselKind::Lake, 30};
    std::vector<Pipe> pipes(40);
    for (std::size_t n = 0; n < 40; ++n)
    {
        pipes[n].from = {n, n == 0 ? Real{29} : Real{0}};
        pipes[n].to = {n + 1, 0};
        pipes[n].length = 5;
        pipes[n].diameter = 0.05;
    }
    pipes.push_back(hole({40, 0}, {kOutside, 0}, 0.003, 0.6));
    PipeWorld world{{1.0 / 60}, {}, vessels, pipes};
    for (int i = 0; i < 100; ++i)
    {
        MALLOY_CHECK_TRUE(world.step().ok());
    }
    const detail::Order order{world.vessels(), world.pipes()};
    detail::Solver solver{world.pipe_settings(), world.vessels(), world.pipes(), order,
                          world.simulation_settings().dt};
    detail::Solution answer;
    MALLOY_CHECK_TRUE(solver.solve(world.heads(), answer) == detail::Outcome::Found);
    for (const Real weight : answer.pipe_weight)
    {
        MALLOY_CHECK_TRUE(weight == answer.pipe_weight[0] && weight > Real{0.5} &&
                          weight < Real{1});
    }
    return 0;
}

// Random networks between lakes, changed and then left alone until they rest: the pressure is the
// one that steady() finds from another beginning, also where nothing runs and a valve holds it.
int at_rest()
{
    int compared = 0;
    int unknown = 0;
    for (int w = 0; w < 1500; ++w)
    {
        Dice dice{700000000 + static_cast<std::uint64_t>(w)};
        PipeWorld world = random_world(dice, 7, 10, dice.scale(1, 1000));
        for (std::size_t n = 0; n < world.vessels().size(); ++n)
        {
            if (world.vessels()[n].kind == VesselKind::Tank)
            {
                world.replace_vessel(n, {VesselKind::Lake, world.vessels()[n].surface()});
            }
        }
        for (int k = 0; k < 120; ++k)
        {
            if (k < 20 && dice.chance(0.3) && !world.pipes().empty())
            {
                world.set_opening(dice.below(world.pipes().size()), dice.chance(0.5) ? 0 : 1);
            }
            MALLOY_CHECK_TRUE(world.trapped_junction() || world.step().ok());
        }
        const std::optional<Reading> now = world.reading();
        const std::optional<Reading> rest = world.steady();
        MALLOY_CHECK_TRUE(now.has_value() == rest.has_value());
        bool is_still = now.has_value();
        for (std::size_t p = 0; is_still && p < world.pipes().size(); ++p)
        {
            const Real a = now->pipes[p].flow;
            is_still = std::abs(a - rest->pipes[p].flow) <= 1e-9 * std::abs(a);
        }
        for (std::size_t n = 0; is_still && n < world.vessels().size(); ++n)
        {
            if (world.vessels()[n].kind != VesselKind::Junction)
            {
                continue;
            }
            MALLOY_CHECK_TRUE(now->vessels[n].unknown == rest->vessels[n].unknown);
            ++(now->vessels[n].unknown ? unknown : compared);
            if (std::abs(now->vessels[n].head - rest->vessels[n].head) >
                1e-5 * (1 + std::abs(rest->vessels[n].head)))
            {
                std::printf("at rest: world %d, junction %zu: %g m, and steady() says %g\n", w, n,
                            now->vessels[n].head, rest->vessels[n].head);
                return 1;
            }
        }
    }
    std::printf("left alone: %d junctions as steady() has them, %d without a pressure\n", compared,
                unknown);
    MALLOY_CHECK_TRUE(compared > 1000 && unknown > 10);
    return 0;
}

// Water is pressed into junctions of random networks without tanks. There is an answer exactly
// when every group of them that it gets into, and not out of, has takers enough. The test asks
// all groups, one by one.
int pressed()
{
    int with = 0;
    int without = 0;
    for (int w = 0; w < 4000; ++w)
    {
        Dice dice{900000000 + static_cast<std::uint64_t>(w)};
        std::vector<Vessel> vessels(2 + dice.below(5));
        for (Vessel& vessel : vessels)
        {
            vessel.kind = dice.chance(0.12) ? VesselKind::Lake : VesselKind::Junction;
            vessel.elevation = dice.between(-5, 5);
            if (vessel.kind == VesselKind::Junction)
            {
                // Halves of a liter, so that sums are exact.
                vessel.inflow = (static_cast<Real>(dice.below(6)) - 3) / 2048;
            }
        }
        std::vector<Pipe> pipes(1 + dice.below(7));
        for (Pipe& pipe : pipes)
        {
            do
            {
                pipe.from.vessel = dice.below(vessels.size());
                pipe.to.vessel = dice.below(vessels.size());
            } while (pipe.to.vessel == pipe.from.vessel);
            for (End* end : {&pipe.from, &pipe.to})
            {
                end->height = vessels[end->vessel].kind == VesselKind::Lake
                                  ? vessels[end->vessel].elevation - 1
                                  : 0;
            }
            pipe.length = dice.scale(1, 100);
            pipe.diameter = dice.scale(0.02, 0.3);
            pipe.one_way = dice.chance(0.5);
            pipe.opening = dice.chance(0.15) ? 0 : 1;
        }
        bool has_answer = true;
        for (std::size_t group = 1; group < (std::size_t{1} << vessels.size()); ++group)
        {
            const auto is_in = [&](std::size_t n) { return (group >> n & 1U) != 0; };
            Real more = 0;
            bool is_closed = true;
            for (std::size_t n = 0; n < vessels.size(); ++n)
            {
                is_closed = is_closed && !(is_in(n) && vessels[n].kind == VesselKind::Lake);
                more += is_in(n) ? vessels[n].inflow : 0;
            }
            for (const Pipe& pipe : pipes)
            {
                const bool leads_out = is_in(pipe.from.vessel) && !is_in(pipe.to.vessel);
                const bool leads_back =
                    is_in(pipe.to.vessel) && !is_in(pipe.from.vessel) && !pipe.one_way;
                is_closed = is_closed && !(pipe.opening > Real{0} && (leads_out || leads_back));
            }
            has_answer = has_answer && !(is_closed && more > Real{0});
        }
        PipeWorld world{{dice.scale(1e-3, 10)}, {}, vessels, pipes};
        const std::vector<Real> heads = world.heads();
        if (world.trapped_junction().has_value() == has_answer)
        {
            std::printf("pressed: world %d names a junction wrongly\n", w);
            return 1;
        }
        const StepStatus status = world.step().status;
        if ((status == StepStatus::Ok) != has_answer)
        {
            std::printf("pressed: world %d has %s answer\n", w, has_answer ? "an" : "no");
            return 1;
        }
        if (!has_answer)
        {
            MALLOY_CHECK_TRUE(status == StepStatus::InvalidState && world.tick_count() == 0);
            MALLOY_CHECK_TRUE(same_bits(world.heads(), heads) && !world.reading());
        }
        ++(has_answer ? with : without);
    }
    std::printf("water pressed into junctions: %d worlds with an answer found, "
                "%d without refused\n",
                with, without);
    return 0;
}

// A tank runs empty through a hole at its foot, whatever its size, and stays so. Its level halves
// again and again at the end, and the last digits of the smallest numbers used to stop the run or
// to take a second for each step.
int runs_empty()
{
    for (int k = 0; k < 12; ++k)
    {
        const Real area = 0.1 + 0.01 * k;
        PipeWorld world{{1.0 / 60}, {}, {{VesselKind::Tank, 0, area, 1, 0.01, 0}},
                        {hole({0, 0}, {kOutside, 0}, 0.012)}};
        const Real water = 0.01 * area;
        std::uint64_t most = 0;
        for (int i = 0; i < 9000; ++i)
        {
            if (!world.step().ok())
            {
                std::printf("a tank of %g m2 stopped at step %d\n", area, i);
                return 1;
            }
            most = std::max(most, world.last_work());
        }
        const Real left = world.vessels()[0].level;
        const Real out = world.pipe_tallies()[0].air_volume;
        if (left != 0 || std::abs(out - water) > 1e-15 || most > 5000)
        {
            std::printf("a tank of %g m2 has %g m left, gave %g m3 of %g, and a step took %llu\n",
                        area, left, out, water, static_cast<unsigned long long>(most));
            return 1;
        }
    }
    return 0;
}
} // namespace

// How many worlds of each kind, and where the seeds begin.
int pipe_books_tests(int worlds, std::uint64_t from); // called by main() in pipe_world_tests.cpp

int pipe_books_tests(int worlds, std::uint64_t from)
{
    int failed = 0;
    failed += fuzz("up to 10 vessels, 0.1 ms to a day", from + 1, 2 * worlds, 10, 1e-4, 1e5);
    failed += fuzz("up to 3 vessels, 0.1 ms to a day", from + 3000001, 2 * worlds, 3, 1e-4, 1e5);
    failed += fuzz("up to 40 vessels, 1 ms to 1 minute", from + 5000001, worlds / 5, 40, 1e-3, 60);
    failed += fuzz("a screen: 1/60 s", from + 6000001, worlds, 12, 1.0 / 60, 1.0 / 60);
    failed += fuzz("a nanosecond to a microsecond", from + 7000001, worlds, 8, 1e-9, 1e-6);
    failed += fuzz("a day to thirty years", from + 8000001, worlds, 8, 1e5, 1e9);
    if (from == 0)
    {
        failed += at_once();
        failed += in_halves();
        failed += a_row_shares();
        failed += at_rest();
        failed += pressed();
        failed += runs_empty();
    }
    return failed;
}
