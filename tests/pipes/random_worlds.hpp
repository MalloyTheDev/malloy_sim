#pragma once

// Random networks and random changes to them, the same every time.
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

#include <malloy/pipes/pipes.hpp>

namespace random_worlds
{
using malloy::math::Real;
using namespace malloy::pipes;

class Dice
{
public:
    explicit Dice(std::uint64_t seed)
        : state_{seed}
    {
    }
    Real share() { return static_cast<Real>(next() >> 11U) * 0x1.0p-53; }
    Real between(Real low, Real high) { return low + (high - low) * share(); }
    Real scale(Real low, Real high) { return std::exp(between(std::log(low), std::log(high))); }
    bool chance(Real of) { return share() < of; }
    std::size_t below(std::size_t count) { return static_cast<std::size_t>(next() % count); }

private:
    std::uint64_t next() // SplitMix64, Steele, Lea and Flood 2014
    {
        std::uint64_t z = (state_ += 0x9e3779b97f4a7c15ULL);
        z = (z ^ (z >> 30U)) * 0xbf58476d1ce4e5b9ULL;
        z = (z ^ (z >> 27U)) * 0x94d049bb133111ebULL;
        return z ^ (z >> 31U);
    }
    std::uint64_t state_;
};

inline Vessel random_vessel(Dice& dice)
{
    Vessel vessel;
    const Real kind = dice.share();
    vessel.elevation = dice.between(-5, 20);
    if (kind < 0.45)
    {
        vessel.kind = VesselKind::Tank;
        vessel.area = dice.scale(1e-3, 100);
        vessel.height = dice.scale(0.1, 10);
        const Real fill = dice.share();
        vessel.level = fill < 0.2 ? 0 : fill > 0.9 ? vessel.height : vessel.height * dice.share();
        vessel.inflow = dice.chance(0.3) ? dice.between(-1, 1) * dice.scale(1e-6, 1e-1) : 0;
    }
    else if (kind < 0.85)
    {
        vessel.kind = VesselKind::Junction;
        vessel.inflow = dice.chance(0.3) ? -dice.scale(1e-6, 1e-1) : 0;
    }
    else
    {
        vessel.kind = VesselKind::Lake;
    }
    return vessel;
}

inline Pipe random_pipe(Dice& dice, const std::vector<Vessel>& vessels)
{
    Pipe pipe;
    const auto end = [&](bool may_be_air)
    {
        End e;
        if (may_be_air && dice.chance(0.15))
        {
            e.height = dice.between(-5, 15);
            return e;
        }
        e.vessel = dice.below(vessels.size());
        const Vessel& vessel = vessels[e.vessel];
        if (vessel.kind == VesselKind::Tank)
        {
            e.height = dice.chance(0.4) ? 0 : vessel.height * dice.between(0, 1.2);
        }
        else if (vessel.kind == VesselKind::Lake)
        {
            e.height = vessel.elevation + dice.between(-3, 1);
        }
        return e;
    };
    pipe.from = end(true);
    do
    {
        pipe.to = end(pipe.from.vessel != kOutside);
    } while (pipe.to.vessel == pipe.from.vessel);
    const bool jet =
        pipe.to.vessel == kOutside || vessels[pipe.to.vessel].kind != VesselKind::Junction;
    pipe.diameter = dice.scale(3e-3, 1);
    if (jet && dice.chance(0.3))
    {
        pipe = hole(pipe.from, pipe.to, pipe.diameter, dice.between(0.5, 0.9));
    }
    else
    {
        pipe.length = dice.scale(0.05, 1000);
        pipe.roughness = dice.chance(0.5) ? 0 : pipe.diameter * dice.scale(1e-5, 0.05);
        pipe.loss = dice.chance(0.3) ? 0 : dice.scale(0.1, 100);
        pipe.jet_diameter = jet && dice.chance(0.3) ? pipe.diameter * dice.between(0.2, 1) : 0;
        if (dice.chance(0.2))
        {
            fit_pump(pipe, dice.scale(1, 50), dice.scale(1e-4, 0.1), dice.between(0.3, 0.9));
            pipe.pump_speed = dice.chance(0.2) ? 0 : dice.between(0.3, 1.2);
            pipe.pump_exponent = dice.chance(0.5) ? 2 : dice.between(1, 4);
        }
        pipe.one_way = dice.chance(0.15);
    }
    pipe.opening = dice.chance(0.15) ? 0 : dice.chance(0.5) ? 1 : dice.scale(0.01, 1);
    pipe.flow = dice.chance(0.3) ? dice.between(pipe.is_one_way() ? 0 : -2, 2) * pipe.bore() : 0;
    return pipe;
}

inline PipeWorld random_world(Dice& dice, std::size_t most_vessels, std::size_t most_pipes, Real dt)
{
    std::vector<Vessel> vessels(2 + dice.below(most_vessels - 1));
    for (Vessel& vessel : vessels)
    {
        vessel = random_vessel(dice);
    }
    std::vector<Pipe> pipes(1 + dice.below(most_pipes));
    for (Pipe& pipe : pipes)
    {
        pipe = random_pipe(dice, vessels);
    }
    PipeSettings water;
    if (dice.chance(0.1))
    {
        water.viscosity = dice.chance(0.5) ? 0 : dice.scale(1e-6, 10);
    }
    return PipeWorld{{dt}, water, vessels, pipes};
}

// One thing that a person could do to it. Returns whether the world took it.
inline bool random_change(Dice& dice, PipeWorld& world)
{
    using malloy::sim_core::StepStatus;
    const std::size_t what = dice.below(8);
    const std::size_t n = dice.below(world.vessels().size());
    if (what == 0 && world.vessels().size() < 30)
    {
        return world.add_vessel(random_vessel(dice)) == StepStatus::Ok;
    }
    if (what == 1)
    {
        return world.vessels().size() > 2 && world.remove_vessel(n) == StepStatus::Ok;
    }
    if (what == 2)
    {
        return world.replace_vessel(n, random_vessel(dice)) == StepStatus::Ok;
    }
    if (what == 3)
    {
        return world.pour(n, dice.between(-1, 1) * world.vessels()[n].area) == StepStatus::Ok;
    }
    if (what == 4 || world.pipes().empty())
    {
        return world.add_pipe(random_pipe(dice, world.vessels())) == StepStatus::Ok;
    }
    const std::size_t p = dice.below(world.pipes().size());
    if (what == 5)
    {
        return world.remove_pipe(p) == StepStatus::Ok;
    }
    Pipe pipe = world.pipes()[p];
    if (what == 6)
    {
        pipe.opening = dice.chance(0.4) ? 0 : dice.chance(0.5) ? 1 : dice.share();
    }
    else
    {
        pipe.pump_speed = dice.chance(0.3) ? 0 : dice.between(0.2, 1.3);
    }
    return world.replace_pipe(p, pipe) == StepStatus::Ok;
}
} // namespace random_worlds
