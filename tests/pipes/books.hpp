#pragma once

// The books of a world, added up here and not by the library: what it holds, and what came
// in less what went out since it was made.
#include <algorithm>
#include <cmath>

#include <malloy/pipes/pipes.hpp>

namespace books
{
using malloy::math::Real;

struct Account
{
    Real held{0.0};
    Real in{0.0};     // less what went out
    Real turned{0.0}; // all entries without their signs, to measure an error against
};

struct Books
{
    Account volume;
    Account energy;
};

inline Books of(const malloy::pipes::PipeWorld& world)
{
    Books b;
    const auto& settings = world.pipe_settings();
    b.volume.held = stored_volume(world.vessels());
    b.energy.held =
        potential_energy(settings, world.vessels()) + kinetic_energy(settings, world.pipes());
    const auto enter = [](Account& account, Real amount)
    {
        account.in += amount;
        account.turned += std::abs(amount);
    };
    // Where a pipe takes little from a great height and gives it back, that is rounded too.
    Real height = 0;
    for (const Real head : world.heads())
    {
        height = std::max(height, std::abs(head));
    }
    const Real weight_of_height = settings.density * settings.gravity * height;
    for (const auto& t : world.vessel_tallies())
    {
        enter(b.volume, t.inflow_volume);
        enter(b.volume, -t.spilled_volume);
        enter(b.volume, -t.lake_volume);
        enter(b.energy, t.inflow_energy);
        enter(b.energy, -t.spilled_energy);
        enter(b.energy, -t.lake_energy);
        enter(b.energy, -t.step_loss);
    }
    for (const auto& t : world.pipe_tallies())
    {
        enter(b.volume, -t.air_volume);
        b.volume.turned += std::abs(t.volume);
        b.energy.turned += std::abs(t.volume) * weight_of_height;
        enter(b.energy, t.pump_work);
        for (const Real out : {t.wall_heat, t.fitting_heat, t.fall_heat, t.starved_heat,
                               t.air_energy, t.jet_energy, t.stopped_energy, t.step_loss})
        {
            enter(b.energy, -out);
        }
    }
    return b;
}
} // namespace books
