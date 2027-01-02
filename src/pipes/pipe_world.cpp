#include <malloy/pipes/pipe_world.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <utility>

#include <malloy/pipes/measures.hpp>

#include <malloy/pipes/detail/solver.hpp>

namespace malloy::pipes
{
using math::Real;
using sim_core::StepStatus;
using Kind = detail::Solver::Mouth::Kind;

namespace
{
constexpr Real kForEver = 1e12; // s: a step in which everything settles
constexpr int kMostSplits = 10; // how often a step is cut in half when it finds no answer

bool fits(const End& end, const std::vector<Vessel>& vessels)
{
    if (end.vessel == kOutside)
    {
        return true;
    }
    if (end.vessel >= vessels.size())
    {
        return false;
    }
    switch (vessels[end.vessel].kind)
    {
    case VesselKind::Tank:
        return end.height >= Real{0};
    case VesselKind::Junction:
        return end.height == Real{0};
    case VesselKind::Lake:
        break;
    }
    return true;
}

std::shared_ptr<const detail::Order> order_for(const std::vector<Vessel>& vessels,
                                               const std::vector<Pipe>& pipes)
{
    return std::make_shared<const detail::Order>(vessels, pipes);
}

// The heads that one pipe's water meets, and what it loses between them, m.
struct Losses
{
    Real pump{0.0};
    Real wall{0.0};
    Real fittings{0.0}; // bends and the valve
    Real leaving{0.0};
};

Losses losses_of(const detail::Solver::Line& line, Real flow)
{
    const detail::Resistance& law = flow < Real{0} ? line.backwards : line.forwards;
    if (flow == Real{0}) // and a shut valve has no loss that could be written down
    {
        return {law.pump_rest};
    }
    const Real y = std::abs(flow);
    return {law.pump_rest - law.pump(y).value, law.wall(y).value, law.fittings(y), law.leaving(y)};
}
} // namespace

PipeWorld::PipeWorld(sim_core::SimulationSettings simulation_settings, PipeSettings pipe_settings,
                     std::vector<Vessel> vessels, std::vector<Pipe> pipes)
    : simulation_settings_{simulation_settings},
      pipe_settings_{pipe_settings},
      state_{std::move(vessels), std::move(pipes), {}, {}, {}},
      step_{time::FixedStep::create(simulation_settings.dt)}
{
    state_.vessel_tallies.resize(state_.vessels.size());
    state_.pipe_tallies.resize(state_.pipes.size());
    state_.heads.reserve(state_.vessels.size());
    for (const Vessel& vessel : state_.vessels)
    {
        state_.heads.push_back(vessel.surface());
    }
}

// A tank that runs empty halves what is left again and again, down to numbers that no longer
// have all their digits, and no step can be solved with those. This part of its height is less
// than the rounding of any water there ever was in it.
constexpr Real kDry = 1e-30;

bool PipeWorld::accepts(const Pipe& pipe, const std::vector<Vessel>& vessels) const
{
    return pipe.is_valid() && fits(pipe.from, vessels) && fits(pipe.to, vessels) &&
           (pipe.from.vessel != pipe.to.vessel) && // and so not from the air into the air
           // A stream that gets narrower has to leave the water of the pipe to do so.
           (pipe.jet_diameter == Real{0} || pipe.to.vessel == kOutside ||
            vessels[pipe.to.vessel].kind != VesselKind::Junction);
}

StepStatus PipeWorld::validate() const
{
    if (!simulation_settings_.is_valid() || !pipe_settings_.is_valid())
    {
        return StepStatus::InvalidSettings;
    }
    const bool valid = std::all_of(state_.vessels.begin(), state_.vessels.end(),
                                   [](const Vessel& vessel) { return vessel.is_valid(); }) &&
                       std::all_of(state_.pipes.begin(), state_.pipes.end(),
                                   [&](const Pipe& pipe) { return accepts(pipe, state_.vessels); });
    return valid ? StepStatus::Ok : StepStatus::InvalidState;
}

sim_core::StepResult PipeWorld::step()
{
    last_work_ = 0;
    const StepStatus status = validate();
    if (status != StepStatus::Ok)
    {
        return {status};
    }
    if (!order_)
    {
        order_ = order_for(state_.vessels, state_.pipes);
        last_work_ = 2 * order_->cost() + 20 * std::uint64_t{state_.pipes.size()};
    }
    State next = state_;
    if (!run(next, *order_, simulation_settings_.dt, 0, last_work_))
    {
        return {StepStatus::InvalidState};
    }
    state_ = std::move(next);
    step_->advance();
    return {};
}

// Two halves end where the whole does, with the same books, so a step that is too hard to solve
// at once is taken in parts.
bool PipeWorld::run(State& state, const detail::Order& order, Real dt, int splits,
                    std::uint64_t& work) const
{
    const detail::Outcome outcome = run_once(state, order, dt, work);
    if (outcome == detail::Outcome::NotFound && splits < kMostSplits && work < detail::kMostWork)
    {
        return run(state, order, dt / 2, splits + 1, work) &&
               run(state, order, dt / 2, splits + 1, work);
    }
    return outcome == detail::Outcome::Found;
}

detail::Outcome PipeWorld::run_once(State& state, const detail::Order& order, Real dt,
                                    std::uint64_t& work) const
{
    using detail::Outcome;
    detail::Solver solver{pipe_settings_, state.vessels, state.pipes, order, dt};
    detail::Solution now;
    const Outcome outcome = solver.solve(state.heads, now);
    work += solver.work();
    if (outcome != Outcome::Found)
    {
        return outcome;
    }

    // What comes into each vessel less what goes out, m3/s. The levels follow from that and not
    // from the heads, so that no water is lost to rounding.
    std::vector<Real> gain(state.vessels.size(), 0.0);
    for (std::size_t p = 0; p < state.pipes.size(); ++p)
    {
        if (state.pipes[p].from.vessel != kOutside)
        {
            gain[state.pipes[p].from.vessel] -= now.flow[p];
        }
        if (state.pipes[p].to.vessel != kOutside)
        {
            gain[state.pipes[p].to.vessel] += now.flow[p];
        }
    }
    std::vector<Vessel> vessels = state.vessels;
    std::vector<VesselTally> vessel_tallies = state.vessel_tallies;
    const Real volume = dt;                                                   // of a flow of 1
    const Real energy = pipe_settings_.density * pipe_settings_.gravity * dt; // and at a head of 1
    for (std::size_t n = 0; n < vessels.size(); ++n)
    {
        VesselTally& tally = vessel_tallies[n];
        if (vessels[n].kind == VesselKind::Lake)
        {
            tally.lake_volume += volume * gain[n];
            tally.lake_energy += energy * gain[n] * now.head[n];
            continue;
        }
        if (vessels[n].kind == VesselKind::Tank)
        {
            Vessel& tank = vessels[n];
            now.spill[n] = std::max(Real{0}, now.spill[n]); // rounding at the rim
            const Real rise = dt * (gain[n] + now.inflow[n] - now.spill[n]) / tank.area;
            tank.level = std::max(Real{0}, tank.level + rise);
            if (rise < Real{0} && tank.level < kDry * tank.height)
            {
                tank.level = 0;
            }
            now.rise[n] = now.vessel_weight[n] * rise;
            now.head[n] = state.vessels[n].surface() + now.rise[n];
            // What stood over the rim went over from the height that it stood at.
            (state.vessels[n].level > tank.height ? tally.spilled_energy : tally.step_loss) +=
                energy / dt * tank.area * (now.vessel_weight[n] - Real{0.5}) * rise * rise;
        }
        tally.inflow_volume += volume * now.inflow[n];
        tally.inflow_energy += energy * now.inflow[n] * now.head[n];
        tally.spilled_volume += volume * now.spill[n];
        tally.spilled_energy += energy * now.spill[n] * now.head[n];
    }

    std::vector<Pipe> pipes = state.pipes;
    std::vector<PipeTally> pipe_tallies = state.pipe_tallies;
    for (std::size_t p = 0; p < pipes.size(); ++p)
    {
        const detail::Solver::Line& line = solver.line(p);
        const Real flow = now.flow[p];
        const Real size = std::abs(flow);
        pipes[p].flow = solver.flow_after(now, p);
        if (pipes[p].is_one_way())
        {
            pipes[p].flow = std::max(Real{0}, pipes[p].flow);
        }
        const Real change = pipes[p].flow - state.pipes[p].flow;
        PipeTally& tally = pipe_tallies[p];
        tally.volume += volume * flow;
        (pipes[p].opening > Real{0} && now.jolted[p] == 0 ? tally.step_loss
                                                          : tally.stopped_energy) +=
            energy / dt * line.inertia * (now.pipe_weight[p] - Real{0.5}) * change * change;
        if (pipes[p].has_pump())
        {
            tally.pump_input += dt * pump_power(pipe_settings_, pipes[p], flow);
        }
        if (flow == Real{0})
        {
            continue;
        }
        const Losses losses = losses_of(line, flow);
        const Real lift = std::max(Real{0}, losses.pump);
        tally.pump_work += energy * size * lift;
        tally.wall_heat += energy * size * losses.wall;
        // A pump that is driven by the water holds it up like a bend does.
        tally.fitting_heat += energy * size * (losses.fittings + lift - losses.pump);
        const detail::Solver::Mouth& source = flow > Real{0} ? line.from : line.to;
        const detail::Solver::Mouth& target = flow > Real{0} ? line.to : line.from;
        if (target.kind == Kind::Air)
        {
            tally.air_volume += volume * size;
            tally.air_energy += energy * size * target.height;
            tally.jet_energy += energy * size * losses.leaving;
        }
        else
        {
            tally.fitting_heat += energy * size * losses.leaving;
            tally.fall_heat += energy * size * (target.seen(now) - now.head[target.vessel]);
        }
        const bool from_air =
            source.kind == Kind::Air; // no more than rounding ever comes from there
        if (from_air)
        {
            tally.air_volume -= volume * size;
            tally.air_energy -= energy * size * source.height;
        }
        if (now.starved[p] != 0)
        {
            const Real along = (flow > Real{0} ? Real{1} : Real{-1}) * line.inertia * change / dt;
            tally.starved_heat +=
                energy * size *
                ((from_air ? source.height : now.head[source.vessel]) - target.seen(now) +
                 losses.pump - losses.wall - losses.fittings - losses.leaving - along);
        }
    }

    const auto finite = [](const auto& list, auto&& number)
    {
        return std::all_of(list.begin(), list.end(),
                           [&](const auto& item) { return math::is_finite(number(item)); });
    };
    if (!finite(vessels, [](const Vessel& vessel)
                { return vessel.area * vessel.surface() * vessel.surface(); }) ||
        !finite(pipes, [](const Pipe& pipe) { return pipe.flow * pipe.flow; }) ||
        !finite(now.head, [](Real head) { return head; }) ||
        !finite(vessel_tallies, [](const VesselTally& t)
                { return t.inflow_energy + t.spilled_energy + t.lake_energy + t.step_loss; }) ||
        !finite(pipe_tallies,
                [](const PipeTally& t)
                {
                    return t.pump_input + t.wall_heat + t.fitting_heat + t.fall_heat +
                           t.starved_heat + t.air_energy + t.jet_energy + t.stopped_energy +
                           t.step_loss;
                }))
    {
        return Outcome::None; // a number too large to write down
    }
    state = {std::move(vessels), std::move(pipes), std::move(vessel_tallies),
             std::move(pipe_tallies), std::move(now.head)};
    return Outcome::Found;
}

// --- Changing a world between steps ---

StepStatus PipeWorld::add_vessel(const Vessel& vessel)
{
    if (!vessel.is_valid())
    {
        return StepStatus::InvalidState;
    }
    state_.vessels.push_back(vessel);
    state_.vessel_tallies.push_back({});
    state_.heads.push_back(state_.vessels.back().surface());
    order_.reset();
    return StepStatus::Ok;
}

StepStatus PipeWorld::remove_vessel(std::size_t index)
{
    if (index >= state_.vessels.size() ||
        std::any_of(state_.pipes.begin(), state_.pipes.end(), [&](const Pipe& pipe)
                    { return pipe.from.vessel == index || pipe.to.vessel == index; }))
    {
        return StepStatus::InvalidState;
    }
    const auto at = static_cast<std::ptrdiff_t>(index);
    state_.vessels.erase(state_.vessels.begin() + at);
    state_.vessel_tallies.erase(state_.vessel_tallies.begin() + at);
    state_.heads.erase(state_.heads.begin() + at);
    for (Pipe& pipe : state_.pipes)
    {
        for (End* end : {&pipe.from, &pipe.to})
        {
            if (end->vessel != kOutside && end->vessel > index)
            {
                --end->vessel;
            }
        }
    }
    order_.reset();
    return StepStatus::Ok;
}

StepStatus PipeWorld::replace_vessel(std::size_t index, const Vessel& vessel)
{
    if (index >= state_.vessels.size() || !vessel.is_valid())
    {
        return StepStatus::InvalidState;
    }
    const Vessel before = state_.vessels[index];
    state_.vessels[index] = vessel;
    const Vessel& after = state_.vessels[index];
    // A tank that becomes a junction may have pipes that do not fit it.
    if (!std::all_of(state_.pipes.begin(), state_.pipes.end(),
                     [&](const Pipe& pipe)
                     {
                         return (pipe.from.vessel != index && pipe.to.vessel != index) ||
                                accepts(pipe, state_.vessels);
                     }))
    {
        state_.vessels[index] = before;
        return StepStatus::InvalidState;
    }
    if (after.kind != before.kind || after.elevation != before.elevation)
    {
        state_.heads[index] = after.surface();
    }
    if (after.kind != before.kind)
    {
        order_.reset();
    }
    return StepStatus::Ok;
}

StepStatus PipeWorld::add_pipe(const Pipe& pipe)
{
    if (!accepts(pipe, state_.vessels))
    {
        return StepStatus::InvalidState;
    }
    state_.pipes.push_back(pipe);
    state_.pipe_tallies.push_back({});
    order_.reset();
    return StepStatus::Ok;
}

StepStatus PipeWorld::remove_pipe(std::size_t index)
{
    if (index >= state_.pipes.size())
    {
        return StepStatus::InvalidState;
    }
    const auto at = static_cast<std::ptrdiff_t>(index);
    state_.pipes.erase(state_.pipes.begin() + at);
    state_.pipe_tallies.erase(state_.pipe_tallies.begin() + at);
    order_.reset();
    return StepStatus::Ok;
}

StepStatus PipeWorld::replace_pipe(std::size_t index, const Pipe& pipe)
{
    if (index >= state_.pipes.size() || !accepts(pipe, state_.vessels))
    {
        return StepStatus::InvalidState;
    }
    if (pipe.from.vessel != state_.pipes[index].from.vessel ||
        pipe.to.vessel != state_.pipes[index].to.vessel)
    {
        order_.reset();
    }
    state_.pipes[index] = pipe;
    return StepStatus::Ok;
}

StepStatus PipeWorld::set_opening(std::size_t index, Real opening)
{
    if (index >= state_.pipes.size())
    {
        return StepStatus::InvalidState;
    }
    Pipe pipe = state_.pipes[index];
    pipe.opening = opening;
    return replace_pipe(index, pipe);
}

StepStatus PipeWorld::set_pump_speed(std::size_t index, Real speed)
{
    if (index >= state_.pipes.size())
    {
        return StepStatus::InvalidState;
    }
    Pipe pipe = state_.pipes[index];
    pipe.pump_speed = speed;
    return replace_pipe(index, pipe);
}

StepStatus PipeWorld::set_inflow(std::size_t index, Real inflow)
{
    if (index >= state_.vessels.size())
    {
        return StepStatus::InvalidState;
    }
    Vessel vessel = state_.vessels[index];
    vessel.inflow = inflow;
    return replace_vessel(index, vessel);
}

StepStatus PipeWorld::set_pipe_settings(const PipeSettings& settings)
{
    if (!settings.is_valid())
    {
        return StepStatus::InvalidSettings;
    }
    pipe_settings_ = settings;
    return StepStatus::Ok;
}

StepStatus PipeWorld::pour(std::size_t index, Real volume)
{
    if (index >= state_.vessels.size() || state_.vessels[index].kind != VesselKind::Tank)
    {
        return StepStatus::InvalidState;
    }
    Vessel tank = state_.vessels[index];
    const Real rise = volume / tank.area;
    tank.level += rise;
    if (!tank.is_valid())
    {
        return StepStatus::InvalidState;
    }
    VesselTally& tally = state_.vessel_tallies[index];
    tally.inflow_volume += volume;
    tally.inflow_energy += pipe_settings_.density * pipe_settings_.gravity * volume *
                           (state_.vessels[index].surface() + rise / 2);
    state_.vessels[index] = tank;
    return StepStatus::Ok;
}

// --- Reading ---

std::optional<std::size_t> PipeWorld::trapped_junction() const
{
    if (validate() != StepStatus::Ok)
    {
        return std::nullopt;
    }
    const std::shared_ptr<const detail::Order> order =
        order_ ? order_ : order_for(state_.vessels, state_.pipes);
    return detail::Solver{pipe_settings_, state_.vessels, state_.pipes, *order,
                          simulation_settings_.dt}
        .trapped();
}

std::optional<Reading> PipeWorld::reading() const
{
    if (validate() != StepStatus::Ok)
    {
        return std::nullopt;
    }
    const std::shared_ptr<const detail::Order> order =
        order_ ? order_ : order_for(state_.vessels, state_.pipes);
    detail::Solution now;
    Real dt = simulation_settings_.dt;
    std::optional<detail::Solver> found;
    std::uint64_t work = 0;
    for (int splits = 0; !found && splits <= kMostSplits && work < detail::kMostWork;
         ++splits, dt /= 2)
    {
        detail::Solver solver{pipe_settings_, state_.vessels, state_.pipes, *order, dt};
        const detail::Outcome outcome = solver.solve(state_.heads, now);
        work += solver.work();
        if (outcome == detail::Outcome::None)
        {
            break;
        }
        if (outcome == detail::Outcome::Found)
        {
            found.emplace(std::move(solver));
        }
    }
    if (!found)
    {
        return std::nullopt;
    }
    const detail::Solver& solver = *found;
    const Real weight = pipe_settings_.density * pipe_settings_.gravity;
    const Real boiling = pipe_settings_.vapor_pressure - pipe_settings_.air_pressure;
    Reading reading;
    for (std::size_t n = 0; n < state_.vessels.size(); ++n)
    {
        reading.vessels.push_back(
            {now.head[n], weight * (now.head[n] - state_.vessels[n].elevation), now.inflow[n],
             now.spill[n], now.unknown[n] != 0, now.vessel_jolted[n] != 0});
    }
    for (std::size_t p = 0; p < state_.pipes.size(); ++p)
    {
        const detail::Solver::Line& line = solver.line(p);
        const Real flow = now.flow[p];
        const Losses losses = losses_of(line, flow);
        PipeReading out;
        out.flow = flow;
        out.speed = flow_speed(state_.pipes[p], flow);
        out.reynolds =
            flow == Real{0} ? Real{0} : reynolds_number(pipe_settings_, state_.pipes[p], flow);
        out.friction = flow == Real{0}
                           ? Real{0}
                           : friction_factor(out.reynolds,
                                             state_.pipes[p].roughness / state_.pipes[p].diameter);
        out.wall_loss = losses.wall;
        out.fitting_loss = losses.fittings + losses.leaving;
        out.pump_lift = losses.pump;
        out.starved = now.starved[p] != 0;
        // In the bore: what the head leaves over the height and the speed. Where the water
        // leaves, it still has the head that it is about to lose.
        const Real speed_head = out.speed * out.speed / (2 * pipe_settings_.gravity);
        const auto inside = [&](const detail::Solver::Mouth& mouth, bool leaves)
        {
            return weight * (mouth.seen(now) + (leaves ? losses.leaving : Real{0}) - speed_head -
                             mouth.height);
        };
        out.pressure_from = inside(line.from, flow < Real{0});
        out.pressure_to = inside(line.to, flow > Real{0});
        bool is_sure = now.jolted[p] == 0;
        for (const std::size_t n : {state_.pipes[p].from.vessel, state_.pipes[p].to.vessel})
        {
            is_sure = is_sure && (n == kOutside || now.unknown[n] == 0);
        }
        out.boils = is_sure && std::min(out.pressure_from, out.pressure_to) < boiling;
        reading.pipes.push_back(out);
    }
    return reading;
}

std::optional<Reading> PipeWorld::steady() const
{
    std::vector<Vessel> vessels = state_.vessels;
    std::vector<Pipe> pipes = state_.pipes;
    for (Pipe& pipe : pipes)
    {
        pipe.flow = 0;
        for (End* end : {&pipe.from, &pipe.to})
        {
            if (end->vessel < vessels.size() && vessels[end->vessel].kind == VesselKind::Tank)
            {
                end->height += vessels[end->vessel].elevation;
            }
        }
    }
    for (Vessel& vessel : vessels)
    {
        if (vessel.kind == VesselKind::Tank)
        {
            vessel = {VesselKind::Lake, vessel.surface()};
        }
    }
    if (validate() != StepStatus::Ok)
    {
        return std::nullopt;
    }
    std::optional<Reading> reading =
        PipeWorld{{kForEver}, pipe_settings_, std::move(vessels), std::move(pipes)}.reading();
    for (std::size_t n = 0; reading && n < state_.vessels.size(); ++n)
    {
        if (state_.vessels[n].kind == VesselKind::Tank)
        {
            reading->vessels[n].pressure =
                pressure_at_depth(pipe_settings_, state_.vessels[n].level);
        }
    }
    return reading;
}
} // namespace malloy::pipes
