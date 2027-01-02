#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <vector>

#include <malloy/math/real.hpp>
#include <malloy/pipes/pipe.hpp>
#include <malloy/pipes/pipe_settings.hpp>
#include <malloy/pipes/vessel.hpp>
#include <malloy/sim_core/sim_core.hpp>
#include <malloy/time/fixed_step.hpp>

namespace malloy::pipes
{
namespace detail
{
class Order; // how the equations are solved
enum class Outcome;
} // namespace detail

struct VesselReading
{
    math::Real head{0.0};     // m, of the energy of the water there
    math::Real pressure{0.0}; // Pa, gauge: at the floor of a tank, at a junction, and 0 for a
                              // lake. Of water at rest: where it moves, it is less
    math::Real inflow{0.0};   // m3/s that `inflow` really brings or takes: a demand
                              // at a place without pressure is not met
    math::Real spill{0.0};    // m3/s over the rim
    bool unknown{false};      // a junction in a closed part: no open way ties it to a surface
                              // or to the air, and any pressure would do. Show none
    bool jolted{false};       // something was done at once: a valve shut in running water, a
                              // tap turned, a pipe joined on, a mouth fallen dry. The pressure
                              // of this one step depends on dt and means nothing. Show none
};

struct PipeReading
{
    math::Real flow{0.0};  // m3/s, over the whole step
    math::Real speed{0.0}; // m/s
    math::Real reynolds{0.0};
    math::Real friction{0.0};      // the Darcy factor
    math::Real wall_loss{0.0};     // m of head, all losses 0 or above
    math::Real fitting_loss{0.0};  // bends, valve, and the way out into water or air
    math::Real pump_lift{0.0};     // m
    math::Real pressure_from{0.0}; // Pa, gauge, in the bore at its two ends. A pump, then the
    math::Real pressure_to{0.0};   // wall, then the fittings stand between them
    bool starved{false};           // its mouth has less water than it could carry
    bool boils{false};             // below the vapor pressure at one end: real water would
                                   // tear there, and the numbers of this pipe are not to be
                                   // trusted. Never where a pressure is unknown or jolted
};

struct Reading
{
    std::vector<VesselReading> vessels;
    std::vector<PipeReading> pipes;
};

// Tanks, pipes and pumps, full of water that does not give way. Concrete and derived from
// nothing, like every world here (ADR 0006).
class PipeWorld
{
public:
    PipeWorld(sim_core::SimulationSettings simulation_settings, PipeSettings pipe_settings,
              std::vector<Vessel> vessels, std::vector<Pipe> pipes);

    // Ok, or InvalidSettings (dt, the water) / InvalidState (a vessel or a pipe).
    sim_core::StepStatus validate() const;

    // Advance by exactly one fixed step. All flows and levels are solved together, so there
    // is no largest step. One that is too hard to solve at once is taken in halves, which is
    // rare. InvalidState, with nothing changed, also when water is put into a place that it
    // cannot leave.
    //
    // It is the implicit midpoint while dt can follow a pipe: second order, and nothing is
    // damped. What moves faster than dt is taken nearer to the end of the step, just so
    // far that it does not ring (docs/04). So at ANY dt
    // - no water is lost,
    // - the energy put in is the energy stored and given off, to rounding. What the size of the
    //   step cost is a line by itself, step_loss. It is never below 0, and 0 while dt is fine
    //   enough.
    sim_core::StepResult step();

    // --- Changing a world between steps (ADR 0020) ---
    //
    // Each call refuses what validate() would refuse about what it is handed, with the same
    // status, and then leaves the world exactly as it was. An index that is out of range is
    // InvalidState. The tick goes on. New things go to the end with an empty tally, and
    // removing one moves the later ones down by one. What is replaced keeps its tally, so a
    // valve or a pump can be turned that way.
    sim_core::StepStatus add_vessel(const Vessel& vessel);
    // Refused while a pipe ends there: take the pipes away first. Renumbers the ends.
    sim_core::StepStatus remove_vessel(std::size_t index);
    sim_core::StepStatus replace_vessel(std::size_t index, const Vessel& vessel);
    sim_core::StepStatus add_pipe(const Pipe& pipe);
    sim_core::StepStatus remove_pipe(std::size_t index);
    sim_core::StepStatus replace_pipe(std::size_t index, const Pipe& pipe);
    sim_core::StepStatus set_pipe_settings(const PipeSettings& settings);
    // One value, and the rest as it is now. `flow` and `level` are state and sit in the same
    // structs, so replacing with a copy that was kept from before would set them back too.
    sim_core::StepStatus set_opening(std::size_t pipe, math::Real opening);
    sim_core::StepStatus set_pump_speed(std::size_t pipe, math::Real speed);
    sim_core::StepStatus set_inflow(std::size_t vessel, math::Real inflow);

    // Pours a bucket into a tank, or takes one out, m3. Counted as inflow. InvalidState when it is
    // not a tank or has less than that.
    sim_core::StepStatus pour(std::size_t index, math::Real volume);

    // --- Reading ---

    // Heads, pressures and flows over the NEXT step: it solves that step and does not take it. So
    // it is right after a change too, and costs as much as a step.
    // Nothing when that step would fail.
    std::optional<Reading> reading() const;

    // Where everything would settle if the tanks kept their levels.
    std::optional<Reading> steady() const;

    // A junction that more water is put into than can get away, or nothing. It is why a step
    // failed, for a message. Valves that a person shuts can bring it about, so no call refuses it.
    std::optional<std::size_t> trapped_junction() const;

    // References valid for the world's lifetime; pointers into them are not, past a step or a
    // change (docs/04). One tally for each, in the same order.
    const std::vector<Vessel>& vessels() const { return state_.vessels; }
    const std::vector<Pipe>& pipes() const { return state_.pipes; }
    const std::vector<VesselTally>& vessel_tallies() const { return state_.vessel_tallies; }
    const std::vector<PipeTally>& pipe_tallies() const { return state_.pipe_tallies; }
    // The head at each vessel over the last step. Where the next search begins.
    const std::vector<math::Real>& heads() const { return state_.heads; }

    // What the last call of step() has cost, done or failed, in units of about 10 ns, and 0 before the
    // first. Nobody can tell from a network how hard its next step will be: most often a few times
    // the number of its pipes, and seldom a thousand times that. This is counted and not timed, so
    // it is the same in every run. Whoever must not wait for ever adds it up. With numbers at the
    // end of what a double holds a unit can take ten times as long. A step that has cost some
    // billions of them is given up, and fails.
    std::uint64_t last_work() const { return last_work_; }

    std::uint64_t tick_count() const { return step_ ? step_->tick_count() : 0; }
    math::Real elapsed_time() const { return step_ ? step_->elapsed_time() : math::Real{0}; }

    const sim_core::SimulationSettings& simulation_settings() const { return simulation_settings_; }
    const PipeSettings& pipe_settings() const { return pipe_settings_; }

private:
    // All that a step changes, so that it can be taken on a copy and kept or dropped whole.
    struct State
    {
        std::vector<Vessel> vessels;
        std::vector<Pipe> pipes;
        std::vector<VesselTally> vessel_tallies;
        std::vector<PipeTally> pipe_tallies;
        std::vector<math::Real> heads;
    };
    bool run(State& state, const detail::Order& order, math::Real dt, int splits,
             std::uint64_t& work) const;
    detail::Outcome run_once(State& state, const detail::Order& order, math::Real dt,
                             std::uint64_t& work) const;
    bool accepts(const Pipe& pipe, const std::vector<Vessel>& vessels) const;

    sim_core::SimulationSettings simulation_settings_;
    PipeSettings pipe_settings_;
    State state_;
    std::optional<time::FixedStep> step_;
    // The order in which the equations are solved. Depends on what is joined to what, and is
    // made again after a change of that. Never changed once made, so copies may share it.
    std::shared_ptr<const detail::Order> order_;
    std::uint64_t last_work_{0};
};
} // namespace malloy::pipes
