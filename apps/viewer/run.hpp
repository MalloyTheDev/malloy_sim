#pragma once

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <optional>
#include <ostream>
#include <string>
#include <type_traits>
#include <utility>

#include <malloy/scenario/history.hpp>
#include <malloy/scenario/load.hpp>
#include <malloy/scenario/quantity.hpp>
#include <malloy/scenario/run.hpp>
#include <malloy/scenario/scenario.hpp>
#include <malloy/view3d/view3d.hpp>

#include "picture.hpp"

// One run of one scenario, as the viewer controls it (issue #81): play, pause,
// step, reset and playback speed over a world that only ever advances by whole
// calls to step(). No window, no input and no drawing, so the tests drive it
// directly and compare its states with a plain loop's.
namespace viewer
{
enum class RunState
{
    Ready,    // tick 0, not started
    Running,
    Paused,
    Finished, // at the last tick; it holds the final state
    Failed,   // a step failed; it holds the last good state
};

inline const char* state_text(RunState state)
{
    switch (state)
    {
    case RunState::Ready:
        return "Ready";
    case RunState::Running:
        return "Running";
    case RunState::Paused:
        return "Paused";
    case RunState::Finished:
        return "Finished";
    case RunState::Failed:
        return "Failed";
    }
    return "Unknown";
}

// Playback speeds are powers of two, from 1/64 to 64.
inline constexpr int max_speed_exponent = 6;

inline std::string speed_text(int exponent)
{
    return exponent >= 0 ? std::to_string(1 << exponent) + "x"
                         : "1/" + std::to_string(1 << -exponent) + "x";
}

// A template over the world, not a base class: the five 3D worlds share nothing
// but step(), validate() and the run-layer and render-model overloads (ADR
// 0006, rule 12).
template <typename World>
class Run
{
public:
    using Scenario = malloy::scenario::Scenario;
    using Make = World (*)(const Scenario&);
    using Readout = decltype(malloy::scenario::readout(std::declval<const World&>()));

    // Points and charges leave trails; the other types have nothing to trace.
    static constexpr bool leaves_trails =
        std::is_same_v<World, malloy::nbody::NBody3DWorld> ||
        std::is_same_v<World, malloy::charges::Charge3DWorld>;

    struct Options
    {
        std::optional<std::uint64_t> stop_at; // an end before the scenario's own
        std::ostream* reports{nullptr};       // where the terminal's lines go
        bool record_history{false};
    };

    // Ready at tick 0. The scenario must have loaded (load_scenario_file), so
    // its world validates. Nothing is printed until report() or reset() is
    // called.
    Run(Scenario scenario, Make make, const Options& options, double now)
        : scenario_{std::move(scenario)},
          make_{make},
          options_{options},
          steps_{static_cast<std::uint64_t>(std::max(scenario_.steps, 0))},
          end_tick_{std::min(steps_, options.stop_at.value_or(steps_))},
          dt_{scenario_.simulation.dt},
          pacer_{dt_, frame_cap(1 << max_speed_exponent), end_tick_},
          history_{steps_}
    {
        start(now);
    }

    // Back to tick 0 and paused, by building the world again from the scenario,
    // never from bodies(): the rigid warm-start impulses (ADR 0011) and the
    // particle generator (ADR 0010) are world state too. The playback speed is
    // kept.
    void reset(double now)
    {
        start(now);
        report();
    }

    // The report line of the current tick. Stepping prints the ones due.
    void report() const
    {
        if (options_.reports != nullptr)
        {
            *options_.reports << malloy::scenario::report_line(
                                     static_cast<std::int64_t>(tick_), readout())
                              << '\n';
        }
    }

    // The world's readout at the current tick, computed once however many ask:
    // the report line, the history and a panel. A diagnostic of N bodies can
    // cost as much as a step.
    const Readout& readout() const
    {
        if (!readout_)
        {
            readout_ = malloy::scenario::readout(*world_);
        }
        return *readout_;
    }

    void play(double now)
    {
        if (can_step())
        {
            pacer_.set_paused(false, now, tick_);
        }
    }

    void pause(double now)
    {
        if (state() == RunState::Running)
        {
            pacer_.set_paused(true, now, tick_);
        }
    }

    // One step of a run that is not playing; false when there is none to take.
    bool step()
    {
        return can_step() && step_once(true);
    }

    void set_speed_exponent(int exponent, double now)
    {
        speed_exponent_ = std::clamp(exponent, -max_speed_exponent, max_speed_exponent);
        pacer_.set_speed(std::ldexp(1.0, speed_exponent_), now, tick_);
    }

    // The steps due at `now`, run one at a time. `budget` is a cap on the real
    // seconds spent stepping in this frame (none on a synthetic clock, so a
    // headless run is the same on any machine). Whatever cannot be run now is
    // dropped by rebasing the pacer: the run falls behind instead of bursting.
    void advance(double now, std::optional<double> budget)
    {
        if (state() != RunState::Running)
        {
            return;
        }
        std::uint64_t due = pacer_.due(now, tick_);
        bool cut = false;
        const std::uint64_t cap = frame_cap(pacer_.speed());
        if (due > cap)
        {
            due = cap;
            cut = true;
        }
        const auto start = std::chrono::steady_clock::now();
        for (std::uint64_t k = 0; k < due; ++k)
        {
            if (budget && k > 0 &&
                std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count() >
                    *budget)
            {
                cut = true;
                break;
            }
            if (!step_once(false))
            {
                return;
            }
        }
        if (cut)
        {
            pacer_.rebase(now, tick_);
        }
        if (cut || pacer_.behind())
        {
            behind_until_ = now + 0.5; // held, so a person can read it
        }
    }

    RunState state() const
    {
        if (failure_ != malloy::sim_core::StepStatus::Ok)
        {
            return RunState::Failed;
        }
        if (tick_ >= end_tick_)
        {
            return RunState::Finished;
        }
        if (!pacer_.paused())
        {
            return RunState::Running;
        }
        return tick_ == 0 ? RunState::Ready : RunState::Paused;
    }

    // Whether the run could go on and is not playing: Play and Step are offered.
    bool can_step() const
    {
        return state() == RunState::Ready || state() == RunState::Paused;
    }

    // Whether playback is held. A run that ended while playing is not paused,
    // so a front end can tell to replay it after a reset.
    bool paused() const { return pacer_.paused(); }

    // Why the step after the current tick failed; Ok when none has.
    malloy::sim_core::StepStatus failure() const { return failure_; }

    // Whether playback has recently been slower than asked for. The states are
    // the same states, only later.
    bool behind(double now) const { return now < behind_until_; }

    const World& world() const { return *world_; }
    const Scenario& scenario() const { return scenario_; }
    std::uint64_t tick() const { return tick_; }
    std::uint64_t end_tick() const { return end_tick_; }
    int speed_exponent() const { return speed_exponent_; }
    const Trails& trails() const { return trails_; }
    const malloy::scenario::History& history() const { return history_; }

private:
    // At most a quarter of a second of simulated time at `speed` in one frame,
    // so a stall (a dragged window, a breakpoint) is not repaid in a burst.
    std::uint64_t frame_cap(double speed) const
    {
        const double cap = std::floor(0.25 * speed / dt_);
        if (!std::isfinite(cap) || cap < 1.0)
        {
            return 1;
        }
        return cap > 1e15 ? static_cast<std::uint64_t>(1e15) : static_cast<std::uint64_t>(cap);
    }

    void start(double now)
    {
        world_.emplace(make_(scenario_));
        readout_.reset();
        tick_ = 0;
        failure_ = malloy::sim_core::StepStatus::Ok;
        behind_until_ = now;
        pacer_.set_paused(true, now, 0);
        trails_.clear();
        history_.clear();
        sample(true);
    }

    // The trails and the plots, at the same tick interval. `always` is for the
    // ticks a person chose, or that end the run, whatever the interval.
    void sample(bool always)
    {
        const bool due = history_.due(tick_);
        if constexpr (leaves_trails)
        {
            if (due)
            {
                trails_.record(malloy::view3d::build_frame(*world_, malloy::view3d::Bounds{}));
            }
        }
        if (options_.record_history && (due || always))
        {
            history_.record(tick_, world_->elapsed_time(),
                            malloy::scenario::quantities(readout()));
        }
    }

    bool step_once(bool single)
    {
        const malloy::sim_core::StepResult result = world_->step();
        if (!result.ok())
        {
            failure_ = result.status;
            return false;
        }
        ++tick_;
        readout_.reset();
        if (scenario_.output_every > 0 &&
            tick_ % static_cast<std::uint64_t>(scenario_.output_every) == 0)
        {
            report();
        }
        sample(single || tick_ == end_tick_);
        return true;
    }

    Scenario scenario_;
    Make make_;
    Options options_;
    std::uint64_t steps_;
    std::uint64_t end_tick_;
    double dt_;
    malloy::view3d::Pacer pacer_;
    std::optional<World> world_;
    mutable std::optional<Readout> readout_; // of the current tick, once asked for
    std::uint64_t tick_{0};
    malloy::sim_core::StepStatus failure_{malloy::sim_core::StepStatus::Ok};
    int speed_exponent_{0};
    double behind_until_{0.0};
    Trails trails_;
    malloy::scenario::History history_;
};
} // namespace viewer
