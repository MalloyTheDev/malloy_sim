#include "playback.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>

#include <malloy/scenario/draft.hpp>
#include <malloy/scenario/load.hpp>
#include <malloy/scene/scene.hpp>

namespace viewer
{
namespace run_layer = malloy::scenario;
namespace scene = malloy::scene;
namespace view3d = malloy::view3d;
using malloy::sim_core::StepStatus;

view3d::Frame build_frame(const scene::Worlds& worlds, const view3d::Bounds& bounds)
{
    return with_world(worlds,
                      [&](const auto& world) { return view3d::build_frame(world, bounds); });
}

const char* state_text(RunState state)
{
    switch (state)
    {
    case RunState::Ready:
        return "Ready";
    case RunState::Running:
        return "Running";
    case RunState::Paused:
        return "Paused";
    case RunState::Going:
        return "Going there";
    case RunState::Finished:
        return "At the end";
    case RunState::Failed:
        return "Failed";
    }
    return "Unknown";
}

std::string speed_text(int exponent)
{
    return exponent >= 0 ? std::to_string(1 << exponent) : "1/" + std::to_string(1 << -exponent);
}

Playback::Begun Playback::begin(const run_layer::Scenario& scenario,
                                std::optional<std::uint64_t> stop_at, double now)
{
    scene::Timeline::Begun begun =
        scene::Timeline::begin(scene::open_draft(run_layer::make_draft(scenario)));
    if (!begun.run)
    {
        Begun refused;
        for (const scene::Problem& problem : begun.problems)
        {
            refused.problem += (refused.problem.empty() ? "" : "\n") + scene::describe(problem);
        }
        return refused;
    }
    const auto steps = static_cast<std::uint64_t>(std::max(scenario.steps, 0));
    Begun ready;
    ready.run = Playback{std::move(*begun.run), steps, std::min(steps, stop_at.value_or(steps)),
                         now};
    return ready;
}

Playback::Playback(scene::Timeline scene, std::uint64_t steps, std::uint64_t stop, double now)
    : scene_{std::move(scene)},
      stop_{stop},
      pacer_{scene_.worlds().dt(), frame_cap(1 << max_speed_exponent)},
      behind_until_{now},
      history_{steps}
{
    pacer_.set_paused(true, now, 0);
    sample(true);
}

// At most a quarter of a second of waiting at `speed` in one frame, so a stall (a
// dragged window, a breakpoint) is not repaid in a burst.
std::uint64_t Playback::frame_cap(double speed) const
{
    const double cap = std::floor(0.25 * speed / dt());
    if (!std::isfinite(cap) || cap < 1.0)
    {
        return 1;
    }
    return cap > 1e15 ? static_cast<std::uint64_t>(1e15) : static_cast<std::uint64_t>(cap);
}

RunState Playback::state() const
{
    if (failure_ != StepStatus::Ok)
    {
        return RunState::Failed;
    }
    if (target_)
    {
        return RunState::Going;
    }
    if (!pacer_.paused())
    {
        return RunState::Running;
    }
    if (stop_ && tick() == *stop_)
    {
        return RunState::Finished;
    }
    return tick() == 0 ? RunState::Ready : RunState::Paused;
}

bool Playback::can_step() const
{
    const RunState now = state();
    return now == RunState::Ready || now == RunState::Paused || now == RunState::Finished;
}

bool Playback::moving() const
{
    const RunState now = state();
    return now == RunState::Running || now == RunState::Going;
}

malloy::math::Real Playback::time_at(std::uint64_t tick) const
{
    return static_cast<malloy::math::Real>(tick) * dt(); // as every world counts it
}

void Playback::play(double now)
{
    if (!can_step())
    {
        return;
    }
    if (stop_ && tick() >= *stop_)
    {
        stop_.reset(); // whoever plays from the end wants to see more
    }
    pacer_.set_paused(false, now, tick());
}

void Playback::pause(double now)
{
    target_.reset();
    if (!pacer_.paused())
    {
        pacer_.set_paused(true, now, tick());
    }
}

bool Playback::step(double now)
{
    if (!can_step())
    {
        return false;
    }
    if (stop_ && tick() >= *stop_)
    {
        stop_.reset();
    }
    const bool taken = step_once(true);
    pacer_.rebase(now, tick());
    return taken;
}

void Playback::go_to(std::uint64_t tick, double now)
{
    if (!target_)
    {
        play_on_ = state() == RunState::Running;
    }
    pacer_.set_paused(true, now, this->tick());
    if (tick < this->tick())
    {
        scene_.go_near(tick);
        trails_.forget_after(this->tick());
        readouts_.reset();
        failure_ = StepStatus::Ok;
    }
    if (failure_ == StepStatus::Ok)
    {
        target_ = tick;
        arrive(now);
    }
}

// Ends the way to a moment, when it is reached.
void Playback::arrive(double now)
{
    if (target_ != tick())
    {
        return;
    }
    target_.reset();
    sample(true);
    if (play_on_ && !(stop_ && tick() >= *stop_))
    {
        pacer_.set_paused(false, now, tick());
    }
}

void Playback::set_speed_exponent(int exponent, double now)
{
    speed_exponent_ = std::clamp(exponent, -max_speed_exponent, max_speed_exponent);
    pacer_.set_speed(std::ldexp(1.0, speed_exponent_), now, tick());
}

void Playback::advance(double now, std::optional<double> budget)
{
    const auto start = std::chrono::steady_clock::now();
    const auto out_of_time = [&] {
        return budget &&
               std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count() >
                   *budget;
    };
    if (target_)
    {
        for (bool first = true; target_ && tick() < *target_ && (first || !out_of_time());
             first = false)
        {
            if (!step_once(false))
            {
                return;
            }
        }
        arrive(now);
        return;
    }
    if (state() != RunState::Running)
    {
        return;
    }
    std::uint64_t due = pacer_.due(now, tick());
    bool cut = false;
    const std::uint64_t cap = frame_cap(pacer_.speed());
    if (due > cap)
    {
        due = cap;
        cut = true;
    }
    for (std::uint64_t k = 0; k < due; ++k)
    {
        if (k > 0 && out_of_time())
        {
            cut = true;
            break;
        }
        if (!step_once(false))
        {
            return;
        }
        if (stop_ && tick() >= *stop_)
        {
            pacer_.set_paused(true, now, tick());
            sample(true);
            return;
        }
    }
    if (cut)
    {
        pacer_.rebase(now, tick());
    }
    if (cut || pacer_.behind())
    {
        behind_until_ = now + 0.5; // held, so a person can read it
    }
}

bool Playback::step_once(bool single)
{
    const malloy::sim_core::StepResult result = scene_.step();
    if (!result.ok())
    {
        failure_ = result.status;
        target_.reset();
        return false;
    }
    readouts_.reset();
    sample(single);
    return true;
}

// The trails and the plots, every so many steps. `always` is for the ones a person
// chose, or that a run ends at.
void Playback::sample(bool always)
{
    const bool due = history_.due(tick());
    if (due && leaves_trails())
    {
        trails_.record(tick(), build_frame(worlds(), view3d::Bounds{}),
                       worlds().ids(run_layer::EntityKind::Body));
    }
    const std::vector<std::uint64_t>& known = history_.ticks();
    if ((due || always) && (known.empty() || tick() > known.back()))
    {
        history_.record(tick(), time(), readouts());
    }
}

const std::vector<run_layer::Quantity>& Playback::readouts() const
{
    if (!readouts_)
    {
        readouts_ = scene_.readouts();
    }
    return *readouts_;
}

std::uint64_t Playback::end() const
{
    const std::uint64_t far = std::max({scene_.reached(), tick(), target_.value_or(0)});
    if (stop_ && *stop_ >= far)
    {
        return *stop_;
    }
    return far + far / 8 + 1;
}

bool Playback::leaves_trails() const
{
    return worlds().nbody() != nullptr || worlds().charges() != nullptr;
}

std::string Playback::unit(const run_layer::Dimension& dimension) const
{
    return run_layer::unit_label(dimension, scene_.start().units);
}

bool Shown::refresh(const Playback& run, scene::Id selection, double now)
{
    const RunState state = run.state();
    const bool moved = run.tick() != tick_;
    const bool under_way = state == RunState::Running || state == RunState::Going;
    // `now` can be before the last reading only if the clock is not one; the reading
    // is then due, never stuck.
    const bool in_time = now - read_at_ >= interval || now < read_at_;
    const bool due = !read_ || state != state_ || selection != selection_ ||
                     (moved && (!under_way || in_time));
    if (!due)
    {
        return false;
    }
    read_ = true;
    state_ = state;
    selection_ = selection;
    tick_ = run.tick();
    read_at_ = now;
    readouts_ = run.readouts();
    if (tick_ == 0)
    {
        start_ = readouts_;
    }
    changes_ = start_.empty() ? std::vector<std::string>{}
                              : run_layer::changes(start_, readouts_);
    if (const auto* gas = run.worlds().particles())
    {
        walls_ = run_layer::wall_impulses(*gas);
    }
    selected_ = run.worlds().has(selection) ? run.scene().inspect(selection) : Rows{};
    return true;
}
} // namespace viewer
