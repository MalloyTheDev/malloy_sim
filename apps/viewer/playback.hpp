#pragma once

#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <malloy/scenario/history.hpp>
#include <malloy/scenario/quantity.hpp>
#include <malloy/scenario/scenario.hpp>
#include <malloy/scene/timeline.hpp>
#include <malloy/view3d/view3d.hpp>

#include "picture.hpp"

// The run a window shows (issue #81): play, pause, step, go to a moment and the
// speed of playback, over a scene::Timeline that only ever advances by whole calls to
// step() (ADR 0022). No window, no input and no drawing, so the tests drive it
// directly and compare its states with a plain loop's.
namespace viewer
{
// Calls `f` with the one world that is there. A scene holds one science for now, and
// one of the five worlds with it.
template <typename F>
auto with_world(const malloy::scene::Worlds& worlds, F&& f)
{
    if (const auto* world = worlds.nbody())
    {
        return f(*world);
    }
    if (const auto* world = worlds.particles())
    {
        return f(*world);
    }
    if (const auto* world = worlds.rigid())
    {
        return f(*world);
    }
    if (const auto* world = worlds.springs())
    {
        return f(*world);
    }
    return f(*worlds.charges());
}

malloy::view3d::Frame build_frame(const malloy::scene::Worlds& worlds,
                                  const malloy::view3d::Bounds& bounds);

enum class RunState
{
    Ready, // step 0, not started
    Running,
    Paused,
    Going,    // on the way to a moment somebody asked for
    Finished, // at the step it was to stop at; playing goes on from there
    Failed,   // a step failed; it holds the last good state
};

const char* state_text(RunState state);

// Playback speeds are powers of two, from 1/64 to 64: units of time of the scene for
// each second of waiting.
inline constexpr int max_speed_exponent = 6;
std::string speed_text(int exponent); // "1/4", "2"

class Playback
{
public:
    struct Begun;

    // Ready at step 0, to stop where the scenario says or at `stop_at`, whichever is
    // first. Or why the scenario cannot be run as a scene.
    static Begun begin(const malloy::scenario::Scenario& scenario,
                       std::optional<std::uint64_t> stop_at, double now);

    // --- Running ---

    void play(double now);
    void pause(double now); // also stops on the way to a moment
    // One step of a run that is not playing; false when there is none to take.
    bool step(double now);
    // Goes to a step, back or ahead, and plays on from there if it was playing. Going
    // back loses nothing: playing again takes the same steps. The steps on the way
    // are taken by advance(), as many as there is time for.
    void go_to(std::uint64_t tick, double now);
    void set_speed_exponent(int exponent, double now);

    // The steps due at `now`, or the ones on the way. `budget` is a cap on the real
    // seconds spent stepping in this frame, and none for tests, where a run has to be
    // the same on any machine. What cannot be run now is dropped by rebasing the
    // pacer: the run falls behind instead of bursting.
    void advance(double now, std::optional<double> budget);

    // --- Reading ---

    RunState state() const;
    bool can_step() const;
    // Running, or on the way to a step: what Pause stops.
    bool moving() const;
    // Whether playback has lately been slower than asked for. The states are the same
    // ones, only later.
    bool behind(double now) const { return now < behind_until_; }
    // Why the step after this one failed; Ok when it has not.
    malloy::sim_core::StepStatus failure() const { return failure_; }

    const malloy::scene::Timeline& scene() const { return scene_; }
    const malloy::scene::Worlds& worlds() const { return scene_.worlds(); }
    malloy::scenario::ScenarioType type() const { return worlds().type(); }
    std::uint64_t tick() const { return scene_.tick(); }
    malloy::math::Real time() const { return worlds().elapsed_time(); }
    malloy::math::Real dt() const { return worlds().dt(); }
    malloy::math::Real time_at(std::uint64_t tick) const;
    int speed_exponent() const { return speed_exponent_; }
    std::optional<std::uint64_t> stop() const { return stop_; }
    std::optional<std::uint64_t> going_to() const { return target_; }
    std::string unit(const malloy::scenario::Dimension& dimension) const;

    // The step at the right end of the timeline: the stop, or a little past the last
    // one that was reached.
    std::uint64_t end() const;

    bool leaves_trails() const;
    const Trails& trails() const { return trails_; }
    // What was recorded on the way, also of the steps after this one when the run has
    // been taken back: they will be the same.
    const malloy::scenario::History& history() const { return history_; }

    // The readouts of this step, computed once however many ask: a diagnostic of N
    // bodies can cost as much as a step.
    const std::vector<malloy::scenario::Quantity>& readouts() const;

private:
    Playback(malloy::scene::Timeline scene, std::uint64_t steps, std::uint64_t stop,
             double now);

    std::uint64_t frame_cap(double speed) const;
    bool step_once(bool single);
    void sample(bool always);
    void arrive(double now);

    malloy::scene::Timeline scene_;
    std::optional<std::uint64_t> stop_;
    malloy::view3d::Pacer pacer_;
    int speed_exponent_{0};
    std::optional<std::uint64_t> target_;
    bool play_on_{false}; // on arrival at the target
    malloy::sim_core::StepStatus failure_{malloy::sim_core::StepStatus::Ok};
    double behind_until_{0.0};
    Trails trails_;
    malloy::scenario::History history_;
    mutable std::optional<std::vector<malloy::scenario::Quantity>> readouts_;
};

struct Playback::Begun
{
    std::optional<Playback> run;
    std::string problem; // why there is none
};

// The values the panels show (docs/11, section 6.2): one consistent set from one
// step, read at most ten times a second while it runs, and at once whenever something
// a person did, or the end of the run, changed what is there to read.
class Shown
{
public:
    using Rows = std::vector<malloy::scenario::Quantity>;
    static constexpr double interval = 0.1; // wall-clock seconds

    // Call once a frame. True when the rows were read again.
    bool refresh(const Playback& run, malloy::scene::Id selection, double now);

    std::uint64_t tick() const { return tick_; }
    const Rows& readouts() const { return readouts_; }
    // How far each readout is from its value at step 0, in words.
    const std::vector<std::string>& changes() const { return changes_; }
    const Rows& walls() const { return walls_; } // particles only
    const Rows& selected() const { return selected_; }

private:
    bool read_{false};
    RunState state_{RunState::Ready};
    malloy::scene::Id selection_{malloy::scene::no_id};
    std::uint64_t tick_{0};
    double read_at_{0.0};
    Rows start_; // the readouts at step 0
    Rows readouts_;
    std::vector<std::string> changes_;
    Rows walls_;
    Rows selected_;
};
} // namespace viewer
