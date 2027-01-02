#pragma once

#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <malloy/scenario/history.hpp>
#include <malloy/scenario/quantity.hpp>
#include <malloy/scenario/scenario.hpp>
#include <malloy/scene/answers.hpp>
#include <malloy/scene/ready.hpp>
#include <malloy/scene/timeline.hpp>
#include <malloy/view3d/view3d.hpp>

#include "picture.hpp"
#include "scenes.hpp"

// The run a window shows (issue #81): play, pause, step, go to a moment and the
// speed of playback, over a scene::Timeline that only ever advances by whole calls to
// step() (ADR 0022). No window, no input and no drawing, so the tests drive it
// directly and compare its states with a plain loop's.
namespace viewer
{
// Calls `f` with the one world that is there. A scene holds one science for now, and
// one of the seven worlds with it.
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
    if (const auto* world = worlds.cars())
    {
        return f(*world);
    }
    if (const auto* world = worlds.pipes())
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

// A reason as the library has it, with a capital at its start.
std::string sentence(std::string reason);

// Playback speeds are powers of two, from 1/64 to 64 times the usual one. That is one unit of
// time of the scene for each second of waiting. In a scene with units whose steps are long it
// is as many minutes, hours or days as up to sixty steps take.
inline constexpr int max_speed_exponent = 6;
double usual_speed(double dt, malloy::scenario::Units units);

class Playback
{
public:
    struct Begun;

    // Ready at step 0, to stop where the scene says or at `stop_at`, whichever is
    // first. Or why it cannot be run.
    static Begun begin(const Start& start, std::optional<std::uint64_t> stop_at, double now);
    static Begun begin(const malloy::scenario::Scenario& scenario,
                       std::optional<std::uint64_t> stop_at, double now);
    // The same run from step 0 with the settings of `scenario`, those of its start that no
    // change can reach included. What was changed on the way is changed again, each at
    // the step nearest to its old time.
    Begun again(const malloy::scenario::Scenario& scenario, std::optional<std::uint64_t> stop_at,
                double now) const;
    // The step of such a run that is nearest in time to one of this run.
    std::uint64_t same_moment(std::uint64_t tick, const malloy::scenario::Scenario& scenario) const;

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
    void set_speed(double speed, double now); // the nearest to it that there is

    // --- Changing (ADR 0022) ---

    // Changes the run now, or says why not and leaves it alone. `field` is what the hand is
    // on: changes in a row with the same one are undone together, until end_field(). A run
    // on its way to a step stays where it is changed.
    //
    // A change made after going back takes the place of the later ones. The run with
    // those is kept first, and open_copy() brings it back.
    std::vector<malloy::scene::Problem> change(std::vector<malloy::scene::Change> group,
                                               const std::string& field);
    // The same by whoever makes the change itself, all in one, and says why it was refused.
    std::vector<malloy::scene::Problem> change_by(
        const std::function<std::vector<malloy::scene::Problem>(malloy::scene::Timeline&)>& make);
    void end_field() { scene_.end_field(); }

    // How things are built is edited beside the run, which goes on as it is (ADR 0022). One
    // without a number of its own has to get one first, from new_id().
    std::vector<malloy::scene::Problem> edit_recipe(malloy::scene::Recipe recipe,
                                                    const std::string& field);
    std::vector<malloy::scene::Problem> remove_recipe(malloy::scene::Id id);
    malloy::scene::Id new_id() { return scene_.new_id(); }

    // What to change for a ready-made thing. Only its numbers are new to the run.
    malloy::scene::Making ready(const std::string& id, const malloy::scene::Spot& spot)
    {
        return malloy::scene::make_ready(scene_, id, spot);
    }
    // To just before the last change, and back to just after it. A run that was playing
    // plays on from there. An edit of a recipe leaves the run where it is.
    void undo(double now);
    void redo(double now);

    // A run as it was before later changes of it were dropped.
    struct Copy
    {
        malloy::scene::Record record;
        std::shared_ptr<const malloy::scenario::Scenario> scenario;
        std::optional<std::uint64_t> stop;
        std::uint64_t tick{0};    // where it stood when it was kept
        std::size_t edits{0};     // how many times something was changed
        std::uint64_t changed{0}; // the step of the last time
        std::string last;         // and what that was
    };
    static constexpr std::size_t most_copies = 5; // the oldest goes first
    const std::vector<Copy>& copies() const { return copies_; }
    // Goes back to one, with the settings that it was started with, and keeps the run
    // there is now in its place if that has changes. Or nothing happens, and false: its nodes
    // and those of now can be too much for one scene.
    bool open_copy(std::size_t which, double now);
    std::uint64_t kept() const { return kept_; } // how many there have been

    // --- Keeping it (docs/14) ---

    // Whether there is something that no file has: a change, or other settings.
    bool unsaved() const { return unsaved_ || scene_.unsaved(); }
    void mark_saved();

    // The steps due at `now`, or the ones on the way. `budget` is a cap on the real
    // seconds spent stepping in this frame, and none for tests, where a run has to be
    // the same on any machine. What cannot be run now is dropped by rebasing the
    // pacer: the run falls behind instead of bursting.
    void advance(double now, std::optional<double> budget);
    // In place of advance(), in a frame in which time stands still: a hand is on a thing.
    // The run goes on afterwards as if the wait had not been.
    void hold(double now) { pacer_.rebase(now, tick()); }

    // --- Reading ---

    RunState state() const;
    bool can_step() const;
    // Running, or on the way to a step: what Pause stops.
    bool moving() const;
    // Whether it plays, or will once it is where it is going.
    bool plays_on() const { return target_ ? play_on_ : state() == RunState::Running; }
    // Whether playback has lately been slower than asked for. The states are the same
    // ones, only later.
    bool behind(double now) const { return now < behind_until_; }
    // Why the step after this one failed; Ok when it has not.
    malloy::sim_core::StepStatus failure() const { return failure_; }

    // What the run was started from. Its changes are not in there.
    const malloy::scenario::Scenario& scenario() const { return *scenario_; }
    const malloy::scene::Timeline& scene() const { return scene_; }
    const malloy::scene::Worlds& worlds() const { return scene_.worlds(); }
    malloy::scenario::ScenarioType type() const { return worlds().type(); }
    std::uint64_t tick() const { return scene_.tick(); }
    malloy::math::Real time() const { return worlds().elapsed_time(); }
    malloy::math::Real dt() const { return worlds().dt(); }
    malloy::math::Real time_at(std::uint64_t tick) const;
    int speed_exponent() const { return speed_exponent_; }
    double speed() const; // time of the scene for each second of waiting
    std::string speed_text() const; // "1/4 s", "2 T", "10 days"
    // The time in words, where seconds would say little: "3 y 109 d". Empty elsewhere.
    std::string clock_text() const;
    std::string clock_text(std::uint64_t tick) const;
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

    // Another number whenever there may be other things, or other values than stepping gives:
    // something was changed, or the clock has passed the step of a change in either direction.
    std::uint64_t version() const { return version_; }
    // How many times something was changed: how often Undo has something to take back.
    std::size_t edits() const;
    // From which step on it is not what its file says it was, until it is saved as it is.
    std::optional<std::uint64_t> parted() const
    {
        return scene_.differs() == settled_ ? std::nullopt : scene_.differs();
    }
    // Those since it was saved or opened. None when some were only taken back.
    std::size_t new_edits() const { return edits() > saved_edits_ ? edits() - saved_edits_ : 0; }
    // What was changed, one line each with its step, or nothing.
    std::string changes_text() const;

    // The readouts of this step, computed once however many ask: a diagnostic of N
    // bodies can cost as much as a step.
    const std::vector<malloy::scenario::Quantity>& readouts() const;
    // The ones of step 0.
    const std::vector<malloy::scenario::Quantity>& first_readouts() const { return first_; }

    // --- What theory says (scene/answers.hpp) ---

    // The answers that hold since the start, or since the last time something was changed.
    std::vector<malloy::scene::Answer> answers() const;
    // From which step on they hold. It can be a later one than that of the change, when the
    // run went back to between two of very many.
    std::uint64_t left_alone_since() const;
    // How many balls of a gas had each speed since then, up to this step.
    std::optional<malloy::scene::SpeedRecord::Spread> speeds() const;

private:
    std::vector<malloy::scene::Problem> changed(
        bool acted,
        const std::function<std::vector<malloy::scene::Problem>(malloy::scene::Timeline&)>& make);
    // A moment from which on nobody has touched the run, until the next one.
    struct Since
    {
        std::uint64_t tick;
        malloy::scene::Worlds worlds;
        std::vector<malloy::scenario::Quantity> readouts;
        malloy::scene::SpeedRecord speeds;
    };
    std::size_t touches() const;
    const Since* since() const;
    void remember();

    using From = std::shared_ptr<const malloy::scenario::Scenario>;
    Playback(malloy::scene::Timeline scene, From scenario, std::optional<std::uint64_t> limit,
             double now);

    void keep_saved(const Playback& before);

    static Begun started(malloy::scene::Record record, From scenario,
                         std::optional<std::uint64_t> limit, double now);
    std::uint64_t frame_cap(double speed) const;
    bool step_once(bool single);
    void sample(bool always);
    void arrive(double now);
    void head_for(std::uint64_t tick, double now);
    void stay();
    // The moments stay that had no more changes before them than `kept`.
    void has_changed(std::size_t kept);
    Copy copy() const;
    void keep(Copy copy);

    malloy::scene::Timeline scene_;
    From scenario_;
    std::optional<std::uint64_t> limit_; // the last step that was asked for, if any was
    std::optional<std::uint64_t> stop_;
    double usual_speed_{1.0};
    malloy::view3d::Pacer pacer_;
    int speed_exponent_{0};
    std::optional<std::uint64_t> target_;
    bool play_on_{false}; // on arrival at the target
    malloy::sim_core::StepStatus failure_{malloy::sim_core::StepStatus::Ok};
    double behind_until_{0.0};
    Trails trails_;
    malloy::scenario::History history_;
    std::vector<Copy> copies_;
    std::uint64_t kept_{0};
    // What was last saved or opened, to tell a run that was begun again from it. The scene
    // knows only of changes.
    From saved_scenario_;
    std::vector<malloy::scene::TimedChange> saved_changes_;
    std::vector<malloy::scene::Recipe> saved_recipes_;
    std::size_t saved_edits_{0};
    std::optional<std::uint64_t> settled_; // where it had parted from its file by then
    bool unsaved_{false};
    std::uint64_t version_{0};
    mutable std::optional<std::vector<malloy::scenario::Quantity>> readouts_;
    std::vector<malloy::scenario::Quantity> first_;
    // By how many changes had been made by then: the newest ones, each from the first time
    // that the run passes it until what led to it is changed.
    std::map<std::size_t, Since> since_;
    mutable std::size_t touches_{0}; // among the first `counted_` changes
    mutable std::size_t counted_{0};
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
    // The selected thing as a hand has it, which is no moment of the run. The next
    // refresh() reads the run again.
    void hold(const Playback& run, const malloy::scene::Worlds& worlds);
    // What theory says about it, and how many balls of a gas have each speed.
    const std::vector<malloy::scene::Answer>& answers() const { return answers_; }
    const std::optional<malloy::scene::SpeedRecord::Spread>& speeds() const { return speeds_; }
    const Rows& walls() const { return walls_; } // particles only
    const Rows& selected() const { return selected_; }
    // What to say about each thing that is too far out to be calculated well (ADR 0029),
    // after its name.
    // Most often there is none.
    const std::map<malloy::scene::Id, std::string>& too_far_out() const { return far_; }
    // The selected thing as it was then, for its fields; nothing when there is none.
    const std::optional<malloy::scenario::Object>& object() const { return object_; }

private:
    void look_far(const malloy::scene::Worlds& worlds);

    bool read_{false};
    RunState state_{RunState::Ready};
    std::uint64_t version_{0};
    malloy::scene::Id selection_{malloy::scene::no_id};
    std::uint64_t tick_{0};
    double read_at_{0.0};
    Rows readouts_;
    std::vector<std::string> changes_;
    std::vector<malloy::scene::Answer> answers_;
    std::optional<malloy::scene::SpeedRecord::Spread> speeds_;
    Rows walls_;
    Rows selected_;
    std::map<malloy::scene::Id, std::string> far_;
    std::optional<malloy::scenario::Object> object_;
};
} // namespace viewer
