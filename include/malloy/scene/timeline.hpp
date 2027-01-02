#pragma once

#include <cstddef>
#include <cstdint>
#include <deque>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <vector>

#include <malloy/scenario/quantity.hpp>
#include <malloy/scene/change.hpp>
#include <malloy/scene/scene.hpp>
#include <malloy/scene/worlds.hpp>
#include <malloy/sim_core/sim_core.hpp>

namespace malloy::scene
{
// A run written down: what it started from and what was changed on the way, in the
// order of the ticks. Running a record gives the same numbers every time, to the last
// bit, on the same program and platform (docs/04). This is what is saved.
struct Record
{
    Scene start; // its last_id counts the objects added since as well
    std::vector<TimedChange> changes;
};

// What a run was like on arrival at a tick, before the changes made there, in 64 bits.
// Saved with a run, it tells whether a later version of the program, or another
// computer, still computes the same (docs/04 promises neither).
struct Print
{
    std::uint64_t tick{0};
    std::uint64_t bits{0};

    bool operator==(const Print&) const = default;
};

// How much a timeline may keep for going back: of the copies at even distances, and of
// those at the newest changes, which are at most 16, as many bytes again. Two of the
// first and four of the second are kept however large a run is.
struct Keep
{
    std::size_t copies{64};
    std::size_t bytes{std::size_t{256} << 20U};
};

// How much the edits of recipes that can be undone may take, in bytes: each keeps a text as
// it was. Past this the oldest are forgotten, and the last one never is.
inline constexpr std::size_t max_edit_text = std::size_t{64} << 20U;

// A run that can be changed while it goes, and taken back to any earlier moment (ADR
// 0022). Every way of changing a scene goes through one of these, so there is one
// list of changes and one undo.
//
// The state at a tick is what the start and the changes give, so going back is
// computing it again, from the start or from a copy kept on the way. Nothing here runs
// backward. Copies are kept at even distances, and on arrival at the ticks of the
// newest changes, so undoing one of those costs no steps.
//
// The name, notes and units of the scene, its timestep and its seed belong to the start.
// They are not changes, and no undo covers them: another one is another run, begun with
// now() or start().
//
// Undo and rewind are two things. Undo takes the last change out of the run and goes
// back to just before it. Rewind (go_to) moves the clock and leaves the list alone.
//
// Which files of models there are is no part of the run either, and no step for undo().
//
// A recipe as it is being edited is no part of the run. Going back leaves it alone, and so
// does a change made after going back. What it built is part of the run, a Build among the
// changes. Edits and changes share one undo, in the order in which they were made.
class Timeline
{
public:
    struct Begun;

    // Starts a run at tick 0, or says why it cannot be started. A saved run begins the
    // same way, with its changes, which are made again as their ticks are reached.
    static Begun begin(Record record, Keep keep = {});
    static Begun begin(Scene scene);

    // --- Reading ---

    const Worlds& worlds() const { return worlds_; }
    std::uint64_t tick() const { return worlds_.tick_count(); }

    // The recipes: the text as it is edited now, and `built` as of this tick.
    const std::vector<Recipe>& recipes() const { return recipes_; }
    // One of them, until the next call that changes anything, or null.
    const Recipe* recipe(Id id) const;

    // Where an object came from, which is nowhere for what was put in by hand. Also for one
    // that was removed or undone.
    Origin origin(Id id) const;

    // The models from files that the scene has, and one of them, until the next keep_model(),
    // or null.
    const std::vector<ModelFile>& models() const { return start_.models; }
    const ModelFile* model(Id id) const { return find_model(start_, id); }

    // What an object is drawn as, which is no model for most. Also for one that was removed
    // or undone.
    Shown shown(Id id) const;

    // The names at this moment, those of objects that have been removed included, and
    // the label of anything that the start or the list of
    // changes speaks of, also when it is not there at this tick. A recipe is not among the
    // names() and has a label.
    const Names& names() const { return names_; }
    std::string label(Id id) const;
    std::string plain_label(Id id) const; // without a name of its own, "Tank 3"

    std::vector<scenario::Quantity> inspect(Id id) const { return worlds_.inspect(id, names_); }
    std::vector<scenario::Quantity> readouts() const { return worlds_.readouts(names_); }

    // The scene this run started from, and the list of its changes. The first done()
    // of them have been made on the way to this tick, and the rest will be made again
    // at theirs. The recipes of the start have their texts as they are edited now.
    const Scene& start() const { return start_; }
    const std::vector<TimedChange>& changes() const { return changes_; }
    std::size_t done() const { return done_; }
    Record record() const { return {start_, changes_}; }

    // A change in words, for a list of them, with the names of this moment:
    // "Moon: Mass 3 kg", "Remove Crate", "Friction coefficient 0.5". Its numbers have six
    // digits, or all it takes to read them back when it is to be `exact`. A turn is in
    // degrees (degrees_of()).
    std::string describe(const Change& change, bool exact = false) const;

    // The scene of this moment, for "make this the new start": begin() it. It continues
    // very nearly and not exactly, as scenario::moment() says: resting contacts are
    // found anew, and time and tallies start at 0.
    Scene now() const;

    // The last tick this run has been computed to: as far as going forward only
    // repeats what was seen.
    std::uint64_t reached() const { return reached_; }

    // The first recorded change that was not taken when it was made again, as a place
    // in changes(), and why. Nothing in a run made here. A file that is damaged, or
    // from a version that computed differently, can have one.
    struct Refused
    {
        std::size_t change{0};
        Problem problem;
    };
    std::optional<Refused> refused() const;

    // Why the change at a place in changes() was not taken, or null when it was, or when
    // it has not been reached.
    const Problem* refusal(std::size_t change) const;

    // At most 16 prints, spread over the steps that have been computed and, from expect(),
    // those still ahead.
    std::vector<Print> prints() const;

    // What a saved run was like, to be compared as their ticks are reached. Those after
    // a tick where something is changed are dropped with the future they belong to.
    void expect(const std::vector<Print>& prints);

    // The first tick of expect() at which the run was not what that said, or nothing. They
    // parted there or since the print before it. The run is as good as any, and not the one
    // that was saved.
    std::optional<std::uint64_t> differs() const { return differs_; }

    // --- Running ---

    // One step, and then the changes recorded for the tick it leads to. A step that
    // fails leaves the run where it was.
    sim_core::StepResult step();

    // Goes to a tick in either direction, with the changes made there. Ok, or why the
    // step that leads on failed: the run is then at the tick before it.
    sim_core::StepStatus go_to(std::uint64_t tick);

    // The part of going back that takes no steps: to the nearest copy at or before a
    // tick. For a screen that shows the way from there, or that can be told to stop, one
    // step() at a time. It does nothing for a tick that is ahead, and going near to
    // where the run is forgets where undo_near() or redo_near() was leading.
    void go_near(std::uint64_t tick);

    // --- Changing ---

    // The Id for an object about to be added. Each is given once, also when the object
    // is then refused or undone.
    Id new_id();

    // Changes the run now: all of the group, undone together, or none of it and why. A
    // change made after going back starts a new future: the later ones are dropped, and
    // whoever wants to keep those keeps record() first.
    //
    // Changes in a row that name the same `field` are undone together, so a drag, or
    // typing 12.5, is one step back. It names what the hand is on, the object included,
    // such as "12 mass": two objects' masses are two steps back. At one tick a value
    // that is set again takes the place of the one before it in the list. An empty
    // `field` is always a step of its own.
    std::vector<Problem> change(std::vector<Change> group, const std::string& field = {});
    std::vector<Problem> change(Change one, const std::string& field = {});

    // Adds one object, or says why not. `id` receives its Id.
    std::vector<Problem> add(scenario::Object object, std::string name = {}, Id* id = nullptr);

    // Removes an object with what has to go with it, as one group.
    std::vector<Problem> remove(Id id);

    // The next change or edit is undone on its own even if it names the same field.
    void end_field()
    {
        field_.clear();
        edit_field_.clear();
    }

    // --- Keeping a model ---

    // Adds a model from a file to the scene, or finds the one that is there already, with the
    // same contents and the same scale. `id` is its number, for Shown::model. Its own `id` is not
    // looked at, and neither is its `file` when the same contents are here already, since one file
    // is enough for two sizes. Or it says why not, and nothing is kept.
    //
    // It alters no run, stays when the run goes back, and is not undone: a drawing that lies
    // ready is no event. What is drawn as it comes and goes with the Adds. One that nothing is
    // drawn as is left out when the scene is saved.
    struct Kept
    {
        Id id{no_id};
        std::vector<Problem> problems;

        bool ok() const { return problems.empty(); }
    };
    Kept keep_model(ModelFile model);

    // --- Editing a recipe ---

    // Both alter no run, move no clock and stay when the run goes back. Each is one step
    // for undo(), after whatever was done before it. Or they say why not, and nothing is
    // edited.

    // Gives a recipe this kind, name and text, or adds it at the end when its `id`, from
    // new_id(), is new. Its `built` is not looked at: only a Build sets that. Edits of one
    // recipe in a row that name the same `field` are one step back, as with change(), and
    // the clock may go on or back between them. One that changes nothing is no edit.
    std::vector<Problem> set_recipe(Recipe recipe, const std::string& field = {});

    // What it built stays, and so does what the objects say of where they came from.
    std::vector<Problem> remove_recipe(Id id);

    // --- Undoing ---

    bool can_undo() const { return !changes_.empty() || !edits_.empty(); }
    bool can_redo() const { return !undone_.empty(); }

    // Whether undo() would take back, or redo() put back, an edit of a recipe. Neither then
    // touches changes(), and the run stays where it is.
    bool undoes_edit() const;
    bool redoes_edit() const;

    // What undo() would take back, in words, or nothing: "Edit Domino ring", or the last
    // change of its group as describe() has it, or what the group built when it built.
    std::string undo_words() const;

    // Takes back the last thing that was done. An edit gives the recipe its text from
    // before. A group is taken out of the run, which goes to the moment just before it was
    // made. Nothing moves when it is still ahead, because the run was taken back, or
    // when it only gave names.
    //
    // Ok, or why a step on the way failed, as go_to() says. That can only happen in a
    // run that was opened and has not been there yet.
    sim_core::StepStatus undo() { return arrive_at(undo_near()); }

    // Puts it back, and goes to the moment after it was made, also when that is ahead.
    // Nothing moves when it only gave names.
    sim_core::StepStatus redo() { return arrive_at(redo_near()); }

    // The same without the steps, as go_near() is: they return the tick to step() to.
    // Both can be called again before it is reached, and so can everything else: a
    // change first takes the steps that are left, and going somewhere forgets them.
    std::uint64_t undo_near();
    std::uint64_t redo_near();

    // The screen is on its way to this tick, as if one of those had led there.
    void head_for(std::uint64_t tick);

    // Whether the list of changes or a recipe differs from what was last saved, or from
    // what the run began with. Moving the clock changes neither.
    bool unsaved() const { return stamp() != saved_ || edit_stamp_ != saved_edit_; }
    void mark_saved();

private:
    // A change with the mark of the list that ends in it, for unsaved().
    struct Undone
    {
        TimedChange change;
        std::uint64_t stamp{0};
    };

    // An edit holds the recipe as it is not now: as it was before, and once the edit is
    // undone as it was after. Undo and redo both trade the one for the other.
    struct Edit
    {
        Recipe other;            // of `built` only what the start has, when it was removed
        bool there{false};       // whether there is another, or only its Id
        std::size_t place{0};    // in the list of recipes
        std::uint64_t group{0};  // the last group of changes that had been made before it
        std::uint64_t stamp{0};  // the mark of the recipes as they are not now
    };

    // What redo() puts back: one group of changes, or an edit when there are none.
    struct Redo
    {
        std::vector<Undone> changes;
        Edit edit;
    };

    Timeline(Scene start, Worlds worlds, std::vector<TimedChange> changes, Keep keep);

    std::uint64_t stamp() const { return stamps_.empty() ? 0 : stamps_.back(); }
    sim_core::StepStatus arrive_at(std::uint64_t tick);
    std::uint64_t head_for(std::uint64_t target, std::uint64_t changed);
    std::size_t first_at(std::uint64_t tick) const;
    void arrive();
    void make_changes();
    void make_change(std::size_t index);
    void know(const Thing& thing);
    void find_names();
    void take_name(const Change& change);
    void find_builds();
    void take_build(const Change& change);
    std::vector<Problem> text_problem(std::size_t text, std::size_t changes) const;
    void trade(Edit& edit);
    void record_edit(Edit edit);
    void cut_to(std::size_t count);
    const Worlds* marked() const;
    void keep();
    void mark();
    void forget_after(std::uint64_t tick);
    const Worlds& nearest(std::uint64_t tick) const;
    void load(std::uint64_t tick);
    std::vector<Problem> named(std::vector<Problem> problems,
                               const std::vector<Change>& group) const;

    Scene start_;
    Worlds worlds_;
    Names names_;
    Keep keep_;

    std::map<Id, scenario::ObjectKind> kinds_; // of every object that the run has had
    std::map<Id, Origin> origins_;             // of those that came from somewhere
    std::map<Id, Shown> shown_;                // of those that are drawn as a model

    std::vector<Recipe> recipes_; // those of start_, with what was built by this tick

    std::vector<TimedChange> changes_; // in the order of their ticks
    std::vector<std::uint64_t> stamps_; // one for each of them
    std::size_t done_{0};
    std::deque<Edit> edits_;    // of recipes, in the order they were made in
    std::vector<Redo> undone_;  // the last at the back
    std::map<std::size_t, Problem> refused_; // by the place of the change

    std::map<std::uint64_t, std::uint64_t> expected_; // prints, by their ticks
    std::optional<std::uint64_t> differs_;

    std::set<Id> given_; // by new_id(), and not used yet
    std::uint64_t last_group_{0};
    std::uint64_t last_stamp_{0};
    std::uint64_t saved_{0};
    std::uint64_t edit_stamp_{0}; // of the recipes as they are edited now
    std::uint64_t saved_edit_{0};
    std::string field_;      // of the last change, when nothing was done since
    std::string edit_field_; // of the last edit, in the same way
    std::uint64_t reached_{0};
    std::optional<std::uint64_t> heading_; // where undo_near() or redo_near() leads

    // Copies of the run on arrival at a tick, before the changes made there, in the
    // order of their ticks.
    std::vector<Worlds> kept_;    // at even distances, tick 0 first
    std::vector<Worlds> marks_;   // at the ticks of the newest changes
    std::uint64_t spacing_{1};    // ticks between two of kept_
};

struct Timeline::Begun
{
    std::optional<Timeline> run;
    std::vector<Problem> problems; // why there is none
};
} // namespace malloy::scene
