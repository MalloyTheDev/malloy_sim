#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <variant>
#include <vector>

#include <malloy/math/vec3.hpp>
#include <malloy/scenario/quantity.hpp>
#include <malloy/scene/change.hpp>
#include <malloy/scene/scene.hpp>
#include <malloy/scene/timeline.hpp>
#include <malloy/scene/worlds.hpp>

// One scene run many times with one thing different each time, and what came of each (ADR
// 0032): a throw at 41 angles, a car from ten speeds, an orbit with four timesteps. Every run
// is a copy of its own, so none of it touches the run that it is asked about.
namespace malloy::scene
{
// The one number that is different from run to run.
struct Vary
{
    enum class What : std::uint8_t
    {
        Field,      // of the object `id`: `name` is that of a Set, "mass" or "px"
        Setting,    // of the science `id`: "gravity", and "dt" and "seed" as well
        ThrowAngle, // of a body that moves: how far its velocity points above the level, in
                    // degrees. Its speed and the way it goes over the ground stay
        ThrowSpeed, // of a body that moves: its speed, 0 or more. The direction stays
    };
    What what{What::Field};
    Id id{no_id};
    std::string name;    // not looked at for a throw
    std::size_t part{0}; // which of its values, where it has several: 2 for the z of "px"

    bool operator==(const Vary&) const = default;
};

// What there is to say about such a number before anybody tries it.
struct Varied
{
    Vary vary;
    std::string label; // "Mass", "Position (world) X"
    scenario::Dimension dimension{};
    std::string unit; // where it is not that of the dimension: "degrees"
    Real now{0.0};    // what it is in the run at this moment
};

// A turn, which a Set takes in radians, is in degrees here, as a person types it. It is about the
// axis that somebody gave the thing last, or once it has turned away from that, about the one that
// it stands turned about.
std::optional<Varied> varied(const Timeline& run, const Vary& vary);
// Every number of an object or of the science that can be tried. What a spring or a pipe joins
// is none, and neither are the axis of a turn and a seed that nothing draws from.
std::vector<Varied> can_vary(const Timeline& run, Id id);

// A number to read in a run, by a name of measurable(), or the time since the number was set.
struct Reading
{
    Id id{no_id}; // the object, or no_id for the whole run
    std::string quantity;

    bool operator==(const Reading&) const = default;
};
inline constexpr const char* time_reading = "time"; // for the whole run

struct Wanted
{
    enum class When : std::uint8_t
    {
        AtTheEnd,
        Largest, // of all steps from the start to the end, those two included
        Smallest,
    };
    Reading reading;
    When when{When::AtTheEnd};

    bool operator==(const Wanted&) const = default;
};

// A run can end when something happens: the ball is down again, the car stands. The number
// has to come to the value from the other side, so one that begins there does not end the run.
// The moment is found between two steps, on the straight line from the one to the other. What a
// change of the run does at a step is at once, and ends the run at that step.
struct Ending
{
    Reading reading;
    Real value{0.0};
    bool rising{false}; // it comes from below. Otherwise it falls to the value

    bool operator==(const Ending&) const = default;
};

inline constexpr std::size_t max_tries = 1000;
inline constexpr std::size_t max_wanted = 20;
inline constexpr std::uint64_t max_all_steps = 1'000'000'000'000; // of all runs together

struct Plan
{
    // What is different: a number with its values, or the changes of each run for what is more
    // than one number, as when nodes build with another input (malloy_nodes, build_again()).
    std::variant<Vary, std::vector<std::vector<Change>>> what;
    std::vector<Real> values; // with changes, what each run is called by, and as many

    // The step at which it is set, after what the run changes there. Everything before is the
    // same for all. A timestep and a seed belong to the start, and take no other than 0.
    std::uint64_t from{0};
    std::uint64_t steps{0}; // from there on, at most. With another timestep it is the same time
    std::optional<Ending> ending; // and a run that does not come to it has no result
    std::vector<Wanted> wanted;
    Id follow{no_id}; // the object whose path is kept, or none
};

// So many values from the first to the last, both exactly: at even distances, or each so many
// times the one before it, which takes two numbers on one side of 0. None when there is no such
// row, and the first alone for one.
std::vector<Real> evenly(Real first, Real last, std::size_t count);
std::vector<Real> by_factors(Real first, Real last, std::size_t count);

// What came of one of the runs.
struct Tried
{
    enum class State : std::uint8_t
    {
        Waiting, // or under way
        Done,
        Failed, // and `problem` says why
    };
    Real value{0.0};
    State state{State::Waiting};
    std::vector<Real> results;    // one for each Plan::wanted, when it is done
    std::uint64_t steps{0};       // how many it took
    Real time{0.0};               // from Plan::from to its end, which can be between two steps
    std::string problem;          // a sentence without its end: "Ball: mass must be above 0"
    std::string warning;          // why the numbers may not be good, or empty (ADR 0029)
    std::vector<math::Vec3> path; // at most max_path places at even distances in time, and
                                  // where it ended
};
inline constexpr std::size_t max_path = 200;

// The runs, one after the other. Nothing here starts a thread: whoever has one to spare calls
// go_on() there and hands over what is ready. Everything else waits while it is at work, also
// reading, so that thread makes the copies. What a run gives does not depend on how many
// steps are asked for at once, nor on the other runs.
class ManyRuns
{
public:
    struct Begun;
    // Or why nothing can be tried. That one value cannot is told by its run. Nothing is
    // stepped yet.
    static Begun begin(Record record, Plan plan);

    // At most so many steps on. False when there is nothing left to do.
    bool go_on(std::uint64_t steps);

    const Plan& plan() const { return plan_; }
    const std::vector<Tried>& tried() const { return tried_; } // in the order of the values
    std::size_t finished() const { return current_; }          // how many of the first ones

    // For a bar: how many steps are behind, and how many there are at most. A run that ends
    // early leaves its others out, so the first ends at the second.
    std::uint64_t steps_done() const { return done_; }
    std::uint64_t most_steps() const { return most_; }

    // The step at which the run sets the number again by itself, so that from there on all
    // runs have the same. Nothing when it does not. Changes of a throw are not looked for.
    std::optional<std::uint64_t> set_again() const;

    // One of the runs as it stands for itself. Opened, it is that run to the last bit: to look
    // at, or to go on with. Or why there is none.
    struct Opened
    {
        Record record;
        std::vector<Problem> problems;

        bool ok() const { return problems.empty(); }
    };
    Opened record_of(std::size_t index) const;

private:
    // The numbers of one moment that anybody asked for, in the order of asked_.
    using Numbers = std::vector<std::optional<Real>>;

    // A run that is under way.
    struct Running
    {
        Worlds worlds;
        std::uint64_t left{0};
        std::uint64_t every{1};          // steps between two places of the path
        std::size_t next{0};             // of the changes of the record
        Real began{0.0};                 // the time at which the number was set
        std::optional<math::Vec3> place; // of what is followed, after the last step
        Numbers before;
        Numbers largest;
        Numbers smallest;
    };

    ManyRuns(Record record, Plan plan, Timeline base);

    bool comes_to_the_start() const { return base_.tick() < plan_.from; }
    bool varies_start() const;
    std::uint64_t steps_of(std::size_t index) const;
    std::vector<Problem> changes_of(std::size_t index, const Worlds& at,
                                    std::vector<Change>& out) const;
    std::vector<Problem> start_with(Real value, Scene& start) const;

    void begin_run();
    void step_run();
    std::vector<Problem> make_changes(Worlds& worlds, const std::vector<Change>& changes) const;
    bool came_to_end(const Numbers& before, const Numbers& now, Real& part) const;
    void warn_of_far();
    void note(const Numbers& now);
    Numbers read(const Running& run) const;
    void finish(const Numbers& end);
    void fail(std::string problem);
    void close();

    Record record_;
    Plan plan_;
    Timeline base_; // as it is at Plan::from, once it has come there
    std::vector<Reading> asked_;
    bool every_step_{false}; // whether they are read at each step, or only at the end
    std::vector<Tried> tried_;
    std::size_t current_{0};
    std::optional<Running> running_;
    std::uint64_t done_{0};
    std::uint64_t most_{0};
};

struct ManyRuns::Begun
{
    std::optional<ManyRuns> runs;
    std::vector<Problem> problems; // why there are none
};
} // namespace malloy::scene
