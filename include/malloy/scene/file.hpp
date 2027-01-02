#pragma once

#include <cstddef>
#include <cstdint>
#include <iosfwd>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include <malloy/scene/scene.hpp>
#include <malloy/scene/timeline.hpp>

// The scene file (ADR 0022): a scene, its names, and the changes of its run, as text
// that a person can read and a program can compare. docs/14_SCENE_FILE.md describes it
// line by line.
//
// Like a scenario file it comes from outside, so it is read with limits and never
// trusted. Nothing it does not know is skipped: a science, a kind of object, a setting
// or a word that this version lacks is refused by name, so that saving a file again
// never loses what somebody put in it.
namespace malloy::scene
{
// Something a run is claimed to give, as `# check` lines are for a scenario file: at a
// step, one number of the whole run or of one object, and how far off it may be.
struct Check
{
    std::uint64_t tick{0};
    Id id{no_id};         // the object, or no_id for the readouts of the run
    std::string quantity; // "energy", "momentum_x", "position_z": see measure()
    Real value{0.0};
    Real tolerance{0.0};

    bool operator==(const Check&) const = default;
};

// What a file holds beside the record: where the run stood when it was saved, what it
// was like on the way, and what it is claimed to give.
struct SceneFile
{
    Record record;
    std::uint64_t tick{0};
    std::vector<Print> prints;
    std::vector<Check> checks;
};

// The models from files that something in a run is drawn as, at its start or later. The others
// are left out of a file, and these are the ones whose files it needs (model_files.hpp).
std::vector<ModelFile> models_in_use(const Record& record);

// The text of a file. Every number reads back as the same double.
std::string write_scene(const SceneFile& file);

struct SceneRead
{
    std::string error; // "line 12: ...", printable ASCII, or empty when it was read
    SceneFile file;    // meaningful only when ok()

    // The lines the objects, the science and the changes stand on, for saying where a
    // problem is.
    std::map<Id, std::size_t> lines;

    bool ok() const { return error.empty(); }
};

// Reads the text. What it means for a run is for Timeline::begin() to judge.
SceneRead read_scene(std::istream& input);

// A run from a file, at tick 0, or why there is none: at most 100 reasons, each with
// its line where it has one. Going on to `file.tick`, where the run stood, is for the
// caller, since it can take long.
struct OpenedScene
{
    std::optional<Timeline> run;
    SceneFile file;
    std::vector<std::string> errors;
};
OpenedScene open_scene(std::istream& input);
OpenedScene open_scene_file(const std::string& path);

// Whether a file is meant to be a scene: its name ends in .mscene, or the first thing it
// says, after comments, is malloy_scene. Only an ordinary file is looked into: what comes
// through a pipe can be read once.
bool is_scene_file(const std::string& path);

// A run as a file, with these checks.
SceneFile to_file(const Timeline& run, std::vector<Check> checks = {});

// Saves it, as scenario::save_text() does, and returns why it could not, or nothing. It
// is opened first, so what was saved can be opened. Notes lose the control characters
// that a file cannot hold.
std::string save_scene(const std::string& path, const SceneFile& file, bool replace);

// --- Checks ---

// A number of the run at this moment, by the name of its row in readouts(), or in
// inspect() for an object: the label in small letters, with _ between the words, without
// what stands in brackets, and with the axis at the end. "Angular momentum (world)" has
// angular_momentum_x. Nothing when there is no such row, or no number in it now.
std::optional<Real> measure(const Timeline& run, Id id, const std::string& quantity);

// The same of several names at once, for a state that is in no Timeline. In the order of the names.
std::vector<std::optional<Real>> measure(const Worlds& worlds, const Names& names, Id id,
                                         const std::vector<std::string>& quantities);

// Every name that measure() knows at this moment, for an error or a list.
std::vector<std::string> measurable(const Timeline& run, Id id);

struct CheckResult
{
    std::optional<Real> value; // what the run gives
    bool ok{false};
};
CheckResult check_now(const Timeline& run, const Check& check);
} // namespace malloy::scene
