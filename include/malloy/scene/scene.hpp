#pragma once

#include <cstddef>
#include <cstdint>
#include <map>
#include <string>
#include <utility>
#include <vector>

#include <malloy/math/quat.hpp>
#include <malloy/math/vec3.hpp>
#include <malloy/rigid/rigid_body3d.hpp>
#include <malloy/scenario/draft.hpp>
#include <malloy/scenario/quantity.hpp>
#include <malloy/scenario/scenario.hpp>

// What somebody made: a road, a planet, a bench with one spring (ADR 0022). Plain
// data. Nothing here steps and nothing here is a world: the worlds of a run are
// built from a scene (worlds.hpp), and a Timeline runs, changes and rewinds them
// (timeline.hpp).
//
// A scene holds one science for now: one of the five 3D types, cars on a road, or water in
// pipes. It sits above the scenario layer and every domain, and none of them knows it exists.
namespace malloy::scene
{
using math::Real;
using scenario::Units;

// The lasting number of an object, a science, a recipe or a model file. It is given once and
// never used again, also after the object is gone, so a selection, a trail, a name or a change
// can hold it. A world knows its objects by their place in a list, which shifts when one is
// removed; worlds.hpp keeps the two together.
//
// At most max_id, so that one fits a Real exactly: a spring's `a` and `b` and a pipe's `from`
// and `to` hold the Ids of the objects they join.
using Id = std::uint64_t;
inline constexpr Id no_id = 0;
inline constexpr Id max_id = (Id{1} << 53) - 1;

// Where an object came from: the recipe that built it and the name it has in there, which
// comes from its cause ("7/12"). No recipe when somebody put it in by hand. It is given
// with the object and never changes.
struct Origin
{
    Id recipe{no_id};
    std::string item; // one line, as a name is

    bool operator==(const Origin&) const = default;
};

// What a body is drawn as: a model from a file of the scene (ModelFile), or some parts of it.
// No model when it is drawn as the shape it touches with. It is given with the object and never
// changes, and no number of a run depends on it. Only a model, a box or a ball among the 3D
// rigid bodies can have one.
struct Shown
{
    Id model{no_id};
    std::vector<std::uint32_t> parts; // by their place in the file, going up. Empty is all of it
    math::Vec3 at{};   // the point of the scaled model that is at the body's place: where it
                       // balances, which is MassProperties3D::center_of_mass
    math::Quat turn{}; // the body's own axes in the model, MassProperties3D::orientation

    bool operator==(const Shown& other) const;
};

// Where a point of the scaled model stands while the body is there.
math::Vec3 point_of_model(const rigid::RigidBody3D& body, const Shown& shown,
                          const math::Vec3& point);

// One object. Its values are those of a line of a scenario file, by the names and in
// the order of scenario::fields(), except that a Field marked `index` holds an Id
// where the file has a place in a list. A pipe that ends in the open air has no_id there.
struct Thing
{
    Id id{no_id};
    std::string name; // UTF-8 on one line, and may be empty
    scenario::Object object;
    Origin origin{};
    Shown shown{};

    bool operator==(const Thing&) const = default;
};

// "Moon", or for an object without a name its kind and number: "Box 12".
std::string label(const Thing& thing);

// The names of the objects and sciences that have one.
using Names = std::map<Id, std::string>;

// Why a name cannot be given, or nothing when it can: at most 200 bytes of valid
// UTF-8 without control characters.
std::string name_error(const std::string& name);

// Why a scene, or a change to a run, is refused.
struct Problem
{
    Id id{no_id};      // the object, science, recipe or model it is about, or no_id for all
    std::string who;   // its label, or empty
    std::string field; // the value to mend, as in scenario::Problem, or empty
    std::string reason;

    bool operator==(const Problem&) const = default;
};

// "Moon: mass must be above 0", or the reason alone for the whole scene.
std::string describe(const Problem& problem);

// A science of a scene. It has a number and a name of its own, by which a change of a
// setting finds it, so that a scene can one day hold two of one kind.
struct Science
{
    Id id{no_id};
    std::string name; // as an object's, and may be empty

    // Its type, its timestep and its settings. The lists of bodies, springs and planes
    // stay empty, as in a Draft. `steps` and `output_every` are kept for a scenario
    // file, and a run of a scene does not stop at them.
    scenario::Scenario settings;
};

// Its name, or "Gravity", "Rigid bodies".
std::string label(const Science& science);

// Something that builds objects: a node graph. Its text is for whoever reads it
// (malloy_nodes) and is not looked into here. The objects it built say so themselves
// (Thing::origin), and the changes of a run say when (Build in change.hpp).
struct Recipe
{
    Id id{no_id};
    std::string kind;  // "nodes"
    std::string name;  // as an object's, and may be empty
    std::string text;  // as it was last edited, lines divided by \n
    std::string built; // as it was when it last built something in the run, or empty

    bool operator==(const Recipe&) const = default;
};

// What a scene holds of them at most. The texts of a scene are all that its recipes and
// the builds of its run hold, added up.
inline constexpr std::size_t max_recipes = 1000;
inline constexpr std::size_t max_recipe_text = std::size_t{4} << 20U;  // bytes of one text
inline constexpr std::size_t max_scene_text = std::size_t{64} << 20U;  // and of all of them
inline constexpr std::size_t max_text_line = 32000; // so that one fits a line of a file

// Its name, or "Recipe 9".
std::string label(const Recipe& recipe);

// Why a text cannot be that of a recipe, or nothing when it can: valid UTF-8 within the
// limits above, without control characters other than a tab and \n.
std::string text_error(const std::string& text);

// Why an object cannot say that it came from there, or nothing when it can: a recipe has a
// number up to the last one given, and the name in it is one that name_error() takes. A
// recipe that is gone is no reason.
std::string origin_error(const Origin& origin, Id last_id);

// Why a recipe cannot be kept: its kind, which is 1 to 32 lower-case letters, its name or
// a text, each named as the `field`.
std::vector<Problem> problems(const Recipe& recipe);

// A model from another program, in a file beside the scene file (model_files.hpp). The scene
// keeps which file it is and not what is in it.
struct ModelFile
{
    Id id{no_id};
    std::string name;       // as an object's, and may be empty
    std::string file;       // its name in the folder `models` beside the scene file
    std::string hash;       // SHA-256 of the file, as 64 digits from 0 to 9 and a to f
    std::uint64_t bytes{0}; // how large the file is
    Real scale{1.0};        // how many times as large as in the file it is taken
    std::string credit;     // who made it and under what license, on one line. May be empty

    bool operator==(const ModelFile&) const = default;
};

// What a scene holds of them at most, and what each may be. malloy_gltf reads no larger file
// and no more parts.
inline constexpr std::size_t max_models = 1000;
inline constexpr std::uint64_t max_model_bytes = std::uint64_t{256} << 20U;
inline constexpr std::size_t max_model_parts = 10000;
inline constexpr std::size_t max_file_name = 200; // bytes
inline constexpr std::size_t max_credit = 2000;   // bytes

// Its name, or "Model file 9".
std::string label(const ModelFile& model);

// Why a file of a model cannot have this name, or nothing when it can: one that ends in .glb
// and names a file in its folder and nothing else, on Windows and on Linux. A scene file is a
// stranger's, and no name in it may lead anywhere else.
std::string file_name_error(const std::string& file);

// Why a model file cannot be kept, each reason with its `field`.
std::vector<Problem> problems(const ModelFile& model);

// Why the second of two models cannot be in one scene with the first, or nothing when it can:
// two files with one name that are not the same file. Windows takes "Ship.glb" and "ship.glb"
// for one name, so they have to be written alike.
std::string clash(const ModelFile& a, const ModelFile& b);

struct Scene
{
    std::string name;  // one line
    std::string notes; // any number of lines; a file holds 10,000
    Units units{Units::SI};

    Science science;
    std::vector<Thing> things;
    std::vector<Recipe> recipes;
    std::vector<ModelFile> models;

    // The highest Id ever given, those of objects that are gone included. A run
    // raises it as it gives new ones (timeline.hpp).
    Id last_id{no_id};
};

// The object with this Id, or null.
const Thing* find(const Scene& scene, Id id);
Thing* find(Scene& scene, Id id);

// The recipe with this Id, or null.
const Recipe* find_recipe(const Scene& scene, Id id);

// The model file with this Id, or null.
const ModelFile* find_model(const Scene& scene, Id id);

// Why an object cannot be drawn as it says, or nothing when it can. The model must be one of
// the scene, and the parts go up with none twice.
std::string shown_error(const Thing& thing, const Scene& scene);

// Puts an object at the end of the scene under the next Id, and returns that. When the
// numbers have run out it adds nothing and returns no_id.
Id add(Scene& scene, scenario::Object object, std::string name = {});

// What is wrong with a spring or a pipe whose ends are both this.
const char* joined_to_itself(Real end);

// --- Where a scene starts ---

// An empty scene, as blank_draft() makes one: a rigid scene has a floor and gravity.
// In SI its constants are the measured ones (constants()), and without units they
// are 1. The type must be one that fits_a_scene().
Scene blank_scene(scenario::ScenarioType type, Units units = Units::SI);

// A draft or a scenario as a scene, with new Ids from 1 in the order of the file:
// bodies, planes, springs, and then the science. A scenario file does not say what its
// numbers are in, so that is for the caller to say, and a file nobody has vouched for
// has no units.
Scene open_draft(const scenario::Draft& draft, Units units = Units::None);

// --- Back to a scenario ---

// The draft a scene is checked and run as, with the Id of each of its objects. Also
// how a scene is saved as a scenario file, which has no room for names, units, recipes or
// models, and none for cars or pipes at all: write_draft() gives no text for them.
struct SceneDraft
{
    scenario::Draft draft;
    std::vector<Id> bodies; // in the order of draft.bodies
    std::vector<Id> springs;
    std::vector<Id> planes;
    // What a draft cannot hold: a type that does not fit a scene, an Id that is missing,
    // too large or used twice, a name that is none, a spring or a pipe that joins something
    // other than two objects of the scene, or a recipe or a model that cannot be kept.
    std::vector<Problem> problems;
};
SceneDraft to_draft(const Scene& scene);

// Every reason the scene cannot run, and none when it can. An empty scene can: it is
// where somebody starts to build. The values are judged by the parser and the world,
// as those of a scenario file are (ADR 0018). At most 100 are listed.
std::vector<Problem> problems(const Scene& scene);

// What can run but is probably a mistake: scenario::warnings(), and in an SI scene a
// constant that is not the measured one. The scene must have no problems.
std::vector<Problem> warnings(const Scene& scene);

// --- Units (ADR 0016) ---

// A constant of nature a science has as a setting, by that setting's name, with the
// value CODATA recommended in 2022, in SI.
struct Constant
{
    const char* setting; // "g", "coulomb"
    const char* name;    // "gravitational constant"
    Real value;
};
std::vector<Constant> constants(scenario::ScenarioType type);
} // namespace malloy::scene
