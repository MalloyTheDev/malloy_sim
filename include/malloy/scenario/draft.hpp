#pragma once

#include <array>
#include <cstddef>
#include <iosfwd>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include <malloy/charges/charges.hpp>
#include <malloy/math/real.hpp>
#include <malloy/math/vec3.hpp>
#include <malloy/nbody/nbody.hpp>
#include <malloy/particles/particles.hpp>
#include <malloy/pipes/pipes.hpp>
#include <malloy/rigid/rigid.hpp>
#include <malloy/scenario/inspect.hpp>
#include <malloy/scenario/problems.hpp>
#include <malloy/scenario/quantity.hpp>
#include <malloy/scenario/scenario.hpp>
#include <malloy/springs/springs.hpp>

// Making a scenario, as opposed to running one (ADR 0018). A Draft holds what a
// person types: the values of a scenario file, one list of numbers for each
// object line. It is not a world and nothing steps it. To run, it is written as
// scenario text and that text is read back by parse_scenario(), so
//
//   - what runs is exactly what a saved file holds, and
//   - the parser and the world's validate() stay the only judges of a value.
//
// Like the rest of the run layer these are plain data and plain functions with
// a switch over ScenarioType inside (ADR 0006), and none of them needs a window.
namespace malloy::scenario
{
// The kinds of object line, each with the key it is written with. Two kinds
// share `rigid_body3d`: a Sphere3's moments of inertia are computed from its
// mass and radius, a RigidBody3's are typed, as a gyroscope's are.
enum class ObjectKind
{
    Body,        // body
    Body3,       // body3
    Particle,    // particle
    Particle3,   // particle3
    RigidBody,   // rigid_body
    RigidStatic, // rigid_static
    RigidBox,    // rigid_box
    Box3,        // rigid_box3d
    Shape3,      // rigid_shape3d
    Sphere3,     // rigid_body3d
    RigidBody3,  // rigid_body3d
    SpringNode,  // spring_body
    SpringNode3, // spring_body3
    Spring,      // spring
    Charge,      // charge
    Charge3,     // charge3
    Ground,      // ground
    Plane3,      // plane3
    Car,         // car, in a scene file only (ADR 0022)
    Stretch,     // stretch, the same
    Tank,        // tank, the same, and so are the next three
    Junction,    // junction
    Lake,        // lake
    Pipe,        // pipe
};

// One thing a person edits: a number, or the two or three numbers of a vector.
struct Field
{
    const char* label; // "Mass", "Position (world)"
    const char* names; // as in the file's documentation: "mass", "px py pz"
    Dimension dimension{};
    std::size_t count{1};
    math::Real start{0.0};  // what a new object begins with, in each component
    bool index{false};      // the number of a node, counted from 0. Of a pipe, -1 is the open air
    const char* note{""};   // for a tooltip; may be empty
};

// The fields of a kind, in the order `Object::values` holds them.
std::span<const Field> fields(ObjectKind kind);

// Of a field that people give in another unit than that of its dimension: its name, and how many
// of it there are in one of those. The width of a pipe is in mm and a flow in L/s. Nothing for
// the rest.
struct DailyUnit
{
    const char* name;
    math::Real in_one;
};
std::optional<DailyUnit> daily_unit(ObjectKind kind, const Field& field);

// The place in fields(kind) of the field a Problem names, or nothing when it
// names none of them.
std::optional<std::size_t> field_of(ObjectKind kind, std::string_view name);

const char* kind_name(ObjectKind kind); // "Box", "Sphere", "Spring", ...
const char* key(ObjectKind kind);       // "rigid_box3d", ...
EntityKind entity_kind(ObjectKind kind);

// The names of the two fields that say what a spring or a pipe joins: "a" and "b", or "from"
// and "to".
std::array<const char*, 2> end_names(ObjectKind kind);

// Each of the three moments of inertia a Sphere3 is written with: a solid ball's,
// 2/5 m r^2.
math::Real ball_inertia(math::Real mass, math::Real radius);

struct Object
{
    ObjectKind kind{ObjectKind::Body3};
    std::vector<math::Real> values; // one for each component of fields(kind)

    bool operator==(const Object&) const = default;
};

struct Draft
{
    std::string name;  // one line
    std::string notes; // any number of lines

    // The type and the settings of the whole scenario. Its lists of bodies,
    // springs and planes stay empty: the objects are below.
    Scenario settings;

    std::vector<Object> bodies; // what the world moves, in file order
    std::vector<Object> springs;
    std::vector<Object> planes;
};

// The numbers of one field of an object, by the first of the field's names: "mass",
// "px". Empty when its kind has no such field, or it has too few values.
std::span<math::Real> values_of(Object& object, std::string_view name);
std::span<const math::Real> values_of(const Object& object, std::string_view name);

const std::vector<Object>& objects(const Draft& draft, EntityKind kind);

// The object, or null when the draft has no such one.
const Object* find(const Draft& draft, const Entity& entity);
Object* find(Draft& draft, const Entity& entity);

// --- Where a draft starts ---

// A scenario of this type with nothing in it, at the file format's defaults,
// but 10,000 steps long. A rigid3d one also has a floor at z = 0, gravity 9.8
// downward, restitution 0 and friction 0.5, so a box put in it lands. Cars have a level
// road without an end, and the standard gravity of the Earth. Pipes have water at 20 C.
Draft blank_draft(ScenarioType type);

// A scenario as a draft. Of a turned 3D body it keeps an axis and an angle that
// give the same orientation, to the last bit where such a pair is found and
// within a few units in the last place otherwise. A 3D sphere is a Sphere3 only
// when its moments of inertia are exactly the computed ones, and a body with half-widths is
// a Box3 only when it has exactly those of that box. Otherwise it is a Shape3.
Draft make_draft(const Scenario& scenario, std::string name = {}, std::string notes = {});

// A 3D body with half-widths as a Shape3, also when its moments happen to be those of a box.
Object shape_object(const rigid::RigidBody3D& body);

// A run as it is now: the scenario it was started from, with the objects and the
// settings its world has at this moment, changed or not (ADR 0020), and the random
// number stream carried on. Its time and its tallies start again at 0. So does what the rigid
// contact solver remembers of the step before, which no scenario can hold, so
// bodies resting on each other continue very nearly, not exactly, as they would
// have.
Scenario moment(const Scenario& started, const nbody::NBody3DWorld& world);
Scenario moment(const Scenario& started, const particles::ParticleWorld3D& world);
Scenario moment(const Scenario& started, const rigid::Rigid3DWorld& world);
Scenario moment(const Scenario& started, const springs::SpringWorld3D& world);
Scenario moment(const Scenario& started, const charges::Charge3DWorld& world);
Scenario moment(const Scenario& started, const cars::CarWorld& world);
// The places of the vessels in a picture are not in the world, so they are left out.
Scenario moment(const Scenario& started, const pipes::PipeWorld& world);

// A file's opening comment: its first paragraph as describe() reads it, and the
// lines after that, without the template library's `# check` lines, which a
// changed scenario would not keep to.
struct OpeningComment
{
    std::string name;
    std::string notes;
};
OpeningComment read_opening_comment(std::istream& input);

// --- Changing it ---

// What can be added to a draft of this type, the usual choice first.
std::vector<ObjectKind> kinds(ScenarioType type);

// A new object that overlaps nothing in the draft where there is room for it. A
// spring joins the last two nodes at their present distance, and there is none
// to give while the draft has fewer than two.
std::optional<Object> new_object(ObjectKind kind, const Draft& draft);

// Moves a particle to the first cell of a grid over the walls that no other one is near, or
// to the middle when they are all taken.
void place_between_walls(Object& particle, const Draft& draft);

// Puts an object at the end of its list, since the order of a file is the order
// its world computes in, and returns where it went.
Entity add(Draft& draft, Object object);

// Adds a copy where there is room for it: for a particle, the first free place
// between the walls, and for any other body the first along x from the original.
// A spring's copy joins the same two nodes, and a plane's is the same plane.
// Nothing happens when there is no such object.
std::optional<Entity> duplicate(Draft& draft, const Entity& entity);

// Removes an object. A node takes its springs with it, and the springs of later
// nodes are renumbered. False when there is no such object.
bool remove(Draft& draft, const Entity& entity);

// Fills the walls of a particle draft with a grid of gas, as the `lattice` and
// `lattice3` keys do, with one particle object for each (nz is 1 in 2D). Returns
// why it could not, in the parser's own words, or nothing.
std::string add_gas(Draft& draft, int nx, int ny, int nz, math::Real mass,
                    math::Real radius, math::Real speed);

// --- Writing it ---

// The scenario file. Every number is the shortest decimal that reads back as the
// same double, in every locale. The text is plain ASCII except for the name and
// the notes, which keep their UTF-8. `lines`, when given, receives the line each
// object was written on. Empty for cars and pipes, which no scenario file can hold.
std::string write_draft(const Draft& draft, SourceLines* lines = nullptr);

// make_draft() and write_draft() in one. A scenario that was parsed comes back
// with every value it had, but for the last places of a turned body's
// orientation or a slanted plane's normal (see make_draft). One built in memory
// can hold what no file can. For an immovable 2D box, or an immovable disc that
// moves, the parser refuses what is written. A box's inertia is computed from its
// size again, and the radius of a 3D box, which its world never reads, is left out.
std::string write_scenario(const Scenario& scenario, const std::string& name = {},
                           const std::string& notes = {});

// A file name for a scenario: "Ring of boxes!" gives "ring_of_boxes.scn". Only
// lower-case ASCII letters, digits and underscores, never a name Windows keeps
// for itself, and "scenario.scn" when nothing is left.
std::string suggested_file_name(const std::string& name);

// Writes text to a path in UTF-8, whole or not at all: it goes to a new file in
// the same folder, which then takes the name. An existing file is left alone
// unless `replace` is set; replacing a link replaces the file it leads to. Returns
// why it failed, or nothing.
//
// parse_scenario_file() opens a path in the program's own code page. On Windows that
// is UTF-8 only with the manifest the apps here have, so a program without one should
// keep to plain ASCII paths.
std::string save_text(const std::string& path, std::string_view text, bool replace);

// An axis of a draft as a person reads it. A world keeps a tiny turn in an axis as tiny, and
// this is the same direction with a length of 1. One with parts of an ordinary size is
// returned as it is, and so is none.
math::Vec3 readable_axis(const math::Vec3& axis);

// A turn, as a draft has it, with one more made after it about an axis of the world.
struct AxisAngle
{
    math::Vec3 axis{0.0, 0.0, 1.0};
    math::Real angle{0.0};
};
AxisAngle turned_further(const AxisAngle& from, const math::Vec3& about, math::Real by);

// An angle in radians as the degrees that a person typed: rounded to 12 digits, since a
// world keeps radians and 30 degrees would come back as 30.000000000000004.
math::Real degrees_of(math::Real radians);

// --- Asking whether it can run ---

struct DraftCheck
{
    std::string text;                  // what Save writes; empty for cars and pipes
    std::vector<Problem> problems;     // why it cannot run; empty when it can
    std::vector<Problem> warnings;     // why it may not be what was meant
    std::optional<Scenario> scenario;  // what a run starts from, when it can run

    bool can_run() const { return scenario.has_value(); }
};

// Writes the draft, reads it back and asks its world, as loading a file does. Cars and pipes,
// which have no file, go to their world as they are. A file
// with nothing in it to simulate is refused there; a caller that can start with an
// empty world sets `may_be_empty`.
DraftCheck check(const Draft& draft, bool may_be_empty = false);

// One object read as parse_scenario() reads its line: `out` becomes the settings with
// that object alone. Returns what the file format refuses about it, as being about
// `entity`. Whether a world takes it is for problems() to say.
std::vector<Problem> read_object(const Scenario& settings, const Object& object,
                                 const Entity& entity, Scenario& out);
} // namespace malloy::scenario
