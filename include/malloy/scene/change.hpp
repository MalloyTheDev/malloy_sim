#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <variant>
#include <vector>

#include <malloy/math/vec3.hpp>
#include <malloy/scene/scene.hpp>

// The changes a run can take (ADR 0022): plain data, so that they can be listed,
// saved, undone and made again. Every way of altering a run goes through one of
// these, whoever asks. worlds.hpp makes them and timeline.hpp records them.
namespace malloy::scene
{
// A new object, at the end of its list. It carries the Id it will have for good,
// which Timeline::new_id() gives.
struct Add
{
    Thing thing;
    bool operator==(const Add&) const = default;
};

// An object goes. Refused while a spring or a pipe holds it: removal() lists what has to go
// with it, to be handed in as one group.
struct Remove
{
    Id id{no_id};
    bool operator==(const Remove&) const = default;
};

// One field of an object, by the first of its names: "mass", "px". Everything else
// about the object keeps its bits, except what is computed from the field: the
// moments of inertia of a box or a ball follow its mass and its size, and those of a model
// (Shape3) grow as its mass does. Of a spring, "a" and "b" hold Ids, and of a pipe "from" and
// "to", where no_id is the open air.
//
// A turn is set whole: "turn" takes the axis and the angle, four values, and either of
// them alone is refused. A world holds a turn in another form, which has no axis while
// there is no turn, and where an angle of -0.1 reads as 0.1 about the opposite axis. So
// whoever offers an angle to drag keeps the axis as well.
struct Set
{
    Id id{no_id};
    std::string field;
    std::vector<Real> values; // as many as the field has
    bool operator==(const Set&) const = default;
};

// The name of an object or a science. It alters no world, so undoing it moves no clock.
struct SetName
{
    Id id{no_id};
    std::string name;
    bool operator==(const SetName&) const = default;
};

// A setting of a science, by the name scenario::settings() gives it: "gravity",
// "friction". The timestep and the seed are fixed while a run lasts.
struct SetSetting
{
    Id science{no_id};
    std::string name;
    std::vector<Real> values; // as many as the setting has
    bool operator==(const SetSetting&) const = default;
};

// A hit or a throw: an impulse, in the scene's directions. It is what Set on a
// velocity is not: a resting object keeps what the solver remembers of its contacts.
// A rigid body can be hit at a point `at` of the scene, which turns it as well, and
// anything is hit at its center when there is none. A car is pushed along its road and
// nowhere else, so its impulse is the x of this, and the other two are 0.
struct Push
{
    Id id{no_id};
    math::Vec3 impulse{};
    std::optional<math::Vec3> at{};
    bool operator==(const Push& other) const;
};

// A bucket of water into a tank, or out of one when it is below 0. What Set on a level is not:
// it is counted as water from outside, so the books of the run still add up.
struct Pour
{
    Id id{no_id};
    Real volume{0.0};
    bool operator==(const Pour&) const = default;
};

// From here on the objects of this recipe are those that this text gives. It alters no
// world: it stands in one group with the Adds, Removes and Sets that the build came to,
// and is undone with them.
struct Build
{
    Id recipe{no_id};
    std::string text;
    bool operator==(const Build&) const = default;
};

using Change = std::variant<Add, Remove, Set, SetName, SetSetting, Push, Pour, Build>;

// The object a change is about, or the science, or the recipe.
Id subject(const Change& change);

// Whether the second makes the first pointless at the same step: both set the same
// field of the same object, the same setting, or the same name, or both build the same
// recipe. Two pushes or pours never do.
bool same_target(const Change& a, const Change& b);

// A change of a run, with when it was made.
struct TimedChange
{
    // The number of steps the run had taken. The change is made on arrival there,
    // before the next step, and those of one tick in their order.
    std::uint64_t tick{0};
    // Changes with the same number are undone together. Numbers never go down along
    // the list.
    std::uint64_t group{0};
    Change change;

    bool operator==(const TimedChange&) const = default;
};
} // namespace malloy::scene
