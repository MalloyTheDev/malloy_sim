#pragma once

#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include <malloy/math/vec3.hpp>
#include <malloy/scene/change.hpp>
#include <malloy/scene/scene.hpp>
#include <malloy/scene/timeline.hpp>
#include <malloy/scene/worlds.hpp>

// Ready-made things to put into a run: a box, a ringed giant, a ball on a spring, a 2007
// Ford Focus. Each is an ordinary change of the run, or a few that are undone together, so
// whoever adds one could have typed it. Nothing here knows a window.
namespace malloy::scene
{
struct Ready
{
    std::string id;    // to ask for it by, and never changed: "heavy_ball"
    std::string name;  // for a person: "Heavy ball"
    std::string group; // what it is listed under: "Solids"
    std::string note;  // a sentence or two: its size and weight, and what about it is a guess
};

// What there is for a run of this science, the usual choice first. Every group stands
// together. With units there are the Sun, its planets and the Moon for space, and without
// them worlds that are as heavy beside the heaviest body as ours are beside the Sun.
std::vector<Ready> ready_things(const Timeline& run);

// What puts a pump into a pipe that has none, as one group: one that lifts 20 m at 3 L/s, and the
// rest of its curve is a guess. Empty for what is no pipe, or has one.
std::vector<Change> with_pump(const Worlds& worlds, Id pipe);

// What somebody pours into a tank by hand, or takes out of it (`Pour`).
inline constexpr Real bucket = 0.01; // m3

// Where somebody wants it.
struct Spot
{
    math::Vec3 at{};    // a place in the scene, such as the middle of the view
    bool exact{false};  // it was put there by hand. Otherwise a good place near it will do
    Id beside{no_id};   // the selected object: what a moon goes round, and a spring holds on to
};

// What to do to the run for it. `first` is what to select, or no_id when there is no such
// thing or nothing to be done. Each call takes new numbers from the run and changes nothing
// else of it.
struct Making
{
    Id first{no_id};
    std::vector<Change> changes; // one group, for Timeline::change()
};
// In a scene with units a solid thing has a size in meters. In one without, things have the size
// and the weight of those that the run began with: half of these are larger, and half smaller.
//
// A solid body rests on the floor, or on what stands there. A particle goes where no other
// one is. A body in space gets the speed of a round path about the heaviest one, or about a
// lighter one that holds on to it. A car stands on the road where no other car is, and a new
// stretch goes at the end of the road. A pipe starts at the selected tank, or at the nearest
// one, with its mouths under water, and brings a tank where there is none.
Making make_ready(Timeline& run, std::string_view id, const Spot& spot);

// --- What that is made of ---

// Up for solid bodies: against gravity, or along z where there is none.
math::Vec3 up_in(const Worlds& worlds);

// Straight down from a place, or up when it is under ground: where the highest floor is.
// The same place where there is no floor.
math::Vec3 on_floor(const Worlds& worlds, const math::Vec3& place);

// Which body of a run of gravity something at a place would go round: the heaviest, or a
// lighter one when the place is in the inner half of its Hill sphere, d (m / 3M)^(1/3) from
// it, where paths last. Nothing when there is no body.
std::optional<Id> held_by(const Worlds& worlds, const math::Vec3& place);
} // namespace malloy::scene
