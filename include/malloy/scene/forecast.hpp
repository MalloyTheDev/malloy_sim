#pragma once

#include <cstdint>
#include <optional>
#include <vector>

#include <malloy/math/real.hpp>
#include <malloy/math/vec3.hpp>
#include <malloy/scene/change.hpp>
#include <malloy/scene/worlds.hpp>

namespace malloy::scene
{
// How a body moves, for aiming it.
struct Motion
{
    math::Vec3 position{};
    math::Vec3 velocity{};
    Real mass{0.0};
};

// Nothing for what does not move by itself: a spring, a plane, the science. A car is in the
// middle of its road, and moves along it. A tank stands still at the height of its floor, and
// so do a junction and a lake. They have no mass that could be pushed.
std::optional<Motion> motion_of(const Worlds& worlds, Id id);

// Where it would be after a time if nothing acted on it, which is how the arrow of a throw
// is drawn, and the velocity whose arrow ends at a place. The time is above 0.
math::Vec3 straight_on(const Motion& now, Real time);
math::Vec3 velocity_to(const Motion& now, const math::Vec3& place, Real time);

// The change that puts a body at a place. A car goes along its road to what is straight
// above or below it there. A tank goes there on the ground and keeps its height, which
// Worlds::lifting() sets.
Set put_at(const Worlds& worlds, Id id, const math::Vec3& place);

// A throw: what gives a body a velocity, and how fast that is. To a body it is a push. A car
// keeps to its road, so only the part along x counts, and it is given that speed.
struct Throw
{
    Change change;
    Real speed{0.0};
};
Throw throw_at(const Worlds& worlds, Id id, const Motion& now, const math::Vec3& velocity);

// Where a body will go: a copy of the worlds, stepped ahead. What it says is what the run
// does, to the last bit, for as long as nobody changes anything else. It is no formula and
// knows no law of its own, so it takes as long as the steps do, and is taken a step at a
// time.
class Forecast
{
public:
    // From now on, with a change made first if there is one. One that is refused leaves the
    // forecast without a path. The path has at most 600 places, at even distances in time.
    Forecast(const Worlds& now, const std::optional<Change>& first, Id id, std::uint64_t steps);

    // One step further. False when it is at its end, or when a step failed.
    bool step();

    const std::vector<math::Vec3>& path() const { return path_; }

private:
    void note();

    Worlds worlds_;
    Id id_{no_id};
    std::uint64_t left_{0};
    std::uint64_t every_{1};
    std::vector<math::Vec3> path_;
};
} // namespace malloy::scene
