#pragma once

#include <array>
#include <cstddef>
#include <optional>
#include <vector>

#include <malloy/math/real.hpp>
#include <malloy/math/vec3.hpp>
#include <malloy/scene/change.hpp>
#include <malloy/scene/worlds.hpp>

namespace malloy::scene
{
// How large a thing is, for somebody who makes it larger or smaller by hand.
struct Size
{
    math::Vec3 center{};
    // Its three directions in the scene, each one long: of a box its own, and of a ball those
    // of the scene.
    std::array<math::Vec3, 3> sides{};
    std::array<Real, 3> across{}; // from one side to the other; a ball has the same three times
    bool round{false};
};

// Nothing for what has no size: a point, a spring, a plane, and a car, whose size is for show.
// Nor for a model (Shape3): its size is that of its picture, and the box it touches with is
// set as a value.
std::optional<Size> size_of(const Worlds& worlds, Id id);

// The changes, to be made as one group, that make a thing `across` along one of its sides
// while the opposite side stays where it is. `outward` is 1 to push out the side that the
// direction points to, and -1 for the other one. A ball is as large in every direction. The
// mass stays, and the moments of inertia are those of the new shape, apart from a ball that
// was given moments of its own: it keeps them.
std::vector<Change> with_side(const Size& now, Id id, std::size_t side, Real outward, Real across);

// A place on the thing, as so much of the way from its center to each of its sides: a corner
// of a box is at 1 or -1 three times.
math::Vec3 place_on(const Size& now, const math::Vec3& part);
// For each direction 1 or -1: the side of the two that somebody at `eye` can see.
std::array<Real, 3> facing(const Size& now, const math::Vec3& eye);

// The point under the center that is as low as the thing goes.
math::Vec3 foot(const Size& now);

// All of it so many times as large, as seen from its foot, which stays where it is. So what
// stands on a floor still does.
std::vector<Change> scaled(const Size& now, Id id, Real factor);
} // namespace malloy::scene
