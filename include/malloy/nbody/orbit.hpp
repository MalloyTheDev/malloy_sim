#pragma once

#include <optional>

#include <malloy/math/real.hpp>
#include <malloy/math/vec3.hpp>
#include <malloy/nbody/body3d.hpp>
#include <malloy/nbody/nbody_settings.hpp>

namespace malloy::nbody
{
// The velocity that takes a body of this mass once round `center` on a circle, if those two
// were alone: sqrt(G (M + m) / r) beside the center's own, with the softening of the world
// taken into account. It goes round `axis` by the right hand, in the plane through the two
// that leans from the axis the least. The center's own velocity alone when the two are at one
// place, when nothing pulls, or when a number leaves the range of a Real.
math::Vec3 circular_velocity(const Body3D& center, math::Real mass, const math::Vec3& position,
                             const math::Vec3& axis, const NBodySettings& settings);

// How one of two bodies moves as seen from the other.
struct RelativeMotion
{
    math::Vec3 position{};
    math::Vec3 velocity{};
};

// Where that one is after `time`, which may be before 0, when nothing else acts on the two:
// the exact answer to the two-body problem, for a path that closes as well as for one that
// does not. The one is accelerated by -strength r / |r|^3, and the strength is G (M + m), or
// below 0 for two that push each other away. Nothing when they pull each other and are on one
// line with the way they move, so that they meet, or when a number leaves the range of a Real.
std::optional<RelativeMotion> two_body_motion(const RelativeMotion& start, math::Real strength,
                                              math::Real time);
} // namespace malloy::nbody
