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

// An orbit as people write it down: the path of one of two bodies as seen from the other, and
// where on it that one is now. Angles in radians. They can be any finite number, and a whole
// turn more changes nothing.
struct OrbitShape
{
    // Of a closed path (eccentricity below 1) half the long way across. An open path has no
    // such length, or one below 0, so there this is the distance at the nearest point, which is
    // how comets are listed. At 1 the meaning changes, and the nearest distance of a closed
    // path is semi_major * (1 - eccentricity).
    math::Real semi_major{1};
    math::Real eccentricity{0};
    math::Real inclination{0};  // between the plane of the path and the xy plane, and above a
                                // quarter turn when it goes round z by the left hand
    math::Real node{0};         // the direction in which it goes up through the xy plane, from x
    math::Real argument{0};     // from there to the nearest point, along the path
    math::Real true_anomaly{0}; // where it is now, from the nearest point, along the path
};

// The place and the velocity on such a path. The strength is G (M + m), as above, and has to
// be above 0. There is no softening in it: in a world that has some, the path is followed the
// less well the nearer the two come to each other.
//
// On a round path the argument and the true anomaly only count together, and in the xy plane
// so do the node and the argument, so each of them may be 0 there. Turned over (an inclination
// of pi) the node is counted one way and the argument the other, and it is their difference.
//
// Nothing when the eccentricity is below 0, the length is not above 0, an open path never gets
// to that true anomaly, or a number is not finite or leaves the range of a Real.
std::optional<RelativeMotion> on_orbit(const OrbitShape& shape, math::Real strength);

// From the mean anomaly, which grows evenly with time from 0 at the nearest point to 2 pi one
// round later, to the true one, for a closed path. It solves Kepler's equation for every
// eccentricity from 0 up to, but not including, 1. What it gives is in the same round as the
// mean anomaly, so it grows without a jump, and for an eccentricity of 0 it is the same number.
// Nothing for any other eccentricity or a number that is not finite. To move along an open
// path, take on_orbit() at its nearest point and then two_body_motion().
std::optional<math::Real> true_anomaly(math::Real eccentricity, math::Real mean_anomaly);

// The path that two bodies are on now, and the other way round from on_orbit(). The node and
// the argument are from 0 up to 2 pi, and the true anomaly is from -pi to pi, below 0 on the
// way in. What does not exist is 0: the argument of a path that is round to rounding, where the
// true anomaly is then counted from the node, and the node of one in the xy plane, where the
// next angle is then counted from x. So an angle can jump there, and the place never does.
//
// Near an eccentricity of 1 the length of a closed path is only as good as the digits that are
// left in 1 - eccentricity: to about 1e-10 of itself at 0.999999. A path right at the edge can
// come out on either side of it.
//
// Nothing when the strength is not above 0, when the two are on one line with the way they
// move, as in a straight fall (by the same measure as in two_body_motion()), or when a number
// is not finite or leaves the range of a Real.
std::optional<OrbitShape> orbit_shape(const RelativeMotion& motion, math::Real strength);

// The time once round a closed path, 2 pi sqrt(a^3 / strength), whatever its eccentricity.
// Nothing when the length or the strength is not above 0, or when a number is not finite or
// leaves the range of a Real.
std::optional<math::Real> orbit_period(math::Real semi_major, math::Real strength);
} // namespace malloy::nbody
