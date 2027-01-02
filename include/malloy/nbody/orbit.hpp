#pragma once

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
} // namespace malloy::nbody
