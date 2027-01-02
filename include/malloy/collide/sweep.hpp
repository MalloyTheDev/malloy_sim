#pragma once

#include <malloy/collide/shapes.hpp>
#include <malloy/collide/shapes3d.hpp>
#include <malloy/math/vec2.hpp>
#include <malloy/math/vec3.hpp>

namespace malloy::collide
{
// --- Passing through (issue #90) ---
//
// Contacts are looked for at step boundaries only, so a pair that moves far
// enough in one step can go in on one side and come out on the other. These
// queries say whether a pair did.
//
// `displacement` is how far `b` moves relative to `a` during the step, in a
// straight line and without turning; both shapes are given where they START. A
// pair passes through when all three hold:
//
//   far          it moves by more than half its combined half-thickness (the
//                sum of the radii, or of each box's smallest half-extent);
//   through      the path enters the pair's CORE: every combined half-width
//                scaled by sqrt(3)/2, about 87 per cent;
//   not stopped  where it ends, the shapes are apart, or their contact no
//                longer opposes the motion, so a response would push `b` on
//                out of the far side instead of back.
//
// sqrt(3)/2 is the core because of what it promises. A straight pass that
// starts apart and enters it moves more than sqrt(1 - 3/4) = 1/2 of the
// touching distance, which is the "far" rule, so a pair that moves less than
// that per step is never reported from any start. It also leaves out the
// shallow grazes that every gas has at any timestep (docs/04).
//
// A diagnostic: there is no time of impact and no contact here. An invalid
// shape or a non-finite input never passes through; these never throw.

// The square of the core's fraction, 3/4, which the round pairs use as it is.
// The one place the core is set.
inline constexpr math::Real kPassCoreSquared = 0.75;

// Two round shapes. "Through" and "not stopped" are then one condition: the
// closest approach falls inside the step and is nearer than the core. Its end
// counts as inside: there the contact is square to the motion, and nothing stops
// the pair. Only head on, with the centres together, is the contact free to point
// either way, and then the pair may well be stopped. Compared squared and
// multiplied out, so there is no root and no division, and written
// so that a NaN or an overflow says no.
//
// In the header, unlike every other query: a world asks this of every pair a
// fast body makes, and out of line it cost about three times as much.
inline bool passes_through(const Circle& a, const Circle& b,
                           const math::Vec2& displacement)
{
    const math::Vec2 offset = b.center - a.center;
    // The closest the whole line comes to `a`, times the length of the
    // displacement. This alone settles nearly every pair.
    const math::Real turn = offset.x * displacement.y - offset.y * displacement.x;
    const math::Real reach = a.radius + b.radius;
    const math::Real travel = math::dot(displacement, displacement);
    if (!(turn * turn < kPassCoreSquared * reach * reach * travel))
    {
        return false;
    }
    const math::Real along = -math::dot(offset, displacement);
    return along > math::Real{0} &&
           (along < travel || (along == travel && turn != math::Real{0})) &&
           math::Real{4} * travel > reach * reach && a.radius >= math::Real{0} &&
           b.radius >= math::Real{0};
}

inline bool passes_through(const Sphere& a, const Sphere& b,
                           const math::Vec3& displacement)
{
    const math::Vec3 offset = b.center - a.center;
    const math::Vec3 turn = math::cross(offset, displacement);
    const math::Real reach = a.radius + b.radius;
    const math::Real travel = math::dot(displacement, displacement);
    if (!(math::dot(turn, turn) < kPassCoreSquared * reach * reach * travel))
    {
        return false;
    }
    const math::Real along = -math::dot(offset, displacement);
    return along > math::Real{0} &&
           (along < travel || (along == travel && math::dot(turn, turn) > math::Real{0})) &&
           math::Real{4} * travel > reach * reach && a.radius >= math::Real{0} &&
           b.radius >= math::Real{0};
}

// Two oriented boxes, by the separating axes `contact` uses (4 in 2D, 15 in
// 3D): the path is in the core while every axis overlaps within it, and it has
// to start outside on at least one.
bool passes_through(const Obb2& a, const Obb2& b, const math::Vec2& displacement);
bool passes_through(const Box3& a, const Box3& b, const math::Vec3& displacement);

// A sphere moving by `displacement` relative to a box. The core is the box
// scaled down and rounded by the scaled radius, so a sphere that goes round a
// corner does not count.
bool passes_through(const Box3& box, const Sphere& sphere, const math::Vec3& displacement);
// A box moving by `displacement` relative to a sphere.
inline bool passes_through(const Sphere& sphere, const Box3& box,
                           const math::Vec3& displacement)
{
    return passes_through(box, sphere, -displacement);
}
} // namespace malloy::collide
