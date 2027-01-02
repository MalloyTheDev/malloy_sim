#include <malloy/collide/sweep.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>

#include <malloy/collide/contact.hpp>
#include <malloy/collide/contact3d.hpp>
#include <malloy/math/math.hpp>

namespace malloy::collide
{
namespace
{
// A half-width of the core (sweep.hpp).
math::Real core(math::Real half_width)
{
    return std::sqrt(kPassCoreSquared) * half_width;
}

// Whether a pair moves by more than half its combined half-thickness. Asked
// first, because it is cheap and most pairs fail it; a NaN fails it too.
template <typename Vec>
bool moves_far(const Vec& displacement, math::Real thickness)
{
    const math::Real half = thickness / math::Real{2};
    return math::dot(displacement, displacement) > half * half;
}

// The part of the step during which every axis tested so far overlaps within
// the core, as an interval of [0, 1].
struct CoreOverlap
{
    math::Real enter{0.0};
    math::Real leave{1.0};
    bool starts_apart{false}; // some axis is outside its core at the start

    // One axis: the centres' offset and the displacement along it, and the sum
    // of the two half-widths along it.
    void axis(math::Real offset, math::Real displacement, math::Real half_width)
    {
        const math::Real edge = core(half_width);
        const bool inside = std::abs(offset) < edge;
        starts_apart = starts_apart || !inside;
        if (displacement == math::Real{0})
        {
            if (!inside)
            {
                leave = math::Real{-1}; // never in the core
            }
            return;
        }
        const math::Real one = (-edge - offset) / displacement;
        const math::Real other = (edge - offset) / displacement;
        const math::Real first = std::min(one, other);
        const math::Real last = std::max(one, other);
        if (!(first < last)) // a NaN, from an input too large to follow
        {
            leave = math::Real{-1};
            return;
        }
        enter = std::max(enter, first);
        leave = std::min(leave, last);
    }

    bool entered() const { return starts_apart && enter < leave; }
};

// Whether the contact where the pair ends, if there is one, still opposes the
// motion, so that a response pushes the pair back the way it came.
template <typename Hit, typename Vec>
bool resisted(const Hit& hit, const Vec& displacement)
{
    return hit && math::dot(hit->normal, displacement) < math::Real{0};
}

std::array<math::Vec2, 2> axes_of(const Obb2& box)
{
    const math::Real c = std::cos(box.orientation);
    const math::Real s = std::sin(box.orientation);
    return {math::Vec2{c, s}, math::Vec2{-s, c}};
}

std::array<math::Vec3, 3> axes_of(const Box3& box)
{
    return {math::rotate(box.orientation, math::Vec3{1.0, 0.0, 0.0}),
            math::rotate(box.orientation, math::Vec3{0.0, 1.0, 0.0}),
            math::rotate(box.orientation, math::Vec3{0.0, 0.0, 1.0})};
}

// A box's half-width along `n`.
math::Real extent_along(const Obb2& box, const std::array<math::Vec2, 2>& axes,
                        const math::Vec2& n)
{
    return box.half_extents.x * std::abs(math::dot(axes[0], n)) +
           box.half_extents.y * std::abs(math::dot(axes[1], n));
}

math::Real extent_along(const Box3& box, const std::array<math::Vec3, 3>& axes,
                        const math::Vec3& n)
{
    return box.half_extents.x * std::abs(math::dot(axes[0], n)) +
           box.half_extents.y * std::abs(math::dot(axes[1], n)) +
           box.half_extents.z * std::abs(math::dot(axes[2], n));
}

math::Real thickness(const Obb2& box)
{
    return std::min(box.half_extents.x, box.half_extents.y);
}

math::Real thickness(const Box3& box)
{
    return std::min({box.half_extents.x, box.half_extents.y, box.half_extents.z});
}

// Two edges closer to parallel than this (the sine of their angle, squared)
// give no axis of their own: their cross product is mostly rounding, and a face
// axis already separates such a pair.
constexpr math::Real kParallelSquared = 1e-12;
} // namespace

bool passes_through(const Obb2& a, const Obb2& b, const math::Vec2& displacement)
{
    if (!moves_far(displacement, thickness(a) + thickness(b)) || !a.is_valid() ||
        !b.is_valid())
    {
        return false;
    }
    const math::Vec2 offset = b.center - a.center;
    const std::array<math::Vec2, 2> axes_a = axes_of(a);
    const std::array<math::Vec2, 2> axes_b = axes_of(b);
    CoreOverlap sweep;
    for (const math::Vec2& n : {axes_a[0], axes_a[1], axes_b[0], axes_b[1]})
    {
        sweep.axis(math::dot(offset, n), math::dot(displacement, n),
                   extent_along(a, axes_a, n) + extent_along(b, axes_b, n));
    }
    return sweep.entered() &&
           !resisted(contact(a, Obb2{b.center + displacement, b.half_extents, b.orientation}),
                     displacement);
}

bool passes_through(const Box3& a, const Box3& b, const math::Vec3& displacement)
{
    if (!moves_far(displacement, thickness(a) + thickness(b)) || !a.is_valid() ||
        !b.is_valid())
    {
        return false;
    }
    const math::Vec3 offset = b.center - a.center;

    // The bounding spheres first, which spares most pairs the fifteen axes.
    const math::Real bound = math::length(a.half_extents) + math::length(b.half_extents);
    const math::Real nearest_at =
        std::clamp(-math::dot(offset, displacement) / math::dot(displacement, displacement),
                   math::Real{0}, math::Real{1});
    const math::Vec3 nearest = offset + displacement * nearest_at;
    if (math::dot(nearest, nearest) > bound * bound)
    {
        return false;
    }

    const std::array<math::Vec3, 3> axes_a = axes_of(a);
    const std::array<math::Vec3, 3> axes_b = axes_of(b);
    CoreOverlap sweep;
    const auto test = [&](const math::Vec3& n) {
        sweep.axis(math::dot(offset, n), math::dot(displacement, n),
                   extent_along(a, axes_a, n) + extent_along(b, axes_b, n));
    };
    for (const math::Vec3& n : axes_a)
    {
        test(n);
    }
    for (const math::Vec3& n : axes_b)
    {
        test(n);
    }
    for (const math::Vec3& edge_a : axes_a)
    {
        for (const math::Vec3& edge_b : axes_b)
        {
            // Not normalized: both sides of every comparison carry its length.
            const math::Vec3 n = math::cross(edge_a, edge_b);
            if (math::dot(n, n) > kParallelSquared)
            {
                test(n);
            }
        }
    }
    return sweep.entered() &&
           !resisted(contact(a, Box3{b.center + displacement, b.half_extents, b.orientation}),
                     displacement);
}

bool passes_through(const Box3& box, const Sphere& sphere, const math::Vec3& displacement)
{
    if (!moves_far(displacement, thickness(box) + sphere.radius) || !box.is_valid() ||
        !sphere.is_valid())
    {
        return false;
    }
    // In the box's own frame, where the sphere's centre runs along a segment.
    const math::Quat to_box = math::conjugate(box.orientation);
    const math::Vec3 start = math::rotate(to_box, sphere.center - box.center);
    const math::Vec3 move = math::rotate(to_box, displacement);
    const std::array<math::Real, 3> p{start.x, start.y, start.z};
    const std::array<math::Real, 3> d{move.x, move.y, move.z};
    const std::array<math::Real, 3> h{box.half_extents.x, box.half_extents.y,
                                      box.half_extents.z};
    CoreOverlap sweep;
    for (std::size_t k = 0; k < 3; ++k)
    {
        sweep.axis(p[k], d[k], h[k] + sphere.radius);
    }
    if (!sweep.entered())
    {
        return false;
    }

    // The three axes alone would count a sphere that goes round an edge or a
    // corner, so find the nearest its centre comes to the core box. The squared
    // distance is convex along the path and quadratic between the points where
    // the centre crosses a face plane, so its slope is continuous, rising and
    // piecewise linear: keep the piece where the slope changes sign, and the
    // minimum on it is exact.
    struct Distance
    {
        math::Real squared{0.0};
        math::Real slope{0.0}; // half the derivative along the path
    };
    const auto distance_at = [&](math::Real s) {
        Distance to_core;
        for (std::size_t k = 0; k < 3; ++k)
        {
            const math::Real x = p[k] + s * d[k];
            const math::Real outside = x - std::clamp(x, -core(h[k]), core(h[k]));
            to_core.squared += outside * outside;
            to_core.slope += outside * d[k];
        }
        return to_core;
    };
    math::Real low = 0.0;
    math::Real high = 1.0;
    for (std::size_t k = 0; k < 3; ++k)
    {
        if (d[k] == math::Real{0})
        {
            continue; // it never crosses this pair of faces
        }
        for (const math::Real face : {-core(h[k]), core(h[k])})
        {
            const math::Real crossing = (face - p[k]) / d[k];
            if (crossing > low && crossing < high)
            {
                (distance_at(crossing).slope <= math::Real{0} ? low : high) = crossing;
            }
        }
    }
    const math::Real slope_low = distance_at(low).slope;
    const math::Real slope_high = distance_at(high).slope;
    const math::Real nearest_at =
        slope_high > slope_low
            ? std::clamp(low - slope_low * (high - low) / (slope_high - slope_low), low, high)
            : low;
    const math::Real squared = distance_at(nearest_at).squared;
    const math::Real reach = core(sphere.radius);
    // The second test is for a point, whose reach is 0: inside is inside.
    return (squared < reach * reach || squared == math::Real{0}) &&
           !resisted(contact(box, Sphere{sphere.center + displacement, sphere.radius}),
                     displacement);
}
} // namespace malloy::collide
