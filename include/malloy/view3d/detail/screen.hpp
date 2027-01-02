#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <optional>

#include <malloy/math/vec2.hpp>
#include <malloy/math/vec3.hpp>
#include <malloy/view3d/pick.hpp>
#include <malloy/view3d/view3d.hpp>

// Between the world and the screen, for what is aimed at: picking and handles.
namespace malloy::view3d::detail
{
inline constexpr Real pi = 3.14159265358979323846;

// The camera's own directions. project() uses the same three and divides by the
// depth; a ray needs them undivided.
struct Basis
{
    Vec3 right{};
    Vec3 up{};
    Vec3 forward{};
};

inline std::optional<Basis> basis_of(const Camera& camera)
{
    Basis b;
    b.forward = math::normalize(camera.target - camera.position);
    b.right = math::normalize(math::cross(b.forward, camera.up));
    b.up = math::cross(b.right, b.forward);
    // normalize() answers a zero or non-finite vector with zero, and either one
    // leaves no right direction.
    if (!(math::length_squared(b.right) > Real{0}))
    {
        return std::nullopt;
    }
    return b;
}

inline bool usable(const PickView& view)
{
    const Camera& c = view.camera;
    return math::is_finite(c.position) && math::is_finite(c.lift) && math::is_finite(c.fovy) &&
           c.fovy > Real{0} &&
           c.fovy < pi && math::is_finite(c.near_plane) && c.near_plane > Real{0} &&
           math::is_finite(view.aspect) && view.aspect > Real{0} &&
           math::is_finite(view.viewport_height_pixels) &&
           view.viewport_height_pixels > Real{0} && math::is_finite(view.point_pixels) &&
           math::is_finite(view.min_point_target_pixels) &&
           math::is_finite(view.spring_target_pixels);
}

inline Vec3 project(const PickView& view, const Vec3& p)
{
    return project(view.camera, view.aspect, p);
}

// Pixels per NDC unit, each way.
inline math::Vec2 pixels_per_ndc(const PickView& view)
{
    const Real half = view.viewport_height_pixels * Real{0.5};
    return math::Vec2{half * view.aspect, half};
}

// The part of a segment in front of the near plane, with both ends projected.
inline std::optional<std::array<Vec3, 2>> project_clipped(const PickView& view, const Vec3& a,
                                                   const Vec3& b)
{
    const Real near = view.camera.near_plane;
    Vec3 pa = project(view, a);
    Vec3 pb = project(view, b);
    const bool a_shows = pa.z >= near;
    const bool b_shows = pb.z >= near;
    if (!a_shows && !b_shows)
    {
        return std::nullopt;
    }
    if (!a_shows)
    {
        pa = project(view, a + (b - a) * ((near - pa.z) / (pb.z - pa.z)));
    }
    if (!b_shows)
    {
        pb = project(view, b + (a - b) * ((near - pb.z) / (pa.z - pb.z)));
    }
    return std::array<Vec3, 2>{pa, pb};
}

// The ray under the pointer, scaled so its forward component is 1: a parameter
// along it IS a view depth, and no hit has to be converted.
struct Ray
{
    Vec3 origin{};
    Vec3 direction{};
};

inline std::optional<Ray> ray_under(const PickView& view, const math::Vec2& ndc)
{
    const std::optional<Basis> b = basis_of(view.camera);
    if (!usable(view) || !b || !math::is_finite(ndc))
    {
        return std::nullopt;
    }
    const Real up = std::tan(view.camera.fovy * Real{0.5});
    return Ray{view.camera.position,
               b->forward + b->right * (ndc.x * up * view.aspect) +
                   b->up * ((ndc.y - view.camera.lift) * up)};
}
} // namespace malloy::view3d::detail
