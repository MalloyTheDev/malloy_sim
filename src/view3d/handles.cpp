#include <malloy/view3d/handles.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <utility>

#include <malloy/view3d/detail/screen.hpp>

namespace malloy::view3d
{
namespace
{
using namespace detail;
using math::Vec2;

constexpr Real arrow_pixels = 76.0;
constexpr Real arrow_starts = 16.0; // outside the ring in the middle
constexpr Real turn_pixels = 74.0;
constexpr Real middle_pixels = 9.0;
constexpr Real reach_pixels = 8.0;
constexpr Real size_pixels = 30.0;   // from a side to the square that pulls it
constexpr Real beyond_corner = 20.0;
constexpr std::size_t ring_points = 48;
constexpr std::array<Handle, 3> axes{Handle::X, Handle::Y, Handle::Z};

// A length of the world at a place that is so many pixels on screen, or 0.
Real pixels_at(const PickView& view, const Vec3& place, Real pixels)
{
    const Real depth = project(view, place).z;
    return depth >= view.camera.near_plane
               ? world_size_of_pixels(view.camera, view.viewport_height_pixels, depth, pixels)
               : Real{0};
}

bool shows(const PickView& view, const Vec3& place)
{
    return usable(view) && basis_of(view.camera) && math::is_finite(place) &&
           project(view, place).z >= view.camera.near_plane;
}

Vec2 flat(const Vec3& projected)
{
    return Vec2{projected.x, projected.y};
}

Real pixels_between(const PickView& view, const Vec2& a, const Vec2& b)
{
    const Vec2 scale = pixels_per_ndc(view);
    return std::hypot((b.x - a.x) * scale.x, (b.y - a.y) * scale.y);
}

// From a point to the nearest one of a segment, in pixels.
Real pixels_to_segment(const PickView& view, const Vec2& p, const Vec2& a, const Vec2& b)
{
    const Vec2 scale = pixels_per_ndc(view);
    const Vec2 along_it{(b.x - a.x) * scale.x, (b.y - a.y) * scale.y};
    const Vec2 to_p{(p.x - a.x) * scale.x, (p.y - a.y) * scale.y};
    const Real square = along_it.x * along_it.x + along_it.y * along_it.y;
    const Real t = square > Real{0} ? std::clamp((to_p.x * along_it.x + to_p.y * along_it.y) / square,
                                                 Real{0}, Real{1})
                                    : Real{0};
    return std::hypot(to_p.x - along_it.x * t, to_p.y - along_it.y * t);
}

HandleShape ring_at(const PickView& view, const Vec2& at)
{
    HandleShape ring{Handle::Free, {}, true, false};
    const Vec2 scale = pixels_per_ndc(view);
    for (std::size_t i = 0; i < ring_points; ++i)
    {
        const Real angle = Real{2} * pi * static_cast<Real>(i) / static_cast<Real>(ring_points);
        ring.points.push_back(Vec2{at.x + std::cos(angle) * middle_pixels / scale.x,
                                   at.y + std::sin(angle) * middle_pixels / scale.y});
    }
    return ring;
}

HandleShape middle(const PickView& view, const Vec3& place)
{
    return ring_at(view, flat(project(view, place)));
}

// Where the ray under the pointer meets the plane through a place, or nothing when it runs
// along it or meets it behind the eye.
std::optional<Vec3> on_plane(const PickView& view, const Vec3& through, const Vec3& normal,
                             const Vec2& pointer)
{
    const std::optional<Ray> ray = ray_under(view, pointer);
    if (!ray)
    {
        return std::nullopt;
    }
    const Real facing = math::dot(ray->direction, normal);
    const Real depth = math::dot(through - ray->origin, normal) / facing;
    const Vec3 at = ray->origin + ray->direction * depth;
    if (!(std::abs(facing) > Real{1e-6}) || !(depth > Real{0}) || !math::is_finite(at))
    {
        return std::nullopt;
    }
    return at;
}

// How far along an axis through a place the pointer is, by the point of the axis that is
// nearest to the ray under it.
std::optional<Real> along_axis(const PickView& view, const Vec3& through, const Vec3& axis,
                               const Vec2& pointer)
{
    const std::optional<Ray> ray = ray_under(view, pointer);
    if (!ray)
    {
        return std::nullopt;
    }
    const Vec3 from_place = ray->origin - through;
    const Real dd = math::length_squared(ray->direction);
    const Real ad = math::dot(axis, ray->direction);
    const Real apart = dd - ad * ad; // 0 when the ray runs along the axis
    const Real t =
        (dd * math::dot(axis, from_place) - ad * math::dot(ray->direction, from_place)) / apart;
    // Past the point where the axis vanishes the nearest one is behind the eye.
    const Real depth = (math::dot(axis * t - from_place, ray->direction)) / dd;
    if (!(apart > Real{1e-4} * dd) || !(depth > Real{0}) || !std::isfinite(t))
    {
        return std::nullopt;
    }
    return t;
}
} // namespace

Vec3 handle_axis(Handle part)
{
    switch (part)
    {
    case Handle::X:
        return Vec3{1.0, 0.0, 0.0};
    case Handle::Y:
        return Vec3{0.0, 1.0, 0.0};
    case Handle::Z:
        return Vec3{0.0, 0.0, 1.0};
    case Handle::None:
    case Handle::Free:
        break;
    }
    return Vec3{};
}

std::vector<HandleShape> move_handles(const PickView& view, const Vec3& center)
{
    std::vector<HandleShape> shapes;
    if (!shows(view, center))
    {
        return shapes;
    }
    const Real pixel = pixels_at(view, center, Real{1});
    for (const Handle part : axes)
    {
        const Vec3 axis = handle_axis(part);
        const std::optional<std::array<Vec3, 2>> ends = project_clipped(
            view, center + axis * (arrow_starts * pixel), center + axis * (arrow_pixels * pixel));
        if (ends &&
            pixels_between(view, flat((*ends)[0]), flat((*ends)[1])) >= Real{14})
        {
            shapes.push_back({part, {flat((*ends)[0]), flat((*ends)[1])}, false, true});
        }
    }
    shapes.push_back(middle(view, center));
    return shapes;
}

std::vector<HandleShape> turn_handles(const PickView& view, const Vec3& center)
{
    std::vector<HandleShape> shapes;
    if (!shows(view, center))
    {
        return shapes;
    }
    const Real radius = pixels_at(view, center, turn_pixels);
    const Vec3 to_eye = math::normalize(view.camera.position - center);
    for (const Handle part : axes)
    {
        const Vec3 axis = handle_axis(part);
        const Vec3 tilt = to_eye - axis * math::dot(axis, to_eye);
        const bool whole = math::length(tilt) < Real{0.2}; // seen from above: all of it faces us
        const Vec3 front = whole ? math::normalize(math::cross(axis, Vec3{axis.y, axis.z, axis.x}))
                                 : math::normalize(tilt);
        const Vec3 side = math::cross(front, axis);
        HandleShape ring{part, {}, whole, false};
        const std::size_t count = whole ? ring_points : ring_points / 2 + 1;
        for (std::size_t i = 0; i < count; ++i)
        {
            const Real angle =
                Real{2} * pi * static_cast<Real>(i) / static_cast<Real>(ring_points);
            const Vec3 at =
                center + (side * std::cos(angle) + front * std::sin(angle)) * radius;
            const Vec3 seen = project(view, at);
            if (seen.z >= view.camera.near_plane)
            {
                ring.points.push_back(flat(seen));
            }
        }
        if (ring.points.size() == count)
        {
            shapes.push_back(std::move(ring));
        }
    }
    return shapes;
}

std::vector<HandleShape> throw_handles(const PickView& view, const Vec3& from, const Vec3& to)
{
    std::vector<HandleShape> shapes;
    if (!usable(view) || !basis_of(view.camera) || !math::is_finite(from) || !math::is_finite(to))
    {
        return shapes;
    }
    const std::optional<std::array<Vec3, 2>> ends = project_clipped(view, from, to);
    const bool tip_shows = shows(view, to);
    if (ends && pixels_between(view, flat((*ends)[0]), flat((*ends)[1])) > middle_pixels)
    {
        shapes.push_back({Handle::None, {flat((*ends)[0]), flat((*ends)[1])}, false, tip_shows});
    }
    if (tip_shows)
    {
        shapes.push_back(middle(view, to));
    }
    return shapes;
}

std::vector<HandleShape> size_handles(const PickView& view, const Vec3& center,
                                      const std::array<Vec3, 3>& sides, const Vec3& foot,
                                      const Vec3& corner)
{
    std::vector<HandleShape> shapes;
    if (!shows(view, center))
    {
        return shapes;
    }
    for (std::size_t i = 0; i < sides.size(); ++i)
    {
        const Vec3 out = sides[i] - center;
        const Real length = math::length(out);
        if (!(length > Real{0}) || !shows(view, sides[i]))
        {
            continue;
        }
        const Real line = pixels_at(view, sides[i], size_pixels);
        const Vec3 end = sides[i] + out * (line / length);
        if (!shows(view, end))
        {
            continue;
        }
        const Vec2 from = flat(project(view, sides[i]));
        const Vec2 to = flat(project(view, end));
        if (pixels_between(view, from, to) >= Real{9})
        {
            shapes.push_back({axes[i], {from, to}, false, false, true});
        }
    }
    if (shows(view, corner) && shows(view, foot))
    {
        // A little farther out on screen, beside the corner and not on it.
        const Vec2 from = flat(project(view, foot));
        const Vec2 at = flat(project(view, corner));
        const Real away = pixels_between(view, from, at);
        if (away > Real{1})
        {
            const Real more = (away + beyond_corner) / away;
            shapes.push_back(ring_at(
                view, {from.x + (at.x - from.x) * more, from.y + (at.y - from.y) * more}));
        }
    }
    return shapes;
}

std::size_t seen_farthest(const PickView& view, const Vec3& from, std::span<const Vec3> places)
{
    std::size_t best = 0;
    if (!shows(view, from))
    {
        return best;
    }
    const Vec2 start = flat(project(view, from));
    bool best_inside = false;
    Real farthest{0};
    for (std::size_t i = 0; i < places.size(); ++i)
    {
        if (!shows(view, places[i]))
        {
            continue;
        }
        const Vec2 at = flat(project(view, places[i]));
        const bool inside = std::abs(at.x) < Real{0.95} && std::abs(at.y) < Real{0.95};
        const Real away = pixels_between(view, start, at);
        // By more than rounding, so that of two equals it is always the same one.
        if ((inside && !best_inside) ||
            (inside == best_inside && away > farthest * Real{1.000001}))
        {
            best = i;
            best_inside = inside;
            farthest = away;
        }
    }
    return best;
}

Vec3 toward_upper_right(const PickView& view, const Vec3& place)
{
    const Vec3 forward = math::normalize(place - view.camera.position);
    const Vec3 right = math::normalize(math::cross(forward, view.camera.up));
    return math::normalize(right + math::cross(right, forward));
}

Handle handle_at(const std::vector<HandleShape>& shapes, const PickView& view, const Vec2& pointer)
{
    if (!usable(view) || !math::is_finite(pointer))
    {
        return Handle::None;
    }
    Handle best = Handle::None;
    Real nearest = reach_pixels;
    for (const HandleShape& shape : shapes)
    {
        if (shape.part == Handle::None || shape.points.empty())
        {
            continue;
        }
        if (shape.part == Handle::Free)
        {
            Vec2 center{};
            for (const Vec2& p : shape.points)
            {
                center = center + p;
            }
            center = center * (Real{1} / static_cast<Real>(shape.points.size()));
            if (pixels_between(view, center, pointer) <= middle_pixels + Real{4})
            {
                return Handle::Free;
            }
            continue;
        }
        const std::size_t count = shape.points.size();
        for (std::size_t i = 0; i + (shape.closed ? 0U : 1U) < count; ++i)
        {
            const Real away = pixels_to_segment(view, pointer, shape.points[i],
                                                shape.points[(i + 1) % count]);
            if (away <= nearest)
            {
                nearest = away;
                best = shape.part;
            }
        }
    }
    return best;
}

std::optional<Vec3> moved(const PickView& view, Handle part, const Vec3& center, const Vec2& from,
                          const Vec2& to)
{
    if (part == Handle::None)
    {
        return std::nullopt;
    }
    if (part == Handle::Free)
    {
        const std::optional<Basis> basis = basis_of(view.camera);
        if (!basis)
        {
            return std::nullopt;
        }
        const std::optional<Vec3> first = on_plane(view, center, basis->forward, from);
        const std::optional<Vec3> second = on_plane(view, center, basis->forward, to);
        return first && second ? std::optional{*second - *first} : std::nullopt;
    }
    const Vec3 axis = handle_axis(part);
    const std::optional<Real> by = moved_along(view, axis, center, from, to);
    return by ? std::optional{axis * *by} : std::nullopt;
}

std::optional<Real> moved_along(const PickView& view, const Vec3& direction, const Vec3& center,
                                const Vec2& from, const Vec2& to)
{
    const std::optional<Real> first = along_axis(view, center, direction, from);
    const std::optional<Real> second = along_axis(view, center, direction, to);
    return first && second ? std::optional{*second - *first} : std::nullopt;
}

std::optional<Real> turned(const PickView& view, Handle part, const Vec3& center, const Vec2& from,
                           const Vec2& to)
{
    const Vec3 axis = handle_axis(part);
    if (!shows(view, center) || !(math::length_squared(axis) > Real{0}))
    {
        return std::nullopt;
    }
    const Vec3 to_eye = math::normalize(view.camera.position - center);
    if (std::abs(math::dot(axis, to_eye)) > Real{0.3})
    {
        // The ring is open to the eye, and the pointer goes round in its plane.
        const std::optional<Vec3> first = on_plane(view, center, axis, from);
        const std::optional<Vec3> second = on_plane(view, center, axis, to);
        if (!first || !second)
        {
            return std::nullopt;
        }
        const Vec3 a = *first - center;
        const Vec3 b = *second - center;
        const Real angle = std::atan2(math::dot(axis, math::cross(a, b)), math::dot(a, b));
        return std::isfinite(angle) ? std::optional{angle} : std::nullopt;
    }
    // Seen from the side it is a line, and the pointer rolls its front like a wheel.
    const std::optional<Vec3> offset = moved(view, Handle::Free, center, from, to);
    const Real radius = pixels_at(view, center, turn_pixels);
    if (!offset || !(radius > Real{0}))
    {
        return std::nullopt;
    }
    const Vec3 front = math::normalize(to_eye - axis * math::dot(axis, to_eye));
    return math::dot(*offset, math::cross(axis, front)) / radius;
}

Real along(Handle part, const Vec3& offset)
{
    return part == Handle::Free ? math::length(offset) : math::dot(offset, handle_axis(part));
}

Real in_steps(Real value, Real step)
{
    if (!(step > Real{0}) || !std::isfinite(value / step))
    {
        return value;
    }
    // A step below 1 is the inverse of a round number, and dividing by that gives 0.3 where
    // multiplying gives 0.30000000000000004.
    const Real count = std::round(value / step);
    const Real inverse = Real{1} / step;
    const Real whole = std::round(inverse);
    return step < Real{1} && std::abs(inverse - whole) < Real{1e-9} * inverse ? count / whole
                                                                              : count * step;
}

Vec3 in_steps(const Vec3& value, Real step)
{
    return Vec3{in_steps(value.x, step), in_steps(value.y, step), in_steps(value.z, step)};
}

Real handy_step(const PickView& view, const Vec3& place)
{
    const Real wanted = shows(view, place) ? pixels_at(view, place, Real{24}) : Real{0};
    if (!(wanted > Real{0}) || !std::isfinite(wanted))
    {
        return Real{0};
    }
    const Real power = std::pow(Real{10}, std::floor(std::log10(wanted)));
    const Real first = wanted / power;
    return power * (first < Real{1.5} ? Real{1} : first < Real{3.5} ? Real{2}
                    : first < Real{7.5} ? Real{5} : Real{10});
}

std::vector<std::vector<Vec2>> on_screen(const PickView& view, std::span<const Vec3> path)
{
    std::vector<std::vector<Vec2>> lines;
    if (!usable(view) || !basis_of(view.camera))
    {
        return lines;
    }
    bool goes_on = false;
    for (std::size_t i = 0; i + 1 < path.size(); ++i)
    {
        const std::optional<std::array<Vec3, 2>> ends =
            math::is_finite(path[i]) && math::is_finite(path[i + 1])
                ? project_clipped(view, path[i], path[i + 1])
                : std::nullopt;
        if (!ends)
        {
            goes_on = false;
            continue;
        }
        if (!goes_on)
        {
            lines.push_back({flat((*ends)[0])});
        }
        lines.back().push_back(flat((*ends)[1]));
        goes_on = project(view, path[i + 1]).z >= view.camera.near_plane;
    }
    return lines;
}
} // namespace malloy::view3d
