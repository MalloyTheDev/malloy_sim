#include <malloy/view3d/pick.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <optional>
#include <tuple>
#include <utility>
#include <vector>

#include <malloy/math/quat.hpp>
#include <malloy/math/vec2.hpp>
#include <malloy/math/vec3.hpp>
#include <malloy/view3d/detail/screen.hpp>
#include <malloy/view3d/view3d.hpp>

namespace malloy::view3d
{
namespace
{
using namespace detail;
using math::Vec2;

// Points around a disc or a sphere's outline. At 48 the chords of a circle 400
// pixels across stay within half a pixel of it.
constexpr std::size_t circle_points = 48;

// How far outside a drawn point its outline runs.
constexpr Real point_margin_pixels = 1.0;

Real point_target_radius(const PickView& view)
{
    return std::max(view.point_pixels, view.min_point_target_pixels) * Real{0.5};
}

// The ball a point is shown as.
Sphere ball_of(const Point& point)
{
    return Sphere{point.position, point.shown_radius, point.source, point.role, {}};
}

// The depth at which the ray enters a sphere. Measured from the point of the
// ray nearest the centre, which keeps its digits when the sphere is small and
// far away, where the textbook discriminant cancels.
std::optional<Real> enter_sphere(const Ray& ray, const Sphere& sphere)
{
    const Vec3 to_center = sphere.center - ray.origin;
    const Real dd = math::length_squared(ray.direction);
    const Real nearest = math::dot(to_center, ray.direction) / dd;
    const Real miss_squared = math::length_squared(to_center - ray.direction * nearest);
    const Real inside = sphere.radius * sphere.radius - miss_squared;
    if (!(inside >= Real{0}))
    {
        return std::nullopt;
    }
    return nearest - std::sqrt(inside / dd);
}

// The depth at which the ray enters an oriented box: in the box's own frame it
// is an axis-aligned one, and the ray is inside where it is between all three
// pairs of faces at once.
std::optional<Real> enter_box(const Ray& ray, const Box& box)
{
    const Quat to_local = math::conjugate(box.orientation);
    const Vec3 o = math::rotate(to_local, ray.origin - box.center);
    const Vec3 d = math::rotate(to_local, ray.direction);
    const std::array<std::array<Real, 3>, 3> axes{{{o.x, d.x, box.half_extents.x},
                                                  {o.y, d.y, box.half_extents.y},
                                                  {o.z, d.z, box.half_extents.z}}};
    Real enter = -std::numeric_limits<Real>::infinity();
    Real leave = std::numeric_limits<Real>::infinity();
    for (const auto& [from, along, half] : axes)
    {
        if (along == Real{0})
        {
            // Parallel to this pair of faces: between them always or never.
            if (!(std::abs(from) <= half))
            {
                return std::nullopt;
            }
            continue;
        }
        const Real t0 = (-half - from) / along;
        const Real t1 = (half - from) / along;
        enter = std::max(enter, std::min(t0, t1));
        leave = std::min(leave, std::max(t0, t1));
    }
    if (!(enter <= leave))
    {
        return std::nullopt;
    }
    return enter;
}

// The depth at which the ray enters a closed bar with ends of one width.
std::optional<Real> enter_tube(const Ray& ray, const Tube& tube)
{
    const Vec3 whole = tube.b - tube.a;
    const Real length = math::length(whole);
    const Vec3 along = whole / length;
    const Vec3 from = ray.origin - tube.a;
    // Across the bar it is a circle, and along it there are two flat ends.
    const Vec3 o = from - along * math::dot(from, along);
    const Real forward = math::dot(ray.direction, along);
    const Vec3 d = ray.direction - along * forward;
    Real enter = -std::numeric_limits<Real>::infinity();
    Real leave = std::numeric_limits<Real>::infinity();
    const Real dd = math::length_squared(d);
    const Real nearest = dd > Real{0} ? -math::dot(o, d) / dd : Real{0};
    const Real inside =
        tube.radius * tube.radius - math::length_squared(o + d * nearest);
    if (!(inside >= Real{0}))
    {
        return std::nullopt;
    }
    if (dd > Real{0})
    {
        const Real half = std::sqrt(inside / dd);
        enter = nearest - half;
        leave = nearest + half;
    }
    const Real start = math::dot(from, along);
    if (forward != Real{0})
    {
        const Real t0 = -start / forward;
        const Real t1 = (length - start) / forward;
        enter = std::max(enter, std::min(t0, t1));
        leave = std::min(leave, std::max(t0, t1));
    }
    else if (!(start >= Real{0} && start <= length))
    {
        return std::nullopt;
    }
    return enter <= leave ? std::optional{enter} : std::nullopt;
}

// Whether a tube stands for an object, and which kind. What is in a tank, a mark in a pipe and
// a leg stand for none.
std::optional<PickKind> kind_of(const Tube& tube)
{
    switch (tube.role)
    {
    case Role::Tank:
    case Role::Lake:
    case Role::Mains:
        return PickKind::Body;
    case Role::Pipe:
    case Role::Pump:
    case Role::Motor:
    case Role::Valve:
        return PickKind::Spring;
    default:
        return std::nullopt;
    }
}

const Tube* find_tube(const Frame& frame, PickKind kind, std::size_t source)
{
    const auto it = std::find_if(frame.tubes.begin(), frame.tubes.end(), [&](const Tube& t) {
        return t.source == source && kind_of(t) == kind; // the pipe comes before what is on it
    });
    return it == frame.tubes.end() ? nullptr : &*it;
}

// The depth at which the ray crosses a patch, inside what is drawn of it only.
std::optional<Real> cross_patch(const Ray& ray, const Patch& patch)
{
    const Real depth = math::dot(patch.normal, patch.center - ray.origin) /
                       math::dot(patch.normal, ray.direction);
    const Vec3 from_center = ray.origin + ray.direction * depth - patch.center;
    // A ray along the plane gives an infinite or NaN depth, which fails these.
    if (!(std::abs(math::dot(from_center, patch.u)) <= patch.half_size) ||
        !(std::abs(math::dot(from_center, patch.v)) <=
          (patch.half_across > Real{0} ? patch.half_across : patch.half_size)))
    {
        return std::nullopt;
    }
    return depth;
}

// Every corner of the box is in front of the near plane.
bool in_front(const PickView& view, const Box& box)
{
    return std::all_of(box.corners.begin(), box.corners.end(), [&](const Vec3& c) {
        return project(view, c).z >= view.camera.near_plane;
    });
}

// The best candidate of one round so far.
class Nearest
{
public:
    explicit Nearest(Real near_plane) : near_plane_{near_plane} {}

    void offer(PickKind kind, std::size_t source, Real depth)
    {
        // Written so that a NaN depth is refused too.
        if (!(depth >= near_plane_))
        {
            return;
        }
        if (!best_ || std::tie(depth, kind, source) <
                          std::tie(best_->depth, best_->kind, best_->source))
        {
            best_ = Pick{kind, source, depth};
        }
    }

    const std::optional<Pick>& best() const { return best_; }

private:
    Real near_plane_;
    std::optional<Pick> best_;
};

// The convex hull, counter-clockwise (Andrew's monotone chain). Repeated points
// and points along an edge are dropped.
std::vector<Vec2> convex_hull(std::vector<Vec2> points)
{
    std::sort(points.begin(), points.end(), [](const Vec2& a, const Vec2& b) {
        return std::tie(a.x, a.y) < std::tie(b.x, b.y);
    });
    std::vector<Vec2> hull;
    const auto add = [&hull](const Vec2& p, std::size_t keep) {
        while (hull.size() >= keep + 2)
        {
            const Vec2 edge = hull.back() - hull[hull.size() - 2];
            const Vec2 next = p - hull.back();
            if (edge.x * next.y - edge.y * next.x > Real{0})
            {
                break;
            }
            hull.pop_back();
        }
        hull.push_back(p);
    };
    for (const Vec2& p : points)
    {
        add(p, 0);
    }
    const std::size_t lower = hull.size() - 1;
    for (auto p = points.rbegin(); p != points.rend(); ++p)
    {
        add(*p, lower);
    }
    hull.pop_back(); // the first point again
    return hull;
}

// Places the name tag, and refuses an outline that is not finite.
std::optional<Outline> finished(std::vector<Vec2> points, bool closed)
{
    if (points.size() < 2)
    {
        return std::nullopt;
    }
    Vec2 lo = points.front();
    Vec2 hi = lo;
    for (const Vec2& p : points)
    {
        lo = Vec2{std::min(lo.x, p.x), std::min(lo.y, p.y)};
        hi = Vec2{std::max(hi.x, p.x), std::max(hi.y, p.y)};
    }
    Vec2 label = closed ? Vec2{(lo.x + hi.x) * Real{0.5}, hi.y} : (lo + hi) * Real{0.5};
    if (lo.x <= Real{1} && hi.x >= Real{-1} && lo.y <= Real{1} && hi.y >= Real{-1})
    {
        if (closed)
        {
            label.x = (std::max(lo.x, Real{-1}) + std::min(hi.x, Real{1})) * Real{0.5};
        }
        label.x = std::clamp(label.x, Real{-1}, Real{1});
        label.y = std::clamp(label.y, Real{-1}, Real{1});
    }
    return Outline{std::move(points), closed, label};
}

bool finite(const std::vector<Vec2>& points)
{
    return std::all_of(points.begin(), points.end(),
                       [](const Vec2& p) { return math::is_finite(p); });
}

// The outline of a convex shape from points that include every corner of it.
std::optional<Outline> hull_outline(std::vector<Vec2> points)
{
    // Checked before sorting: a NaN has no place in an order.
    if (points.empty() || !finite(points))
    {
        return std::nullopt;
    }
    return finished(convex_hull(std::move(points)), true);
}

// The unit circle, sampled.
Vec2 on_circle(std::size_t i)
{
    const Real angle = Real{2} * pi * static_cast<Real>(i) / static_cast<Real>(circle_points);
    return Vec2{std::cos(angle), std::sin(angle)};
}

// A disc `radius` pixels wide each way around a projected point.
std::optional<Outline> disc_outline(const PickView& view, const Vec3& center, Real radius)
{
    const Vec2 scale = pixels_per_ndc(view);
    std::vector<Vec2> points;
    points.reserve(circle_points);
    for (std::size_t i = 0; i < circle_points; ++i)
    {
        const Vec2 c = on_circle(i);
        points.push_back(
            Vec2{center.x + c.x * radius / scale.x, center.y + c.y * radius / scale.y});
    }
    if (!finite(points))
    {
        return std::nullopt;
    }
    return finished(std::move(points), true);
}

// A convex solid or face cut at the near plane is the hull of its clipped edges.
template <std::size_t Corners, std::size_t Edges>
std::vector<Vec2> clipped_edges(const PickView& view,
                                const std::array<Vec3, Corners>& corners,
                                const std::array<std::array<int, 2>, Edges>& edges)
{
    std::vector<Vec2> points;
    points.reserve(2 * Edges);
    for (const std::array<int, 2>& e : edges)
    {
        const auto ends = project_clipped(view, corners[static_cast<std::size_t>(e[0])],
                                          corners[static_cast<std::size_t>(e[1])]);
        if (ends)
        {
            points.push_back(Vec2{(*ends)[0].x, (*ends)[0].y});
            points.push_back(Vec2{(*ends)[1].x, (*ends)[1].y});
        }
    }
    return points;
}

std::optional<Outline> sphere_outline(const PickView& view, const Basis& basis,
                                      const Sphere& sphere)
{
    const Real near = view.camera.near_plane;
    const Real r = sphere.radius;
    const Vec3 center = project(view, sphere.center);
    const Real least = view.min_point_target_pixels * Real{0.5};
    if (center.z >= near && r < world_size_of_pixels(view.camera, view.viewport_height_pixels,
                                                     center.z, least))
    {
        return disc_outline(view, center, least);
    }

    const Vec3 from_eye = sphere.center - view.camera.position;
    const Real distance = math::length(from_eye);
    if (!(distance > r))
    {
        return std::nullopt;
    }
    // Sight lines graze the sphere along a circle a little nearer than its
    // centre and a little smaller: with sin = r / distance, r sin nearer and
    // r cos in radius.
    const Real sine = r / distance;
    const Real cosine = std::sqrt((Real{1} - sine) * (Real{1} + sine));
    const Vec3 toward = from_eye / distance;
    Vec3 u;
    Vec3 v;
    tangents(toward, u, v);
    const Vec3 graze_center = sphere.center - toward * (r * sine);
    // Where the near plane cuts the sphere, the cut is part of the outline: the
    // piece beyond the plane is convex, and its hull needs both circles.
    const Real to_near = near - center.z;
    const Real cut_squared = r * r - to_near * to_near;
    const Vec3 cut_center = sphere.center + basis.forward * to_near;

    std::vector<Vec2> points;
    points.reserve(2 * circle_points);
    for (std::size_t i = 0; i < circle_points; ++i)
    {
        const Vec2 c = on_circle(i);
        const Vec3 graze = project(view, graze_center + (u * c.x + v * c.y) * (r * cosine));
        if (graze.z >= near)
        {
            points.push_back(Vec2{graze.x, graze.y});
        }
        if (cut_squared > Real{0})
        {
            const Vec3 cut = project(view, cut_center + (basis.right * c.x + basis.up * c.y) *
                                                            std::sqrt(cut_squared));
            points.push_back(Vec2{cut.x, cut.y});
        }
    }
    return hull_outline(std::move(points));
}

std::optional<Outline> box_outline(const PickView& view, const Box& box)
{
    const Ray toward_center{view.camera.position, box.center - view.camera.position};
    const std::optional<Real> enter = enter_box(toward_center, box);
    if (enter && *enter < Real{0})
    {
        return std::nullopt; // the ray to its centre starts inside it
    }
    std::optional<Outline> out = hull_outline(clipped_edges(view, box.corners, box_edges));
    if (!out)
    {
        return out;
    }
    const auto [left, right] =
        std::minmax_element(out->points.begin(), out->points.end(),
                            [](const Vec2& a, const Vec2& b) { return a.x < b.x; });
    const auto [low, high] =
        std::minmax_element(out->points.begin(), out->points.end(),
                            [](const Vec2& a, const Vec2& b) { return a.y < b.y; });
    const Vec2 scale = pixels_per_ndc(view);
    const Real least = view.min_point_target_pixels;
    const Vec3 center = project(view, box.center);
    if ((right->x - left->x) * scale.x < least && (high->y - low->y) * scale.y < least &&
        center.z >= view.camera.near_plane)
    {
        return disc_outline(view, center, least * Real{0.5});
    }
    return out;
}

std::optional<Outline> tube_outline(const PickView& view, const Tube& tube)
{
    const Ray toward_middle{view.camera.position,
                            (tube.a + tube.b) * Real{0.5} - view.camera.position};
    const std::optional<Real> enter = enter_tube(toward_middle, tube);
    if (enter && *enter < Real{0})
    {
        return std::nullopt; // the eye is in it
    }
    Vec3 u;
    Vec3 v;
    tangents(math::normalize(tube.b - tube.a), u, v);
    std::vector<Vec2> points;
    points.reserve(4 * circle_points);
    const auto add = [&](const Vec3& a, const Vec3& b) {
        if (const auto ends = project_clipped(view, a, b))
        {
            points.push_back(Vec2{(*ends)[0].x, (*ends)[0].y});
            points.push_back(Vec2{(*ends)[1].x, (*ends)[1].y});
        }
    };
    const auto side = [&](std::size_t i) {
        const Vec2 c = on_circle(i);
        return (u * c.x + v * c.y) * tube.radius;
    };
    for (std::size_t i = 0; i < circle_points; ++i)
    {
        add(tube.a + side(i), tube.b + side(i));
        // The near plane can cut an end as well.
        add(tube.a + side(i), tube.a + side(i + 1));
        add(tube.b + side(i), tube.b + side(i + 1));
    }
    std::optional<Outline> out = hull_outline(std::move(points));
    const Vec3 middle = project(view, (tube.a + tube.b) * Real{0.5});
    const Vec2 scale = pixels_per_ndc(view);
    const Real least = view.min_point_target_pixels * Real{0.5};
    if (out && middle.z >= view.camera.near_plane &&
        std::all_of(out->points.begin(), out->points.end(), [&](const Vec2& p) {
            return std::hypot((p.x - middle.x) * scale.x, (p.y - middle.y) * scale.y) < least;
        }))
    {
        return disc_outline(view, middle, least);
    }
    return out;
}

template <typename Primitive>
const Primitive* find(const std::vector<Primitive>& list, std::size_t source)
{
    const auto it = std::find_if(list.begin(), list.end(), [source](const Primitive& p) {
        return p.source == source;
    });
    return it == list.end() ? nullptr : &*it;
}

std::optional<Outline> body_outline(const Frame& frame, const PickView& view,
                                    const Basis& basis, std::size_t source)
{
    if (const Sphere* sphere = find(frame.spheres, source))
    {
        return sphere_outline(view, basis, *sphere);
    }
    if (const Box* box = find(frame.boxes, source))
    {
        return box_outline(view, *box);
    }
    if (const Tube* tube = find_tube(frame, PickKind::Body, source))
    {
        return tube_outline(view, *tube);
    }
    if (const Point* point = find(frame.points, source))
    {
        const Vec3 center = project(view, point->position);
        if (point->shown_radius > Real{0} &&
            world_size_of_pixels(view.camera, view.viewport_height_pixels, center.z,
                                 view.point_pixels) < Real{2} * point->shown_radius)
        {
            return sphere_outline(view, basis, ball_of(*point));
        }
        if (!(center.z >= view.camera.near_plane))
        {
            return std::nullopt;
        }
        const Real drawn = view.point_pixels * Real{0.5} + point_margin_pixels;
        return disc_outline(view, center,
                            std::max(drawn, view.min_point_target_pixels * Real{0.5}));
    }
    return std::nullopt;
}

std::optional<Outline> spring_outline(const Frame& frame, const PickView& view,
                                      std::size_t source)
{
    if (const Tube* pipe = find_tube(frame, PickKind::Spring, source))
    {
        std::optional<Outline> around = tube_outline(view, *pipe);
        // Its name goes to the middle of it: a slanted one is far below the top of its box.
        const Vec3 middle = project(view, (pipe->a + pipe->b) * Real{0.5});
        if (around && middle.z >= view.camera.near_plane && std::abs(middle.x) <= Real{1} &&
            std::abs(middle.y) <= Real{1})
        {
            around->label = Vec2{middle.x, middle.y};
        }
        return around;
    }
    for (const Segment& s : frame.segments)
    {
        if (s.role != Role::Spring || s.source != source)
        {
            continue;
        }
        const auto ends = project_clipped(view, s.a, s.b);
        if (!ends)
        {
            return std::nullopt;
        }
        std::vector<Vec2> points{Vec2{(*ends)[0].x, (*ends)[0].y},
                                 Vec2{(*ends)[1].x, (*ends)[1].y}};
        if (!finite(points))
        {
            return std::nullopt;
        }
        return finished(std::move(points), false);
    }
    return std::nullopt;
}
} // namespace

std::optional<Vec3> place_on_thing(const Frame& frame, const PickView& view,
                                   const Vec2& pointer)
{
    const std::optional<Pick> hit = pick(frame, view, pointer.x, pointer.y);
    const std::optional<Ray> ray = ray_under(view, pointer);
    return hit && ray ? std::optional{ray->origin + ray->direction * hit->depth} : std::nullopt;
}

std::optional<Vec3> place_on_level(const PickView& view, const Vec2& pointer, const Vec3& through,
                                   const Vec3& up)
{
    const std::optional<Ray> ray = ray_under(view, pointer);
    const std::optional<Basis> basis = basis_of(view.camera);
    if (!ray || !basis)
    {
        return std::nullopt;
    }
    const Real far = math::dot(through - ray->origin, basis->forward);
    const auto meets = [&](const Vec3& normal) {
        return math::dot(through - ray->origin, normal) / math::dot(ray->direction, normal);
    };
    const Real level = meets(up);
    // Written so that it is also false for a plane that the ray runs along.
    const bool near = level > view.camera.near_plane && level <= Real{10} * far;
    const Real depth = near ? level : far;
    const Vec3 place = ray->origin + ray->direction * depth;
    return depth > view.camera.near_plane && math::is_finite(place) ? std::optional{place}
                                                                     : std::nullopt;
}

std::optional<Pick> pick(const Frame& frame, const PickView& view, Real ndc_x, Real ndc_y)
{
    const std::optional<Basis> basis = basis_of(view.camera);
    if (!basis || !usable(view) || !math::is_finite(ndc_x) || !math::is_finite(ndc_y))
    {
        return std::nullopt;
    }
    const Ray ray = *ray_under(view, Vec2{ndc_x, ndc_y});
    const Real near = view.camera.near_plane;
    const Vec2 scale = pixels_per_ndc(view);
    // A projected position measured in pixels from the pointer.
    const auto from_pointer = [&](const Vec3& ndc) {
        return Vec2{(ndc.x - ndc_x) * scale.x, (ndc.y - ndc_y) * scale.y};
    };
    const Real least = view.min_point_target_pixels * Real{0.5};
    const Real disc = point_target_radius(view);
    // The depth of a line where the pointer is near enough to it. Along a straight line
    // seen in perspective it is 1 / depth, not depth, that varies evenly on screen. An end cut
    // at the near plane may round to just short of it.
    const auto near_line = [&](const std::array<Vec3, 2>& ends) -> std::optional<Real> {
        const Vec2 a = from_pointer(ends[0]);
        const Vec2 b = from_pointer(ends[1]);
        const Real length_squared = math::length_squared(b - a);
        // Seen end on, a line is a dot, and its nearer end is the one in view.
        const Real along = length_squared > Real{0}
                               ? std::clamp(-math::dot(a, b - a) / length_squared, Real{0},
                                            Real{1})
                               : (ends[0].z <= ends[1].z ? Real{0} : Real{1});
        if (!(math::length(a + (b - a) * along) <= view.spring_target_pixels * Real{0.5}))
        {
            return std::nullopt;
        }
        return std::max(near, Real{1} / ((Real{1} - along) / ends[0].z + along / ends[1].z));
    };

    Nearest hit{near};    // round 1: what the pointer is on
    Nearest speck{near};  // round 2: small bodies near it
    Nearest ground{near}; // round 3

    for (const Sphere& s : frame.spheres)
    {
        if (const std::optional<Real> depth = enter_sphere(ray, s))
        {
            hit.offer(PickKind::Body, s.source, *depth);
        }
        // A body cut by the near plane is large on screen, or has the eye
        // inside it; neither is a speck.
        const Vec3 center = project(view, s.center);
        if (center.z - s.radius >= near && math::length(from_pointer(center)) <= least)
        {
            speck.offer(PickKind::Body, s.source, center.z);
        }
    }
    for (const Box& b : frame.boxes)
    {
        if (const std::optional<Real> depth = enter_box(ray, b))
        {
            hit.offer(PickKind::Body, b.source, *depth);
        }
        const Vec3 center = project(view, b.center);
        if (math::length(from_pointer(center)) <= least && in_front(view, b))
        {
            speck.offer(PickKind::Body, b.source, center.z);
        }
    }
    for (const Tube& t : frame.tubes)
    {
        const std::optional<PickKind> kind = kind_of(t);
        if (!kind)
        {
            continue;
        }
        if (const std::optional<Real> depth = enter_tube(ray, t))
        {
            hit.offer(*kind, t.source, *depth);
            continue;
        }
        const auto ends = project_clipped(view, t.a, t.b);
        if (const std::optional<Real> depth = ends ? near_line(*ends) : std::nullopt)
        {
            speck.offer(*kind, t.source, *depth);
        }
    }
    for (const Point& p : frame.points)
    {
        const Vec3 center = project(view, p.position);
        if (math::length(from_pointer(center)) <= disc)
        {
            hit.offer(PickKind::Body, p.source, center.z);
        }
        if (p.shown_radius > Real{0})
        {
            if (const std::optional<Real> depth = enter_sphere(ray, ball_of(p)))
            {
                hit.offer(PickKind::Body, p.source, *depth);
            }
        }
    }
    for (const Segment& s : frame.segments)
    {
        const bool spring = s.role == Role::Spring;
        const bool axis =
            s.role == Role::AxisX || s.role == Role::AxisY || s.role == Role::AxisZ;
        if (!spring && !axis)
        {
            continue;
        }
        const auto ends = project_clipped(view, s.a, s.b);
        if (!ends)
        {
            continue;
        }
        const std::optional<Real> on_line = near_line(*ends);
        if (!on_line)
        {
            continue;
        }
        Real depth = *on_line;
        if (spring)
        {
            // Inside the disc of a node it ends at, no nearer than that node
            // (pick.hpp). A cut end is at the near plane, so it changes nothing.
            for (const Vec3& end : *ends)
            {
                if (math::length(from_pointer(end)) <= disc)
                {
                    depth = std::max(depth, end.z);
                }
            }
        }
        hit.offer(spring ? PickKind::Spring : PickKind::Body, s.source, depth);
    }
    for (const Patch& p : frame.patches)
    {
        if (const std::optional<Real> depth = cross_patch(ray, p))
        {
            ground.offer(PickKind::Plane, p.source, *depth);
        }
    }

    if (hit.best())
    {
        return hit.best();
    }
    return speck.best() ? speck.best() : ground.best();
}

std::optional<Vec3> body_center(const Frame& frame, std::size_t source)
{
    std::optional<Vec3> center;
    if (const Sphere* sphere = find(frame.spheres, source))
    {
        center = sphere->center;
    }
    else if (const Box* box = find(frame.boxes, source))
    {
        center = box->center;
    }
    else if (const Point* point = find(frame.points, source))
    {
        center = point->position;
    }
    else if (const Tube* tube = find_tube(frame, PickKind::Body, source))
    {
        center = (tube->a + tube->b) * Real{0.5};
    }
    return center && math::is_finite(*center) ? center : std::nullopt;
}

std::optional<Outline> outline(const Frame& frame, const PickView& view, PickKind kind,
                               std::size_t source)
{
    const std::optional<Basis> basis = basis_of(view.camera);
    if (!basis || !usable(view))
    {
        return std::nullopt;
    }
    switch (kind)
    {
    case PickKind::Body:
        return body_outline(frame, view, *basis, source);
    case PickKind::Spring:
        return spring_outline(frame, view, source);
    case PickKind::Plane:
        if (const Patch* patch = find(frame.patches, source))
        {
            constexpr std::array<std::array<int, 2>, 4> sides{
                {{0, 1}, {1, 2}, {2, 3}, {3, 0}}};
            return hull_outline(clipped_edges(view, patch->corners, sides));
        }
        break;
    }
    return std::nullopt;
}

std::vector<std::size_t> bodies_in_view(const Frame& frame, const PickView& view)
{
    std::vector<std::size_t> out;
    if (!usable(view) || !basis_of(view.camera))
    {
        return out;
    }
    const auto look = [&](const Vec3& middle, std::size_t source) {
        const Vec3 at = project(view.camera, view.aspect, middle);
        if (at.z >= view.camera.near_plane && std::abs(at.x) <= Real{1} &&
            std::abs(at.y) <= Real{1})
        {
            out.push_back(source);
        }
    };
    for (const Sphere& s : frame.spheres)
    {
        look(s.center, s.source);
    }
    for (const Box& b : frame.boxes)
    {
        look(b.center, b.source);
    }
    for (const Point& p : frame.points)
    {
        look(p.position, p.source);
    }
    for (const Tube& t : frame.tubes)
    {
        if (kind_of(t) == PickKind::Body)
        {
            look((t.a + t.b) * Real{0.5}, t.source);
        }
    }
    return out;
}

std::array<Vec3, 3> view_axes(const Camera& camera)
{
    const std::optional<Basis> basis = basis_of(camera);
    if (!basis)
    {
        return {};
    }
    const Vec3& r = basis->right;
    const Vec3& u = basis->up;
    const Vec3& f = basis->forward;
    return {Vec3{r.x, u.x, -f.x}, Vec3{r.y, u.y, -f.y}, Vec3{r.z, u.z, -f.z}};
}
} // namespace malloy::view3d
