#include <malloy/collide/contact3d.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

#include <malloy/collide/shapes3d.hpp>
#include <malloy/math/math.hpp>

namespace malloy::collide
{
bool Sphere::is_valid() const
{
    return radius >= math::Real{0} && math::is_finite(radius) &&
           math::is_finite(center);
}

bool Plane3::is_valid() const
{
    // Unit normal, on purpose: the signed distance below is only a distance
    // when the normal is unit. Same invariant Halfplane keeps in 2D.
    return math::is_finite(normal) && math::is_finite(offset) &&
           std::abs(math::length_squared(normal) - math::Real{1}) <= math::Real{1e-12};
}

bool Aabb3::is_valid() const
{
    return math::is_finite(min) && math::is_finite(max) && min.x <= max.x &&
           min.y <= max.y && min.z <= max.z;
}

bool Box3::is_valid() const
{
    return half_extents.x > math::Real{0} && half_extents.y > math::Real{0} &&
           half_extents.z > math::Real{0} && math::is_finite(half_extents) &&
           math::is_unit(orientation) && math::is_finite(center);
}

namespace
{
// Signed distance from a point to the plane's surface: positive in free space,
// negative inside the solid. The 3D copy of the 2D helper, one component wider.
math::Real signed_distance(const Plane3& plane, const math::Vec3& point)
{
    return math::dot(plane.normal, point) - plane.offset;
}

// Coincident-centre fallback, the 3D copy of the 2D one: arbitrary but fixed,
// so a run repeats.
const math::Vec3 fallback_normal{1.0, 0.0, 0.0};

// A speculative margin (M40) is a distance: finite and not negative. Anything
// else is refused like an invalid shape, so a query never sees a NaN gap.
bool valid_margin(math::Real margin)
{
    return margin >= math::Real{0} && math::is_finite(margin);
}
} // namespace

bool overlaps(const Sphere& sphere, const Plane3& plane)
{
    if (!sphere.is_valid() || !plane.is_valid())
    {
        return false;
    }
    // Touching counts, matching every other query.
    return signed_distance(plane, sphere.center) <= sphere.radius;
}

std::optional<Contact3> contact(const Sphere& sphere, const Plane3& plane)
{
    return contact(sphere, plane, math::Real{0});
}

std::optional<Contact3> contact(const Sphere& sphere, const Plane3& plane,
                                math::Real margin)
{
    if (!sphere.is_valid() || !plane.is_valid() || !valid_margin(margin))
    {
        return std::nullopt;
    }

    const math::Real distance = signed_distance(plane, sphere.center);
    const math::Real depth = sphere.radius - distance;
    // With margin 0 exactly the touching test `depth < 0`; a positive margin
    // also keeps a sphere up to `margin` clear of the plane, at a negative depth.
    if (depth < -margin)
    {
        return std::nullopt;
    }

    Contact3 result;
    // From the sphere toward the plane's solid side, which is the direction the
    // plane's outward normal does not point. No fallback is needed even when
    // the centre lies exactly on the surface: the plane supplies the direction.
    result.normal = -plane.normal;
    result.penetration = depth;
    // Midway between the two surfaces along the normal, as for every other
    // pair: the sphere's surface is `radius` along the normal from its centre,
    // and the plane's surface is `depth` further back.
    result.point =
        sphere.center + result.normal * (sphere.radius - depth / math::Real{2});
    return result;
}

bool overlaps(const Sphere& a, const Sphere& b)
{
    if (!a.is_valid() || !b.is_valid())
    {
        return false;
    }
    const math::Vec3 delta = b.center - a.center;
    const math::Real distance_squared = math::dot(delta, delta);
    if (!math::is_finite(distance_squared))
    {
        return false; // so far apart the squared distance overflowed
    }
    const math::Real radius_sum = a.radius + b.radius;
    return distance_squared <= radius_sum * radius_sum;
}

std::optional<Contact3> contact(const Sphere& a, const Sphere& b)
{
    return contact(a, b, math::Real{0});
}

std::optional<Contact3> contact(const Sphere& a, const Sphere& b, math::Real margin)
{
    if (!a.is_valid() || !b.is_valid() || !valid_margin(margin))
    {
        return std::nullopt;
    }

    const math::Vec3 delta = b.center - a.center;
    const math::Real distance_squared = math::dot(delta, delta);
    if (!math::is_finite(distance_squared))
    {
        return std::nullopt;
    }

    const math::Real radius_sum = a.radius + b.radius;
    // `reach` is the sum itself when the margin is 0 (x + 0 == x for the
    // non-negative sum), so the plain query is unchanged bit for bit.
    const math::Real reach = radius_sum + margin;
    if (distance_squared > reach * reach)
    {
        return std::nullopt;
    }

    Contact3 result;
    if (distance_squared > math::Real{0})
    {
        const math::Real distance = std::sqrt(distance_squared);
        result.normal = delta / distance; // from a toward b
        result.penetration = radius_sum - distance;
    }
    else
    {
        // Coincident centres: every direction separates them equally, so take
        // the documented one rather than dividing by zero. Same rule as the 2D
        // circle pair.
        result.normal = fallback_normal;
        result.penetration = radius_sum;
    }
    // Midway between the two surfaces along the normal, as for every other pair.
    result.point =
        a.center + result.normal * (a.radius - result.penetration / math::Real{2});
    return result;
}

namespace
{
// The eight corners of an oriented box, in a fixed order (the sign bits of the
// three local axes), so any loop over them repeats a run (docs/04).
void box_corners(const Box3& box, math::Vec3 (&out)[8])
{
    for (int i = 0; i < 8; ++i)
    {
        const math::Real sx = (i & 1) ? math::Real{1} : math::Real{-1};
        const math::Real sy = (i & 2) ? math::Real{1} : math::Real{-1};
        const math::Real sz = (i & 4) ? math::Real{1} : math::Real{-1};
        const math::Vec3 local{sx * box.half_extents.x, sy * box.half_extents.y,
                               sz * box.half_extents.z};
        out[i] = box.center + math::rotate(box.orientation, local);
    }
}
} // namespace

bool overlaps(const Box3& box, const Plane3& plane)
{
    if (!box.is_valid() || !plane.is_valid())
    {
        return false;
    }
    math::Vec3 corners[8];
    box_corners(box, corners);
    for (const math::Vec3& corner : corners)
    {
        if (signed_distance(plane, corner) <= math::Real{0}) // touching counts
        {
            return true;
        }
    }
    return false;
}

std::vector<Contact3> contacts(const Box3& box, const Plane3& plane)
{
    return contacts(box, plane, math::Real{0});
}

std::vector<Contact3> contacts(const Box3& box, const Plane3& plane, math::Real margin)
{
    std::vector<Contact3> result;
    if (!box.is_valid() || !plane.is_valid() || !valid_margin(margin))
    {
        return result;
    }
    math::Vec3 corners[8];
    box_corners(box, corners);
    for (const math::Vec3& corner : corners)
    {
        const math::Real distance = signed_distance(plane, corner);
        // With margin 0 exactly the touching test; a positive margin also keeps
        // a corner up to `margin` clear of the plane, at a negative depth.
        if (distance > margin)
        {
            continue; // this corner is in free space
        }
        const math::Real depth = -distance;
        Contact3 hit;
        hit.normal = -plane.normal; // from the box toward the solid, no fallback
        hit.penetration = depth;
        // Midway between the corner and the surface along the plane normal, the
        // same convention the sphere pairs use.
        hit.point = corner + plane.normal * (depth / math::Real{2});
        result.push_back(hit);
    }
    return result;
}

namespace
{
// An oriented box reduced to the working form the SAT wants: three orthonormal
// world-frame axes `u`, the matching half-extents `e`, and the centre `c`. A
// Box3's orientation columns ARE its world axes (`to_mat3` is built so its
// columns are the rotated basis vectors), so this is just a repackaging.
struct Obb
{
    math::Vec3 u[3];
    math::Real e[3];
    math::Vec3 c;
};

Obb make_obb(const Box3& box)
{
    const math::Mat3 r = math::to_mat3(box.orientation);
    return Obb{{r.col0, r.col1, r.col2},
               {box.half_extents.x, box.half_extents.y, box.half_extents.z},
               box.center};
}

// Half-width of a box's shadow cast onto direction `axis`: each half-extent
// times how much its own axis leans along `axis`. `axis` is unit for every axis
// tested (the face normals are orthonormal and the edge axes are normalised
// before use), so this radius and the centre gap are both true distances and
// directly comparable.
math::Real projected_radius(const Obb& o, const math::Vec3& axis)
{
    return o.e[0] * std::abs(math::dot(o.u[0], axis)) +
           o.e[1] * std::abs(math::dot(o.u[1], axis)) +
           o.e[2] * std::abs(math::dot(o.u[2], axis));
}

// The corner of the box farthest along direction `d`: step from the centre by
// each half-extent, toward `d` on every axis. Used to place a face contact on
// the deepest vertex of the opposing box.
math::Vec3 support(const Obb& o, const math::Vec3& d)
{
    math::Vec3 p = o.c;
    for (int k = 0; k < 3; ++k)
    {
        const math::Real s =
            math::dot(o.u[k], d) >= math::Real{0} ? math::Real{1} : math::Real{-1};
        p = p + o.u[k] * (s * o.e[k]);
    }
    return p;
}

// Centre of the box edge that runs along local axis `along` and sits farthest
// in direction `dir`: pushed to the extreme corner on the OTHER two axes but
// left centred along the edge itself. One of these per box gives the two line
// segments whose closest approach is the edge-edge contact point.
math::Vec3 edge_center(const Obb& o, int along, const math::Vec3& dir)
{
    math::Vec3 p = o.c;
    for (int k = 0; k < 3; ++k)
    {
        if (k == along)
        {
            continue;
        }
        const math::Real s =
            math::dot(o.u[k], dir) >= math::Real{0} ? math::Real{1} : math::Real{-1};
        p = p + o.u[k] * (s * o.e[k]);
    }
    return p;
}

// Midpoint of the shortest segment between two finite line segments, each given
// as a centre, a unit direction and a half-length (Ericson, Real-Time Collision
// Detection section 5.1.9, in centre+half-length form). Callers reach this only
// for edge axes that passed the near-parallel guard below, so the denominator
// 1 - cos^2 is safely positive and there is no divide by zero. The clamp is
// applied once rather than iterated: away from the edge ends the unconstrained
// solution is already interior and this is exact, and a contact that lands near
// an end only shifts the torque lever arm slightly, which a single bounce
// tolerates (the normal and penetration, which set the impulse, stay exact).
math::Vec3 closest_segment_midpoint(const math::Vec3& p1, const math::Vec3& d1,
                                    math::Real h1, const math::Vec3& p2,
                                    const math::Vec3& d2, math::Real h2)
{
    const math::Vec3 r = p1 - p2;
    const math::Real b = math::dot(d1, d2);
    const math::Real c = math::dot(d1, r);
    const math::Real f = math::dot(d2, r);
    const math::Real denom = math::Real{1} - b * b;
    math::Real s = (b * f - c) / denom;
    math::Real u = (f - b * c) / denom;
    s = std::clamp(s, -h1, h1);
    u = std::clamp(u, -h2, h2);
    const math::Vec3 c1 = p1 + d1 * s;
    const math::Vec3 c2 = p2 + d2 * u;
    return (c1 + c2) * math::Real{0.5};
}

// Edge cross products shorter than this (squared) come from near-parallel edges:
// the axis is numerically meaningless and whatever it would report is already
// covered by the six face axes, so it is skipped. Deliberately looser than the
// other squared tolerances here, because it guards the squared sine between two
// unit edge directions, not a distance.
constexpr math::Real kParallelEpsSq = 1e-8;

// An edge axis must beat the best FACE axis by more than rounding before it is
// chosen (issue #22). When two boxes meet face on face with any twist about the
// shared normal, an edge of each lies in the face plane, and their cross product
// IS the face normal up to rounding, so its overlap ties the face's. Left to
// rounding, the edge could win and collapse a resting face into one arbitrary
// edge point, with a large spurious torque. So an exact tie goes to the face:
// an edge axis is taken only when its overlap is below the best face's by more
// than this fraction of the boxes' size. A genuine edge-on-edge contact
// overlaps far less along its edge axis than along any face, so it still wins.
// (ODE and Bullet also apply a 5 per cent relative margin, against face/edge
// flicker in resting stacks; it changed no outcome measured here, and stacking
// is not built, so it is not carried.)
constexpr math::Real kEdgeTieTolerance = 1e-9;

// The face preference of the speculative box/box manifold (M40): an edge axis
// must beat a penetrating face by more than this FRACTION of the face's overlap
// to win, the relative margin ODE, Bullet and Box2D apply against face/edge
// flicker in resting stacks. Only the speculative query the contact solver
// uses applies it, and only when the face manifold keeps a point (so no point
// can lie outside either box, the defect that kept it out of issue #22's fix);
// the plain queries keep the rounding-level rule above.
constexpr math::Real kFacePreference = 0.05;

// How far in front of the reference face a clipped point may lie and still be
// kept (issue #23), as a fraction of the boxes' size. At a bare touch the SAT
// depth is at rounding level and the clipped incident points sit within about
// 1e-16 of the face on either side; dropping the ones a hair in front left a
// lopsided manifold, or none, and resolving that at one corner put torque into
// a head-on hit. A kept point that is in front counts as penetration 0.
constexpr math::Real kTouchTolerance = 1e-9;

// Remove, from a polygon in cyclic order, every vertex within `tolerance` of the
// line through its two neighbours: a repeated vertex, or one partway along a
// straight edge. Neither changes the polygon's shape, but both would weight a
// vertex average. Repeats until nothing more can go; stops at three vertices.
void drop_redundant_vertices(std::vector<math::Vec3>& poly, math::Real tolerance)
{
    bool removed = true;
    while (removed && poly.size() > 3)
    {
        removed = false;
        const std::size_t n = poly.size();
        for (std::size_t i = 0; i < n; ++i)
        {
            const math::Vec3& prev = poly[(i + n - 1) % n];
            const math::Vec3& next = poly[(i + 1) % n];
            const math::Vec3 chord = next - prev;
            const math::Vec3 offset = poly[i] - prev;
            const math::Real chord_sq = math::length_squared(chord);
            // Distance from the vertex to the line prev-next; when prev and next
            // coincide, its distance from that point.
            const math::Real distance_sq =
                chord_sq > tolerance * tolerance
                    ? math::length_squared(math::cross(offset, chord)) / chord_sq
                    : math::length_squared(offset);
            if (distance_sq <= tolerance * tolerance)
            {
                poly.erase(poly.begin() + static_cast<std::ptrdiff_t>(i));
                removed = true;
                break;
            }
        }
    }
}

enum AxisKind
{
    FaceA,
    FaceB,
    Edge
};

// The separating axis of least overlap: the direction, how much the boxes
// overlap along it (the penetration once they are known to touch), which family
// it came from, and for an edge axis which local edge of each box produced it.
struct MinAxis
{
    math::Vec3 axis;
    math::Real overlap;
    AxisKind kind;
    int i;
    int j;
};

// The one SAT core behind BOTH `overlaps` and `contact`, so the two can never
// disagree. Tests all fifteen candidate axes (three face normals per box and
// the nine pairwise edge cross products); returns false the instant one
// separates the boxes (an overlap below zero), otherwise fills `out` with the
// axis of least overlap. Two coincident centres are not special-cased: every
// gap is zero, no axis separates, and the least-overlap axis is simply the one
// of least combined projected radius, a fixed and repeatable choice.
// The SAT sweep itself: the best (least-overlap) FACE axis and the best EDGE
// axis, kept apart so a caller can weigh one against the other. `margin` (M40)
// lets a gap of up to that width count as touching: an axis separates only when
// its overlap is below -margin, and a winning overlap may then be negative (the
// gap). With margin 0 the test is exactly `overlap < 0`, so `box_box_min_axis`
// below, and every plain query built on it, is unchanged.
bool box_box_axes(const Box3& a, const Box3& b, math::Real margin, MinAxis& face,
                  MinAxis& edge, bool& have_edge)
{
    const Obb box_a = make_obb(a);
    const Obb box_b = make_obb(b);
    const math::Vec3 t = b.center - a.center;

    bool have_face = false;
    have_edge = false;
    auto test = [&](const math::Vec3& axis, AxisKind kind, int i, int j) -> bool
    {
        const math::Real gap = std::abs(math::dot(t, axis));
        const math::Real overlap =
            projected_radius(box_a, axis) + projected_radius(box_b, axis) - gap;
        if (overlap < -margin)
        {
            return false; // a separating axis exists: the boxes are apart
        }
        MinAxis& best = kind == Edge ? edge : face;
        bool& have = kind == Edge ? have_edge : have_face;
        if (!have || overlap < best.overlap)
        {
            best = MinAxis{axis, overlap, kind, i, j};
            have = true;
        }
        return true;
    };

    for (int k = 0; k < 3; ++k)
    {
        if (!test(box_a.u[k], FaceA, k, -1))
        {
            return false;
        }
    }
    for (int k = 0; k < 3; ++k)
    {
        if (!test(box_b.u[k], FaceB, -1, k))
        {
            return false;
        }
    }
    for (int i = 0; i < 3; ++i)
    {
        for (int j = 0; j < 3; ++j)
        {
            const math::Vec3 raw = math::cross(box_a.u[i], box_b.u[j]);
            const math::Real len_sq = math::length_squared(raw);
            if (len_sq <= kParallelEpsSq)
            {
                continue; // near-parallel edges: the axis is degenerate, skip it
            }
            if (!test(raw / std::sqrt(len_sq), Edge, i, j))
            {
                return false;
            }
        }
    }
    return true;
}

// The larger half-extent of the two boxes, the size every tolerance here scales
// with.
math::Real pair_size(const Box3& a, const Box3& b)
{
    return std::fmax(
        std::fmax(std::fmax(a.half_extents.x, a.half_extents.y), a.half_extents.z),
        std::fmax(std::fmax(b.half_extents.x, b.half_extents.y), b.half_extents.z));
}

// The axis of least overlap: a face axis unless an edge axis is better by more
// than rounding (kEdgeTieTolerance, issue #22).
bool box_box_min_axis(const Box3& a, const Box3& b, MinAxis& out,
                      math::Real margin = math::Real{0})
{
    MinAxis face{};
    MinAxis edge{};
    bool have_edge = false;
    if (!box_box_axes(a, b, margin, face, edge, have_edge))
    {
        return false;
    }
    out = face;
    if (have_edge && edge.overlap < face.overlap - kEdgeTieTolerance * pair_size(a, b))
    {
        out = edge;
    }
    return true;
}

// The single representative contact for a SAT axis `m`: an edge axis at the
// closest approach of the two edges, a face axis at the deepest vertex of the
// other box, each moved half the depth back to the midpoint. `is_signed` keeps
// a negative overlap (a speculative gap, M40) instead of clamping it to 0, which
// is what the plain query does for a bare touch that rounds a hair negative.
Contact3 box_point_contact(const Box3& a, const Box3& b, const MinAxis& m,
                           bool is_signed)
{
    const Obb box_a = make_obb(a);
    const Obb box_b = make_obb(b);
    const math::Vec3 t = b.center - a.center;

    // The axis is only a line; orient it from `a` toward `b`, like every 3D pair.
    // When the centres coincide the gap is zero, `dot(n, t)` is zero, and the
    // sign is left as computed: a fixed, repeatable choice, the box analogue of
    // the sphere pair's +x fallback.
    math::Vec3 n = m.axis;
    if (math::dot(n, t) < math::Real{0})
    {
        n = -n;
    }
    // A bare touch can round to a hair-negative overlap; never report a negative
    // penetration (docs/04), matching the sphere and box/plane pairs. The
    // speculative query reports the gap instead.
    const math::Real depth = is_signed ? m.overlap : std::max(math::Real{0}, m.overlap);

    Contact3 result;
    result.normal = n;
    result.penetration = depth;
    if (m.kind == Edge)
    {
        // The contact rides where the two edges cross: `a`'s edge pushed toward
        // `b` (along +n), `b`'s edge pushed toward `a` (along -n).
        const math::Vec3 p1 = edge_center(box_a, m.i, n);
        const math::Vec3 p2 = edge_center(box_b, m.j, -n);
        result.point = closest_segment_midpoint(p1, box_a.u[m.i], box_a.e[m.i], p2,
                                                 box_b.u[m.j], box_b.e[m.j]);
    }
    else if (m.kind == FaceA)
    {
        // A face of `a` separates: the contact is `b`'s deepest vertex into `a`
        // (its support along -n), nudged half the penetration back to the midway
        // point the other pairs report.
        result.point = support(box_b, -n) + n * (depth / math::Real{2});
    }
    else
    {
        // A face of `b` separates: `a`'s deepest vertex into `b` (support along
        // +n), nudged half the penetration back.
        result.point = support(box_a, n) - n * (depth / math::Real{2});
    }
    return result;
}
} // namespace

bool overlaps(const Box3& a, const Box3& b)
{
    if (!a.is_valid() || !b.is_valid())
    {
        return false;
    }
    MinAxis axis;
    return box_box_min_axis(a, b, axis);
}

std::optional<Contact3> contact(const Box3& a, const Box3& b)
{
    if (!a.is_valid() || !b.is_valid())
    {
        return std::nullopt;
    }
    MinAxis m;
    if (!box_box_min_axis(a, b, m))
    {
        return std::nullopt;
    }
    return box_point_contact(a, b, m, false);
}

bool overlaps(const Box3& box, const Sphere& sphere)
{
    // The contact query itself, so the two agree exactly. Measuring the
    // distance to the clamped nearest point instead lost a centre inside a
    // rotated box: the point rebuilt from the box frame misses the centre by
    // rounding, which exceeds a zero or tiny radius squared, so `overlaps` said
    // no where `contact`'s exact inside test said yes (issue #57).
    return contact(box, sphere).has_value();
}

bool overlaps(const Sphere& sphere, const Box3& box)
{
    return overlaps(box, sphere); // the query is symmetric
}

std::optional<Contact3> contact(const Box3& box, const Sphere& sphere)
{
    return contact(box, sphere, math::Real{0});
}

std::optional<Contact3> contact(const Box3& box, const Sphere& sphere, math::Real margin)
{
    if (!box.is_valid() || !sphere.is_valid() || !valid_margin(margin))
    {
        return std::nullopt;
    }
    const Obb o = make_obb(box);
    const math::Vec3 d = sphere.center - o.c;
    if (!math::is_finite(d))
    {
        return std::nullopt; // too far apart for the gap to be a number
    }

    // Where the centre is along each box axis, and how far past the box's face it
    // is there: exactly 0 within the slab, and signed outward beyond it. Together
    // the three are the vector from the nearest point of the box to the centre
    // (Ericson, Real-Time Collision Detection, section 5.1.5), in the box's own
    // frame. They also say, with no distance to compare with zero, whether the
    // centre is inside the box: that is when all three are 0.
    math::Real projection[3];
    math::Real beyond[3];
    math::Real farthest{0};
    for (int k = 0; k < 3; ++k)
    {
        projection[k] = math::dot(d, o.u[k]);
        beyond[k] = projection[k] - std::clamp(projection[k], -o.e[k], o.e[k]);
        farthest = std::max(farthest, std::abs(beyond[k]));
    }

    math::Vec3 normal;
    math::Real penetration;
    math::Vec3 box_surface;
    if (farthest > math::Real{0})
    {
        // The usual case: the push direction runs from the nearest point to the
        // sphere's centre. It is built from the box's axes and not from the
        // difference of the two points in the world: when they are close that
        // difference is mostly the rounding of both, and a centre a hair in front
        // of a face got a normal pointing anywhere, or NaN. Scaled by a power of
        // two first, which is exact, so a tiny gap does not vanish when squared
        // and an exact touch stays one.
        int exponent = 0;
        static_cast<void>(std::frexp(farthest, &exponent));
        const math::Vec3 part{std::ldexp(beyond[0], -exponent), std::ldexp(beyond[1], -exponent),
                              std::ldexp(beyond[2], -exponent)};
        const math::Real distance = std::ldexp(math::length(part), exponent);
        // A positive margin keeps a sphere up to `margin` clear.
        if (!math::is_finite(distance) || distance > sphere.radius + margin)
        {
            return std::nullopt; // clear of the box, or too far to be finite
        }
        // From the box toward the sphere. Normalized by its own length, since the
        // box's axes are unit only to rounding.
        normal = math::normalize(o.u[0] * part.x + o.u[1] * part.y + o.u[2] * part.z);
        penetration = sphere.radius - distance;
        box_surface = sphere.center - normal * distance;
    }
    else
    {
        // The sphere's centre is inside the box (or exactly on a face): every
        // direction to the surface is valid, so push out through the LEAST
        // penetrated face, ties broken by axis order (0 then 1 then 2), the
        // deterministic analogue of the sphere pair's fixed normal.
        int axis = 0;
        math::Real shallowest = o.e[0] - std::abs(projection[0]);
        for (int k = 1; k < 3; ++k)
        {
            const math::Real depth_k = o.e[k] - std::abs(projection[k]);
            if (depth_k < shallowest)
            {
                shallowest = depth_k;
                axis = k;
            }
        }
        const math::Real sign =
            projection[axis] >= math::Real{0} ? math::Real{1} : math::Real{-1};
        normal = o.u[axis] * sign;                 // outward through that face
        penetration = sphere.radius + shallowest;  // its depth plus the radius
        // The box's surface is that face, `shallowest` out along the normal,
        // not the centre: the centre made the point miss midway by half that
        // depth, which moved the friction lever arm (issue #57).
        box_surface = sphere.center + normal * shallowest;
    }

    Contact3 result;
    result.normal = normal;
    result.penetration = penetration;
    // Midway between the two surfaces along the normal: the box's at
    // `box_surface`, the sphere's `radius` back along the normal from its centre.
    result.point =
        (box_surface + (sphere.center - normal * sphere.radius)) * math::Real{0.5};
    return result;
}

std::optional<Contact3> contact(const Sphere& sphere, const Box3& box)
{
    // The same contact with the roles swapped, so the normal points from the
    // sphere toward the box instead of from the box toward the sphere.
    std::optional<Contact3> hit = contact(box, sphere);
    if (hit)
    {
        hit->normal = -hit->normal;
    }
    return hit;
}

namespace
{
// Index of the box axis most nearly parallel (or antiparallel) to `d`. Ties go
// to the lowest index, a fixed choice so a run repeats (docs/04).
int most_aligned_axis(const Obb& o, const math::Vec3& d)
{
    int best = 0;
    math::Real best_alignment = std::abs(math::dot(o.u[0], d));
    for (int k = 1; k < 3; ++k)
    {
        const math::Real alignment = std::abs(math::dot(o.u[k], d));
        if (alignment > best_alignment)
        {
            best_alignment = alignment;
            best = k;
        }
    }
    return best;
}

// Sutherland-Hodgman: the part of polygon `poly` (vertices in cyclic order) with
// dot(plane_normal, x) <= offset. A vertex exactly on the plane counts as inside
// and no intersection is added at it, so a boundary vertex is never doubled
// (a doubled vertex would bias the centroid a rigid body reduces this to).
std::vector<math::Vec3> clip_polygon(const std::vector<math::Vec3>& poly,
                                     const math::Vec3& plane_normal, math::Real offset)
{
    std::vector<math::Vec3> out;
    const std::size_t count = poly.size();
    for (std::size_t i = 0; i < count; ++i)
    {
        const math::Vec3& current = poly[i];
        const math::Vec3& next = poly[(i + 1) % count];
        const math::Real dc = math::dot(plane_normal, current) - offset;
        const math::Real dn = math::dot(plane_normal, next) - offset;
        if (dc <= math::Real{0})
        {
            out.push_back(current);
        }
        if ((dc < math::Real{0} && dn > math::Real{0}) ||
            (dc > math::Real{0} && dn < math::Real{0}))
        {
            out.push_back(current + (next - current) * (dc / (dc - dn)));
        }
    }
    return out;
}
} // namespace

namespace
{
// The face-clipped contact manifold for a FACE axis `m` (FaceA or FaceB),
// appended to `out`. The reference box owns that face; the face of the other
// box that points most against it is clipped to the reference face's four side
// planes and kept where it lies behind the face, or within `keep` in front of
// it. Every kept point lies on the incident box's surface and inside the
// reference box's side slabs, so it is a genuine point of the touch whatever
// axis won. Returns whether any point was kept.
bool box_face_manifold(const Box3& a, const Box3& b, const MinAxis& m, math::Real keep,
                       bool is_signed, std::vector<Contact3>& out)
{
    const math::Vec3 t = b.center - a.center;
    math::Vec3 n = m.axis; // oriented from a toward b, exactly as contact() does
    if (math::dot(n, t) < math::Real{0})
    {
        n = -n;
    }

    // The reference box owns the separating face; the other box is incident.
    // `face_normal` points out of the reference face toward the incident box.
    const bool a_is_reference = m.kind == FaceA;
    const Obb ref = make_obb(a_is_reference ? a : b);
    const Obb inc = make_obb(a_is_reference ? b : a);
    const math::Vec3 face_normal = a_is_reference ? n : -n;
    const int k = a_is_reference ? m.i : m.j;
    const math::Real face_offset = math::dot(face_normal, ref.c) + ref.e[k];

    // The incident face: the face of the other box whose outward normal points
    // most against the reference face, as a quad in cyclic order.
    const int j = most_aligned_axis(inc, face_normal);
    const math::Real s =
        math::dot(inc.u[j], face_normal) > math::Real{0} ? math::Real{-1} : math::Real{1};
    const math::Vec3 centre = inc.c + inc.u[j] * (s * inc.e[j]);
    const math::Vec3 half1 = inc.u[(j + 1) % 3] * inc.e[(j + 1) % 3];
    const math::Vec3 half2 = inc.u[(j + 2) % 3] * inc.e[(j + 2) % 3];
    std::vector<math::Vec3> poly = {centre + half1 + half2, centre - half1 + half2,
                                    centre - half1 - half2, centre + half1 - half2};

    // Clip it to the reference face's four side planes.
    for (int step = 1; step <= 2; ++step)
    {
        const int side = (k + step) % 3;
        const math::Vec3& u = ref.u[side];
        const math::Real side_centre = math::dot(u, ref.c);
        poly = clip_polygon(poly, u, side_centre + ref.e[side]);
        poly = clip_polygon(poly, -u, ref.e[side] - side_centre);
    }

    // Drop vertices that add nothing to the polygon's shape. When an incident
    // edge lies within rounding of a side plane, clipping can emit an extra
    // vertex partway along that edge, or on top of a corner; either one pulls
    // the manifold's centroid toward itself, so two aligned faces gave five
    // points instead of four and a head-on hit spun up (issue #23).
    const math::Real size =
        std::fmax(std::fmax(std::fmax(ref.e[0], ref.e[1]), ref.e[2]),
                  std::fmax(std::fmax(inc.e[0], inc.e[1]), inc.e[2]));
    const math::Real tolerance = kTouchTolerance * size;
    drop_redundant_vertices(poly, tolerance);

    // Keep what lies inside the reference box (behind its face), or within
    // `keep` in front of it: a rounding-level tolerance for the plain query
    // (kTouchTolerance, issue #23), the speculative margin for M40's.
    bool any = false;
    for (const math::Vec3& v : poly)
    {
        const math::Real separation = math::dot(face_normal, v) - face_offset;
        if (separation > keep)
        {
            continue; // in front of the reference face: not touching
        }
        Contact3 hit;
        hit.normal = n;
        hit.penetration = is_signed ? -separation : std::fmax(math::Real{0}, -separation);
        hit.point = v + face_normal * (-separation / math::Real{2});
        out.push_back(hit);
        any = true;
    }
    return any;
}
} // namespace

std::vector<Contact3> contacts(const Box3& a, const Box3& b)
{
    std::vector<Contact3> result;
    if (!a.is_valid() || !b.is_valid())
    {
        return result;
    }
    MinAxis m;
    if (!box_box_min_axis(a, b, m))
    {
        return result;
    }
    if (m.kind == Edge)
    {
        // Two crossing edges touch at a single point, which contact() already
        // places at their closest approach.
        result.push_back(box_point_contact(a, b, m, false));
        return result;
    }
    if (!box_face_manifold(a, b, m, kTouchTolerance * pair_size(a, b), false, result))
    {
        // A bare touch can round every clipped point a hair outside while the
        // SAT still reports overlap; keep the single-point contact rather than
        // reporting nothing, so the manifold agrees with overlaps().
        result.push_back(box_point_contact(a, b, m, false));
    }
    return result;
}

std::vector<Contact3> contacts(const Box3& a, const Box3& b, math::Real margin)
{
    std::vector<Contact3> result;
    if (!a.is_valid() || !b.is_valid() || !valid_margin(margin))
    {
        return result;
    }
    MinAxis face{};
    MinAxis edge{};
    bool have_edge = false;
    if (!box_box_axes(a, b, margin, face, edge, have_edge))
    {
        return result;
    }
    const math::Real size = pair_size(a, b);
    const math::Real keep = std::fmax(kTouchTolerance * size, margin);

    // The plain rule: an edge wins when it beats the best face by more than
    // rounding (issue #22).
    const bool edge_wins =
        have_edge && edge.overlap < face.overlap - kEdgeTieTolerance * size;
    // The resting-contact rule (M40, kFacePreference): an edge that beats a
    // PENETRATING face by less than that fraction of the face's overlap does not
    // win, provided the face manifold actually keeps a point. A stack of boxes
    // twisted about their shared normal sits within rounding of such a tie, and
    // letting the edge win collapses the face to one point the solver cannot
    // stand a box on. The face manifold's points lie on the incident box and
    // inside the reference box's slabs (see box_face_manifold), so preferring it
    // never puts a point outside either box; an empty face manifold falls back
    // to the edge.
    const bool prefer_face = edge_wins && face.overlap > math::Real{0} &&
                             edge.overlap >= (math::Real{1} - kFacePreference) * face.overlap -
                                                 kEdgeTieTolerance * size;
    if (edge_wins && !prefer_face)
    {
        result.push_back(box_point_contact(a, b, edge, true));
        return result;
    }
    if (box_face_manifold(a, b, face, keep, true, result))
    {
        return result;
    }
    // Nothing survived clipping: the edge contact if the face was only
    // preferred, else the face's single point, so the manifold is never empty
    // while the boxes are within the margin.
    result.push_back(box_point_contact(a, b, prefer_face ? edge : face, true));
    return result;
}
} // namespace malloy::collide
