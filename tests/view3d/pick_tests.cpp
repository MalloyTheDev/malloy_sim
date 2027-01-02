#include <malloy/view3d/mesh.hpp>
#include <malloy/view3d/pick.hpp>
#include <malloy/view3d/view3d.hpp>

#include <malloy/scenario/run.hpp>
#include <malloy/scenario/scenario.hpp>

#include <test_check.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <filesystem>
#include <iostream>
#include <limits>
#include <optional>
#include <string>
#include <utility>
#include <vector>

// Picking and the selection outline (issue #81). The expected answers come from
// project(), which has its own tests, and from triangles and polygons tested in
// SCREEN space, never from a ray: picking casts a ray, so a wrong ray cannot
// agree with itself here.

int test_picking();

namespace
{
using namespace malloy;
using namespace malloy::view3d;
using malloy::math::Quat;
using malloy::math::Real;
using malloy::math::Vec2;
using malloy::math::Vec3;

constexpr Real nan_value = std::numeric_limits<Real>::quiet_NaN();
constexpr Real inf_value = std::numeric_limits<Real>::infinity();
constexpr Real pi = 3.14159265358979323846;

// An eye on no axis, a target off the origin, and an aspect far from 1, so a
// swapped axis, a dropped aspect or a flipped sign all show.
PickView skew_view()
{
    PickView view;
    view.camera.target = Vec3{1.0, -0.5, 0.75};
    view.camera.position = Vec3{5.0, -7.0, 4.0};
    view.camera.fovy = 0.9;
    view.camera.near_plane = 0.1;
    view.camera.far_plane = 200.0;
    view.aspect = 1.7;
    view.viewport_height_pixels = 640.0;
    return view;
}

// An eye at the origin looking along +y: right is +x, up is +z, and the depth of
// a point is its y. For cases worked out by hand.
PickView plain_view()
{
    PickView view;
    view.camera.target = Vec3{0.0, 1.0, 0.0};
    view.camera.position = Vec3{};
    view.camera.fovy = pi / 2.0; // tan(fovy / 2) = 1
    view.camera.near_plane = 1.0;
    view.camera.far_plane = 1000.0;
    view.aspect = 1.5;
    view.viewport_height_pixels = 400.0; // 200 pixels per NDC y, 300 per NDC x
    return view;
}

Vec3 seen(const PickView& view, const Vec3& p)
{
    return project(view.camera, view.aspect, p);
}

// A position this many pixels right and up of a projected point.
Vec2 beside(const PickView& view, const Vec3& ndc, Real right, Real up)
{
    const Real half = view.viewport_height_pixels / 2.0;
    return Vec2{ndc.x + right / (half * view.aspect), ndc.y + up / half};
}

std::optional<Pick> pick_at(const Frame& frame, const PickView& view, const Vec2& at)
{
    return pick(frame, view, at.x, at.y);
}

std::optional<Pick> pick_at(const Frame& frame, const PickView& view, const Vec3& ndc)
{
    return pick(frame, view, ndc.x, ndc.y);
}

std::optional<Pick> pick_beside(const Frame& frame, const PickView& view, const Vec3& ndc,
                                Real right, Real up)
{
    return pick_at(frame, view, beside(view, ndc, right, up));
}

bool is(const std::optional<Pick>& p, PickKind kind, std::size_t source)
{
    return p && p->kind == kind && p->source == source;
}

Box make_box(const Vec3& center, const Quat& q, const Vec3& half, std::size_t source)
{
    return Box{center, q, half, box_corners(center, q, half), source, Role::Body};
}

Patch make_patch(const Vec3& center, const Vec3& normal, Real half, std::size_t source)
{
    Patch p;
    p.center = center;
    p.normal = math::normalize(normal);
    p.offset = math::dot(p.normal, center);
    tangents(p.normal, p.u, p.v);
    p.half_size = half;
    p.corners = {center - p.u * half - p.v * half, center + p.u * half - p.v * half,
                 center + p.u * half + p.v * half, center - p.u * half + p.v * half};
    p.source = source;
    return p;
}

Vec3 on_sphere(Real polar, Real around)
{
    return Vec3{std::sin(polar) * std::cos(around), std::sin(polar) * std::sin(around),
                std::cos(polar)};
}

Real cross2(const Vec2& a, const Vec2& b)
{
    return a.x * b.y - a.y * b.x;
}

// The depth at which a triangle covers a screen position, or nothing: twice-area
// barycentric weights in NDC, and 1 / depth, which is linear on screen. All three
// corners must be in front of the eye.
std::optional<Real> triangle_depth(const PickView& view, const Triangle& t, const Vec2& at)
{
    const std::array<Vec3, 3> p{seen(view, t.a), seen(view, t.b), seen(view, t.c)};
    const Vec2 a{p[0].x, p[0].y};
    const Vec2 b{p[1].x, p[1].y};
    const Vec2 c{p[2].x, p[2].y};
    const Real area = cross2(b - a, c - a);
    const Real wa = cross2(b - at, c - at) / area;
    const Real wb = cross2(c - at, a - at) / area;
    const Real wc = cross2(a - at, b - at) / area;
    if (!(wa >= 0.0 && wb >= 0.0 && wc >= 0.0))
    {
        return std::nullopt;
    }
    return 1.0 / (wa / p[0].z + wb / p[1].z + wc / p[2].z);
}

// The nearest depth of a whole mesh at a screen position.
template <typename Triangles>
std::optional<Real> mesh_depth(const PickView& view, const Triangles& mesh, const Vec2& at)
{
    std::optional<Real> best;
    for (const Triangle& t : mesh)
    {
        const std::optional<Real> depth = triangle_depth(view, t, at);
        if (depth && (!best || *depth < *best))
        {
            best = depth;
        }
    }
    return best;
}

// --- 1. Spheres ------------------------------------------------------------------

int test_spheres()
{
    const PickView view = skew_view();
    const Vec3 eye = view.camera.position;
    // Well off the view axis, where the outline is a clear ellipse.
    const Vec3 center{3.5, 1.5, 2.5};
    const Real radius = 1.3;
    Frame frame;
    frame.spheres.push_back(Sphere{center, radius, 7, Role::Body});

    // Points on the near side of the surface: each must be hit at its own depth.
    int near_side = 0;
    for (int i = 0; i < 20; ++i)
    {
        for (int k = 0; k < 20; ++k)
        {
            const Real polar = pi * (i + 0.5) / 20.0;
            const Real around = 2.0 * pi * (k + 0.3) / 20.0;
            const Vec3 n = on_sphere(polar, around);
            const Vec3 p = center + n * radius;
            if (math::dot(n, math::normalize(eye - p)) < 0.05)
            {
                continue;
            }
            ++near_side;
            const Vec3 ndc = seen(view, p);
            const auto got = pick_at(frame, view, ndc);
            MALLOY_CHECK_TRUE(is(got, PickKind::Body, 7));
            MALLOY_CHECK_NEAR(got->depth, ndc.z, 1e-9);
        }
    }
    MALLOY_CHECK_TRUE(near_side > 100);

    // By the depth of the hit, not of the centre, and not by list order: the large
    // ball's centre lies behind the small one's, its front before it.
    const PickView plain = plain_view();
    Frame two;
    two.spheres.push_back(Sphere{Vec3{0.0, 10.0, 0.0}, 0.5, 0, Role::Body});
    two.spheres.push_back(Sphere{Vec3{0.0, 12.0, 0.0}, 5.0, 1, Role::Body});
    auto got = pick(two, plain, 0.0, 0.0);
    MALLOY_CHECK_TRUE(is(got, PickKind::Body, 1));
    MALLOY_CHECK_NEAR(got->depth, 7.0, 1e-12);
    two.spheres[1].radius = 1.0; // front at 11, behind the small ball's 9.5
    got = pick(two, plain, 0.0, 0.0);
    MALLOY_CHECK_TRUE(is(got, PickKind::Body, 0));
    MALLOY_CHECK_NEAR(got->depth, 9.5, 1e-12);

    // A ball a millionth of its distance across still has an exact edge, here
    // under a field of view narrow enough to show it large.
    PickView far = plain;
    far.camera.fovy = 1e-5;
    Frame tiny;
    tiny.spheres.push_back(Sphere{Vec3{0.0, 1e6, 0.0}, 1.0, 3, Role::Body});
    const Vec3 inside = seen(far, Vec3{0.999, 1e6, 0.0});
    const Vec3 outside = seen(far, Vec3{1.001, 1e6, 0.0});
    MALLOY_CHECK_TRUE(is(pick_at(tiny, far, inside), PickKind::Body, 3));
    MALLOY_CHECK_FALSE(pick_at(tiny, far, outside).has_value());
    return 0;
}

// --- 2. Boxes against their own triangles ----------------------------------------

int check_box_grid(const PickView& view, const Box& box, int& hits)
{
    Frame frame;
    frame.boxes.push_back(box);
    const auto mesh = box_triangles(box);
    PickView exact = view;
    exact.min_point_target_pixels = 0.0; // the box alone, without its least target
    // The grid covers the box with a margin, at spacings that share no factor.
    Vec2 lo{inf_value, inf_value};
    Vec2 hi{-inf_value, -inf_value};
    for (const Vec3& c : box.corners)
    {
        const Vec3 p = seen(view, c);
        lo = Vec2{std::min(lo.x, p.x), std::min(lo.y, p.y)};
        hi = Vec2{std::max(hi.x, p.x), std::max(hi.y, p.y)};
    }
    const Vec2 size = hi - lo;
    hits = 0;
    for (int i = 0; i <= 60; ++i)
    {
        for (int k = 0; k <= 52; ++k)
        {
            const Vec2 at{lo.x + size.x * (-0.1 + 1.2 * i / 60.0),
                          lo.y + size.y * (-0.1 + 1.2 * k / 52.0)};
            const std::optional<Real> expected = mesh_depth(view, mesh, at);
            const auto got = pick_at(frame, exact, at);
            MALLOY_CHECK_EQ(got.has_value(), expected.has_value());
            if (got)
            {
                MALLOY_CHECK_TRUE(is(got, PickKind::Body, box.source));
                MALLOY_CHECK_NEAR(got->depth, *expected, 1e-9);
                ++hits;
            }
        }
    }
    return 0;
}

int test_boxes()
{
    const Quat turned = math::from_axis_angle(Vec3{1.0, -2.0, 0.5}, 0.7);
    const Quat other = math::from_axis_angle(Vec3{-0.3, 0.4, 1.0}, 2.1);
    const std::vector<Box> boxes{
        make_box(Vec3{1.5, -1.0, 1.0}, turned, Vec3{0.3, 1.1, 0.6}, 4),
        make_box(Vec3{2.5, 0.5, -0.5}, other, Vec3{1.4, 0.2, 0.7}, 5),
        // A plate a hundredth as thick as it is wide, and an untilted box, whose
        // faces a ray can run almost along.
        make_box(Vec3{0.0, -2.0, 1.5}, turned, Vec3{1.0, 0.8, 0.01}, 6),
        make_box(Vec3{1.0, -0.5, 0.0}, Quat{}, Vec3{0.5, 1.0, 1.5}, 7),
    };
    std::vector<PickView> views{skew_view(), skew_view(), skew_view()};
    views[1].camera.position = Vec3{-4.0, 6.0, -3.0}; // from below, behind
    views[1].aspect = 0.6;
    views[2].camera.position = Vec3{1.2, 1.0, 9.0}; // from almost straight above
    views[2].aspect = 2.2;
    for (const PickView& view : views)
    {
        for (const Box& box : boxes)
        {
            int hits = 0;
            if (check_box_grid(view, box, hits) != 0)
            {
                return 1;
            }
            MALLOY_CHECK_TRUE(hits > 300 || box.source == 6);
            MALLOY_CHECK_TRUE(hits > 30);
        }
    }

    // Rays exactly parallel to two pairs of faces, which divide by zero.
    const PickView plain = plain_view();
    Frame frame;
    frame.boxes.push_back(make_box(Vec3{0.0, 10.0, 0.0}, Quat{}, Vec3{1.0, 2.0, 3.0}, 2));
    const auto got = pick(frame, plain, 0.0, 0.0);
    MALLOY_CHECK_TRUE(is(got, PickKind::Body, 2));
    MALLOY_CHECK_NEAR(got->depth, 8.0, 1e-12);
    frame.boxes[0] = make_box(Vec3{5.0, 10.0, 0.0}, Quat{}, Vec3{1.0, 2.0, 3.0}, 2);
    MALLOY_CHECK_FALSE(pick(frame, plain, 0.0, 0.0).has_value());
    return 0;
}

// --- 3. Points -------------------------------------------------------------------

int test_points()
{
    PickView view = skew_view();
    const Vec3 at{2.0, 0.5, 2.0};
    Frame frame;
    frame.points.push_back(Point{at, 1.0, 3, Role::Charge});
    const Vec3 ndc = seen(view, at);
    const Real slant = std::sqrt(0.5);
    const Vec2 ways[] = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}, {slant, -slant}, {-slant, slant}};

    // Drawn 10 pixels wide, but a target of 12: 6 each way, the same number of
    // PIXELS across as up, which is where a forgotten aspect shows.
    for (const Vec2& way : ways)
    {
        const auto in = pick_beside(frame, view, ndc, 5.9 * way.x, 5.9 * way.y);
        MALLOY_CHECK_TRUE(is(in, PickKind::Body, 3));
        MALLOY_CHECK_NEAR(in->depth, ndc.z, 1e-12);
        MALLOY_CHECK_FALSE(
            pick_beside(frame, view, ndc, 6.1 * way.x, 6.1 * way.y).has_value());
    }
    // Drawn larger than the least target, the drawn size rules.
    view.point_pixels = 30.0;
    for (const Vec2& way : ways)
    {
        MALLOY_CHECK_TRUE(is(pick_beside(frame, view, ndc, 14.9 * way.x, 14.9 * way.y),
                             PickKind::Body, 3));
        MALLOY_CHECK_FALSE(
            pick_beside(frame, view, ndc, 15.1 * way.x, 15.1 * way.y).has_value());
    }

    // Two overlapping discs: the nearer one, whichever comes first in the list and
    // even where the other's centre is closer to the pointer.
    const PickView plain = plain_view();
    Frame two;
    two.points.push_back(Point{Vec3{0.0, 20.0, 0.0}, 1.0, 0, Role::Mass});
    two.points.push_back(Point{Vec3{0.1, 10.0, 0.0}, 1.0, 1, Role::Mass}); // 3 px right
    MALLOY_CHECK_TRUE(is(pick(two, plain, 0.0, 0.0), PickKind::Body, 1));
    std::swap(two.points[0], two.points[1]);
    MALLOY_CHECK_TRUE(is(pick(two, plain, 0.0, 0.0), PickKind::Body, 1));
    return 0;
}

// A point shown as a ball is picked and outlined as that ball, and never as less
// than the mark.
int test_sized_points()
{
    const PickView view = plain_view();
    Frame frame;
    frame.points.push_back(Point{Vec3{0.3, 10.0, 0.2}, 1.0, 4, Role::Mass, 0.5});
    Frame ball;
    ball.spheres.push_back(Sphere{Vec3{0.3, 10.0, 0.2}, 0.5, 4, Role::Body, {}});
    int hits = 0;
    for (int i = -30; i <= 30; ++i)
    {
        for (int j = -30; j <= 30; ++j)
        {
            const Real x = Real{0.01} * i;
            const Real y = Real{0.01} * j;
            const auto as_point = pick(frame, view, x, y);
            const auto as_ball = pick(ball, view, x, y);
            MALLOY_CHECK_EQ(as_point.has_value(), as_ball.has_value());
            if (as_point)
            {
                ++hits;
                MALLOY_CHECK_TRUE(is(as_point, PickKind::Body, 4));
                MALLOY_CHECK_TRUE(as_point->depth <= seen(view, frame.points[0].position).z);
            }
        }
    }
    MALLOY_CHECK_TRUE(hits > 20);
    const auto around_point = outline(frame, view, PickKind::Body, 4);
    const auto around_ball = outline(ball, view, PickKind::Body, 4);
    MALLOY_CHECK_TRUE(around_point && around_ball);
    MALLOY_CHECK_EQ(around_point->points.size(), around_ball->points.size());
    for (std::size_t i = 0; i < around_ball->points.size(); ++i)
    {
        MALLOY_CHECK_EQ(around_point->points[i].x, around_ball->points[i].x);
        MALLOY_CHECK_EQ(around_point->points[i].y, around_ball->points[i].y);
    }
    // Smaller than the mark, the mark is what there is.
    frame.points[0].shown_radius = 1e-4;
    Frame mark = frame;
    mark.points[0].shown_radius = 0.0;
    const auto small = outline(frame, view, PickKind::Body, 4);
    const auto bare = outline(mark, view, PickKind::Body, 4);
    MALLOY_CHECK_TRUE(small && bare && small->points.front().x == bare->points.front().x);
    // In front of a ball that hides it, a spring behind is not picked.
    frame.points[0].shown_radius = 0.5;
    frame.segments.push_back(
        Segment{Vec3{-1.0, 12.0, 0.2}, Vec3{1.5, 12.0, 0.2}, 0.0, 0, Role::Spring});
    const Vec3 middle = seen(view, frame.points[0].position);
    MALLOY_CHECK_TRUE(is(pick(frame, view, middle.x + 0.03, middle.y), PickKind::Body, 4));
    return 0;
}

// --- 4. Springs ------------------------------------------------------------------

int test_springs()
{
    const PickView view = skew_view();
    const Vec3 a{-1.0, -3.0, 0.5};
    const Vec3 b{3.0, 2.0, 2.0};
    Frame frame;
    frame.segments.push_back(Segment{a, b, 0.0, 9, Role::Spring});
    const Vec3 pa = seen(view, a);
    const Vec3 pb = seen(view, b);
    const Vec2 half{view.aspect * 320.0, 320.0};
    Vec2 across = Vec2{-(pb.y - pa.y) * half.y, (pb.x - pa.x) * half.x};
    across = across / math::length(across); // a unit vector in pixels
    for (const Real k : {0.15, 0.4, 0.8})
    {
        const Vec3 on = seen(view, a + (b - a) * k);
        for (const Real side : {-1.0, 1.0})
        {
            const Vec2 step = across * side;
            const auto in = pick_beside(frame, view, on, 3.9 * step.x, 3.9 * step.y);
            MALLOY_CHECK_TRUE(is(in, PickKind::Spring, 9));
            // The depth of the point of the line beside the pointer. The ends are
            // at depths 7.4 and 8.8, so reading it off evenly along the screen
            // would be out by 0.01 and more.
            MALLOY_CHECK_NEAR(in->depth, on.z, 1e-9);
            MALLOY_CHECK_FALSE(
                pick_beside(frame, view, on, 4.1 * step.x, 4.1 * step.y).has_value());
        }
    }
    // The ends are round, and the line does not go on past them.
    const Vec2 past{across.y, -across.x}; // from a toward b
    MALLOY_CHECK_TRUE(pick_beside(frame, view, pb, 3.9 * past.x, 3.9 * past.y));
    MALLOY_CHECK_FALSE(pick_beside(frame, view, pb, 4.1 * past.x, 4.1 * past.y));
    MALLOY_CHECK_TRUE(pick_beside(frame, view, pa, -3.9 * past.x, -3.9 * past.y));
    MALLOY_CHECK_FALSE(pick_beside(frame, view, pa, -4.1 * past.x, -4.1 * past.y));

    // From in front of the eye to behind it, each way round. Only the part beyond
    // the near plane counts; projected whole, the end behind would come out
    // mirrored, on the other side.
    const PickView plain = plain_view();
    const Vec3 front{2.0, 9.0, 1.0};
    const Vec3 back{1.0, -3.0, -2.0};
    for (const bool flipped : {false, true})
    {
        Frame through;
        through.segments.push_back(
            Segment{flipped ? back : front, flipped ? front : back, 0.0, 1, Role::Spring});
        for (const Real k : {0.1, 0.4, 0.6, 0.66})
        {
            const Vec3 on = seen(plain, front + (back - front) * k);
            const auto got = pick_at(through, plain, on);
            MALLOY_CHECK_TRUE(is(got, PickKind::Spring, 1));
            MALLOY_CHECK_NEAR(got->depth, on.z, 1e-9);
        }
        // Depth 0.6, in front of the eye but short of the near plane at 1.
        const Vec3 short_of_it = front + (back - front) * 0.7;
        MALLOY_CHECK_FALSE(pick_at(through, plain, seen(plain, short_of_it)));
        MALLOY_CHECK_FALSE(pick_at(through, plain, seen(plain, back)));
    }

    // End on, a spring is a dot, picked at its nearer end. No node is drawn here,
    // and a node's disc is given no size, since inside one the node's depth rules.
    PickView bare = plain;
    bare.point_pixels = 0.0;
    bare.min_point_target_pixels = 0.0;
    for (const bool flipped : {false, true})
    {
        Frame end_on;
        const Vec3 near_end{0.0, 4.0, 0.0};
        const Vec3 far_end{0.0, 6.0, 0.0};
        end_on.segments.push_back(Segment{flipped ? far_end : near_end,
                                          flipped ? near_end : far_end, 0.0, 2,
                                          Role::Spring});
        const auto got = pick(end_on, bare, 0.0, 0.01);
        MALLOY_CHECK_TRUE(is(got, PickKind::Spring, 2));
        MALLOY_CHECK_NEAR(got->depth, 4.0, 1e-12);
        // Coming through the near plane, it is picked there.
        end_on.segments[0].a = flipped ? far_end : Vec3{0.0, -1.3, 0.0};
        end_on.segments[0].b = flipped ? Vec3{0.0, -1.3, 0.0} : far_end;
        const auto cut = pick(end_on, bare, 0.0, 0.01);
        MALLOY_CHECK_TRUE(is(cut, PickKind::Spring, 2));
        MALLOY_CHECK_NEAR(cut->depth, 1.0, 1e-12);
    }
    return 0;
}

// --- 5. A node beats the springs that end at it ----------------------------------

int test_nodes()
{
    const PickView view = plain_view();
    // A spring from node 0 TOWARD the eye, so close to the node it is nearer.
    const Vec3 node{0.0, 10.0, 0.0};
    const Vec3 nearer{2.0, 5.0, 1.0};
    for (const bool flipped : {false, true})
    {
        Frame frame;
        frame.segments.push_back(
            Segment{flipped ? nearer : node, flipped ? node : nearer, 0.0, 0, Role::Spring});
        frame.points.push_back(Point{node, 1.0, 5, Role::Node});
        frame.points.push_back(Point{nearer, 1.0, 6, Role::Node});
        const Vec3 on = seen(view, node);
        // On the line: direction in pixels is (120, 40) per unit of k.
        const Real slope = 1.0 / 3.0;
        const Real x = 5.5 / std::sqrt(1.0 + slope * slope);
        const Vec2 in = beside(view, on, x, x * slope);
        MALLOY_CHECK_TRUE(is(pick_at(frame, view, in), PickKind::Body, 5));
        const Vec2 out = beside(view, on, 1.2 * x, 1.2 * x * slope);
        MALLOY_CHECK_TRUE(is(pick_at(frame, view, out), PickKind::Spring, 0));
        MALLOY_CHECK_TRUE(is(pick_at(frame, view, seen(view, nearer)), PickKind::Body, 6));

        // A spring that passes in front of a node without ending there keeps its
        // own depth, and wins.
        frame.segments.push_back(
            Segment{Vec3{-2.0, 6.0, 0.0}, Vec3{3.0, 7.0, 0.0}, 0.0, 1, Role::Spring});
        MALLOY_CHECK_TRUE(is(pick_at(frame, view, on), PickKind::Spring, 1));
        // And one that passes behind it loses.
        frame.segments[1].a.y = 16.0;
        frame.segments[1].b.y = 17.0;
        MALLOY_CHECK_TRUE(is(pick_at(frame, view, on), PickKind::Body, 5));
    }
    // With the node left out of the frame (its position was not finite, say) the
    // spring is still there to click.
    Frame bare;
    bare.segments.push_back(Segment{node, nearer, 0.0, 0, Role::Spring});
    MALLOY_CHECK_TRUE(is(pick(bare, view, 0.0, 0.0), PickKind::Spring, 0));
    return 0;
}

// --- 6. Axis lines stand for their body ------------------------------------------

int test_axes_and_context()
{
    const PickView view = plain_view();
    for (const Role role : {Role::AxisX, Role::AxisY, Role::AxisZ})
    {
        Frame frame;
        frame.segments.push_back(
            Segment{Vec3{0.0, 10.0, 0.0}, Vec3{4.0, 10.0, 0.0}, 0.0, 8, role});
        const Vec3 on = seen(view, Vec3{3.0, 10.0, 0.0});
        MALLOY_CHECK_TRUE(is(pick_beside(frame, view, on, 0, 3.9), PickKind::Body, 8));
        MALLOY_CHECK_FALSE(pick_beside(frame, view, on, 0, 4.1).has_value());
        // A solid body in front of the line beats it; one behind loses to it.
        frame.spheres.push_back(Sphere{Vec3{3.0, 7.0, 0.0}, 1.0, 1, Role::Body});
        MALLOY_CHECK_TRUE(is(pick_at(frame, view, on), PickKind::Body, 1));
        frame.spheres[0].center = Vec3{3.5, 14.0, 0.0};
        MALLOY_CHECK_TRUE(is(pick_at(frame, view, on), PickKind::Body, 8));
    }

    // An axis coming toward the eye keeps its own depth right up to its body's
    // centre; only a spring yields to the node it ends at. Here the line is at
    // depth 9.4, its end at 10, and the front of another body at 9.7.
    Frame toward;
    toward.segments.push_back(
        Segment{Vec3{0.0, 10.0, 0.0}, Vec3{2.0, 5.0, 1.0}, 0.0, 8, Role::AxisY});
    toward.spheres.push_back(Sphere{Vec3{0.0, 11.7, 0.0}, 2.0, 1, Role::Body});
    const Vec3 base = seen(view, Vec3{0.0, 10.0, 0.0});
    MALLOY_CHECK_TRUE(is(pick_beside(toward, view, base, 5.2, 1.7), PickKind::Body, 8));

    // Walls, grid lines and field arrows are scenery.
    Frame scenery;
    const Vec3 a{-4.0, 10.0, 0.0};
    const Vec3 b{4.0, 10.0, 0.0};
    for (const Role role : {Role::Wall, Role::Ground, Role::Electric, Role::Magnetic})
    {
        scenery.segments.push_back(Segment{a, b, 0.0, 0, role});
    }
    scenery.arrows.push_back(Arrow{a, b, Role::Electric});
    MALLOY_CHECK_FALSE(pick(scenery, view, 0.0, 0.0).has_value());
    return 0;
}

// --- 7. Ground planes come last --------------------------------------------------

int test_planes()
{
    const PickView view = skew_view();
    const Patch patch = make_patch(Vec3{0.5, 0.5, 0.2}, Vec3{0.2, -0.1, 1.0}, 2.0, 2);
    Frame frame;
    frame.patches.push_back(patch);
    PickView below = view;
    below.camera.position = Vec3{4.0, -5.0, -4.0};
    for (const PickView& from : {view, below}) // either side
    {
        for (const Real u : {-0.99, -0.3, 0.5, 0.99})
        {
            for (const Real v : {-0.99, 0.2, 0.99})
            {
                const Vec3 p = patch.center + patch.u * (2.0 * u) + patch.v * (2.0 * v);
                const Vec3 ndc = seen(from, p);
                const auto got = pick_at(frame, from, ndc);
                MALLOY_CHECK_TRUE(is(got, PickKind::Plane, 2));
                MALLOY_CHECK_NEAR(got->depth, ndc.z, 1e-9);
            }
        }
        // Just past each side of the square.
        for (const Vec2& s :
             {Vec2{1.01, 0.3}, Vec2{-1.01, 0.3}, Vec2{0.3, 1.01}, Vec2{0.3, -1.01}})
        {
            const Vec3 p = patch.center + patch.u * (2.0 * s.x) + patch.v * (2.0 * s.y);
            MALLOY_CHECK_FALSE(pick_at(frame, from, seen(from, p)).has_value());
        }
    }

    // A plane in front of everything still loses to a body, to a spring, and to
    // the least target of a speck.
    const PickView plain = plain_view();
    Frame behind;
    behind.patches.push_back(make_patch(Vec3{0.0, 3.0, 0.0}, Vec3{0.0, -1.0, 0.0}, 2.0, 0));
    behind.patches.push_back(make_patch(Vec3{0.0, 2.0, 0.0}, Vec3{0.3, -1.0, 0.0}, 2.0, 1));
    const auto nearest = pick(behind, plain, 0.0, 0.0);
    MALLOY_CHECK_TRUE(is(nearest, PickKind::Plane, 1));
    MALLOY_CHECK_NEAR(nearest->depth, 2.0, 1e-12);
    Frame with = behind;
    with.spheres.push_back(Sphere{Vec3{0.0, 30.0, 0.0}, 2.0, 4, Role::Body});
    MALLOY_CHECK_TRUE(is(pick(with, plain, 0.0, 0.0), PickKind::Body, 4));
    with = behind;
    with.segments.push_back(
        Segment{Vec3{-5.0, 30.0, 0.0}, Vec3{5.0, 30.0, 0.0}, 0.0, 3, Role::Spring});
    MALLOY_CHECK_TRUE(is(pick(with, plain, 0.0, 0.0), PickKind::Spring, 3));
    with = behind;
    with.spheres.push_back(Sphere{Vec3{0.0, 30.0, 0.0}, 0.0, 6, Role::Body});
    MALLOY_CHECK_TRUE(is(pick(with, plain, 0.01, 0.0), PickKind::Body, 6));

    // Behind the eye, and edge on.
    Frame none;
    none.patches.push_back(make_patch(Vec3{0.0, -3.0, 0.0}, Vec3{0.0, 1.0, 0.0}, 50.0, 0));
    none.patches.push_back(make_patch(Vec3{0.0, 5.0, 0.0}, Vec3{0.0, 0.0, 1.0}, 2.0, 1));
    none.patches.push_back(make_patch(Vec3{0.0, 5.0, -1.0}, Vec3{0.0, 0.0, 1.0}, 2.0, 2));
    MALLOY_CHECK_FALSE(pick(none, plain, 0.0, 0.0).has_value());
    return 0;
}

// --- 8. The near plane, and an eye inside a body ---------------------------------

int test_near_plane()
{
    const PickView view = plain_view(); // near plane at 1
    Frame frame;
    frame.spheres.push_back(Sphere{Vec3{0.0, -5.0, 0.0}, 1.0, 0, Role::Body}); // behind
    frame.boxes.push_back(make_box(Vec3{0.0, -5.0, 0.0}, Quat{}, Vec3{1, 1, 1}, 1));
    frame.points.push_back(Point{Vec3{0.0, -5.0, 0.0}, 1.0, 2, Role::Mass});
    frame.points.push_back(Point{Vec3{0.0, 0.9, 0.0}, 1.0, 3, Role::Mass}); // too near
    frame.spheres.push_back(Sphere{Vec3{0.0, 0.5, 0.0}, 0.2, 4, Role::Body});
    frame.segments.push_back(
        Segment{Vec3{0.0, -5.0, 0.0}, Vec3{0.1, 0.9, 0.0}, 0.0, 5, Role::Spring});
    MALLOY_CHECK_FALSE(pick(frame, view, 0.0, 0.0).has_value());
    frame.points.push_back(Point{Vec3{0.0, 1.1, 0.0}, 1.0, 6, Role::Mass});
    MALLOY_CHECK_TRUE(is(pick(frame, view, 0.0, 0.0), PickKind::Body, 6));

    // From inside a sphere or a box nothing of it is drawn, so what shows through
    // it is what a click finds.
    Frame inside;
    inside.spheres.push_back(Sphere{Vec3{1.0, 2.0, 0.5}, 8.0, 0, Role::Body});
    inside.boxes.push_back(make_box(Vec3{-1.0, 2.0, 0.5}, Quat{}, Vec3{5, 6, 7}, 1));
    MALLOY_CHECK_FALSE(pick(inside, view, 0.0, 0.0).has_value());
    // Even aimed at their centres, where a speck would be found.
    MALLOY_CHECK_FALSE(pick_at(inside, view, seen(view, Vec3{1.0, 2.0, 0.5})).has_value());
    MALLOY_CHECK_FALSE(pick_at(inside, view, seen(view, Vec3{-1.0, 2.0, 0.5})).has_value());
    inside.spheres.push_back(Sphere{Vec3{0.0, 30.0, 0.0}, 2.0, 2, Role::Body});
    MALLOY_CHECK_TRUE(is(pick(inside, view, 0.0, 0.0), PickKind::Body, 2));

    // An eye outside, but the front cut away: entered at 0.7, left at 5.7.
    Frame cut;
    cut.spheres.push_back(Sphere{Vec3{0.0, 3.2, 0.0}, 2.5, 0, Role::Body});
    cut.boxes.push_back(make_box(Vec3{0.0, 3.2, 0.0}, Quat{}, Vec3{2.5, 2.5, 2.5}, 1));
    MALLOY_CHECK_FALSE(pick(cut, view, 0.0, 0.0).has_value());
    // Near its rim the same sphere is entered beyond the plane, and is there.
    const Vec3 rim{std::sqrt(2.5 * 2.5 - 2.1 * 2.1), 1.1, 0.0};
    const auto got = pick_at(cut, view, seen(view, rim));
    MALLOY_CHECK_TRUE(is(got, PickKind::Body, 0));
    MALLOY_CHECK_NEAR(got->depth, rim.y, 1e-9);
    return 0;
}

// --- 9. The least target of a small body -----------------------------------------

int test_least_target()
{
    const PickView view = skew_view();
    const Vec3 at{2.0, 0.5, 2.0};
    const Vec3 ndc = seen(view, at);
    const Real pixel =
        world_size_of_pixels(view.camera, view.viewport_height_pixels, ndc.z, 1.0);
    const Quat turned = math::from_axis_angle(Vec3{1.0, -2.0, 0.5}, 0.7);
    std::vector<Frame> specks(3);
    specks[0].spheres.push_back(Sphere{at, 0.0, 3, Role::Body}); // a point particle
    specks[1].spheres.push_back(Sphere{at, 2.0 * pixel, 3, Role::Body});
    specks[2].boxes.push_back(make_box(at, turned, Vec3{pixel, 2.0 * pixel, 1.5 * pixel}, 3));
    for (Frame& frame : specks)
    {
        for (const Vec2& way : {Vec2{1, 0}, Vec2{0, -1}, Vec2{-0.6, 0.8}})
        {
            MALLOY_CHECK_TRUE(is(pick_beside(frame, view, ndc, 5.9 * way.x, 5.9 * way.y),
                                 PickKind::Body, 3));
            MALLOY_CHECK_FALSE(
                pick_beside(frame, view, ndc, 6.1 * way.x, 6.1 * way.y).has_value());
        }
        // A body really under the pointer wins over a speck beside it, even from
        // behind; aimed at the other side of the speck there is only the speck.
        const Vec3 away = math::normalize(at - view.camera.position);
        const Vec3 side = math::normalize(math::cross(away, Vec3{0, 0, 1}));
        frame.spheres.push_back(
            Sphere{at + away * 3.0 + side * (1.0 + 4.5 * pixel), 1.0, 1, Role::Body});
        MALLOY_CHECK_TRUE(is(pick_beside(frame, view, ndc, 5.9, 0), PickKind::Body, 1));
        MALLOY_CHECK_TRUE(is(pick_beside(frame, view, ndc, -5.9, 0), PickKind::Body, 3));
    }
    // Two specks in reach: the nearer.
    const PickView plain = plain_view();
    Frame two;
    two.spheres.push_back(Sphere{Vec3{0.0, 20.0, 0.0}, 0.0, 0, Role::Body});
    two.spheres.push_back(Sphere{Vec3{0.1, 10.0, 0.0}, 0.0, 1, Role::Body});
    MALLOY_CHECK_TRUE(is(pick(two, plain, -0.001, 0.0), PickKind::Body, 1));
    return 0;
}

// --- 10. Ties, and the same answer every time ------------------------------------

int test_ties()
{
    const PickView view = plain_view();
    const Vec3 at{1.0, 10.0, 0.5};
    const Vec3 ndc = seen(view, at);
    // Exactly equal depths: the lower source, in either list order.
    for (const bool flipped : {false, true})
    {
        Frame points;
        points.points.push_back(Point{at, 1.0, flipped ? 9U : 2U, Role::Mass});
        points.points.push_back(Point{at, 1.0, flipped ? 2U : 9U, Role::Mass});
        MALLOY_CHECK_TRUE(is(pick_at(points, view, ndc), PickKind::Body, 2));
        Frame balls;
        balls.spheres.push_back(Sphere{at, 1.0, flipped ? 9U : 2U, Role::Body});
        balls.spheres.push_back(Sphere{at, 1.0, flipped ? 2U : 9U, Role::Body});
        MALLOY_CHECK_TRUE(is(pick_at(balls, view, ndc), PickKind::Body, 2));
        Frame planes;
        planes.patches.push_back(
            make_patch(Vec3{0, 5, 0}, Vec3{0, 1, 0}, 3.0, flipped ? 9U : 2U));
        planes.patches.push_back(
            make_patch(Vec3{0, 5, 0}, Vec3{0, 1, 0}, 3.0, flipped ? 2U : 9U));
        MALLOY_CHECK_TRUE(is(pick(planes, view, 0.1, 0.1), PickKind::Plane, 2));
    }
    // A node and its spring at one depth: the node, though its source is higher.
    Frame both;
    both.segments.push_back(Segment{at, Vec3{4.0, 10.0, 0.5}, 0.0, 0, Role::Spring});
    both.points.push_back(Point{at, 1.0, 7, Role::Node});
    MALLOY_CHECK_TRUE(is(pick_at(both, view, ndc), PickKind::Body, 7));

    // A crowd, in two list orders: the same answers, and one that a plain search
    // of the projected points agrees with.
    const PickView skew = skew_view();
    Frame crowd;
    unsigned state = 12345;
    const auto next = [&state] {
        state = state * 1664525U + 1013904223U;
        return static_cast<Real>(state >> 8U) / 16777216.0;
    };
    for (std::size_t i = 0; i < 3000; ++i)
    {
        crowd.points.push_back(
            Point{Vec3{8.0 * next() - 4.0, 8.0 * next() - 4.0, 8.0 * next() - 4.0}, 1.0, i,
                  Role::Mass});
    }
    Frame reversed = crowd;
    std::reverse(reversed.points.begin(), reversed.points.end());
    int found = 0;
    for (int i = 0; i < 400; ++i)
    {
        const Vec2 at_i{2.0 * next() - 1.0, 2.0 * next() - 1.0};
        std::optional<Pick> expected;
        for (const Point& p : crowd.points)
        {
            const Vec3 c = seen(skew, p.position);
            const Real dx = (c.x - at_i.x) * 320.0 * skew.aspect;
            const Real dy = (c.y - at_i.y) * 320.0;
            if (c.z > 0.1 && dx * dx + dy * dy < 36.0 && (!expected || c.z < expected->depth))
            {
                expected = Pick{PickKind::Body, p.source, c.z};
            }
        }
        const auto one = pick_at(crowd, skew, at_i);
        const auto two = pick_at(reversed, skew, at_i);
        MALLOY_CHECK_EQ(one.has_value(), expected.has_value());
        MALLOY_CHECK_EQ(two.has_value(), expected.has_value());
        if (expected)
        {
            MALLOY_CHECK_TRUE(is(one, PickKind::Body, expected->source));
            MALLOY_CHECK_TRUE(is(two, PickKind::Body, expected->source));
            MALLOY_CHECK_TRUE(one->depth == two->depth);
            ++found;
        }
    }
    MALLOY_CHECK_TRUE(found > 50);
    return 0;
}

// --- 11. Bad input ---------------------------------------------------------------

int test_bad_input()
{
    const PickView good = plain_view();
    Frame frame;
    frame.spheres.push_back(Sphere{Vec3{0.0, 10.0, 0.0}, 2.0, 0, Role::Body});
    frame.boxes.push_back(make_box(Vec3{5.0, 10.0, 0.0}, Quat{}, Vec3{1, 1, 1}, 1));
    frame.points.push_back(Point{Vec3{-5.0, 10.0, 0.0}, 1.0, 2, Role::Mass});
    frame.segments.push_back(
        Segment{Vec3{-5.0, 10.0, 4.0}, Vec3{5.0, 10.0, 4.0}, 0.0, 0, Role::Spring});
    frame.patches.push_back(make_patch(Vec3{0, 20, 0}, Vec3{0, 1, 0}, 30.0, 0));
    MALLOY_CHECK_TRUE(pick(frame, good, 0.0, 0.0).has_value());

    for (const Real bad : {nan_value, inf_value, -inf_value})
    {
        MALLOY_CHECK_FALSE(pick(frame, good, bad, 0.0).has_value());
        MALLOY_CHECK_FALSE(pick(frame, good, 0.0, bad).has_value());
    }
    std::vector<PickView> views;
    const auto with = [&](auto change) {
        PickView v = good;
        change(v);
        views.push_back(v);
    };
    for (const Real bad : {nan_value, inf_value, -inf_value})
    {
        with([bad](PickView& v) { v.camera.position.x = bad; });
        with([bad](PickView& v) { v.camera.target.z = bad; });
        with([bad](PickView& v) { v.camera.up.y = bad; });
        with([bad](PickView& v) { v.camera.near_plane = bad; });
        with([bad](PickView& v) { v.point_pixels = bad; });
        with([bad](PickView& v) { v.min_point_target_pixels = bad; });
        with([bad](PickView& v) { v.spring_target_pixels = bad; });
    }
    for (const Real bad : {nan_value, inf_value, 0.0, -1.0})
    {
        with([bad](PickView& v) { v.camera.fovy = bad; });
        with([bad](PickView& v) { v.aspect = bad; });
        with([bad](PickView& v) { v.viewport_height_pixels = bad; });
    }
    with([](PickView& v) { v.camera.fovy = 3.2; });
    with([](PickView& v) { v.camera.near_plane = 0.0; });
    with([](PickView& v) { v.camera.target = v.camera.position; });
    with([](PickView& v) { v.camera.up = Vec3{0.0, 2.0, 0.0}; }); // along the view
    for (const PickView& v : views)
    {
        for (const Real x : {0.0, 0.33, -0.33})
        {
            MALLOY_CHECK_FALSE(pick(frame, v, x, 0.0).has_value());
        }
        for (std::size_t i = 0; i < 3; ++i)
        {
            MALLOY_CHECK_FALSE(outline(frame, v, PickKind::Body, i).has_value());
        }
        MALLOY_CHECK_FALSE(outline(frame, v, PickKind::Spring, 0).has_value());
        MALLOY_CHECK_FALSE(outline(frame, v, PickKind::Plane, 0).has_value());
    }

    // A frame built by hand may hold what a builder drops, or numbers that
    // overflow when squared. None of it is picked or outlined, and it does not
    // hide what is there.
    for (const Real bad : {nan_value, inf_value, 1e300})
    {
        const Vec3 p{bad, 9.0, 0.0};
        Frame broken;
        broken.spheres.push_back(Sphere{p, 1.0, 0, Role::Body});
        broken.spheres.push_back(Sphere{Vec3{0.0, 9.0, 0.0}, nan_value, 1, Role::Body});
        broken.boxes.push_back(make_box(p, Quat{}, Vec3{1, 1, 1}, 2));
        broken.boxes.push_back(
            make_box(Vec3{0, 9, 0}, Quat{nan_value, 0, 0, 0}, Vec3{1, 1, 1}, 3));
        broken.points.push_back(Point{p, 1.0, 4, Role::Mass});
        broken.segments.push_back(Segment{p, p, 0.0, 0, Role::Spring});
        broken.segments.push_back(Segment{Vec3{nan_value, nan_value, nan_value},
                                          Vec3{0.0, 9.0, 0.0}, 0.0, 1, Role::Spring});
        broken.patches.push_back(make_patch(p, Vec3{0, 1, 0}, 2.0, 0));
        MALLOY_CHECK_FALSE(pick(broken, good, 0.0, 0.0).has_value());
        if (bad != 1e300) // finite, if absurd, and its outline may be too
        {
            MALLOY_CHECK_FALSE(outline(broken, good, PickKind::Body, 0).has_value());
            MALLOY_CHECK_FALSE(outline(broken, good, PickKind::Body, 2).has_value());
            MALLOY_CHECK_FALSE(outline(broken, good, PickKind::Body, 4).has_value());
            MALLOY_CHECK_FALSE(outline(broken, good, PickKind::Spring, 0).has_value());
            MALLOY_CHECK_FALSE(outline(broken, good, PickKind::Plane, 0).has_value());
        }
        MALLOY_CHECK_FALSE(outline(broken, good, PickKind::Body, 1).has_value());
        MALLOY_CHECK_FALSE(outline(broken, good, PickKind::Body, 3).has_value());
        MALLOY_CHECK_FALSE(outline(broken, good, PickKind::Spring, 1).has_value());
        broken.spheres.push_back(Sphere{Vec3{0.0, 10.0, 0.0}, 2.0, 5, Role::Body});
        MALLOY_CHECK_TRUE(is(pick(broken, good, 0.0, 0.0), PickKind::Body, 5));
        // Nor is a place that is not a number one to look at.
        MALLOY_CHECK_EQ(body_center(broken, 0).has_value(), std::isfinite(bad));
        MALLOY_CHECK_EQ(body_center(broken, 4).has_value(), std::isfinite(bad));
        MALLOY_CHECK_TRUE(body_center(broken, 5).has_value());
    }

    // Finite, but off the end of the number line once projected: there is no
    // outline a viewer could draw.
    PickView narrow = good;
    narrow.camera.fovy = 0.1;
    const Vec3 far_out{1.7e308, 9.0, 0.0};
    Frame vast;
    vast.boxes.push_back(make_box(far_out, Quat{}, Vec3{1, 1, 1}, 0));
    vast.points.push_back(Point{far_out, 1.0, 1, Role::Mass});
    vast.segments.push_back(Segment{Vec3{0, 9, 0}, far_out, 0.0, 0, Role::Spring});
    vast.patches.push_back(make_patch(far_out, Vec3{0, 1, 0}, 2.0, 0));
    MALLOY_CHECK_FALSE(outline(vast, narrow, PickKind::Body, 0).has_value());
    MALLOY_CHECK_FALSE(outline(vast, narrow, PickKind::Body, 1).has_value());
    MALLOY_CHECK_FALSE(outline(vast, narrow, PickKind::Spring, 0).has_value());
    MALLOY_CHECK_FALSE(outline(vast, narrow, PickKind::Plane, 0).has_value());

    const Frame empty;
    MALLOY_CHECK_FALSE(pick(empty, good, 0.0, 0.0).has_value());
    MALLOY_CHECK_FALSE(outline(empty, good, PickKind::Body, 0).has_value());
    MALLOY_CHECK_FALSE(outline(frame, good, PickKind::Body, 3).has_value());
    MALLOY_CHECK_FALSE(outline(frame, good, PickKind::Spring, 1).has_value());
    MALLOY_CHECK_FALSE(outline(frame, good, PickKind::Plane, 1).has_value());
    return 0;
}

// --- 12. Outlines ----------------------------------------------------------------

// Walks the closed outline of a frame's one object: convex, counter-clockwise,
// picked everywhere just inside it and nowhere just outside. `slack` is in
// pixels, for the chords of a round shape.
int check_outline(const Frame& frame, const PickView& view, PickKind kind, std::size_t source,
                  Real slack)
{
    const auto line = outline(frame, view, kind, source);
    MALLOY_CHECK_TRUE(line.has_value());
    MALLOY_CHECK_TRUE(line->closed);
    const std::vector<Vec2>& p = line->points;
    MALLOY_CHECK_TRUE(p.size() >= 3);
    const Vec2 scale{view.viewport_height_pixels / 2.0 * view.aspect,
                     view.viewport_height_pixels / 2.0};
    for (std::size_t i = 0; i < p.size(); ++i)
    {
        const Vec2 a = p[i];
        const Vec2 b = p[(i + 1) % p.size()];
        const Vec2 c = p[(i + 2) % p.size()];
        MALLOY_CHECK_TRUE(cross2(b - a, c - b) > 0.0);
        const Vec2 edge{(b.x - a.x) * scale.x, (b.y - a.y) * scale.y};
        const Vec2 out = Vec2{edge.y, -edge.x} / math::length(edge); // in pixels
        for (const Real k : {0.1, 0.5, 0.9})
        {
            const Vec2 on = a + (b - a) * k;
            const Vec2 step{out.x * slack / scale.x, out.y * slack / scale.y};
            if (!is(pick_at(frame, view, on - step), kind, source) ||
                pick_at(frame, view, on + step))
            {
                std::cerr << "outline side " << i << " at " << k << '\n';
                return 1;
            }
        }
    }
    return 0;
}

// Width and height on screen, in pixels.
Vec2 size_of(const Outline& line, const PickView& view)
{
    Vec2 lo{inf_value, inf_value};
    Vec2 hi{-inf_value, -inf_value};
    for (const Vec2& p : line.points)
    {
        lo = Vec2{std::min(lo.x, p.x), std::min(lo.y, p.y)};
        hi = Vec2{std::max(hi.x, p.x), std::max(hi.y, p.y)};
    }
    const Real half = view.viewport_height_pixels / 2.0;
    return Vec2{(hi.x - lo.x) * half * view.aspect, (hi.y - lo.y) * half};
}

int test_outlines()
{
    const PickView view = skew_view();
    const Quat turned = math::from_axis_angle(Vec3{1.0, -2.0, 0.5}, 0.7);
    Frame ball;
    ball.spheres.push_back(Sphere{Vec3{3.5, 1.5, 2.5}, 1.3, 7, Role::Body});
    MALLOY_CHECK_EQ(check_outline(ball, view, PickKind::Body, 7, 0.5), 0);
    Frame box;
    box.boxes.push_back(make_box(Vec3{1.5, -1.0, 1.0}, turned, Vec3{0.3, 1.1, 0.6}, 4));
    MALLOY_CHECK_EQ(check_outline(box, view, PickKind::Body, 4, 0.05), 0);
    Frame plane;
    plane.patches.push_back(make_patch(Vec3{0.5, 0.5, 0.2}, Vec3{0.2, -0.1, 1.0}, 2.0, 2));
    MALLOY_CHECK_EQ(check_outline(plane, view, PickKind::Plane, 2, 0.05), 0);
    MALLOY_CHECK_EQ(outline(plane, view, PickKind::Plane, 2)->points.size(), std::size_t{4});
    Frame dot;
    dot.points.push_back(Point{Vec3{2.0, 0.5, 2.0}, 1.0, 3, Role::Charge});
    MALLOY_CHECK_EQ(check_outline(dot, view, PickKind::Body, 3, 0.05), 0);
    Frame speck;
    speck.spheres.push_back(Sphere{Vec3{2.0, 0.5, 2.0}, 0.0, 1, Role::Body});
    MALLOY_CHECK_EQ(check_outline(speck, view, PickKind::Body, 1, 0.05), 0);
    Frame crumb;
    crumb.boxes.push_back(make_box(Vec3{2.0, 0.5, 2.0}, turned, Vec3{0.02, 0.04, 0.03}, 1));
    MALLOY_CHECK_EQ(check_outline(crumb, view, PickKind::Body, 1, 0.05), 0);

    // The sphere's is an ellipse, longer away from the view axis than the disc of
    // its radius; a centre-and-radius circle would be 2 r / (depth tan) across.
    const PickView plain = plain_view();
    Frame aside;
    aside.spheres.push_back(Sphere{Vec3{8.0, 10.0, 0.0}, 2.0, 0, Role::Body});
    const auto ellipse = outline(aside, plain, PickKind::Body, 0);
    MALLOY_CHECK_TRUE(ellipse.has_value());
    // In the horizontal plane the grazing lines lie asin(r / d) either side of the
    // centre's direction. Up, the cone's widest: r / sqrt(depth^2 - r^2).
    const Real middle = std::atan2(8.0, 10.0);
    const Real half_angle = std::asin(2.0 / std::sqrt(164.0));
    const Real wide = std::tan(middle + half_angle) - std::tan(middle - half_angle);
    MALLOY_CHECK_NEAR(size_of(*ellipse, plain).x, 200.0 * wide, 0.5);
    MALLOY_CHECK_NEAR(size_of(*ellipse, plain).y, 200.0 * 2.0 * 2.0 / std::sqrt(96.0), 0.5);

    // Round in pixels, and never under the least size.
    Vec2 size = size_of(*outline(speck, view, PickKind::Body, 1), view);
    MALLOY_CHECK_NEAR(size.x, 12.0, 0.05);
    MALLOY_CHECK_NEAR(size.y, 12.0, 0.05);
    size = size_of(*outline(crumb, view, PickKind::Body, 1), view);
    MALLOY_CHECK_NEAR(size.x, 12.0, 0.05);
    MALLOY_CHECK_NEAR(size.y, 12.0, 0.05);
    size = size_of(*outline(dot, view, PickKind::Body, 3), view);
    MALLOY_CHECK_NEAR(size.x, 12.0, 0.05);
    MALLOY_CHECK_NEAR(size.y, 12.0, 0.05);
    PickView large = view;
    large.point_pixels = 30.0; // a pixel clear of the drawn disc all round
    size = size_of(*outline(dot, large, PickKind::Body, 3), large);
    MALLOY_CHECK_NEAR(size.x, 32.0, 0.1);
    MALLOY_CHECK_NEAR(size.y, 32.0, 0.1);

    // A rod that is thin on screen but long keeps its own shape.
    Frame rod;
    rod.boxes.push_back(make_box(Vec3{0, 10, 0}, Quat{}, Vec3{2.0, 0.01, 0.01}, 0));
    size = size_of(*outline(rod, plain, PickKind::Body, 0), plain);
    MALLOY_CHECK_NEAR(size.x, 200.0 * 4.0 / 9.99, 1e-6);
    MALLOY_CHECK_TRUE(size.y < 1.0);
    return 0;
}

int test_clipped_outlines()
{
    const PickView view = plain_view(); // near plane at 1
    // Floor tiles running under the eye: without the cut, the corners behind it
    // would project to the ceiling. Height -1, so the near edge is at NDC y -1.
    Frame floor;
    floor.patches.push_back(make_patch(Vec3{0.5, 1.0, -1.0}, Vec3{0, 0, 1}, 9.0, 0));
    MALLOY_CHECK_EQ(check_outline(floor, view, PickKind::Plane, 0, 0.05), 0);
    const auto line = outline(floor, view, PickKind::Plane, 0);
    Real low = inf_value;
    Real high = -inf_value;
    for (const Vec2& p : line->points)
    {
        low = std::min(low, p.y);
        high = std::max(high, p.y);
    }
    MALLOY_CHECK_NEAR(low, -1.0, 1e-12);
    MALLOY_CHECK_NEAR(high, -0.1, 1e-12);

    // A box beside the eye, reaching behind it. Its outline is where its part
    // beyond the near plane appears: x from 3/9 to 5/1, y from -2 to 1.
    Frame wall;
    wall.boxes.push_back(make_box(Vec3{4.0, 3.0, -0.5}, Quat{}, Vec3{1.0, 6.0, 1.5}, 0));
    const auto box_line = outline(wall, view, PickKind::Body, 0);
    MALLOY_CHECK_TRUE(box_line.has_value());
    Vec2 lo{inf_value, inf_value};
    Vec2 hi{-inf_value, -inf_value};
    for (const Vec2& p : box_line->points)
    {
        lo = Vec2{std::min(lo.x, p.x), std::min(lo.y, p.y)};
        hi = Vec2{std::max(hi.x, p.x), std::max(hi.y, p.y)};
    }
    MALLOY_CHECK_TRUE(math::approx_equal(lo, Vec2{2.0 / 9.0, -2.0}, 1e-12));
    MALLOY_CHECK_TRUE(math::approx_equal(hi, Vec2{10.0 / 3.0, 1.0}, 1e-12));

    // A sphere the near plane cuts, the eye outside. Every point of its surface
    // beyond the plane must fall inside the outline, and its rim on it.
    Frame ball;
    const Vec3 center{2.0, 0.7, 0.4};
    const Real r = 1.5;
    ball.spheres.push_back(Sphere{center, r, 0, Role::Body});
    const auto round = outline(ball, view, PickKind::Body, 0);
    MALLOY_CHECK_TRUE(round.has_value());
    Real reach = -inf_value; // the largest excess over any side, in NDC
    for (int i = 0; i <= 60; ++i)
    {
        for (int k = 0; k < 90; ++k)
        {
            const Real polar = pi * i / 60.0;
            const Real around = 2.0 * pi * k / 90.0;
            const Vec3 p = center + on_sphere(polar, around) * r;
            if (p.y < 1.0)
            {
                continue;
            }
            const Vec3 ndc = seen(view, p);
            for (std::size_t e = 0; e < round->points.size(); ++e)
            {
                const Vec2 a = round->points[e];
                const Vec2 b = round->points[(e + 1) % round->points.size()];
                reach = std::max(reach, -cross2(b - a, Vec2{ndc.x, ndc.y} - a) /
                                            math::distance(a, b));
            }
        }
    }
    // The outline is a 48-sided polygon inside the true one, which is about 2.5
    // across: its chords may cut off 1.3 times 0.002, and no more.
    MALLOY_CHECK_TRUE(reach < 0.006);
    MALLOY_CHECK_TRUE(reach > -0.006);

    // A spring through the near plane.
    Frame spring;
    spring.segments.push_back(
        Segment{Vec3{1.0, -3.0, -2.0}, Vec3{3.0, 5.0, 1.0}, 0.0, 6, Role::Spring});
    const auto open = outline(spring, view, PickKind::Spring, 6);
    MALLOY_CHECK_TRUE(open.has_value());
    MALLOY_CHECK_FALSE(open->closed);
    MALLOY_CHECK_EQ(open->points.size(), std::size_t{2});
    MALLOY_CHECK_TRUE(math::approx_equal(open->points[0], Vec2{2.0 / 1.5, -0.5}, 1e-12));
    MALLOY_CHECK_TRUE(math::approx_equal(open->points[1], Vec2{0.6 / 1.5, 0.2}, 1e-12));

    // Nothing in front, or the eye inside.
    Frame gone;
    gone.spheres.push_back(Sphere{Vec3{0, -5, 0}, 1.0, 0, Role::Body});
    gone.spheres.push_back(Sphere{Vec3{0, 0.5, 0}, 0.3, 1, Role::Body});
    gone.spheres.push_back(Sphere{Vec3{1, 2, 0}, 6.0, 2, Role::Body});
    gone.boxes.push_back(make_box(Vec3{0, -5, 0}, Quat{}, Vec3{1, 1, 1}, 3));
    gone.boxes.push_back(make_box(Vec3{1, 2, 0}, Quat{}, Vec3{4, 5, 6}, 4));
    gone.boxes.push_back(make_box(Vec3{}, Quat{}, Vec3{4, 5, 6}, 5)); // centred on the eye
    gone.points.push_back(Point{Vec3{0, 0.9, 0}, 1.0, 6, Role::Mass});
    gone.points.push_back(Point{Vec3{0, -4, 0}, 1.0, 7, Role::Mass});
    for (std::size_t i = 0; i < 8; ++i)
    {
        MALLOY_CHECK_FALSE(outline(gone, view, PickKind::Body, i).has_value());
    }
    gone.segments.push_back(Segment{Vec3{0, -4, 0}, Vec3{0, 0.9, 1}, 0.0, 0, Role::Spring});
    gone.patches.push_back(make_patch(Vec3{0, -4, 0}, Vec3{0, 1, 0}, 2.0, 0));
    MALLOY_CHECK_FALSE(outline(gone, view, PickKind::Spring, 0).has_value());
    MALLOY_CHECK_FALSE(outline(gone, view, PickKind::Plane, 0).has_value());

    // An axis line shares its body's index, and is not a spring of that index.
    Frame axis;
    axis.segments.push_back(Segment{Vec3{0, 5, 0}, Vec3{1, 5, 0}, 0.0, 0, Role::AxisX});
    MALLOY_CHECK_FALSE(outline(axis, view, PickKind::Spring, 0).has_value());
    return 0;
}

int test_labels()
{
    const PickView view = plain_view();
    Frame frame;
    frame.boxes.push_back(make_box(Vec3{2.0, 11.0, 1.0}, Quat{}, Vec3{1.0, 1.0, 2.0}, 0));
    // Front face at depth 10: x from 1 to 3 over 15, top at 3 over 10.
    auto line = outline(frame, view, PickKind::Body, 0);
    MALLOY_CHECK_TRUE(line.has_value());
    MALLOY_CHECK_NEAR(line->label.y, 0.3, 1e-12);
    // The left side is seen at the back, 1 / 12 / 1.5.
    MALLOY_CHECK_NEAR(line->label.x, (1.0 / 18.0 + 0.2) / 2.0, 1e-12);

    // A plane that fills the view: in the middle of its visible part, at the top
    // edge of the view.
    frame.patches.push_back(make_patch(Vec3{5.0, 5.0, 2.0}, Vec3{0, 1, 0}, 6.0, 0));
    line = outline(frame, view, PickKind::Plane, 0);
    MALLOY_CHECK_TRUE(line.has_value());
    MALLOY_CHECK_NEAR(line->label.y, 1.0, 1e-12);
    MALLOY_CHECK_NEAR(line->label.x, (-1.0 / 7.5 + 1.0) / 2.0, 1e-12);

    // A spring: its middle on screen.
    frame.segments.push_back(
        Segment{Vec3{-1.0, 10.0, 2.0}, Vec3{4.0, 10.0, -3.0}, 0.0, 0, Role::Spring});
    line = outline(frame, view, PickKind::Spring, 0);
    MALLOY_CHECK_TRUE(line.has_value());
    MALLOY_CHECK_TRUE(math::approx_equal(line->label, Vec2{0.1, -0.05}, 1e-12));
    // Running far out to the left and down, the tag stays in the corner it leaves by.
    frame.segments[0].b = Vec3{-90.0, 10.0, -50.0};
    line = outline(frame, view, PickKind::Spring, 0);
    MALLOY_CHECK_TRUE(math::approx_equal(line->label, Vec2{-1.0, -1.0}, 1e-12));

    // Wholly off screen, the tag stays with its object.
    frame.boxes[0] = make_box(Vec3{40.0, 11.0, 1.0}, Quat{}, Vec3{1.0, 1.0, 2.0}, 0);
    line = outline(frame, view, PickKind::Body, 0);
    MALLOY_CHECK_TRUE(line.has_value());
    MALLOY_CHECK_TRUE(line->label.x > 2.0);
    return 0;
}

// --- 13. The axis marker ---------------------------------------------------------

// The place of a body in each of the three ways a frame draws one, by its source
// and not by its place in the list.
int test_body_centers()
{
    Frame frame;
    MALLOY_CHECK_FALSE(body_center(frame, 0).has_value());
    frame.spheres.push_back(Sphere{Vec3{1, 2, 3}, 1.0, 7, Role::Body});
    frame.boxes.push_back(make_box(Vec3{4, 5, 6}, Quat{}, Vec3{1, 1, 1}, 2));
    frame.points.push_back(Point{Vec3{7, 8, 9}, 1.0, 4, Role::Mass});
    frame.segments.push_back(Segment{Vec3{}, Vec3{1, 0, 0}, 0.0, 0, Role::Spring});
    const auto at = [&frame](std::size_t source, const Vec3& place) {
        const std::optional<Vec3> center = body_center(frame, source);
        return center && malloy::math::distance(*center, place) == 0.0;
    };
    MALLOY_CHECK_TRUE(at(7, Vec3{1, 2, 3}));
    MALLOY_CHECK_TRUE(at(2, Vec3{4, 5, 6}));
    MALLOY_CHECK_TRUE(at(4, Vec3{7, 8, 9}));
    MALLOY_CHECK_FALSE(body_center(frame, 0).has_value()); // a spring is no body
    return 0;
}

// Those in front of the eye and inside the edges, of every kind, each once.
int test_in_view()
{
    const PickView view = plain_view(); // along +y, from 1 on
    Frame frame;
    frame.spheres.push_back(Sphere{Vec3{0, 5, 0}, 0.1, 4, Role::Body});
    frame.spheres.push_back(Sphere{Vec3{0, -5, 0}, 0.1, 5, Role::Body}); // behind
    frame.boxes.push_back(make_box(Vec3{7.6, 5, 0}, Quat{}, Vec3{1, 1, 1}, 6)); // beside it
    frame.boxes.push_back(make_box(Vec3{7.4, 5, 4.9}, Quat{}, Vec3{1, 1, 1}, 7));
    frame.points.push_back(Point{Vec3{0, 5, -4.9}, 1.0, 8, Role::Mass});
    frame.points.push_back(Point{Vec3{0, 5, -5.1}, 1.0, 9, Role::Mass});
    frame.points.push_back(Point{Vec3{0, 0.5, 0}, 1.0, 10, Role::Mass}); // too near
    frame.segments.push_back(Segment{Vec3{0, 5, 0}, Vec3{1, 5, 0}, 0.0, 0, Role::Spring});
    MALLOY_CHECK_TRUE((bodies_in_view(frame, view) == std::vector<std::size_t>{4, 7, 8}));
    PickView broken = view;
    broken.camera.position = broken.camera.target;
    MALLOY_CHECK_TRUE(bodies_in_view(frame, broken).empty());
    return 0;
}

int test_view_axes()
{
    // Looking along +y: x is right, y goes away from the viewer, z is up.
    const auto plain = view_axes(plain_view().camera);
    MALLOY_CHECK_TRUE(math::approx_equal(plain[0], Vec3{1, 0, 0}, 1e-15));
    MALLOY_CHECK_TRUE(math::approx_equal(plain[1], Vec3{0, 0, -1}, 1e-15));
    MALLOY_CHECK_TRUE(math::approx_equal(plain[2], Vec3{0, 1, 0}, 1e-15));

    // Against project(): stepping from the target along a world axis moves the
    // picture by the marker's x and y and the depth by minus its z.
    const PickView view = skew_view();
    const auto axes = view_axes(view.camera);
    const Real t = std::tan(view.camera.fovy / 2.0);
    const Real from = seen(view, view.camera.target).z;
    const Vec3 units[3] = {Vec3{1, 0, 0}, Vec3{0, 1, 0}, Vec3{0, 0, 1}};
    for (std::size_t i = 0; i < 3; ++i)
    {
        const Vec3 p = seen(view, view.camera.target + units[i]);
        MALLOY_CHECK_NEAR(axes[i].x, p.x * p.z * view.aspect * t, 1e-12);
        MALLOY_CHECK_NEAR(axes[i].y, p.y * p.z * t, 1e-12);
        MALLOY_CHECK_NEAR(axes[i].z, from - p.z, 1e-12);
        MALLOY_CHECK_NEAR(math::length(axes[i]), 1.0, 1e-12);
    }
    Camera blind;
    blind.position = blind.target;
    for (const Vec3& a : view_axes(blind))
    {
        MALLOY_CHECK_TRUE(a.x == 0.0 && a.y == 0.0 && a.z == 0.0);
    }
    return 0;
}

// --- 14. Every shipped 3D template -----------------------------------------------

// Aimed at the projected centre of each object, a click finds that object, or one
// that is really nearer there. Checked from the default view, at the start and
// after a while, with the frame the viewer would draw.
template <typename World>
int check_world(const std::string& name, World world, int steps)
{
    PickView view;
    view.aspect = 16.0 / 10.0;
    ViewAngles angles;
    angles.aspect = view.aspect;
    for (int round = 0; round < 2; ++round)
    {
        const Bounds bounds = fit_bounds(build_frame(world, Bounds{}));
        const Frame frame = build_frame(world, bounds);
        view.camera = fit_camera(bounds, angles);
        int subjects = 0;
        const auto check = [&](PickKind kind, std::size_t source, const Vec3& at) {
            ++subjects;
            const Vec3 ndc = seen(view, at);
            const auto got = pick_at(frame, view, ndc);
            const auto line = outline(frame, view, kind, source);
            const bool right = got && (is(got, kind, source) ||
                                       (got->kind != PickKind::Plane && got->depth <= ndc.z));
            if (!right || !line || line->points.size() < 2)
            {
                std::cerr << name << ": object " << source << " of round " << round << '\n';
                return 1;
            }
            return 0;
        };
        for (const Sphere& s : frame.spheres)
        {
            MALLOY_CHECK_EQ(check(PickKind::Body, s.source, s.center), 0);
        }
        for (const Box& b : frame.boxes)
        {
            MALLOY_CHECK_EQ(check(PickKind::Body, b.source, b.center), 0);
        }
        for (const Point& p : frame.points)
        {
            MALLOY_CHECK_EQ(check(PickKind::Body, p.source, p.position), 0);
        }
        for (const Segment& s : frame.segments)
        {
            if (s.role == Role::Spring)
            {
                const Vec3 middle = (s.a + s.b) * 0.5;
                MALLOY_CHECK_EQ(check(PickKind::Spring, s.source, middle), 0);
            }
        }
        MALLOY_CHECK_TRUE(subjects > 0);
        for (int k = 0; k < std::min(steps, 300); ++k)
        {
            MALLOY_CHECK_TRUE(world.step().ok());
        }
    }
    return 0;
}

int test_templates()
{
    using scenario::ScenarioType;
    int count = 0;
    for (const auto& entry : std::filesystem::directory_iterator(MALLOY_SCENARIO_DIR))
    {
        if (entry.path().extension() != ".scn")
        {
            continue;
        }
        const auto parsed = scenario::parse_scenario_file(entry.path().string());
        MALLOY_CHECK_TRUE(parsed.ok);
        const scenario::Scenario& s = parsed.scenario;
        const std::string name = entry.path().stem().string();
        int rc = 0;
        switch (s.type)
        {
        case ScenarioType::Rigid3D:
            rc = check_world(name, scenario::make_rigid3d_world(s), s.steps);
            break;
        case ScenarioType::Particles3D:
            rc = check_world(name, scenario::make_particle3d_world(s), s.steps);
            break;
        case ScenarioType::NBody3D:
            rc = check_world(name, scenario::make_nbody3d_world(s), s.steps);
            break;
        case ScenarioType::Springs3D:
            rc = check_world(name, scenario::make_spring3d_world(s), s.steps);
            break;
        case ScenarioType::Charges3D:
            rc = check_world(name, scenario::make_charge3d_world(s), s.steps);
            break;
        case ScenarioType::NBody:
        case ScenarioType::Particles:
        case ScenarioType::Rigid:
        case ScenarioType::Springs:
        case ScenarioType::Charges:
            continue; // 2D: not drawn by the 3D view
        case ScenarioType::Cars:
        case ScenarioType::Pipes:
            continue; // no scenario file holds them
        }
        if (rc != 0)
        {
            return rc;
        }
        ++count;
    }
    MALLOY_CHECK_TRUE(count >= 15);
    return 0;
}
// Where a thing goes that is let go of over the picture.
int test_places()
{
    const PickView view = skew_view();
    const auto seen = [&view](const Vec3& p) {
        const Vec3 at = project(view.camera, view.aspect, p);
        return Vec2{at.x, at.y};
    };
    // On a ball: on the side of it that one sees, under the pointer.
    Frame frame;
    frame.spheres.push_back(Sphere{view.camera.target, 0.5, 0, Role::Body, {}});
    const std::optional<Vec3> on = place_on_thing(frame, view, seen(view.camera.target));
    MALLOY_CHECK_TRUE(on.has_value());
    MALLOY_CHECK_NEAR(malloy::math::distance(*on, view.camera.target), 0.5, 1e-9);
    MALLOY_CHECK_TRUE(malloy::math::distance(*on, view.camera.position) <
                      malloy::math::distance(view.camera.target, view.camera.position));
    MALLOY_CHECK_FALSE(place_on_thing(frame, view, Vec2{0.99, 0.99}).has_value());

    // On a level plane through a place: what is seen there comes back.
    for (const Vec3& offset : {Vec3{}, Vec3{0.3, -0.2, 0.0}, Vec3{-0.4, 0.5, 0.0}})
    {
        const Vec3 p = view.camera.target + offset;
        const auto back = place_on_level(view, seen(p), view.camera.target, Vec3{0, 0, 1});
        MALLOY_CHECK_TRUE(back.has_value());
        MALLOY_CHECK_NEAR(malloy::math::distance(*back, p), 0.0, 1e-9);
    }
    // Seen from the side, or without an up, it is the plane that faces the eye: everything on
    // that is as far ahead as the place itself.
    PickView side = view;
    side.camera.target = Vec3{0, 0, 2};
    side.camera.position = Vec3{5, 0, 2};
    side.camera.up = Vec3{0, 0, 1};
    for (const Vec3& up : {Vec3{0, 0, 1}, Vec3{}})
    {
        for (const Vec2& at : {Vec2{0, 0}, Vec2{0.5, 0.7}, Vec2{-0.5, -0.01}})
        {
            const auto p = place_on_level(side, at, side.camera.target, up);
            MALLOY_CHECK_TRUE(p.has_value());
            MALLOY_CHECK_NEAR(p->x, 0.0, 1e-9);
        }
    }
    // Nothing behind the eye, or for what is no place.
    MALLOY_CHECK_FALSE(place_on_level(side, Vec2{0, 0}, Vec3{9, 0, 2}, Vec3{0, 0, 1}).has_value());
    const double nan = std::numeric_limits<double>::quiet_NaN();
    MALLOY_CHECK_FALSE(place_on_level(side, Vec2{nan, 0}, Vec3{}, Vec3{0, 0, 1}).has_value());
    return 0;
}
} // namespace

int test_picking()
{
    const std::pair<const char*, int (*)()> parts[] = {
        {"spheres", test_spheres},
        {"boxes", test_boxes},
        {"points", test_points},
        {"sized points", test_sized_points},
        {"springs", test_springs},
        {"nodes", test_nodes},
        {"axes and context", test_axes_and_context},
        {"planes", test_planes},
        {"near plane", test_near_plane},
        {"least target", test_least_target},
        {"ties", test_ties},
        {"bad input", test_bad_input},
        {"outlines", test_outlines},
        {"clipped outlines", test_clipped_outlines},
        {"labels", test_labels},
        {"body centers", test_body_centers},
        {"bodies in view", test_in_view},
        {"view axes", test_view_axes},
        {"places", test_places},
        {"templates", test_templates},
    };
    int failures = 0;
    for (const auto& [name, test] : parts)
    {
        if (test() != 0)
        {
            std::cerr << "picking: " << name << " failed\n";
            ++failures;
        }
    }
    return failures == 0 ? 0 : 1;
}
