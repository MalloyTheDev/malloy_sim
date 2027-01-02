#include <malloy/view3d/handles.hpp>

#include <malloy/math/quat.hpp>

#include <test_check.hpp>

#include <array>
#include <cmath>
#include <iostream>
#include <limits>
#include <optional>
#include <span>
#include <vector>

// The handles a thing is moved, turned, thrown and sized with (issue #81). The pointer's places
// come from project(), which has its own tests, of points that are where the drag is to go:
// whoever takes hold of a point of the world and brings it somewhere gets it there.

int test_handles();

namespace
{
using namespace malloy::view3d;
using malloy::math::Real;
using malloy::math::Vec2;
using malloy::math::Vec3;

constexpr std::array<Handle, 3> axes{Handle::X, Handle::Y, Handle::Z};

PickView a_view()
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

Vec2 seen(const PickView& view, const Vec3& p)
{
    const Vec3 at = project(view.camera, view.aspect, p);
    return Vec2{at.x, at.y};
}

Real pixels(const PickView& view, const Vec2& a, const Vec2& b)
{
    const Real half = view.viewport_height_pixels / 2.0;
    return std::hypot((a.x - b.x) * half * view.aspect, (a.y - b.y) * half);
}

Real apart(const Vec3& a, const Vec3& b)
{
    return malloy::math::length(a - b);
}

int test_moving()
{
    const PickView view = a_view();
    const Vec3 center{0.3, 0.4, -0.2};
    for (const Handle part : axes)
    {
        const Vec3 axis = handle_axis(part);
        for (const Real from : {0.0, 0.4})
        {
            for (const Real by : {-1.5, -0.01, 0.7, 2.0})
            {
                const std::optional<Vec3> moved_by =
                    moved(view, part, center, seen(view, center + axis * from),
                          seen(view, center + axis * (from + by)));
                MALLOY_CHECK_TRUE(moved_by.has_value());
                MALLOY_CHECK_TRUE(apart(*moved_by, axis * by) < 1e-9);
                MALLOY_CHECK_NEAR(along(part, *moved_by), by, 1e-9);
            }
        }
    }
    // The ring: in the plane that faces the eye, whatever that is.
    const Vec3 forward = malloy::math::normalize(view.camera.target - view.camera.position);
    const Vec3 right = malloy::math::normalize(malloy::math::cross(forward, view.camera.up));
    const Vec3 up = malloy::math::cross(right, forward);
    const Vec3 by = right * 0.8 - up * 0.35;
    const std::optional<Vec3> free =
        moved(view, Handle::Free, center, seen(view, center + up * 0.1),
              seen(view, center + up * 0.1 + by));
    MALLOY_CHECK_TRUE(free.has_value());
    MALLOY_CHECK_TRUE(apart(*free, by) < 1e-9);
    MALLOY_CHECK_NEAR(along(Handle::Free, *free), malloy::math::length(by), 1e-9);

    // No distance can be told along an axis that runs at the eye, nor from a pointer past
    // the point where the axis vanishes, nor with no handle.
    PickView above = view;
    above.camera.position = Vec3{0.3, 0.4, 9.0};
    above.camera.target = center;
    above.camera.up = Vec3{0.0, 1.0, 0.0};
    MALLOY_CHECK_FALSE(moved(above, Handle::Z, center, Vec2{0.0, 0.0}, Vec2{0.0, 0.0}));
    MALLOY_CHECK_TRUE(moved(above, Handle::X, center, Vec2{0.0, 0.0}, Vec2{0.1, 0.0}));
    PickView level = view;
    level.camera.position = Vec3{-5.0, 0.0, 1.0};
    level.camera.target = Vec3{0.0, 0.0, 1.0};
    MALLOY_CHECK_TRUE(moved(level, Handle::X, Vec3{}, Vec2{0.0, -0.4}, Vec2{0.0, -0.05}));
    MALLOY_CHECK_FALSE(moved(level, Handle::X, Vec3{}, Vec2{0.0, -0.4}, Vec2{0.0, 0.4}));
    MALLOY_CHECK_FALSE(moved(view, Handle::None, center, Vec2{}, Vec2{0.1, 0.1}));
    MALLOY_CHECK_FALSE(moved(view, Handle::X, center, Vec2{},
                             Vec2{std::numeric_limits<Real>::quiet_NaN(), 0.0}));
    return 0;
}

int test_turning()
{
    const PickView view = a_view();
    const Vec3 center{0.3, 0.4, -0.2};
    const Vec3 to_eye = malloy::math::normalize(view.camera.position - center);
    for (const Handle part : axes)
    {
        const Vec3 axis = handle_axis(part);
        const Vec3 arm{axis.y, axis.z, axis.x}; // another axis
        for (const Real start : {0.0, 1.0, 2.5, 4.0})
        {
            for (const Real by : {-0.5, 0.02, 1.2, 3.0})
            {
                const auto at = [&](Real angle) {
                    return seen(view, center + malloy::math::rotate(
                                                   malloy::math::from_axis_angle(axis, angle),
                                                   arm * 0.6));
                };
                const std::optional<Real> angle =
                    turned(view, part, center, at(start), at(start + by));
                MALLOY_CHECK_TRUE(angle.has_value());
                MALLOY_CHECK_NEAR(*angle, by, 1e-9);
            }
        }
    }
    MALLOY_CHECK_TRUE(std::abs(to_eye.z) > 0.3); // all three were open to the eye

    // Seen from the side the front of the ring goes with the pointer, as far as it does.
    PickView level = view;
    level.camera.position = Vec3{4.0, -8.0, -0.2};
    level.camera.target = center;
    const Vec3 front = malloy::math::normalize(
        Vec3{level.camera.position.x - center.x, level.camera.position.y - center.y, 0.0});
    const Real depth = project(level.camera, level.aspect, center).z;
    const Real radius = world_size_of_pixels(level.camera, 640.0, depth, 74.0);
    for (const Real by : {-0.05, 0.05})
    {
        const Vec3 moved_front = malloy::math::rotate(
            malloy::math::from_axis_angle(Vec3{0.0, 0.0, 1.0}, by), front);
        // In the plane of the center, where the drag is measured.
        const std::optional<Real> angle =
            turned(level, Handle::Z, center, seen(level, center),
                   seen(level, center + (moved_front - front) * radius));
        MALLOY_CHECK_TRUE(angle.has_value());
        MALLOY_CHECK_NEAR(*angle, by, 1e-3);
    }
    MALLOY_CHECK_FALSE(turned(view, Handle::Free, center, Vec2{}, Vec2{0.1, 0.0}));
    return 0;
}

int test_where_they_are()
{
    const PickView view = a_view();
    const Vec3 center{0.3, 0.4, -0.2};
    const std::vector<HandleShape> arrows = move_handles(view, center);
    MALLOY_CHECK_EQ(arrows.size(), std::size_t{4});
    for (std::size_t i = 0; i < 3; ++i)
    {
        const HandleShape& arrow = arrows[i];
        MALLOY_CHECK_TRUE(arrow.part == axes[i] && arrow.arrow && arrow.points.size() == 2);
        // It points the way that the axis goes, and never longer than it is from the side.
        const Vec2 away = seen(view, center + handle_axis(axes[i]) * 0.01);
        const Vec2 at = seen(view, center);
        MALLOY_CHECK_TRUE((arrow.points[1].x - at.x) * (away.x - at.x) +
                              (arrow.points[1].y - at.y) * (away.y - at.y) >
                          0.0);
        MALLOY_CHECK_TRUE(pixels(view, arrow.points[1], at) < 90.0);
        const Vec2 half = (arrow.points[0] + arrow.points[1]) * 0.5;
        MALLOY_CHECK_TRUE(handle_at(arrows, view, half) == axes[i]);
    }
    MALLOY_CHECK_TRUE(handle_at(arrows, view, seen(view, center)) == Handle::Free);
    MALLOY_CHECK_TRUE(handle_at(arrows, view, Vec2{0.9, 0.9}) == Handle::None);
    MALLOY_CHECK_TRUE(handle_at(arrows, view, Vec2{std::numeric_limits<Real>::quiet_NaN(), 0.0}) ==
                      Handle::None);

    // The same size on screen from ten times as far.
    PickView far = view;
    far.camera.position = center + (view.camera.position - center) * 10.0;
    far.camera.target = center;
    PickView close = far;
    close.camera.position = view.camera.position;
    for (std::size_t i = 0; i < 3; ++i)
    {
        const auto length = [&](const PickView& from) {
            const HandleShape arrow = move_handles(from, center)[i];
            return pixels(from, arrow.points[0], arrow.points[1]);
        };
        MALLOY_CHECK_NEAR(length(far), length(close), 3.0);
    }

    // None along the line of sight, and none at all behind the eye.
    PickView above = view;
    above.camera.position = Vec3{0.3, 0.4, 9.0};
    above.camera.target = center;
    above.camera.up = Vec3{0.0, 1.0, 0.0};
    MALLOY_CHECK_EQ(move_handles(above, center).size(), std::size_t{3});
    const Vec3 behind = view.camera.position * 2.0 - view.camera.target;
    MALLOY_CHECK_TRUE(move_handles(view, behind).empty());
    MALLOY_CHECK_TRUE(turn_handles(view, behind).empty());
    MALLOY_CHECK_TRUE(throw_handles(view, behind, behind).empty());

    // Of each ring the half in front, and all of one that is seen from above.
    const std::vector<HandleShape> rings = turn_handles(view, center);
    MALLOY_CHECK_EQ(rings.size(), std::size_t{3});
    for (std::size_t i = 0; i < 3; ++i)
    {
        MALLOY_CHECK_TRUE(rings[i].part == axes[i] && !rings[i].closed && !rings[i].arrow);
        MALLOY_CHECK_TRUE(handle_at(rings, view, rings[i].points[7]) == axes[i]);
    }
    const std::vector<HandleShape> from_above = turn_handles(above, center);
    MALLOY_CHECK_TRUE(from_above[2].closed);
    for (const Vec2& p : from_above[2].points)
    {
        MALLOY_CHECK_NEAR(pixels(above, p, seen(above, center)), 74.0, 1e-6);
    }
    for (const Vec2& p : rings[2].points)
    {
        // In front of the middle: of a ring that lies flat, and is seen from above it, lower.
        MALLOY_CHECK_TRUE(p.y < seen(view, center).y + 1e-2);
    }

    // The arrow of a throw, and only its ring when there is no speed yet.
    const Vec3 tip = center + Vec3{0.8, 0.2, 0.4};
    const std::vector<HandleShape> thrown = throw_handles(view, center, tip);
    MALLOY_CHECK_EQ(thrown.size(), std::size_t{2});
    MALLOY_CHECK_TRUE(thrown[0].arrow && thrown[0].part == Handle::None);
    MALLOY_CHECK_TRUE(handle_at(thrown, view, seen(view, tip)) == Handle::Free);
    MALLOY_CHECK_TRUE(handle_at(thrown, view, seen(view, center)) == Handle::None);
    MALLOY_CHECK_EQ(throw_handles(view, center, center).size(), std::size_t{1});
    return 0;
}

// The squares and the ring that make a thing larger: where they are, and what a pull is.
int test_sizing()
{
    const PickView view = a_view();
    const Vec3 center{0.3, 0.4, -0.2};
    const Vec3 to_eye = view.camera.position - center;
    const std::array<Vec3, 3> sides{center + Vec3{0.7, 0.0, 0.0}, center + Vec3{0.0, -0.5, 0.0},
                                    center + Vec3{0.0, 0.0, 0.3}};
    const Vec3 foot = center - Vec3{0.0, 0.0, 0.3};
    const Vec3 corner = center + Vec3{0.7, 0.5, 0.3};
    const std::vector<HandleShape> shapes = size_handles(view, center, sides, foot, corner);
    MALLOY_CHECK_EQ(shapes.size(), std::size_t{4});
    for (std::size_t i = 0; i < 3; ++i)
    {
        MALLOY_CHECK_TRUE(shapes[i].part == axes[i] && shapes[i].square && !shapes[i].arrow);
        MALLOY_CHECK_TRUE(pixels(view, shapes[i].points.front(), seen(view, sides[i])) < 1e-9);
        // Outward, by at most what a line across the view would be.
        const Real line = pixels(view, shapes[i].points.front(), shapes[i].points.back());
        MALLOY_CHECK_TRUE(line > 9.0 && line < 34.0);
        MALLOY_CHECK_TRUE(pixels(view, shapes[i].points.back(), seen(view, center)) >
                          pixels(view, shapes[i].points.front(), seen(view, center)));
        MALLOY_CHECK_TRUE(handle_at(shapes, view, shapes[i].points.back()) == axes[i]);
    }
    // The ring is beyond the corner, on the line from the foot.
    Vec2 middle{};
    for (const Vec2& p : shapes[3].points)
    {
        middle.x += p.x / static_cast<Real>(shapes[3].points.size());
        middle.y += p.y / static_cast<Real>(shapes[3].points.size());
    }
    MALLOY_CHECK_TRUE(shapes[3].part == Handle::Free && shapes[3].closed);
    MALLOY_CHECK_NEAR(pixels(view, middle, seen(view, corner)), 20.0, 1e-6);
    MALLOY_CHECK_NEAR(pixels(view, middle, seen(view, foot)),
                      pixels(view, seen(view, corner), seen(view, foot)) + 20.0, 1e-6);
    MALLOY_CHECK_TRUE(handle_at(shapes, view, middle) == Handle::Free);

    // Where the ring goes: the farthest place, one inside the view before one that is not.
    const std::array<Vec3, 4> places{center, corner, center + Vec3{0.0, 0.0, 50.0},
                                     center + to_eye * 1.5};
    MALLOY_CHECK_EQ(seen_farthest(view, foot, places), std::size_t{1});
    MALLOY_CHECK_EQ(seen_farthest(view, foot, std::span{places}.subspan(2)), std::size_t{0});
    MALLOY_CHECK_EQ(seen_farthest(view, foot, std::span{places}.subspan(3)), std::size_t{0});
    const Vec3 up_right = toward_upper_right(view, center);
    MALLOY_CHECK_NEAR(malloy::math::length(up_right), 1.0, 1e-12);
    MALLOY_CHECK_NEAR(malloy::math::dot(up_right, to_eye), 0.0, 1e-12);
    MALLOY_CHECK_TRUE(seen(view, center + up_right).x > seen(view, center).x);
    MALLOY_CHECK_TRUE(seen(view, center + up_right).y > seen(view, center).y);

    // A side that points at the eye has no square, and one without a length none either.
    const Vec3 at_eye = center + to_eye * (0.5 / malloy::math::length(to_eye));
    MALLOY_CHECK_EQ(size_handles(view, center, {at_eye, center, sides[2]}, foot, corner).size(),
                    std::size_t{2});
    // Behind the eye there is nothing at all.
    const Vec3 behind = center + to_eye * 1.5;
    MALLOY_CHECK_TRUE(size_handles(view, behind, sides, foot, corner).empty());

    // A pull along a slanted direction gets there.
    const Vec3 slanted = malloy::math::normalize(Vec3{1.0, 2.0, -0.5});
    for (const Real by : {-0.4, 0.0, 1.3})
    {
        const std::optional<Real> pulled =
            moved_along(view, slanted, center, seen(view, center + slanted * 0.5),
                        seen(view, center + slanted * (0.5 + by)));
        MALLOY_CHECK_TRUE(pulled.has_value());
        MALLOY_CHECK_NEAR(*pulled, by, 1e-9);
    }
    return 0;
}

int test_steps_and_paths()
{
    MALLOY_CHECK_TRUE(in_steps(0.31, 0.1) == 0.3);
    MALLOY_CHECK_TRUE(in_steps(-1.2349, 0.01) == -1.23);
    MALLOY_CHECK_TRUE(in_steps(1234.0, 50.0) == 1250.0);
    MALLOY_CHECK_TRUE(in_steps(1.0, 0.3) == 0.3 * 3.0);
    MALLOY_CHECK_TRUE(in_steps(1.23456, 0.0) == 1.23456);
    MALLOY_CHECK_TRUE(in_steps(1.23456, -1.0) == 1.23456);
    const Vec3 v = in_steps(Vec3{0.31, 0.59, -0.04}, 0.1);
    MALLOY_CHECK_TRUE(v.x == 0.3 && v.y == 0.6 && v.z == 0.0);

    PickView view = a_view();
    const Vec3 to_eye = view.camera.position - view.camera.target;
    for (const Real farther : {1.0, 3.0, 1e6, 1e-3})
    {
        view.camera.position = view.camera.target + to_eye * farther;
        view.camera.near_plane = 0.01 * farther;
        const Real step = handy_step(view, view.camera.target);
        const Real depth = malloy::math::length(to_eye) * farther;
        const Real wide = step / world_size_of_pixels(view.camera, 640.0, depth, 1.0);
        MALLOY_CHECK_TRUE(wide > 15.0 && wide < 40.0);
        const Real power = std::pow(10.0, std::floor(std::log10(step) + 1e-9));
        const Real first = step / power;
        MALLOY_CHECK_TRUE(std::abs(first - 1.0) < 1e-9 || std::abs(first - 2.0) < 1e-9 ||
                          std::abs(first - 5.0) < 1e-9);
    }
    MALLOY_CHECK_TRUE(handy_step(view, view.camera.position + to_eye) == 0.0);

    // A way that goes behind the eye and comes back is two lines.
    view = a_view();
    const Vec3 ahead = view.camera.target;
    const Vec3 behind = view.camera.position + to_eye;
    const std::vector<Vec3> path{ahead, ahead + Vec3{0.1, 0.0, 0.0}, behind, behind, ahead};
    const auto lines = on_screen(view, path);
    MALLOY_CHECK_EQ(lines.size(), std::size_t{2});
    MALLOY_CHECK_EQ(lines[0].size(), std::size_t{3});
    MALLOY_CHECK_EQ(lines[1].size(), std::size_t{2});
    MALLOY_CHECK_TRUE(pixels(view, lines[0][1], seen(view, path[1])) < 1e-6);
    MALLOY_CHECK_TRUE(pixels(view, lines[1][1], seen(view, ahead)) < 1e-6);
    MALLOY_CHECK_TRUE(on_screen(view, {}).empty());
    return 0;
}
} // namespace

int test_handles()
{
    return test_moving() != 0 || test_turning() != 0 || test_where_they_are() != 0 ||
                   test_sizing() != 0 || test_steps_and_paths() != 0
               ? 1
               : 0;
}
