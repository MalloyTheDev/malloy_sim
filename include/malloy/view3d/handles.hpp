#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <span>
#include <vector>

#include <malloy/math/vec2.hpp>
#include <malloy/math/vec3.hpp>
#include <malloy/view3d/pick.hpp>
#include <malloy/view3d/view3d.hpp>

namespace malloy::view3d
{
// What a person takes hold of to move, turn or throw a thing with the mouse (GUI
// milestone, issue #81): where the handles are on screen, which one is under the
// pointer, and what dragging one means in the world. Like picking it changes nothing and
// knows no graphics library. Places on screen are in NDC and sizes in the pixels of
// `PickView`, so a handle is as large on screen however far away the thing is.

// Along an axis of the world, or about it, and the round one in the middle, which goes
// where the pointer goes: in the plane through the thing that faces the eye.
enum class Handle : std::uint8_t
{
    None,
    X,
    Y,
    Z,
    Free,
};

struct HandleShape
{
    Handle part{Handle::None};
    std::vector<math::Vec2> points;
    bool closed{false};
    bool arrow{false}; // with a head at its last point
    bool square{false}; // or with a square there
};

// Three arrows and a ring in the middle. An axis that points at the eye, or away from it,
// has none, because no drag could say how far.
std::vector<HandleShape> move_handles(const PickView& view, const Vec3& center);
// Three rings about the axes, of each the half that faces the eye.
std::vector<HandleShape> turn_handles(const PickView& view, const Vec3& center);
// An arrow from a place to another, and a ring to take hold of at its tip.
std::vector<HandleShape> throw_handles(const PickView& view, const Vec3& from, const Vec3& to);

// To make a thing larger and smaller: from the middle of each of three sides a short line
// outward with a square at its end, and for all of it together a ring beyond `corner`, on the
// line there from `foot`, the place that stays. A side that points at the eye has no square.
std::vector<HandleShape> size_handles(const PickView& view, const Vec3& center,
                                      const std::array<Vec3, 3>& sides, const Vec3& foot,
                                      const Vec3& corner);

// Which of some places is seen farthest from another one: of those inside the view, or of all
// when none is. Of equals the first, and 0 when none can be seen.
std::size_t seen_farthest(const PickView& view, const Vec3& from, std::span<const Vec3> places);
// The direction that is to the upper right on screen at a place, one long.
Vec3 toward_upper_right(const PickView& view, const Vec3& place);

// The handle under the pointer: the ring in the middle first, then the nearest line within
// 8 pixels.
Handle handle_at(const std::vector<HandleShape>& shapes, const PickView& view,
                 const math::Vec2& pointer);

// How far a thing at `center` goes when the pointer goes from one place to another with a
// move handle. Nothing when no distance can be told from that, as at the far end of an axis
// that runs away from the eye.
std::optional<Vec3> moved(const PickView& view, Handle part, const Vec3& center,
                          const math::Vec2& from, const math::Vec2& to);
// The same along any direction that is one long, as how far.
std::optional<Real> moved_along(const PickView& view, const Vec3& direction, const Vec3& center,
                                const math::Vec2& from, const math::Vec2& to);
// The angle about the axis of a turn handle, in radians, right-handed: never more than half
// a turn, so it is asked for every small piece of a drag.
std::optional<Real> turned(const PickView& view, Handle part, const Vec3& center,
                           const math::Vec2& from, const math::Vec2& to);
Vec3 handle_axis(Handle part); // of the world, or zero for Free

// How far that is, for a person to read: along the axis, with its sign, or straight.
Real along(Handle part, const Vec3& offset);

// The nearest whole number of steps. A step that is not above 0 changes nothing.
Real in_steps(Real value, Real step);
Vec3 in_steps(const Vec3& value, Real step);
// A round length, 1, 2 or 5 times a power of ten, that is about 24 pixels at a place: the
// step a hand can aim at. Or 0 behind the eye.
Real handy_step(const PickView& view, const Vec3& place);

// A way through the world as it is seen: one line for each stretch in front of the eye.
std::vector<std::vector<math::Vec2>> on_screen(const PickView& view, std::span<const Vec3> path);
} // namespace malloy::view3d
