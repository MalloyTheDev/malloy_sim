#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

#include <malloy/math/vec2.hpp>
#include <malloy/math/vec3.hpp>
#include <malloy/view3d/view3d.hpp>

namespace malloy::view3d
{
// Selection (GUI milestone, issue #81): which object of a frame is under the
// pointer, and the line that marks the selected one. Like the rest of the
// render model it knows no graphics library and only reads what it is given.
//
// The pointer and every result on screen are in NDC, as `project` returns
// them: x right, y up, the view spanning -1 to 1 both ways. Sizes on screen are
// in the same pixels as `viewport_height_pixels` (logical pixels, for a viewer
// that scales its window), so a disc is round in PIXELS and its NDC half-width
// and half-height differ by the aspect ratio.

// A Body is whatever the world calls its bodies: a rigid body, a particle, an
// N-body mass, a charge, a spring node, or a tank, a lake or a junction. A Spring is what
// joins two of them, a pipe too. With `source`, the index in the
// world's own list, it names an object without pointing at it, so a selection
// survives a step. The declared order is the order that breaks ties.
enum class PickKind : std::uint8_t
{
    Body,
    Spring,
    Plane,
};

struct Pick
{
    PickKind kind{PickKind::Body};
    std::size_t source{0};
    Real depth{0.0}; // of the hit, along the view direction, as project() gives it
};

// How the frame is being shown. `point_pixels` is the diameter a viewer draws the
// mark of a Point at, and the least one of a Point shown as a ball.
struct PickView
{
    Camera camera{};
    Real aspect{16.0 / 9.0};
    Real viewport_height_pixels{720.0};
    Real point_pixels{10.0};
    Real min_point_target_pixels{12.0}; // least diameter a click can aim at
    Real spring_target_pixels{8.0};     // full width of a line's target
};

// The object under the pointer, or nothing. Three rounds, and a later one
// counts only when every earlier one found nothing:
//
//   1. What the pointer is really on, nearest first by the depth of the hit
//      itself, not of the object's centre: the front of a sphere or box, the
//      disc of a point (the larger of the two diameters above), the front of the
//      ball a point is shown as, and lines within half of
//      spring_target_pixels. A rigid body's axis line stands for its body and
//      competes at the depth of the line. A tank counts as solid.
//   2. The centre of a sphere or box within half of min_point_target_pixels, so
//      one that is a speck, or a point particle with radius zero, can still be
//      clicked. Nearest centre first.
//      A pipe too thin to hit is there within half of spring_target_pixels of its middle.
//   3. A ground plane, inside the square that is drawn, from either side.
//
// Equal depths go to the earlier PickKind, then to the lower source, so the
// answer never depends on the order of the frame's lists. Inside the disc of a
// node, a spring that ends there counts as no nearer than the node. The node
// therefore wins even when the spring comes toward the eye, and otherwise half
// of the springs around a node would cover it.
//
// Only what is drawn can be picked. A sphere or box counts where the ray ENTERS
// it beyond the near plane, so one that the eye is inside, or whose front is cut
// away, is not picked there: a viewer that culls back faces shows nothing of it,
// and picking it would block everything seen through it. Walls and field arrows
// are never picked. The far plane is not tested, since to_camera keeps the scene
// well inside it.
//
// Nothing when the pointer, the camera or a size is not finite, or the camera
// has no view direction. Linear in the frame, and it allocates nothing.
std::optional<Pick> pick(const Frame& frame, const PickView& view, Real ndc_x, Real ndc_y);

// Where to put a thing that is let go of over the picture. First the place on what the
// pointer is on, as pick() finds it.
std::optional<Vec3> place_on_thing(const Frame& frame, const PickView& view,
                                   const math::Vec2& pointer);
// Then the place on the plane through `through` that `up` stands on. Seen from the side that
// plane is no help, since a pixel would be a mile, and it is the one that faces the eye:
// where the first is more than ten times as far away as `through`, or behind the eye.
std::optional<Vec3> place_on_level(const PickView& view, const math::Vec2& pointer,
                                   const Vec3& through, const Vec3& up);

// The outline that marks a selected object, in NDC, for a viewer to stroke
// twice (a wide dark line, then a narrow light one). Closed outlines are convex
// and run counter-clockwise, and the last point does not repeat the first. A
// flat shape seen exactly edge on has only its two ends.
struct Outline
{
    std::vector<math::Vec2> points;
    bool closed{true};
    // Where a name tag goes: above the middle of the part inside the view for a
    // closed outline, the middle of a spring. Kept inside the view while any of
    // the outline is, so the tag of a large plane does not leave with its edge.
    math::Vec2 label{};
};

// The outline of one object:
//
//   sphere   the circle where sight lines graze it, which perspective turns
//            into an ellipse off the view axis
//   box      the convex hull of its projected corners
//   point    a disc one pixel outside the mark, or the circle of its ball when that
//            is larger
//   spring   the line itself, open
//   tank     and a lake, a main and a pipe: the convex hull of its two ends
//   plane    its drawn square
//
// each cut at the near plane. A sphere or box smaller than the minimum target,
// and every point, gets a disc at least that wide, so the mark is never lost.
//
// Nothing when the frame holds no such object, none of it is in front of the
// near plane, the eye is inside it (it has no outline from there), or the view
// or the object is not finite.
std::optional<Outline> outline(const Frame& frame, const PickView& view, PickKind kind,
                               std::size_t source);

// The bodies whose middle is in view, by their `source`, in one pass over the frame: to ask
// outline() of those alone where there can be very many.
std::vector<std::size_t> bodies_in_view(const Frame& frame, const PickView& view);

// Where the frame draws the centre of a body, for a camera that follows it.
// Nothing when the frame holds no such body, or not at a finite place.
std::optional<Vec3> body_center(const Frame& frame, std::size_t source);

// Where the world's x, y and z axes point as the camera sees them: unit vectors
// with x right, y up and z toward the viewer, for a corner axis marker. All
// zero for a camera without a view direction.
std::array<Vec3, 3> view_axes(const Camera& camera);
} // namespace malloy::view3d
