#pragma once

#include <cstddef>
#include <map>
#include <optional>
#include <vector>

#include <malloy/math/vec2.hpp>
#include <malloy/scene/scene.hpp>
#include <malloy/view3d/pick.hpp>
#include <malloy/view3d/view3d.hpp>

#include "picture.hpp"

// How the scene is being looked at: the camera a person moves, the bounds it
// fits, and auto-fit. No window and no toolkit: it is handed sizes and
// movements, and hands back a Look.
namespace viewer
{
// The size of the 3D view: in window pixels, which the picture is drawn in, and
// the number of those to one logical pixel, which a person's aim and the size
// of a marker are measured in.
struct ViewSize
{
    double width{1280.0};
    double height{720.0};
    double scale{1.0};

    double aspect() const { return height > 0.0 ? width / height : 16.0 / 9.0; }
};

// The standard views: along an axis of the world, and the one a run starts with.
enum class Angle
{
    Top,
    Front,
    Side,
    Angled,
};

class Stage
{
public:
    // The default view of a run's first frame, which must be built with empty
    // bounds so the fit is the bodies' own. `ids` are its bodies' lasting numbers, for
    // resize_points().
    void start(const malloy::view3d::Frame& first, const ViewSize& size,
               const std::vector<malloy::scene::Id>& ids = {});

    // Before each picture: the bounds grow to hold the frame, and the camera
    // follows them under auto-fit. While a body is followed the camera looks at
    // it instead, from the same side and as near as it was; `followed` is the
    // body, and without one, or when the frame does not hold it, following
    // ends. Returns how to draw it.
    Look look_at(const malloy::view3d::Frame& frame, const ViewSize& size,
                 std::optional<std::size_t> followed = std::nullopt);

    // The bounds a frame is built with: they set the size of the ground and of
    // the field arrows.
    const malloy::view3d::Bounds& bounds() const { return bounds_; }

    // The sizes points are shown with. They are chosen when a run starts, when the view
    // is fitted again and when something is changed, and not while the run goes on, so that
    // nothing seems to swell or shrink. At true size a point is only a mark.
    void size_points(malloy::view3d::Frame& frame) const;
    // Something was changed. Only what has another mass, or is new, gets another size, on
    // the scale the rest have. `ids` are the lasting numbers of the frame's bodies.
    void resize_points(const malloy::view3d::Frame& frame,
                       const std::vector<malloy::scene::Id>& ids);
    bool true_size() const { return true_size_; }
    void set_true_size(bool on) { true_size_ = on; }

    // The share of the view's height, from below, that the shelf lies over. The scene is
    // shown in the rest.
    void set_covered(double part) { covered_ = part; }
    malloy::view3d::Vec3 middle() const { return view_.target; } // what it looks at

    // The camera controls. Movements are in logical pixels, angles in radians.
    // Panning and zooming take the camera from auto-fit; orbiting does not. Only
    // one thing decides where the camera looks: following takes it from
    // auto-fit, and auto-fit, a refit and a pan end following.
    void refit(const malloy::view3d::Frame& frame, const ViewSize& size,
               const std::vector<malloy::scene::Id>& ids = {});
    void toggle_auto_fit();
    bool auto_fit() const { return auto_fit_; }
    void toggle_follow();
    bool following() const { return following_; }
    void look_from(Angle angle);
    void orbit(double yaw_pixels, double pitch_pixels);
    void orbit_by(double yaw, double pitch);
    void pan(double dx, double dy, const ViewSize& size);
    void zoom(double steps);

private:
    malloy::view3d::ViewAngles angles(const ViewSize& size) const;
    void fit(const malloy::view3d::Frame& frame, const ViewSize& size);

    malloy::view3d::Bounds bounds_{};
    malloy::view3d::OrbitView view_{};
    bool auto_fit_{true};
    double nearer_{0.5}; // room_to_close_in(), which only ever grows while a run goes on
    bool following_{false};
    void choose_sizes(const malloy::view3d::Frame& frame,
                      const std::vector<malloy::scene::Id>& ids);
    struct Sized
    {
        malloy::view3d::Real weight{0.0};
        malloy::view3d::Real size{0.0};
        malloy::view3d::Real wanted{0.0}; // with no other near it
    };
    std::vector<malloy::view3d::Real> sizes_; // of the points, by body
    std::map<malloy::scene::Id, Sized> sized_; // when they were last chosen or changed
    bool true_size_{false};
    double covered_{0.0};
};

// What a click is measured against: the same camera and marker size as the
// picture, in logical pixels.
malloy::view3d::PickView pick_view(const Look& look, const ViewSize& size);
} // namespace viewer
