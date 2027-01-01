#include "stage.hpp"

#include <optional>

namespace viewer
{
namespace view3d = malloy::view3d;

namespace
{
constexpr double radians_per_pixel = 0.005;

// The bounding sphere of what a frame draws but does not frame (ground,
// walls, field arrows), so the clip planes never cut the context off. It goes
// through the render model's own fit_bounds by presenting the context as
// points; the camera FIT still ignores it.
std::optional<view3d::Bounds> context_bounds(const view3d::Frame& frame)
{
    view3d::Frame context;
    const auto add = [&context](const view3d::Vec3& p) {
        context.points.push_back(view3d::Point{p, 0.0, 0, view3d::Role::Mass});
    };
    for (const view3d::Segment& s : frame.segments)
    {
        if (!view3d::is_subject(s.role))
        {
            add(s.a);
            add(s.b);
        }
    }
    for (const view3d::Patch& p : frame.patches)
    {
        for (const view3d::Vec3& c : p.corners)
        {
            add(c);
        }
    }
    for (const view3d::Arrow& a : frame.arrows)
    {
        add(a.origin);
        add(a.tip);
    }
    if (context.points.empty())
    {
        return std::nullopt;
    }
    return view3d::fit_bounds(context);
}
} // namespace

view3d::ViewAngles Stage::angles(const ViewSize& size) const
{
    view3d::ViewAngles a;
    a.yaw = view_.yaw;
    a.pitch = view_.pitch;
    a.aspect = size.aspect();
    return a;
}

void Stage::start(const view3d::Frame& first, const ViewSize& size)
{
    bounds_ = view3d::fit_bounds(first);
    view_ = view3d::OrbitView{};
    view_ = view3d::fit_view(bounds_, angles(size));
}

Look Stage::look_at(const view3d::Frame& frame, const ViewSize& size)
{
    bounds_ = view3d::merge(bounds_, view3d::fit_bounds(frame));
    if (auto_fit_)
    {
        view_ = view3d::fit_view(bounds_, angles(size));
    }
    view3d::Bounds scene = bounds_;
    if (const auto context = context_bounds(frame))
    {
        scene = view3d::merge(scene, *context);
    }
    Look look;
    look.camera = view3d::to_camera(view_, scene);
    look.aspect = size.aspect();
    look.viewport_height = size.height;
    look.point_pixels *= size.scale;
    return look;
}

void Stage::refit(const view3d::Frame& frame, const ViewSize& size)
{
    bounds_ = view3d::fit_bounds(frame);
    view_ = view3d::fit_view(bounds_, angles(size));
}

void Stage::orbit(double yaw_pixels, double pitch_pixels)
{
    view3d::orbit(view_, yaw_pixels, pitch_pixels, radians_per_pixel);
}

void Stage::orbit_by(double yaw, double pitch)
{
    view3d::orbit(view_, yaw, pitch, 1.0);
}

void Stage::pan(double dx, double dy, const ViewSize& size)
{
    auto_fit_ = false;
    view3d::pan(view_, dx, dy, size.height / size.scale);
}

void Stage::zoom(double steps)
{
    auto_fit_ = false;
    view3d::zoom(view_, steps, 1e-3 * bounds_.radius, 1e3 * bounds_.radius);
}

view3d::PickView pick_view(const Look& look, const ViewSize& size)
{
    view3d::PickView view;
    view.camera = look.camera;
    view.aspect = look.aspect;
    view.viewport_height_pixels = look.viewport_height / size.scale;
    view.point_pixels = look.point_pixels / size.scale;
    return view;
}
} // namespace viewer
