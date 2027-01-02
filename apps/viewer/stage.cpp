#include "stage.hpp"

#include <algorithm>
#include <cmath>
#include <optional>
#include <utility>

namespace viewer
{
namespace view3d = malloy::view3d;

namespace
{
constexpr double radians_per_pixel = 0.005;
constexpr double quarter_turn = 1.5707963267948966;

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
    for (const view3d::Tube& t : frame.tubes)
    {
        if (!view3d::is_subject(t.role))
        {
            add(t.a);
            add(t.b);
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
    a.covered = covered_;
    return a;
}

void Stage::fit(const view3d::Frame& frame, const ViewSize& size)
{
    view_ = view3d::fit_view(bounds_, angles(size));
    nearer_ = std::max(nearer_, view3d::room_to_close_in(frame, view_, size.aspect(), covered_));
    view_.distance *= nearer_;
}

void Stage::start(const view3d::Frame& first, const ViewSize& size,
                  const std::vector<malloy::scene::Id>& ids)
{
    bounds_ = view3d::fit_bounds(first);
    view_ = view3d::OrbitView{};
    nearer_ = 0.5;
    fit(first, size);
    following_ = false;
    choose_sizes(first, ids);
}

namespace
{
// The sizes of point_sizes() before they make room for each other.
std::vector<view3d::Real> wanted_sizes(view3d::Frame frame, view3d::Real radius)
{
    view3d::Real x = 0.0;
    for (view3d::Point& p : frame.points)
    {
        p.position = {x, 0.0, 0.0};
        x += radius;
    }
    return view3d::point_sizes(frame, radius);
}
} // namespace

void Stage::choose_sizes(const view3d::Frame& frame, const std::vector<malloy::scene::Id>& ids)
{
    sizes_ = view3d::point_sizes(frame, bounds_.radius);
    const std::vector<view3d::Real> wanted = wanted_sizes(frame, bounds_.radius);
    sized_.clear();
    for (const view3d::Point& p : frame.points)
    {
        if (p.source < ids.size())
        {
            sized_[ids[p.source]] = Sized{p.weight, sizes_[p.source], wanted[p.source]};
        }
    }
}

void Stage::resize_points(const view3d::Frame& frame, const std::vector<malloy::scene::Id>& ids)
{
    std::vector<view3d::Real> room = view3d::point_sizes(frame, bounds_.radius);
    const std::vector<view3d::Real> wanted = wanted_sizes(frame, bounds_.radius);
    const auto as_it_was = [&](const view3d::Point& p) -> const Sized* {
        const auto before = sized_.find(ids[p.source]);
        // Above a number of bodies none has a size. With fewer they can get one.
        const bool known = before != sized_.end() && before->second.weight == p.weight &&
                           (before->second.size > 0.0 || wanted[p.source] == 0.0);
        return known ? &before->second : nullptr;
    };
    // The sizes are parts of the heaviest one's, which may be another now. The heaviest of
    // those that are as they were says what the scale was.
    view3d::Real scale = 1.0;
    view3d::Real heaviest = -1.0;
    for (const view3d::Point& p : frame.points)
    {
        const Sized* const before = p.source < ids.size() ? as_it_was(p) : nullptr;
        if (before != nullptr && before->wanted > 0.0 && wanted[p.source] > 0.0 &&
            std::abs(p.weight) > heaviest)
        {
            heaviest = std::abs(p.weight);
            scale = before->wanted / wanted[p.source];
        }
    }
    std::map<malloy::scene::Id, Sized> now;
    for (const view3d::Point& p : frame.points)
    {
        if (p.source >= ids.size())
        {
            continue;
        }
        Sized mine{p.weight, 0.0, wanted[p.source] * scale};
        if (const Sized* const before = as_it_was(p))
        {
            mine = *before;
        }
        else
        {
            const bool crowded = room[p.source] < wanted[p.source];
            mine.size = crowded ? std::min(mine.wanted, room[p.source]) : mine.wanted;
        }
        room[p.source] = mine.size;
        now[ids[p.source]] = mine;
    }
    sizes_ = std::move(room);
    sized_ = std::move(now);
}

void Stage::size_points(view3d::Frame& frame) const
{
    if (!true_size_)
    {
        view3d::show_point_sizes(frame, sizes_);
    }
}

Look Stage::look_at(const view3d::Frame& frame, const ViewSize& size,
                    std::optional<std::size_t> followed)
{
    bounds_ = view3d::merge(bounds_, view3d::fit_bounds(frame));
    if (auto_fit_)
    {
        fit(frame, size);
    }
    if (following_)
    {
        const std::optional<view3d::Vec3> centre =
            followed ? view3d::body_center(frame, *followed) : std::nullopt;
        following_ = centre.has_value();
        view_.target = centre.value_or(view_.target);
    }
    view3d::Bounds scene = bounds_;
    if (const auto context = context_bounds(frame))
    {
        scene = view3d::merge(scene, *context);
    }
    Look look;
    look.camera = view3d::to_camera(view_, scene);
    look.camera.lift = covered_;
    look.aspect = size.aspect();
    look.viewport_height = size.height;
    look.point_pixels *= size.scale;
    return look;
}

void Stage::refit(const view3d::Frame& frame, const ViewSize& size,
                  const std::vector<malloy::scene::Id>& ids)
{
    following_ = false;
    bounds_ = view3d::fit_bounds(frame);
    nearer_ = 0.5;
    fit(frame, size);
    choose_sizes(frame, ids);
}

void Stage::toggle_auto_fit()
{
    auto_fit_ = !auto_fit_;
    following_ = following_ && !auto_fit_;
}

void Stage::toggle_follow()
{
    following_ = !following_;
    auto_fit_ = auto_fit_ && !following_;
}

void Stage::look_from(Angle angle)
{
    const view3d::OrbitView standard;
    switch (angle)
    {
    case Angle::Top: // y up on the screen
        view_.yaw = -quarter_turn;
        view_.pitch = view3d::pitch_limit;
        return;
    case Angle::Front: // along y, with x to the right
        view_.yaw = -quarter_turn;
        view_.pitch = 0.0;
        return;
    case Angle::Side: // along x, with y to the right
        view_.yaw = 0.0;
        view_.pitch = 0.0;
        return;
    case Angle::Angled:
        view_.yaw = standard.yaw;
        view_.pitch = standard.pitch;
        return;
    }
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
    following_ = false;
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
