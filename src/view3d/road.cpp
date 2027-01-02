#include <malloy/view3d/road.hpp>

#include <algorithm>
#include <cmath>
#include <vector>

#include <malloy/cars/road.hpp>
#include <malloy/math/quat.hpp>

namespace malloy::view3d
{
namespace
{
constexpr Real least_level = 200.0; // m of level road at each end

Patch stretch_patch(const cars::RoadProfile::Piece& piece, Real from, Real to, Real half_width,
                    std::size_t source)
{
    const Real half = (to - from) * Real{0.5};
    const Real middle = from + half - piece.start;
    Patch patch;
    patch.role = Role::Road;
    patch.source = source;
    patch.u = Vec3{piece.slope.cosine, 0.0, piece.slope.sine};
    patch.v = Vec3{0.0, 1.0, 0.0};
    patch.normal = Vec3{-piece.slope.sine, 0.0, piece.slope.cosine};
    patch.center = Vec3{piece.run, 0.0, piece.height} + patch.u * middle;
    patch.offset = math::dot(patch.normal, patch.center);
    patch.half_size = half;
    patch.half_across = half_width;
    const Vec3 along = patch.u * half;
    const Vec3 across = patch.v * half_width;
    patch.corners = {patch.center - along - across, patch.center + along - across,
                     patch.center + along + across, patch.center - along + across};
    return patch;
}

bool finite_patch(const Patch& p)
{
    return math::is_finite(p.center) && math::is_finite(p.offset) &&
           std::all_of(p.corners.begin(), p.corners.end(),
                       [](const Vec3& c) { return math::is_finite(c); });
}
} // namespace

std::size_t lanes(std::size_t cars)
{
    return std::clamp<std::size_t>(cars, 2, most_lanes);
}

Real road_half_width(std::size_t cars)
{
    return static_cast<Real>(lanes(cars)) * lane_width * Real{0.5} + road_shoulder;
}

Real car_side(std::size_t index, std::size_t cars)
{
    // From the middle outward, right and left in turn. With an odd number of lanes one of
    // them is the middle.
    const std::size_t count = lanes(cars);
    const std::size_t place = index % count;
    const Real first = count % 2 == 0 ? Real{0.5} : Real{0};
    const Real out = count % 2 == 0 ? static_cast<Real>(place / 2) + first
                                    : static_cast<Real>((place + 1) / 2);
    const bool right = place % 2 == 0;
    return (right ? -out : out) * lane_width;
}

RoadPlace road_place(const cars::RoadProfile& road, Real position)
{
    const cars::Slope slope = road.pieces()[road.index(position)].slope;
    RoadPlace place;
    place.at = Vec3{road.run(position), 0.0, road.height(position)};
    place.along = Vec3{slope.cosine, 0.0, slope.sine};
    place.up = Vec3{-slope.sine, 0.0, slope.cosine};
    // Nose up is a turn about y the other way.
    place.turn = math::from_axis_angle(Vec3{0.0, 1.0, 0.0}, -std::atan2(slope.sine, slope.cosine));
    return place;
}

Vec3 car_center(const cars::CarWorld& world, std::size_t index)
{
    const RoadPlace place = road_place(world.road(), world.cars()[index].position);
    return place.at + Vec3{0.0, car_side(index, world.cars().size()), 0.0} +
           place.up * shown_car.z;
}

Frame build_frame(const cars::CarWorld& world, const Bounds& view)
{
    Frame frame;
    frame.tick = world.tick_count();
    frame.time = world.elapsed_time();
    const std::vector<cars::Car>& all = world.cars();
    for (std::size_t i = 0; i < all.size(); ++i)
    {
        const RoadPlace place = road_place(world.road(), all[i].position);
        const Vec3 center = car_center(world, i);
        const Box box{center, place.turn, shown_car, box_corners(center, place.turn, shown_car),
                      i,      Role::Body};
        if (!std::all_of(box.corners.begin(), box.corners.end(),
                         [](const Vec3& c) { return math::is_finite(c); }))
        {
            ++frame.dropped;
            continue;
        }
        frame.boxes.push_back(box);
    }

    const std::vector<cars::RoadProfile::Piece>& pieces = world.road().pieces();
    const Real half_width = road_half_width(all.size());
    const Real reach = Real{2} * view.radius + least_level;
    for (std::size_t i = 0; i < pieces.size(); ++i)
    {
        const bool before = i == 0;
        const bool after = i + 1 == pieces.size();
        // A piece of level road is as long as it is wide of its start.
        const Real from = before ? std::min(pieces[i].start, view.center.x) - reach
                                 : pieces[i].start;
        const Real to = before  ? pieces[1].start
                        : after ? pieces[i].start +
                                      std::max(view.center.x - pieces[i].run, Real{0}) + reach
                                : pieces[i + 1].start;
        const Patch patch =
            stretch_patch(pieces[i], from, to, half_width, before || after ? no_source : i - 1);
        if (!finite_patch(patch))
        {
            ++frame.dropped;
            continue;
        }
        frame.patches.push_back(patch);
    }
    return frame;
}
} // namespace malloy::view3d
