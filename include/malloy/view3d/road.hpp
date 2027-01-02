#pragma once

#include <cstddef>
#include <limits>

#include <malloy/cars/car_world.hpp>
#include <malloy/math/vec3.hpp>
#include <malloy/view3d/view3d.hpp>

namespace malloy::view3d
{
// Cars on their road, as a picture shows them (ADR 0024). To the simulation a car is a
// place on a line, so everything here but that place and the slope is a choice of the
// picture: how large a car is, how wide the road, and which lane a car is in. Cars pass
// through each other, and side by side two at one place can be told apart.
//
// The road starts at the origin, runs along x and climbs along z, as
// scenario::place_on_road() has it.
inline constexpr Vec3 shown_car{2.25, 0.9, 0.72}; // half of its length, width and height, m
inline constexpr Real lane_width = 3.5;
inline constexpr Real road_shoulder = 0.5;     // beyond the outer lanes, on each side
inline constexpr std::size_t most_lanes = 8;   // more cars than this share lanes

// Two, or one for each car up to the most.
std::size_t lanes(std::size_t cars);
// Half of the paved width.
Real road_half_width(std::size_t cars);
// How far to the left of the middle of the road a car is, by its place in the list. The
// first is in the right lane of the two in the middle.
Real car_side(std::size_t index, std::size_t cars);

// Which way is up from the road at a distance along it, and the turn of a car there.
struct RoadPlace
{
    Vec3 at{}; // in the middle of the road
    Vec3 along{1.0, 0.0, 0.0};
    Vec3 up{0.0, 0.0, 1.0};
    Quat turn{};
};
RoadPlace road_place(const cars::RoadProfile& road, Real position);
// The middle of a car as it is drawn.
Vec3 car_center(const cars::CarWorld& world, std::size_t index);

// A Box for each car, standing on the road in its lane, and a Patch of the road for each
// stretch. The level road before the first stretch and after the last is no object, so its
// source is `no_source`. It reaches as far as the view does.
inline constexpr std::size_t no_source = std::numeric_limits<std::size_t>::max();
Frame build_frame(const cars::CarWorld& world, const Bounds& view);
} // namespace malloy::view3d
