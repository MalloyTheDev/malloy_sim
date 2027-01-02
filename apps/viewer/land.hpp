#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

#include <malloy/cars/car_world.hpp>
#include <malloy/math/vec3.hpp>
#include <malloy/view3d/view3d.hpp>

// The land that a road goes through, and the car that stands on it (docs/12, section 11).
// The road is the simulation's: where it goes and how it climbs. The rest is for show and
// nothing in a run knows of it: the hills beside the road, the trees, the rail and the lamps,
// and what a car looks like. Triangles as plain data, with no window and no graphics card.
namespace viewer
{
// Vertices as they are made, before they go to the graphics card.
struct Shape
{
    std::vector<float> places;
    std::vector<float> normals;
    std::vector<float> marks; // two numbers for each that its shader asks for, or none
    std::vector<unsigned short> indices;
};

struct Tree
{
    float x{0.0F}; // m, from the base of its land
    float y{0.0F};
    float z{0.0F};
    float height{8.0F};
    float turn{0.0F};
    float shade{0.5F}; // 0 to 1, of its green
};

// A few kilometers of it, measured in meters from `base`, so that float is exact enough.
struct Land
{
    std::uint64_t made{0}; // another number whenever it has been made again
    malloy::math::Vec3 base{};
    Shape ground;   // marks: how far from the edge of the road, and which side of it
    Shape road;     // marks: along the road and across it
    Shape fittings; // the rail and the lamps
    std::vector<Tree> trees;
    double half_width{4.0}; // of the road
    double reach{1600.0};   // how far it goes from the middle, each way
    std::size_t lanes{2};
};

// The land round the place that is looked at, farther from farther away. The same place in
// the world has the same hills and trees whenever it is made.
class Landscape
{
public:
    const Land& round(const malloy::cars::CarWorld& world, const malloy::view3d::Camera& camera);

    // How high the land or the road is at a place of the land that was made last.
    double height(const malloy::cars::CarWorld& world, double x, double y) const;

private:
    Land land_;
    double center_{0.0};
    std::vector<malloy::cars::Stretch> stretches_;
    std::vector<double> along_; // where the land that was made last has its places
    std::vector<double> across_;
};

// A car in meters: x forward, z up, and the ground at z = 0 under its middle. It has the
// size that view3d::shown_car says.
Shape car_shape();
// A wheel of radius 1 and half width 1, turning about y.
Shape wheel_shape();
inline constexpr float wheel_radius = 0.335F;
inline constexpr float wheel_half_width = 0.115F;
inline constexpr float front_axle = 1.36F; // from the middle of the car
inline constexpr float rear_axle = -1.33F;
inline constexpr float wheel_side = 0.755F;

// A tree of height 1 that stands at the origin: what is green of it, and its trunk.
Shape crown_shape(bool near);
Shape trunk_shape();
} // namespace viewer
