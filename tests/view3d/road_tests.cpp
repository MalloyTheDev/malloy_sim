#include <malloy/view3d/road.hpp>

#include <malloy/cars/car_world.hpp>
#include <malloy/math/quat.hpp>
#include <malloy/view3d/mesh.hpp>
#include <malloy/view3d/pick.hpp>

#include <test_check.hpp>

#include <cmath>
#include <iostream>
#include <set>
#include <vector>

// Cars on their road as a frame (ADR 0024). Where a car is comes from the road; the lanes,
// the sizes and how far the level road reaches are the picture's own.

int test_roads();

namespace
{
using namespace malloy::view3d;
namespace cars = malloy::cars;
using malloy::math::Real;
using malloy::math::Vec3;

cars::CarWorld on_hills(const std::vector<Real>& positions)
{
    std::vector<cars::Car> all;
    for (const Real position : positions)
    {
        cars::Car car;
        car.position = position;
        car.mass = 1000.0;
        all.push_back(car);
    }
    return cars::CarWorld{{0.01}, {9.8, {{100.0, 0.0}, {200.0, 0.1}, {50.0, -0.2}}}, all};
}

int test_lanes()
{
    MALLOY_CHECK_EQ(lanes(0), std::size_t{2});
    MALLOY_CHECK_EQ(lanes(1), std::size_t{2});
    MALLOY_CHECK_EQ(lanes(5), std::size_t{5});
    MALLOY_CHECK_EQ(lanes(100), most_lanes);
    MALLOY_CHECK_NEAR(car_side(0, 1), -1.75, 1e-15); // in the right lane
    for (std::size_t count = 1; count <= most_lanes; ++count)
    {
        std::set<Real> taken;
        for (std::size_t i = 0; i < count; ++i)
        {
            const Real side = car_side(i, count);
            taken.insert(side);
            MALLOY_CHECK_TRUE(std::abs(side) + shown_car.y < road_half_width(count));
        }
        MALLOY_CHECK_EQ(taken.size(), count); // one to a lane
    }
    return 0;
}

int test_frame()
{
    const cars::CarWorld world = on_hills({-20.0, 40.0, 200.0, 340.0, 900.0});
    MALLOY_CHECK_TRUE(world.validate() == malloy::sim_core::StepStatus::Ok);
    const Frame frame = build_frame(world, Bounds{{300.0, 0.0, 10.0}, 400.0});
    MALLOY_CHECK_TRUE(is_finite(frame) && frame.dropped == 0);
    MALLOY_CHECK_EQ(frame.boxes.size(), std::size_t{5});
    for (const Box& box : frame.boxes)
    {
        // Its wheels are on the road: the middle of its floor is where the road is, and the
        // floor lies along the slope.
        const Real position = world.cars()[box.source].position;
        const Vec3 floor = (box.corners[0] + box.corners[1] + box.corners[2] + box.corners[3]) * 0.25;
        MALLOY_CHECK_NEAR(floor.x, world.road().run(position), 1e-9);
        MALLOY_CHECK_NEAR(floor.z, world.road().height(position), 1e-9);
        MALLOY_CHECK_NEAR(floor.y, car_side(box.source, 5), 1e-12);
        const Vec3 along = box.corners[1] - box.corners[0];
        MALLOY_CHECK_NEAR(along.z / along.x, world.road().grade(position), 1e-12);
        MALLOY_CHECK_NEAR(malloy::math::distance(box.center, car_center(world, box.source)), 0.0,
                          1e-12);
    }

    // The road is in one piece, and only the stretches are objects.
    MALLOY_CHECK_EQ(frame.patches.size(), std::size_t{5});
    for (std::size_t i = 0; i < frame.patches.size(); ++i)
    {
        const Patch& piece = frame.patches[i];
        MALLOY_CHECK_TRUE(piece.role == Role::Road);
        MALLOY_CHECK_EQ(piece.source, i == 0 || i == 4 ? no_source : i - 1);
        MALLOY_CHECK_TRUE(patch_grid(piece).empty());
        MALLOY_CHECK_NEAR(malloy::math::dot(piece.normal, piece.corners[2]), piece.offset, 1e-9);
        if (i > 0)
        {
            MALLOY_CHECK_NEAR(malloy::math::distance(frame.patches[i - 1].corners[1],
                                                     piece.corners[0]),
                              0.0, 1e-9);
        }
    }
    // As far as the view goes, on both sides, and past the car that has gone farthest.
    MALLOY_CHECK_TRUE(frame.patches.front().corners[0].x <= -500.0);
    MALLOY_CHECK_TRUE(frame.patches.back().corners[1].x >= 1100.0);

    // The camera is fitted to the cars and not to the road.
    const Bounds fit = fit_bounds(build_frame(on_hills({40.0}), Bounds{}));
    MALLOY_CHECK_TRUE(fit.radius < 3.0);

    // A road without stretches is level both ways.
    const cars::CarWorld level{{0.01}, {}, {cars::Car{}}};
    const Frame flat = build_frame(level, Bounds{});
    MALLOY_CHECK_EQ(flat.patches.size(), std::size_t{2});
    MALLOY_CHECK_NEAR(flat.patches[0].corners[1].x, flat.patches[1].corners[0].x, 1e-12);
    return 0;
}

// A click on a car takes the car, one on a stretch the stretch, and one beside the road
// nothing, though a square as long as the stretch would reach there.
int test_clicks()
{
    const cars::CarWorld world = on_hills({40.0});
    const Frame frame = build_frame(world, Bounds{{40.0, 0.0, 0.0}, 50.0});
    PickView view;
    view.camera.target = Vec3{60.0, 0.0, 0.0};
    view.camera.position = Vec3{60.0, -30.0, 25.0};
    view.camera.near_plane = 0.1;
    view.camera.far_plane = 1000.0;
    const auto at = [&](const Vec3& place) {
        const Vec3 seen = project(view.camera, view.aspect, place);
        return pick(frame, view, seen.x, seen.y);
    };
    const auto car = at(car_center(world, 0));
    MALLOY_CHECK_TRUE(car && car->kind == PickKind::Body && car->source == 0);
    const auto stretch = at(Vec3{70.0, 1.0, 0.0});
    MALLOY_CHECK_TRUE(stretch && stretch->kind == PickKind::Plane && stretch->source == 0);
    MALLOY_CHECK_FALSE(at(Vec3{70.0, 9.0, 0.0}));
    const auto before = at(Vec3{-5.0, 1.0, 0.0});
    MALLOY_CHECK_TRUE(before && before->source == no_source);
    return 0;
}
} // namespace

int test_roads()
{
    return test_lanes() != 0 || test_frame() != 0 || test_clicks() != 0 ? 1 : 0;
}
