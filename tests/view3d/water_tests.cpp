#include <malloy/view3d/water.hpp>

#include <malloy/math/quat.hpp>
#include <malloy/pipes/measures.hpp>
#include <malloy/pipes/pipe_world.hpp>
#include <malloy/view3d/mesh.hpp>
#include <malloy/view3d/pick.hpp>
#include <malloy/view3d/road.hpp>

#include <test_check.hpp>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <vector>

// Tanks and pipes as a frame (ADR 0026). Heights, depths and how far the water has come are
// the world's. The rest is the picture's own.

int test_water();

namespace
{
using namespace malloy::view3d;
namespace pipes = malloy::pipes;
using malloy::math::Real;
using malloy::math::Vec2;
using malloy::math::Vec3;

constexpr Real pi = 3.14159265358979323846;
const Bounds near_by{{1.0, 0.0, 1.0}, 3.0};

pipes::Vessel tank(Real floor, Real area, Real height, Real level)
{
    return {pipes::VesselKind::Tank, floor, area, height, level, 0.0};
}
pipes::Vessel lake(Real surface)
{
    return {pipes::VesselKind::Lake, surface, 0.0, 0.0, 0.0, 0.0};
}
pipes::Vessel junction(Real height)
{
    return {pipes::VesselKind::Junction, height, 0.0, 0.0, 0.0, 0.0};
}
pipes::Pipe joined(std::size_t from, std::size_t to, Real length, Real diameter)
{
    pipes::Pipe pipe;
    pipe.from = {from, 0.0};
    pipe.to = {to, 0.0};
    pipe.length = length;
    pipe.diameter = diameter;
    return pipe;
}

pipes::PipeWorld world_of(std::vector<pipes::Vessel> vessels, std::vector<pipes::Pipe> all)
{
    return pipes::PipeWorld{{0.01}, {}, std::move(vessels), std::move(all)};
}

bool is_mains(const pipes::PipeWorld& world, std::size_t vessel)
{
    return pipes::is_main(world.vessels(), world.pipes(), vessel);
}
Real mouth_depth(const pipes::PipeWorld& world, std::size_t vessel)
{
    return pipes::mouth_depth(world.vessels(), world.pipes(), vessel);
}

std::vector<Tube> of(const Frame& frame, Role role)
{
    std::vector<Tube> out;
    std::copy_if(frame.tubes.begin(), frame.tubes.end(), std::back_inserter(out),
                 [role](const Tube& t) { return t.role == role; });
    return out;
}

Real floor_of(const Frame& frame) { return frame.patches.at(0).offset; }

// Two tanks and a pipe: everything is where the world has it.
int test_tanks()
{
    const pipes::PipeWorld world =
        world_of({tank(0.0, 1.0, 2.5, 2.0), tank(1.0, 0.5, 2.0, 0.4)}, {joined(0, 1, 5.0, 0.05)});
    MALLOY_CHECK_TRUE(world.validate() == malloy::sim_core::StepStatus::Ok);
    const Frame frame = build_frame(world, {{0.0, 0.0}, {5.0, 0.0}}, near_by);
    MALLOY_CHECK_TRUE(is_finite(frame) && frame.dropped == 0);

    const std::vector<Tube> walls = of(frame, Role::Tank);
    const std::vector<Tube> water = of(frame, Role::Water);
    MALLOY_CHECK_EQ(walls.size(), std::size_t{2});
    MALLOY_CHECK_EQ(water.size(), std::size_t{2});
    for (std::size_t i = 0; i < 2; ++i)
    {
        const pipes::Vessel& vessel = world.vessels()[i];
        MALLOY_CHECK_EQ(walls[i].source, i);
        MALLOY_CHECK_NEAR(pi * walls[i].radius * walls[i].radius, vessel.area, 1e-12);
        MALLOY_CHECK_NEAR(walls[i].a.z, vessel.elevation, 1e-15);
        MALLOY_CHECK_NEAR(walls[i].b.z, vessel.elevation + vessel.height, 1e-15);
        MALLOY_CHECK_NEAR(water[i].b.z, vessel.surface(), 1e-15);
        MALLOY_CHECK_TRUE(water[i].radius < walls[i].radius);
    }
    // The pipe goes from the one wall to the other, and the bottom of it is on the floor.
    const std::vector<Tube> pipe = of(frame, Role::Pipe);
    MALLOY_CHECK_EQ(pipe.size(), std::size_t{1});
    MALLOY_CHECK_NEAR(pipe[0].radius, 0.025, 1e-15);
    MALLOY_CHECK_NEAR(pipe[0].a.x, walls[0].radius, 1e-12);
    MALLOY_CHECK_NEAR(pipe[0].b.x, 5.0 - walls[1].radius, 1e-12);
    MALLOY_CHECK_NEAR(pipe[0].a.z, 0.025, 1e-12);
    MALLOY_CHECK_NEAR(pipe[0].b.z, 1.025, 1e-12);
    // The second stands on four legs, and the first on the floor.
    const std::vector<Tube> legs = of(frame, Role::Stand);
    MALLOY_CHECK_EQ(legs.size(), std::size_t{4});
    MALLOY_CHECK_EQ(floor_of(frame), 0.0);
    MALLOY_CHECK_EQ(frame.patches[0].source, no_source);
    for (const Tube& leg : legs)
    {
        MALLOY_CHECK_EQ(leg.source, std::size_t{1});
        MALLOY_CHECK_NEAR(leg.a.z, 0.0, 1e-15);
        MALLOY_CHECK_NEAR(leg.b.z, 1.0, 1e-15);
    }
    MALLOY_CHECK_TRUE(of(frame, Role::Flow).empty()); // nothing has moved
    MALLOY_CHECK_FALSE(is_subject(Role::Stand));
    MALLOY_CHECK_TRUE(is_subject(Role::Tank) && is_subject(Role::Pipe));

    // What stands over the rim is not drawn over it, and an empty tank has no water.
    const Frame full = build_frame(
        world_of({tank(0.0, 1.0, 1.0, 1.5), tank(0.0, 1.0, 1.0, 0.0)}, {}), {{}, {3.0, 0.0}}, near_by);
    MALLOY_CHECK_EQ(of(full, Role::Water).size(), std::size_t{1});
    MALLOY_CHECK_NEAR(of(full, Role::Water)[0].b.z, 1.0, 1e-15);

    // From far away a pipe is drawn wider than it is, and its world is not touched.
    const Frame far = build_frame(world, {{0.0, 0.0}, {5.0, 0.0}}, Bounds{{}, 100.0});
    MALLOY_CHECK_NEAR(of(far, Role::Pipe)[0].radius, 0.6, 1e-12);
    MALLOY_CHECK_EQ(world.pipes()[0].diameter, 0.05);
    return 0;
}

// The marks in a pipe have come as far as the water.
int test_flow()
{
    pipes::PipeWorld world =
        world_of({tank(0.0, 1.0, 2.5, 2.0), tank(0.0, 0.5, 2.0, 0.4)}, {joined(0, 1, 5.0, 0.05)});
    for (int i = 0; i < 50; ++i)
    {
        MALLOY_CHECK_TRUE(world.step().ok());
    }
    const std::vector<Vec2> places{{0.0, 0.0}, {5.0, 0.0}};
    const std::vector<Tube> before = of(build_frame(world, places, near_by), Role::Flow);
    const Real gone = world.pipe_tallies()[0].volume;
    MALLOY_CHECK_TRUE(world.step().ok());
    const Real by = (world.pipe_tallies()[0].volume - gone) / world.pipes()[0].bore();
    const std::vector<Tube> after = of(build_frame(world, places, near_by), Role::Flow);
    MALLOY_CHECK_TRUE(before.size() >= 3 && by > 0.0);
    // Each goes on by as much, and it points the way the water goes.
    const std::size_t same = after.size() == before.size() ? 0 : 1;
    MALLOY_CHECK_NEAR(after[same].a.x - before[0].a.x, by, 1e-9);
    MALLOY_CHECK_TRUE(after[0].b.x > after[0].a.x && after[0].end_radius == 0.0);
    MALLOY_CHECK_TRUE(after[0].radius > of(build_frame(world, places, near_by), Role::Pipe)[0].radius);

    // And back when it runs back.
    pipes::PipeWorld back =
        world_of({tank(0.0, 0.5, 2.0, 0.4), tank(0.0, 1.0, 2.5, 2.0)}, {joined(0, 1, 5.0, 0.05)});
    for (int i = 0; i < 50; ++i)
    {
        MALLOY_CHECK_TRUE(back.step().ok());
    }
    const std::vector<Tube> marks = of(build_frame(back, places, near_by), Role::Flow);
    MALLOY_CHECK_FALSE(marks.empty());
    MALLOY_CHECK_TRUE(marks[0].b.x < marks[0].a.x && marks[0].end_radius == 0.0);
    return 0;
}

// A jet begins at the mouth with the speed the library gives, and falls as far as a thing does.
int test_jet()
{
    std::vector<pipes::Vessel> barrel{tank(0.0, 0.28, 1.0, 0.9)};
    pipes::PipeWorld world = world_of(barrel, {pipes::drill(barrel, 0, 0.0, 0.012)});
    const Frame still = build_frame(world, {{0.0, 0.0}}, near_by);
    MALLOY_CHECK_TRUE(of(still, Role::Jet).empty());
    // It is put up a little, so that the water has some way to fall.
    MALLOY_CHECK_NEAR(floor_of(still), of(still, Role::Pipe)[0].b.z -
                                           of(still, Role::Pipe)[0].radius - 0.3, 1e-12);
    for (int i = 0; i < 100; ++i)
    {
        MALLOY_CHECK_TRUE(world.step().ok());
    }
    const Frame frame = build_frame(world, {{0.0, 0.0}}, near_by);
    const std::vector<Tube> jet = of(frame, Role::Jet);
    MALLOY_CHECK_EQ(jet.size(), std::size_t{10});
    const Vec3 from = jet.front().a;
    const Vec3 to = jet.back().b;
    MALLOY_CHECK_NEAR(malloy::math::distance(from, of(frame, Role::Pipe)[0].b), 0.0, 1e-12);
    MALLOY_CHECK_NEAR(to.z, floor_of(frame), 1e-9);
    const Real speed = pipes::jet_speed(world.pipes()[0], world.pipes()[0].flow);
    const Real time = std::sqrt(2.0 * (from.z - to.z) / world.pipe_settings().gravity);
    MALLOY_CHECK_NEAR(std::hypot(to.x - from.x, to.y - from.y), speed * time, 1e-9);
    for (std::size_t i = 1; i < jet.size(); ++i)
    {
        MALLOY_CHECK_EQ(malloy::math::distance(jet[i].a, jet[i - 1].b), 0.0);
    }

    // Two more taps on it do not lie on each other, and a shut one has a wheel and no jet.
    pipes::Pipe shut = pipes::drill(barrel, 0, 0.5, 0.012);
    shut.opening = 0.0;
    pipes::PipeWorld three = world_of(barrel, {pipes::drill(barrel, 0, 0.5, 0.012), shut,
                                               pipes::drill(barrel, 0, 0.5, 0.012)});
    for (int i = 0; i < 20; ++i)
    {
        MALLOY_CHECK_TRUE(three.step().ok());
    }
    const Frame all = build_frame(three, {{0.0, 0.0}}, near_by);
    const std::vector<Tube> taps = of(all, Role::Pipe);
    MALLOY_CHECK_EQ(taps.size(), std::size_t{3});
    MALLOY_CHECK_TRUE(malloy::math::distance(taps[0].b, taps[1].b) > 0.1);
    MALLOY_CHECK_TRUE(malloy::math::distance(taps[0].b, taps[2].b) > 0.1);
    MALLOY_CHECK_TRUE(malloy::math::distance(taps[1].b, taps[2].b) > 0.1);
    MALLOY_CHECK_FALSE(of(all, Role::Jet).empty());
    for (const Tube& piece : of(all, Role::Jet))
    {
        MALLOY_CHECK_TRUE(piece.source != 1);
    }
    for (const Tube& piece : of(all, Role::Valve))
    {
        MALLOY_CHECK_EQ(piece.source, std::size_t{1});
    }
    MALLOY_CHECK_EQ(of(all, Role::Valve).size(), std::size_t{2});
    return 0;
}

// A lake has a bed under its deepest mouth, and a high one is the main of a town.
int test_lakes()
{
    pipes::Pipe up = joined(0, 1, 200.0, 0.1);
    up.from.height = -2.0;
    pipes::fit_pump(up, 40.0, 0.015);
    const pipes::PipeWorld tower = world_of({lake(0.0), tank(30.0, 12.0, 5.0, 0.5)}, {up});
    MALLOY_CHECK_FALSE(is_mains(tower, 0));
    MALLOY_CHECK_FALSE(is_mains(tower, 1));
    MALLOY_CHECK_NEAR(mouth_depth(tower, 0), 2.0, 1e-15);
    const Frame frame = build_frame(tower, {{0.0, 0.0}, {60.0, 0.0}}, Bounds{{}, 35.0});
    const std::vector<Tube> water = of(frame, Role::Lake);
    MALLOY_CHECK_EQ(water.size(), std::size_t{1});
    MALLOY_CHECK_NEAR(water[0].b.z, 0.0, 1e-15);
    MALLOY_CHECK_TRUE(water[0].a.z < -2.0);
    MALLOY_CHECK_NEAR(floor_of(frame), water[0].a.z, 1e-15);
    const Tube pipe = of(frame, Role::Pipe)[0];
    MALLOY_CHECK_NEAR(pipe.a.z, -2.0, 1e-12);
    MALLOY_CHECK_TRUE(pipe.a.x < water[0].radius); // its mouth is in the water
    MALLOY_CHECK_EQ(of(frame, Role::Pump).size(), std::size_t{1});
    MALLOY_CHECK_EQ(of(frame, Role::Motor).size(), std::size_t{1});

    const pipes::PipeWorld house =
        world_of({lake(41.0), junction(1.0)}, {joined(0, 1, 20.0, 0.025)});
    MALLOY_CHECK_TRUE(is_mains(house, 0));
    MALLOY_CHECK_NEAR(mouth_depth(house, 0), 41.0, 1e-15);
    MALLOY_CHECK_NEAR(to_shown(house, 0).z, -41.0, 1e-15);
    const Frame street = build_frame(house, {{-20.0, 0.0}, {0.0, 0.0}}, Bounds{{}, 12.0});
    MALLOY_CHECK_TRUE(of(street, Role::Lake).empty());
    const Tube mains = of(street, Role::Mains).at(0);
    MALLOY_CHECK_NEAR((mains.a.z + mains.b.z) / 2.0, 0.0, 1e-12); // in the ground, and not 41 m up
    MALLOY_CHECK_NEAR(mains.a.x, mains.b.x, 1e-12);               // across the pipe
    MALLOY_CHECK_EQ(street.spheres.size(), std::size_t{1});
    MALLOY_CHECK_TRUE(street.spheres[0].role == Role::Junction);
    MALLOY_CHECK_NEAR(street.spheres[0].center.z, 1.0, 1e-15);

    // One that nothing is joined to yet is a main when it is far up.
    MALLOY_CHECK_TRUE(is_mains(world_of({lake(41.0)}, {}), 0));
    MALLOY_CHECK_FALSE(is_mains(world_of({lake(2.0)}, {}), 0));
    // In a town far above the sea that is counted from its ground.
    MALLOY_CHECK_FALSE(is_mains(world_of({lake(102.0), tank(100.0, 1.0, 1.0, 0.5)}, {}), 0));
    MALLOY_CHECK_NEAR(mouth_depth(world_of({lake(141.0), tank(100.0, 1.0, 1.0, 0.5)}, {}), 0), 41.0,
                      1e-12);
    return 0;
}

// What is drawn can be clicked, and has its outline and its middle.
int test_picking_water()
{
    const pipes::PipeWorld world =
        world_of({tank(0.0, 1.0, 2.5, 2.0), tank(0.0, 0.5, 2.0, 0.4)}, {joined(0, 1, 5.0, 0.05)});
    const Frame frame = build_frame(world, {{0.0, 0.0}, {5.0, 0.0}}, near_by);
    PickView view;
    view.camera.target = {2.5, 0.0, 1.0};
    view.camera.position = {2.5, -12.0, 1.0};
    view.camera.near_plane = 0.1;
    const auto at = [&](const Vec3& p) {
        const Vec3 on = project(view.camera, view.aspect, p);
        return pick(frame, view, on.x, on.y);
    };
    // The glass above the water is the tank too.
    for (const Real height : {0.5, 2.2})
    {
        const std::optional<Pick> first = at({0.0, 0.0, height});
        MALLOY_CHECK_TRUE(first && first->kind == PickKind::Body && first->source == 0);
        // On its near side.
        const Real apart = std::hypot(2.5, 12.0);
        MALLOY_CHECK_NEAR(first->depth, 12.0 * (1.0 - std::sqrt(1.0 / pi) / apart), 1e-9);
    }
    const std::optional<Pick> second = at({5.0, 0.0, 1.9});
    MALLOY_CHECK_TRUE(second && second->kind == PickKind::Body && second->source == 1);
    const std::optional<Pick> pipe = at({2.5, 0.0, 0.025});
    MALLOY_CHECK_TRUE(pipe && pipe->kind == PickKind::Spring && pipe->source == 0);
    const std::optional<Pick> beside = at({2.5, 0.0, 0.08}); // a few pixels over it
    MALLOY_CHECK_TRUE(beside && beside->kind == PickKind::Spring);
    MALLOY_CHECK_TRUE(!at({2.5, 0.0, 1.5}) || at({2.5, 0.0, 1.5})->kind == PickKind::Plane);

    const std::optional<Outline> round = outline(frame, view, PickKind::Body, 0);
    MALLOY_CHECK_TRUE(round && round->closed && round->points.size() > 8);
    const Vec3 rim = project(view.camera, view.aspect, {0.0, 0.0, 2.5});
    MALLOY_CHECK_TRUE(round->label.y >= rim.y && round->label.y < rim.y + 0.1);
    const std::optional<Outline> along = outline(frame, view, PickKind::Spring, 0);
    const Vec3 middle = project(view.camera, view.aspect, {2.5, 0.0, 0.025});
    MALLOY_CHECK_TRUE(along && along->closed);
    MALLOY_CHECK_NEAR(along->label.x, middle.x, 0.05);
    MALLOY_CHECK_NEAR(along->label.y, middle.y, 0.02);
    MALLOY_CHECK_FALSE(outline(frame, view, PickKind::Spring, 1).has_value());
    MALLOY_CHECK_NEAR(body_center(frame, 0)->z, 1.25, 1e-15);
    MALLOY_CHECK_NEAR(to_shown(world, 0).z, 1.25, 1e-15);
    MALLOY_CHECK_EQ(bodies_in_view(frame, view).size(), std::size_t{2});

    // From within a tank there is no line round it.
    PickView inside = view;
    inside.camera.position = {0.0, 0.0, 1.0};
    MALLOY_CHECK_FALSE(outline(frame, inside, PickKind::Body, 0).has_value());
    // From straight above, along the axis, it is a disc.
    PickView above = view;
    above.camera.target = {0.0, 0.0, 0.0};
    above.camera.position = {0.0, 1e-3, 20.0};
    const std::optional<Pick> top = pick(frame, above, 0.0, 0.0);
    MALLOY_CHECK_TRUE(top && top->kind == PickKind::Body && top->source == 0);
    MALLOY_CHECK_NEAR(top->depth, 17.5, 1e-3);
    return 0;
}

// The triangles of a tube are closed and face outward.
int test_tube_mesh()
{
    const Tube bar{{1.0, 2.0, 3.0}, {3.0, 1.0, 6.0}, 0.5, 0.5, 0, Role::Pipe};
    const Tube cone{{0.0, 0.0, 0.0}, {0.0, 0.0, 2.0}, 0.5, 0.0, 0, Role::Flow};
    for (const Tube& tube : {bar, cone})
    {
        std::vector<Triangle> mesh;
        place_tube(tube, 64, mesh);
        MALLOY_CHECK_EQ(mesh.size(), std::size_t{tube.end_radius > 0.0 ? 256U : 128U});
        // By the divergence theorem the volume is a sum over the surface, which only comes out
        // right when it is closed and every face looks out.
        Real volume = 0.0;
        for (const Triangle& t : mesh)
        {
            volume += malloy::math::dot(t.a, malloy::math::cross(t.b, t.c)) / 6.0;
            const Vec3 wound =
                malloy::math::normalize(malloy::math::cross(t.b - t.a, t.c - t.a));
            MALLOY_CHECK_NEAR(malloy::math::dot(wound, t.normal), 1.0, 1e-9);
        }
        const Real length = malloy::math::distance(tube.a, tube.b);
        const Real exact = pi * 0.25 * length / (tube.end_radius > 0.0 ? 1.0 : 3.0);
        MALLOY_CHECK_NEAR(volume, exact, 0.002 * exact);
    }
    std::vector<Triangle> none;
    place_tube(Tube{{1.0, 1.0, 1.0}, {1.0, 1.0, 1.0}, 1.0, 1.0, 0, Role::Pipe}, 12, none);
    MALLOY_CHECK_TRUE(none.empty());
    MALLOY_CHECK_EQ(tube_lines(bar, 24).size(), std::size_t{2 * 24 + 8});
    return 0;
}

// The eye goes nearer where there is room, and everything stays in the picture.
int test_closing_in()
{
    const pipes::PipeWorld world =
        world_of({tank(0.0, 1.0, 1.0, 0.5), tank(0.0, 1.0, 1.0, 0.5)}, {joined(0, 1, 20.0, 0.05)});
    const Frame frame = build_frame(world, {{0.0, 0.0}, {20.0, 0.0}}, Bounds{{10.0, 0.0, 0.0}, 10.0});
    const ViewAngles angles;
    OrbitView view = fit_view(fit_bounds(frame), angles);
    const Real part = room_to_close_in(frame, view, angles.aspect);
    MALLOY_CHECK_TRUE(part >= 0.5 && part < 0.9);
    view.distance *= part;
    const Camera camera = to_camera(view, fit_bounds(frame));
    for (const Tube& t : frame.tubes)
    {
        for (const Vec3& end : {t.a, t.b})
        {
            const Vec3 on = project(camera, angles.aspect, end);
            MALLOY_CHECK_TRUE(std::abs(on.x) < 0.8 && std::abs(on.y) < 0.8);
        }
    }
    MALLOY_CHECK_EQ(room_to_close_in(Frame{}, view, angles.aspect), 1.0);
    // A junction that nothing is joined to has to be in the picture too.
    const Frame apart = build_frame(world_of({tank(0.0, 1.0, 1.0, 0.5), junction(0.0)}, {}),
                                    {{0.0, 0.0}, {12.0, 0.0}}, Bounds{{6.0, 0.0, 0.0}, 7.0});
    OrbitView all = fit_view(fit_bounds(apart), angles);
    all.distance *= room_to_close_in(apart, all, angles.aspect);
    const Vec3 ball = project(to_camera(all, fit_bounds(apart)), angles.aspect,
                              apart.spheres.at(0).center);
    MALLOY_CHECK_TRUE(std::abs(ball.x) < 1.0 && std::abs(ball.y) < 1.0);
    return 0;
}

// Pipes on both sides of a tank leave room in front of it and behind it.
int test_room_for_a_tap()
{
    pipes::Pipe tap = joined(1, pipes::kOutside, 1.0, 0.015);
    const pipes::PipeWorld row =
        world_of({tank(0.0, 1.0, 1.0, 0.5), tank(0.0, 1.0, 1.0, 0.5), tank(0.0, 1.0, 1.0, 0.5)},
                 {joined(0, 1, 4.0, 0.05), joined(1, 2, 4.0, 0.05), tap});
    const Frame frame = build_frame(row, {{-4.0, 0.0}, {0.0, 0.0}, {4.0, 0.0}}, near_by);
    const Tube drawn = of(frame, Role::Pipe).at(2);
    MALLOY_CHECK_TRUE(std::abs(drawn.b.y) > 1.0 && std::abs(drawn.b.x) < 1e-9);
    return 0;
}

// Far up, as heights above the sea are, the floor is near, and what runs out changes nothing
// about how much of the world is looked at.
int test_high_up()
{
    std::vector<pipes::Vessel> barrel{tank(1500.0, 0.28, 1.0, 0.9)};
    pipes::PipeWorld world = world_of(barrel, {pipes::drill(barrel, 0, 0.0, 0.012)});
    const Bounds first = fit_bounds(build_frame(world, {{0.0, 0.0}}, Bounds{}));
    Bounds view = first;
    for (int i = 0; i < 20; ++i)
    {
        MALLOY_CHECK_TRUE(world.step().ok());
        const Frame frame = build_frame(world, {{0.0, 0.0}}, view);
        view = merge(view, fit_bounds(frame));
        MALLOY_CHECK_TRUE(floor_of(frame) > 1499.0);
        MALLOY_CHECK_FALSE(of(frame, Role::Jet).empty());
    }
    MALLOY_CHECK_TRUE(view.radius < 1.1 * first.radius);
    return 0;
}

// A very long pipe has no more marks than can be drawn, and a tank that is all but dry no water
// of no height.
int test_limits()
{
    pipes::Pipe pipe = joined(0, 1, 5.0, 0.05);
    pipe.flow = 0.001;
    const pipes::PipeWorld world =
        world_of({tank(20.0, 1.0, 1.0, 1e-17), tank(20.0, 1.0, 1.0, 0.5)}, {pipe});
    for (const Real away : {1e5, 1e9, 1e18})
    {
        const Frame frame = build_frame(world, {{0.0, 0.0}, {away, 0.0}}, near_by);
        MALLOY_CHECK_TRUE(of(frame, Role::Flow).size() >= 2 && of(frame, Role::Flow).size() <= 201);
        MALLOY_CHECK_EQ(of(frame, Role::Water).size(), std::size_t{1});
    }
    return 0;
}

// What is not finite is counted and left out.
int test_dropped()
{
    std::vector<pipes::Vessel> bad{tank(std::nan(""), 1.0, 1.0, 0.5), tank(0.0, 1.0, 1.0, 0.5)};
    const Frame frame = build_frame(world_of(bad, {joined(0, 1, 1.0, 0.05)}), {{}, {2.0, 0.0}}, near_by);
    MALLOY_CHECK_TRUE(frame.dropped > 0 && is_finite(frame));
    // Fewer places than vessels is no reason to read past their end.
    const Frame few = build_frame(world_of({tank(0.0, 1.0, 1.0, 0.5), tank(0.0, 1.0, 1.0, 0.5)}, {}),
                                  {}, near_by);
    MALLOY_CHECK_TRUE(is_finite(few));
    return 0;
}
} // namespace

int test_water()
{
    for (const auto test : {test_tanks, test_flow, test_jet, test_lakes, test_picking_water,
                            test_tube_mesh, test_closing_in, test_room_for_a_tap, test_high_up,
                            test_limits, test_dropped})
    {
        if (const int failed = test(); failed != 0)
        {
            return failed;
        }
    }
    return 0;
}
