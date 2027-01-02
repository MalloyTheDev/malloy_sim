#include "helpers.hpp"
#include "shuttle.hpp"

#include <test_check.hpp>

#include <algorithm>
#include <cmath>
#include <iostream>

#include <malloy/math/math.hpp>
#include <malloy/rigid/rigid3d_world.hpp>

// A model goes into the library that moves it, with the mass it was weighed at.
namespace
{
using namespace model_tests;
namespace math = malloy::math;
namespace rigid = malloy::rigid;
using malloy::sim_core::StepStatus;

// A body that stands where the model's own frame is put.
rigid::RigidBody3D body_of(const Weight& weight, const Vec3& frame, const math::Quat& turn)
{
    rigid::RigidBody3D body = rigid::rigid_body_from(weight.total);
    body.position = frame + math::rotate(turn, weight.total.center_of_mass);
    body.orientation = turn * weight.total.orientation;
    return body;
}

// A place in the model's own frame, out in the world, and how fast it moves there.
Vec3 place_of(const rigid::RigidBody3D& body, const Weight& weight, const Vec3& at)
{
    return body.position +
           math::rotate(body.orientation * math::conjugate(weight.total.orientation),
                        at - weight.total.center_of_mass);
}

Vec3 velocity_at(const rigid::RigidBody3D& body, const Vec3& place)
{
    return body.velocity + math::cross(math::rotate(body.orientation, body.angular_velocity),
                                       place - body.position);
}

// A model that is shaped while its body flies, and then takes the old one's place.
int changed_in_flight()
{
    Mesh model = box();
    const Weight before = weight_of(model);
    rigid::Rigid3DSettings settings;
    settings.gravity = {0, 0, -9.8};
    rigid::RigidBody3D start = body_of(before, {0, 0, 10}, {});
    start.velocity = {3, 0, 0};
    start.angular_velocity = {0, 0, 0.5};
    rigid::Rigid3DWorld world{{0.001}, {start}, settings};
    for (int i = 0; i < 400; ++i)
    {
        MALLOY_CHECK_TRUE(world.step().status == StepStatus::Ok);
    }
    act(model, {Tool::Pull, facing(model, {1, 0, 0}), {}, {}, {0.5, 0, 0, 0, 0}});

    // The model's own frame keeps its place, turn and motion.
    const rigid::RigidBody3D was = world.bodies()[0];
    const Weight after = weight_of(model);
    rigid::RigidBody3D now = body_of(
        after, was.position, was.orientation * math::conjugate(before.total.orientation));
    const Vec3 spin = math::rotate(was.orientation, was.angular_velocity);
    now.angular_velocity = math::rotate(math::conjugate(now.orientation), spin);
    now.velocity = was.velocity + math::cross(spin, now.position - was.position);
    MALLOY_CHECK_TRUE(world.replace(0, now) == StepStatus::Ok);
    MALLOY_CHECK_NEAR(world.bodies()[0].mass, 1.5 * 2700, 1e-8);
    MALLOY_CHECK_NEAR(math::distance(world.bodies()[0].position, was.position), 0.25, 1e-12);
    // A corner that was not touched is where it was, and moves as it did.
    const Vec3 corner = place_of(was, before, {-0.5, 0.5, 0.5});
    MALLOY_CHECK_NEAR(
        math::distance(corner, place_of(world.bodies()[0], after, {-0.5, 0.5, 0.5})), 0.0,
        1e-12);
    MALLOY_CHECK_NEAR(
        math::distance(velocity_at(was, corner), velocity_at(world.bodies()[0], corner)), 0.0,
        1e-12);
    MALLOY_CHECK_TRUE(world.step().status == StepStatus::Ok);
    return 0;
}

// The shuttle is dropped tilted onto a pad, as the box that the rigid library can hold.
int landing()
{
    const Mesh shuttle = whole_shuttle();
    const Weight w = weight_of(shuttle);
    const math::Quat to_body = math::conjugate(w.total.orientation);
    Vec3 half{};
    Real low = 0.0;
    Real high = 0.0;
    for (const Id p : all_points(shuttle))
    {
        const Vec3 q = math::rotate(to_body, shuttle.at(p) - w.total.center_of_mass);
        half = {std::max(half.x, std::abs(q.x)), std::max(half.y, std::abs(q.y)), 0.0};
        low = std::min(low, q.z);
        high = std::max(high, q.z);
    }
    // As deep as the skids reach, which is down or up along the third axis.
    half.z = math::rotate(w.total.orientation, Vec3{0, 0, 1}).z > 0.0 ? -low : high;

    rigid::RigidBody3D body = rigid::rigid_body_from(w.total);
    const math::Quat tilt =
        math::from_axis_angle({0, 1, 0}, -0.20) * math::from_axis_angle({1, 0, 0}, 0.16);
    body.orientation = math::normalize(tilt * w.total.orientation);
    body.position = {0, 0, 3.2};
    body.velocity = {0.6, 0, 0};
    body.angular_velocity =
        math::rotate(math::conjugate(body.orientation), Vec3{0.1, 0.25, 0.15});
    body.half_extents = half;
    rigid::Rigid3DSettings settings;
    settings.gravity = {0, 0, -9.81};
    settings.restitution = 0.15;
    settings.friction = 0.6;
    settings.ground = {{{0, 0, 1}, 0}};
    constexpr Real dt = 1.0 / 1200.0;
    rigid::Rigid3DWorld world{{dt}, {body}, settings};
    MALLOY_CHECK_TRUE(world.validate() == StepStatus::Ok);

    bool falling = true;
    int fell = 0;
    for (int step = 1; step <= 1440; ++step)
    {
        MALLOY_CHECK_TRUE(world.step().status == StepStatus::Ok);
        const rigid::RigidBody3D& b = world.bodies()[0];
        const Real t = step * dt;
        falling = falling && std::abs(b.velocity.z + 9.81 * t) < 1e-9;
        if (falling)
        {
            fell = step;
            // The library adds the speed first, so n steps fall g dt^2 n (n + 1) / 2: more
            // than g t^2 / 2 by g t dt / 2.
            MALLOY_CHECK_NEAR(b.position.z, 3.2 - 0.5 * 9.81 * t * (t + dt), 1e-9);
        }
    }
    // It touches after 0.585 s, and 1.2 s after it was dropped it lies still on the pad.
    MALLOY_CHECK_NEAR(fell * dt, 0.585, 0.01);
    const rigid::RigidBody3D& b = world.bodies()[0];
    MALLOY_CHECK_TRUE(math::length(b.velocity) < 1e-3 &&
                      math::length(b.angular_velocity) < 1e-3);
    MALLOY_CHECK_NEAR(b.position.z, half.z, 2e-3);
    return 0;
}
} // namespace

int world_tests(); // called by main() in model_tests.cpp

int world_tests()
{
    return changed_in_flight() != 0 || landing() != 0 ? 1 : 0;
}
