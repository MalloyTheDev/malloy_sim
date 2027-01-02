// One small use of one installed library (issue #82). tests/package/CMakeLists.txt
// builds this file once for each library, with USE_<LIBRARY> defined and only
// that library linked. Each use calls code that is compiled into the library, if
// it has any, and checks an answer that can be worked out by hand. Returns 0
// when it is right.

#include <every_header.hpp> // the library's own, written by CMakeLists.txt

#include <cmath>
#include <cstdio>

namespace
{
bool close_to(double value, double expected)
{
    return std::abs(value - expected) <= 1e-12;
}

bool right()
{
    using namespace malloy;

#if defined(USE_MATH)
    return close_to(math::dot(math::Vec3{1.0, 2.0, 3.0}, math::Vec3{4.0, 5.0, 6.0}), 32.0);

#elif defined(USE_TIME)
    auto step = time::FixedStep::create(0.25);
    if (!step)
    {
        return false;
    }
    step->advance();
    step->advance();
    return close_to(step->elapsed_time(), 0.5);

#elif defined(USE_SIM_CORE)
    return sim_core::SimulationSettings{0.5}.is_valid() &&
           !sim_core::SimulationSettings{0.0}.is_valid() && sim_core::StepResult{}.ok();

#elif defined(USE_COLLIDE)
    // Radii 1 and 1, 1.5 apart: they overlap by 0.5, in two dimensions and three.
    const auto flat = collide::contact(collide::Circle{{0.0, 0.0}, 1.0},
                                       collide::Circle{{1.5, 0.0}, 1.0});
    const auto solid = collide::contact(collide::Sphere{{0.0, 0.0, 0.0}, 1.0},
                                        collide::Sphere{{0.0, 1.5, 0.0}, 1.0});
    return flat && close_to(flat->penetration, 0.5) && close_to(std::abs(flat->normal.x), 1.0) &&
           solid && close_to(solid->penetration, 0.5) && close_to(std::abs(solid->normal.y), 1.0);

#elif defined(USE_NBODY)
    // Equal masses 2 apart, from rest: each is pulled by G m / 4 = 1, so one step
    // of 0.1 gives a speed of 0.1 towards the other.
    nbody::NBodySettings gravity;
    gravity.g = 1.0;
    nbody::NBodyWorld world({0.1}, gravity,
                            {{{-1.0, 0.0}, {0.0, 0.0}, 4.0}, {{1.0, 0.0}, {0.0, 0.0}, 4.0}});
    // A round path of radius 2 with G (M + m) = 8 is gone along at sqrt(8 / 2) = 2.
    const auto round = nbody::on_orbit({2.0, 0.0, 0.0, 0.0, 0.0, 0.0}, 8.0);
    return world.step().ok() && close_to(world.bodies()[0].velocity.x, 0.1) &&
           close_to(world.bodies()[1].velocity.x, -0.1) && round &&
           close_to(round->position.x, 2.0) && close_to(round->velocity.y, 2.0);

#elif defined(USE_PARTICLES)
    // Equal masses meeting head on with restitution 1 exchange their velocities.
    particles::ParticleSettings box;
    box.bounds = {{-10.0, -10.0}, {10.0, 10.0}};
    particles::ParticleWorld world({0.2}, box,
                                   {{{-0.6, 0.0}, {1.0, 0.0}, 1.0, 0.5},
                                    {{0.6, 0.0}, {-1.0, 0.0}, 1.0, 0.5}});
    return world.step().ok() && close_to(world.particles()[0].velocity.x, -1.0) &&
           close_to(world.particles()[1].velocity.x, 1.0);

#elif defined(USE_RIGID)
    // An impulse of 2 on a disc of mass 1 and inertia 0.5, at its rim: it moves
    // at 2 and turns at 2 * 1 / 0.5 = 4.
    rigid::RigidBody2D disc;
    disc.mass = 1.0;
    disc.inertia = 0.5;
    disc.radius = 1.0;
    rigid::RigidWorld world({0.01}, {disc});
    return world.apply_impulse_at(0, {0.0, 2.0}, {1.0, 0.0}) && world.step().ok() &&
           close_to(world.bodies()[0].velocity.y, 2.0) &&
           close_to(world.bodies()[0].angular_velocity, 4.0);

#elif defined(USE_SPRINGS)
    // Stretched by 1 with stiffness 1: a force of 1 on each mass of 1, so one step
    // of 0.1 gives a speed of 0.1 towards the other.
    springs::SpringNetwork network;
    network.add({0, 1, 1.0, 1.0, 0.0});
    springs::SpringWorld world({0.1}, network,
                               {{{0.0, 0.0}, {0.0, 0.0}, 1.0}, {{2.0, 0.0}, {0.0, 0.0}, 1.0}});
    return world.step().ok() && close_to(world.bodies()[0].velocity.x, 0.1) &&
           close_to(world.bodies()[1].velocity.x, -0.1);

#elif defined(USE_CHARGES)
    // Charge 2 and mass 1 in a field of 3: an acceleration of 6, for 0.1.
    charges::ChargeSettings field;
    field.electric = {3.0, 0.0};
    charges::ChargeWorld world({0.1}, field, {{{0.0, 0.0}, {0.0, 0.0}, 1.0, 2.0}});
    return world.step().ok() && close_to(world.particles()[0].velocity.x, 0.6);

#elif defined(USE_CARS)
    // 800 kg and wheels that count for 200 more, pushed by 2000 N from rest with
    // nothing to slow it: 2 m/s^2. One step of 0.5 s gives a speed of 1, and the mean
    // of 0 and 1 over that time a distance of 0.25. Without the turning parts it would
    // be 1.25. With the new speed for the whole step, 0.5.
    cars::Car car;
    car.mass = 800.0;
    car.turning_mass = 200.0;
    car.drive_force = 2000.0;
    car.power = 1e6;
    car.throttle = 1.0;
    cars::CarWorld world({0.5}, cars::RoadSettings{}, {car});
    return world.step().ok() && close_to(world.cars()[0].velocity, 1.0) &&
           close_to(world.cars()[0].position, 0.25);

#elif defined(USE_PIPES)
    // A hole of 0.02 m, 10 m under the surface of a lake, with half of the flow that a full
    // stream would have: 0.5 x pi/4 x 0.02^2 x sqrt(2 x 9.80665 x 10).
    pipes::PipeWorld world({0.1}, pipes::PipeSettings{}, {{pipes::VesselKind::Lake, 10.0}},
                           {pipes::hole({0, 0.0}, {pipes::kOutside, 0.0}, 0.02, 0.5)});
    const auto settled = world.steady();
    return world.step().ok() && settled && close_to(settled->pipes[0].flow, 0.00219986085923568);

#else
#error "tests/package/CMakeLists.txt names a library that this file does not use"
#endif
}
} // namespace

int main()
{
    if (!right())
    {
        std::puts("wrong answer");
        return 1;
    }
    return 0;
}
