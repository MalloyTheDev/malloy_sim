// Two small bodies around a heavy one, each in its own tilted plane. They are
// the bodies of scenarios/inclined_orbits.scn, so the result is known: this
// program compares its energies with the ones that file is checked against, and
// returns 0 only when they match.

#include <cmath>
#include <cstdio>
#include <vector>

#include <malloy/nbody/nbody.hpp>

int main()
{
    using namespace malloy;

    // No units are built in: with G = 1, mass, length and time are in units of
    // your choice that agree with it.
    sim_core::SimulationSettings timestep;
    timestep.dt = 0.001;
    nbody::NBodySettings gravity;
    gravity.g = 1.0;
    gravity.softening = 0.0;

    // Position, velocity, mass.
    const std::vector<nbody::Body3D> bodies = {
        {{0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, 1.0},
        {{2.0, 0.0, 0.0}, {0.0, 0.5, 0.5}, 0.001},
        {{0.0, 3.0, 0.0}, {0.4, 0.0, 0.3}, 0.001},
    };

    nbody::NBody3DWorld world(timestep, gravity, bodies);
    if (world.validate() != sim_core::StepStatus::Ok)
    {
        std::puts("the settings or the bodies are not usable");
        return 1;
    }

    const double start = nbody::total_energy(world.bodies(), gravity.g, gravity.softening);

    // A game would call step() from its own fixed-timestep loop. A step that
    // fails leaves the world as it was and says so.
    for (int i = 0; i < 12000; ++i)
    {
        if (!world.step().ok())
        {
            std::puts("a step failed");
            return 1;
        }
    }

    const double end = nbody::total_energy(world.bodies(), gravity.g, gravity.softening);
    const math::Vec3 where = world.bodies()[1].position;
    std::printf("after %.1f units of time the first small body is at (%.4f, %.4f, %.4f)\n",
                world.elapsed_time(), where.x, where.y, where.z);
    std::printf("energy %.8e at the start, %.8e at the end\n", start, end);

    const bool matches = std::abs(start - -4.58610683e-04) <= 1e-12 &&
                         std::abs(end - -4.58610686e-04) <= 1e-12;
    std::puts(matches ? "matches the verified result" : "DOES NOT match the verified result");
    return matches ? 0 : 1;
}
