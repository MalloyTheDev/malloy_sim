#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

#include <malloy/nbody/body3d.hpp>
#include <malloy/nbody/nbody_settings.hpp>
#include <malloy/sim_core/sim_core.hpp>
#include <malloy/time/fixed_step.hpp>

namespace malloy::nbody
{
// Newtonian gravity in three dimensions.
//
// The same physics and the same integrator as NBodyWorld, one component wider.
// Concrete and derived from nothing, like every other world here (ADR 0006),
// and it shares NBodySettings with the 2D world because G and the softening
// length mean exactly the same thing in either dimension.
class NBody3DWorld
{
public:
    NBody3DWorld(sim_core::SimulationSettings simulation_settings,
                 NBodySettings nbody_settings, std::vector<Body3D> bodies);

    // Ok, or InvalidSettings (dt, G, softening) / InvalidState (a body).
    sim_core::StepStatus validate() const;

    // Advance by exactly one fixed step: half the move, the pull at the middle
    // of the step for the whole of it, and the other half of the move, as
    // NBodyWorld does and with the same guarantees (docs/04, "How gravity and
    // charges step").
    sim_core::StepResult step();

    // Pairwise gravitational accelerations for the current state, with
    // softening (docs/04), and the same guards as the 2D world: a coincident
    // pair with no softening contributes nothing, and so does a pair whose
    // couplings are exactly zero (G == 0), at any separation (issue #49).
    std::vector<math::Vec3> compute_accelerations() const;

    // --- Changing a world between steps (ADR 0020) ---
    //
    // Each call refuses what validate() would refuse about what it is handed, with
    // the same status, and then leaves the world exactly as it was. An index
    // that is out of range is InvalidState. The tick and everything else the
    // world remembers go on. Like step(), a change invalidates pointers into
    // bodies().
    //
    // A new body goes to the end, and removing one moves the later ones down
    // by one. The order decides the order of the sums, and so the result
    // (docs/04).
    sim_core::StepStatus add(const Body3D& body);
    sim_core::StepStatus remove(std::size_t index);
    sim_core::StepStatus replace(std::size_t index, const Body3D& body);
    sim_core::StepStatus set_nbody_settings(const NBodySettings& settings);

    // Changes the velocity by impulse / mass, as a hit or a throw does. Returns
    // false and changes nothing when the index is out of range or the body
    // would not be valid afterwards.
    bool apply_impulse(std::size_t index, const math::Vec3& impulse);

    // Reference valid for the world's lifetime. Pointers, iterators and
    // data() taken from it are invalidated by any call to step(); a failed
    // step swaps buffers. Re-read through this accessor after each step
    // (docs/04).
    const std::vector<Body3D>& bodies() const { return bodies_; }
    std::uint64_t tick_count() const { return step_ ? step_->tick_count() : 0; }

    math::Real elapsed_time() const
    {
        return step_ ? step_->elapsed_time() : math::Real{0};
    }

    const sim_core::SimulationSettings& simulation_settings() const
    {
        return simulation_settings_;
    }
    const NBodySettings& nbody_settings() const { return nbody_settings_; }

private:
    sim_core::SimulationSettings simulation_settings_;
    NBodySettings nbody_settings_;
    std::vector<Body3D> bodies_;
    std::vector<Body3D> previous_;
    std::optional<time::FixedStep> step_;
};

// --- Diagnostics ---

math::Vec3 total_momentum(const std::vector<Body3D>& bodies);

math::Real total_kinetic_energy(const std::vector<Body3D>& bodies);

// Uses the same softening as the integrator, so total_energy is a quantity the
// dynamics conserve rather than one they approach (docs/04).
math::Real total_potential_energy(const std::vector<Body3D>& bodies, math::Real g,
                                  math::Real softening);

math::Real total_energy(const std::vector<Body3D>& bodies, math::Real g,
                        math::Real softening);

// Total angular momentum about the origin: the sum of m (r x v).
//
// A VECTOR here, where the 2D world returns a scalar, and that is the first
// place three dimensions stop being two with an extra component rather than
// merely being wider. It is still exactly conserved for pairwise central
// forces, to all orders in dt: the (i,j) and (j,i) torque contributions are
// x_i x x_j and x_j x x_i, which cancel identically, and softening changes
// only the magnitude.
math::Vec3 total_angular_momentum(const std::vector<Body3D>& bodies);
} // namespace malloy::nbody
