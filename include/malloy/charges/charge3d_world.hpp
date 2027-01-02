#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

#include <malloy/charges/charge3d_settings.hpp>
#include <malloy/charges/charged_particle3d.hpp>
#include <malloy/sim_core/sim_core.hpp>
#include <malloy/time/fixed_step.hpp>

namespace malloy::charges
{
// A concrete 3D electrostatics and magnetostatics simulation, the 3D sibling of
// ChargeWorld. Concrete and derived from nothing (ADR 0006); it shares
// malloy::math and the sim_core vocabulary and knows about no other domain.
class Charge3DWorld
{
public:
    Charge3DWorld(sim_core::SimulationSettings simulation_settings,
                  Charge3DSettings charge_settings,
                  std::vector<ChargedParticle3D> particles);

    const Charge3DSettings& charge_settings() const { return charge_settings_; }

    // Ok, or InvalidSettings (dt, k, either field, softening) / InvalidState
    // (a particle).
    sim_core::StepStatus validate() const;

    // Advance by exactly one fixed step:
    //
    //   1. move every particle by half a step with the velocity it has;
    //   2. add HALF the ELECTRIC acceleration times dt to every velocity, which
    //      is the pairwise Coulomb term plus the uniform field, evaluated once
    //      from the positions at the middle of the step;
    //   3. ROTATE every velocity about the magnetic-field direction by the
    //      angle -(q |B| / m) dt;
    //   4. add the other half of the same electric kick;
    //   5. move every particle by the other half with the new velocity.
    //
    // A particle that nothing turns (B == 0, or no charge) gets the whole kick
    // at once, and then this is the step that gravity takes (docs/04, "How gravity
    // and charges step").
    //
    // Step 3 is the 3D form of the exact magnetic turn. A magnetic force is
    // always perpendicular to the velocity, so it does no work and cannot
    // change speed; applying it as `v += (q/m)(v x B) dt` would inflate the
    // speed by sqrt(1 + (q |B| dt / m)^2) every step. In three dimensions a
    // uniform field rotates the velocity about the field DIRECTION at a
    // constant rate, leaving the component along the field untouched, so the
    // exact update is a rotation about that axis. Implemented with a
    // quaternion, `rotate(from_axis_angle(B, -(q |B| / m) dt), v)`, so the
    // speed is preserved to rounding error (a few ulp per step), and the
    // component along B is carried exactly: circular motion across the field, uniform drift along it, which
    // together are a helix. This is the physics two dimensions cannot express.
    //
    // As in 2D this is operator splitting, and the symmetric order is what
    // keeps crossed fields right (issue #42): across B the fixed point of the
    // velocity map is exactly perpendicular to E, the continuum E x B / |B|^2
    // scaled by (theta/2) cot(theta/2) with theta = -(q |B| / m) dt, where
    // kick-then-rotate turned it by theta/2 and so crept against qE and gained
    // energy without bound. Along B the turn does nothing, and the two halves
    // add up to one kick, as they would with no field at all.
    //
    // On validation failure, before or after the update, the state is left
    // unchanged and the failing status is returned; this never throws.
    sim_core::StepResult step();

    // The acceleration on each particle from the pairwise Coulomb interaction
    // plus the uniform electric field. Exposed for testing, and it excludes the
    // magnetic term because that one is a rotation, not an acceleration applied
    // for a time. A pair whose coupling k q_i q_j is exactly zero contributes
    // nothing at any separation, as in 2D (issue #49).
    std::vector<math::Vec3> compute_electric_accelerations() const;

    // --- Changing a world between steps (ADR 0020) ---
    //
    // Each call refuses what validate() would refuse about what it is handed, with
    // the same status, and then leaves the world exactly as it was. An index
    // that is out of range is InvalidState. The tick and everything else the
    // world remembers go on. Like step(), a change invalidates pointers into
    // particles().
    //
    // A new particle goes to the end, and removing one moves the later ones down
    // by one. The order decides the order of the sums, and so the result
    // (docs/04).
    sim_core::StepStatus add(const ChargedParticle3D& particle);
    sim_core::StepStatus remove(std::size_t index);
    sim_core::StepStatus replace(std::size_t index, const ChargedParticle3D& particle);
    sim_core::StepStatus set_charge_settings(const Charge3DSettings& settings);

    // Changes the velocity by impulse / mass, as a hit or a throw does. Returns
    // false and changes nothing when the index is out of range or the particle
    // would not be valid afterwards.
    bool apply_impulse(std::size_t index, const math::Vec3& impulse);

    // Reference valid for the world's lifetime. Pointers, iterators and
    // data() taken from it are invalidated by any call to step(); a failed
    // step swaps buffers. Re-read through this accessor after each step
    // (docs/04).
    const std::vector<ChargedParticle3D>& particles() const { return particles_; }
    std::uint64_t tick_count() const { return step_ ? step_->tick_count() : 0; }

    math::Real elapsed_time() const
    {
        return step_ ? step_->elapsed_time() : math::Real{0};
    }

    const sim_core::SimulationSettings& simulation_settings() const
    {
        return simulation_settings_;
    }

private:
    sim_core::SimulationSettings simulation_settings_;
    Charge3DSettings charge_settings_;
    std::vector<ChargedParticle3D> particles_;
    std::vector<ChargedParticle3D> previous_;
    std::optional<time::FixedStep> step_;
};

// Where a charge is after `time`, which may be before 0, when only the uniform fields act on
// it: the exact answer. It goes round along the magnetic field, and drifts across it at E x B
// / B^2; without one it falls along the electric field. Position and velocity are what
// changes.
ChargedParticle3D in_uniform_fields(ChargedParticle3D particle, const Charge3DSettings& settings,
                                    math::Real time);

// --- Diagnostics ---

math::Vec3 total_momentum3d(const std::vector<ChargedParticle3D>& particles);

math::Real total_kinetic_energy3d(const std::vector<ChargedParticle3D>& particles);

// Coulomb potential energy of every pair (+k q_i q_j / r, positive for like
// charges, which want to fly apart) plus the potential of the uniform electric
// field (-q (E . r), the shape of gravity's -m (g . r)). The magnetic field
// contributes nothing: a magnetic force does no work, so there is no potential
// to associate with it. Uses the same softening as the integrator, so
// total_energy3d is a quantity the dynamics conserve rather than approach.
math::Real total_potential_energy3d(const std::vector<ChargedParticle3D>& particles,
                                    const Charge3DSettings& settings);

// Kinetic plus potential. Conserved to rounding when the magnetic field is the
// only thing acting, because the rotation is exact and changes no speed at all.
// Conserved to rounding in uniform electric and magnetic fields too, at any angle
// to each other and for any dt, while no two particles act on each other (see
// the 2D total_energy). With pairwise forces the error is second order in dt.
math::Real total_energy3d(const std::vector<ChargedParticle3D>& particles,
                          const Charge3DSettings& settings);
} // namespace malloy::charges
