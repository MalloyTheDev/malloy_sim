#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

#include <malloy/math/vec2.hpp>
#include <malloy/nbody/body2d.hpp>
#include <malloy/nbody/nbody_settings.hpp>
#include <malloy/sim_core/sim_core.hpp>
#include <malloy/time/fixed_step.hpp>

namespace malloy::nbody
{
// A concrete 2D N-body gravity simulation.
//
// It owns its own fixed-step integration, second order in dt, and is
// deliberately NOT built on any polymorphic simulation base or engine kernel
// (docs/01_V3_ARCHITECTURE_DECISION.md, ADR 0004).
class NBodyWorld
{
public:
    NBodyWorld(sim_core::SimulationSettings simulation_settings,
               NBodySettings nbody_settings,
               std::vector<Body2D> bodies);

    // Check the settings and every body. Returns Ok, or the first failure
    // category found: InvalidSettings (dt/G/softening) or InvalidState (a body).
    sim_core::StepStatus validate() const;

    // Pairwise gravitational accelerations for the current state, with
    // softening (docs/04). accelerations[i] corresponds to bodies()[i].
    //
    // A pair whose softened separation is zero (coincident bodies with
    // softening == 0) contributes nothing rather than dividing by zero, and so
    // does a pair whose coupling G m_j is exactly zero (G == 0), at ANY
    // separation: it is skipped before 1/r^3 is formed, which overflows to
    // +inf below about 1.8e-103 apart (issue #49). Real gravity at such a
    // range is a force too large to represent, and gives a non-finite result
    // that step() reports as InvalidState. Softening is still the intended way
    // to keep close encounters well behaved.
    std::vector<math::Vec2> compute_accelerations() const;

    // Advance the simulation by exactly one fixed step:
    //
    //   1. move every body by half a step with the velocity it has;
    //   2. change every velocity by the pull there, at the middle of the step,
    //      times dt;
    //   3. move every body by the other half with the new velocity.
    //
    // The same move on both sides makes the step its own reverse, second order in
    // dt and symplectic, for one evaluation of the pull (docs/04, "How gravity and
    // charges step"). bodies() is the position and velocity of the same moment,
    // and nothing else is remembered, so a world built from bodies() goes on
    // exactly as this one does.
    //
    // On validation failure the state is left unchanged and the failing status is
    // returned; this never throws (docs/04).
    //
    // The state is validated both before and after the update, so a step that
    // produces non-finite values (overflow from an extreme mass or dt, say)
    // returns InvalidState and rolls back instead of reporting success. A
    // successful step therefore always leaves every body finite.
    sim_core::StepResult step();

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
    sim_core::StepStatus add(const Body2D& body);
    sim_core::StepStatus remove(std::size_t index);
    sim_core::StepStatus replace(std::size_t index, const Body2D& body);
    sim_core::StepStatus set_nbody_settings(const NBodySettings& settings);

    // Changes the velocity by impulse / mass, as a hit or a throw does. Returns
    // false and changes nothing when the index is out of range or the body
    // would not be valid afterwards.
    bool apply_impulse(std::size_t index, const math::Vec2& impulse);

    // Reference valid for the world's lifetime. Pointers, iterators and
    // data() taken from it are invalidated by any call to step(); a failed
    // step swaps buffers. Re-read through this accessor after each step
    // (docs/04).
    const std::vector<Body2D>& bodies() const { return bodies_; }
    std::uint64_t tick_count() const { return step_ ? step_->tick_count() : 0; }

    // Accumulated simulation time. Computed as ticks * dt by FixedStep, so it
    // cannot drift the way repeated addition would.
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
    std::vector<Body2D> bodies_;
    // Scratch copy of the pre-step state, used only to roll back a step that
    // produced non-finite values. Kept as a member so the common case reuses
    // its allocation instead of allocating once per step.
    std::vector<Body2D> previous_;
    // The tick counter and elapsed time live in malloy_time rather than being
    // reimplemented here. Empty when dt is unusable, which validate() reports
    // as InvalidSettings.
    std::optional<time::FixedStep> step_;
};
} // namespace malloy::nbody
