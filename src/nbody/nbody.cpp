#include <malloy/nbody/nbody.hpp>

#include <cmath>
#include <cstddef>
#include <utility>
#include <vector>

#include <malloy/math/math.hpp>
#include <malloy/sim_core/sim_core.hpp>

namespace malloy::nbody
{
bool Body2D::is_valid() const
{
    return mass > math::Real{0} && math::is_finite(mass) &&
           math::is_squarable(position) && math::is_squarable(velocity);
}

bool NBodySettings::is_valid() const
{
    return g >= math::Real{0} && softening >= math::Real{0} &&
           math::is_finite(g) && math::is_finite(softening) &&
           math::is_finite(softening * softening);
}

NBodyWorld::NBodyWorld(sim_core::SimulationSettings simulation_settings,
                       NBodySettings nbody_settings,
                       std::vector<Body2D> bodies)
    : simulation_settings_{simulation_settings},
      nbody_settings_{nbody_settings},
      bodies_{std::move(bodies)},
      step_{time::FixedStep::create(simulation_settings.dt)}
{
}

sim_core::StepStatus NBodyWorld::validate() const
{
    if (!simulation_settings_.is_valid()) // dt > 0, finite
    {
        return sim_core::StepStatus::InvalidSettings;
    }
    if (!nbody_settings_.is_valid()) // G >= 0, softening >= 0, finite
    {
        return sim_core::StepStatus::InvalidSettings;
    }
    for (const Body2D& body : bodies_) // mass > 0, finite position/velocity
    {
        if (!body.is_valid())
        {
            return sim_core::StepStatus::InvalidState;
        }
    }
    return sim_core::StepStatus::Ok;
}

std::vector<math::Vec2> NBodyWorld::compute_accelerations() const
{
    const std::size_t count = bodies_.size();
    std::vector<math::Vec2> accelerations(count); // (1) cleared to zero

    const math::Real g = nbody_settings_.g;
    const math::Real softening_squared =
        nbody_settings_.softening * nbody_settings_.softening;

    // (2) accumulate softened pairwise gravity (docs/04 formula).
    //
    // Each unordered pair is visited once, in ascending (i, j) order, and both
    // bodies are updated in that visit. Body k therefore receives its partners
    // below k during the earlier outer iterations, in ascending order, and its
    // partners above k during its own outer iteration, again ascending. That is
    // the order the former loop over ordered pairs summed them in, and each
    // side computes its term with the same expression and the same delta
    // direction as that loop did, so every acceleration is bit-identical to it
    // while half as many pairs are visited (issue #72).
    for (std::size_t i = 0; i < count; ++i)
    {
        for (std::size_t j = i + 1; j < count; ++j)
        {
            // A switched-off coupling (g == 0) contributes nothing at ANY
            // separation, so it is skipped before 1/r^3 is formed. Below about
            // 1.8e-103 apart, 1/r^3 overflows to +inf, and zero times inf is
            // NaN, which failed the step for two bodies that do not interact
            // at all (issue #49). Skipping a pair whose coupling is zero is
            // otherwise exact: its contribution would have been a zero, and
            // adding a zero changes nothing. Each side is checked on its own,
            // as the ordered loop checked it, because a tiny g can underflow
            // g * m for one mass and not the other.
            const math::Real coupling_i = g * bodies_[j].mass;
            const math::Real coupling_j = g * bodies_[i].mass;
            const bool pulls_i = coupling_i != math::Real{0};
            const bool pulls_j = coupling_j != math::Real{0};
            if (!pulls_i && !pulls_j)
            {
                continue;
            }
            const math::Vec2 delta = bodies_[j].position - bodies_[i].position;
            const math::Real r2 = math::dot(delta, delta) + softening_squared;
            // Coincident bodies with no softening give r2 == 0, where the
            // inverse-cube law is undefined: 1/sqrt(0) is +inf, and inf times a
            // delta that is exactly zero is NaN. Contribute nothing instead.
            // Softening remains the documented way to keep close encounters
            // finite (docs/04). The negated form also rejects a NaN r2.
            if (!(r2 > math::Real{0}))
            {
                continue;
            }
            const math::Real inv_r = math::Real{1} / std::sqrt(r2);
            const math::Real inv_r3 = inv_r * inv_r * inv_r;
            if (pulls_i)
            {
                accelerations[i] += coupling_i * delta * inv_r3;
            }
            if (pulls_j)
            {
                // The separation as body j sees it, computed as i - j rather
                // than as -delta: when the two share a coordinate the
                // subtraction gives +0 and the negation would give -0.
                const math::Vec2 delta_j = bodies_[i].position - bodies_[j].position;
                accelerations[j] += coupling_j * delta_j * inv_r3;
            }
        }
    }
    return accelerations;
}

sim_core::StepStatus NBodyWorld::add(const Body2D& body)
{
    if (!body.is_valid())
    {
        return sim_core::StepStatus::InvalidState;
    }
    bodies_.push_back(body);
    return sim_core::StepStatus::Ok;
}

sim_core::StepStatus NBodyWorld::remove(std::size_t index)
{
    if (index >= bodies_.size())
    {
        return sim_core::StepStatus::InvalidState;
    }
    bodies_.erase(bodies_.begin() + static_cast<std::ptrdiff_t>(index));
    return sim_core::StepStatus::Ok;
}

sim_core::StepStatus NBodyWorld::replace(std::size_t index, const Body2D& body)
{
    if (index >= bodies_.size() || !body.is_valid())
    {
        return sim_core::StepStatus::InvalidState;
    }
    bodies_[index] = body;
    return sim_core::StepStatus::Ok;
}

sim_core::StepStatus NBodyWorld::set_nbody_settings(const NBodySettings& settings)
{
    const NBodySettings before = nbody_settings_;
    nbody_settings_ = settings;
    const sim_core::StepStatus status = validate();
    if (status != sim_core::StepStatus::Ok)
    {
        nbody_settings_ = before;
    }
    return status;
}

bool NBodyWorld::apply_impulse(std::size_t index, const math::Vec2& impulse)
{
    if (index >= bodies_.size())
    {
        return false;
    }
    Body2D body = bodies_[index];
    body.velocity += impulse / body.mass;
    if (!body.is_valid())
    {
        return false;
    }
    bodies_[index] = body;
    return true;
}

sim_core::StepResult NBodyWorld::step()
{
    const sim_core::StepStatus status = validate();
    if (status != sim_core::StepStatus::Ok)
    {
        return sim_core::StepResult{status}; // leave state unchanged
    }

    // Held so a step that produces non-finite state can be rolled back. The
    // header promises the state is unchanged on failure, and that has to stay
    // true for a failure detected after the update, not just before it.
    // previous_ is a reused member rather than a local so the common case does
    // not allocate once per step; measured at roughly 20% of step time.
    previous_ = bodies_;

    const math::Real dt = simulation_settings_.dt;
    const math::Real half = dt * math::Real{0.5};

    // (2) half the move, with the velocities as they are. The positions are then
    //     those of the middle of the step.
    for (Body2D& body : bodies_)
    {
        body.position += body.velocity * half;
    }

    // (3) every velocity by the pull there, for the whole step. The same move on
    //     either side of it is what makes the step second order (docs/04).
    const std::vector<math::Vec2> accelerations = compute_accelerations();
    for (std::size_t i = 0; i < bodies_.size(); ++i)
    {
        bodies_[i].velocity += accelerations[i] * dt;
    }

    // (4) the other half of the move, with the new velocities.
    for (Body2D& body : bodies_)
    {
        body.position += body.velocity * half;
    }

    // (5) validating only the pre-step state would report a step that produced
    //     NaN or infinity as successful, and the caller would act on garbage.
    //     Overflow from extreme masses or dt reaches here even when every input
    //     was finite, so this is checked rather than assumed.
    for (const Body2D& body : bodies_)
    {
        if (!body.is_valid())
        {
            bodies_.swap(previous_);
            return sim_core::StepResult{sim_core::StepStatus::InvalidState};
        }
    }

    step_->advance(); // (6)

    return sim_core::StepResult{sim_core::StepStatus::Ok}; // (7)
}

math::Real specific_orbital_energy(const Body2D& a, const Body2D& b, math::Real g)
{
    const math::Vec2 relative_position = b.position - a.position;
    const math::Vec2 relative_velocity = b.velocity - a.velocity;
    const math::Real r = math::length(relative_position);
    const math::Real v_squared = math::dot(relative_velocity, relative_velocity);
    const math::Real mu = g * (a.mass + b.mass);
    const math::Real kinetic = v_squared / math::Real{2};
    // With g == 0 there is no potential term at all, so r never matters and
    // coincident bodies must not produce 0/0. For mu > 0 with r == 0 the limit
    // is genuinely -infinity, which is left to the caller's r > 0 precondition.
    if (!(mu > math::Real{0}))
    {
        return kinetic;
    }
    return kinetic - mu / r;
}

math::Real total_kinetic_energy(const std::vector<Body2D>& bodies)
{
    math::Real kinetic = 0.0;
    for (const Body2D& body : bodies)
    {
        kinetic += math::Real{0.5} * body.mass * math::dot(body.velocity, body.velocity);
    }
    return kinetic;
}

math::Real total_potential_energy(const std::vector<Body2D>& bodies, math::Real g,
                                  math::Real softening)
{
    const math::Real softening_squared = softening * softening;
    math::Real potential = 0.0;
    for (std::size_t i = 0; i < bodies.size(); ++i)
    {
        for (std::size_t j = i + 1; j < bodies.size(); ++j)
        {
            const math::Vec2 delta = bodies[j].position - bodies[i].position;
            const math::Real r = std::sqrt(math::dot(delta, delta) + softening_squared);
            // The same guard as compute_accelerations, so force and energy stay
            // consistent: a pair that contributes no force must contribute no
            // potential energy either (docs/04).
            if (!(r > math::Real{0}))
            {
                continue;
            }
            potential -= g * bodies[i].mass * bodies[j].mass / r;
        }
    }
    return potential;
}

math::Real total_energy(const std::vector<Body2D>& bodies, math::Real g,
                        math::Real softening)
{
    return total_kinetic_energy(bodies) + total_potential_energy(bodies, g, softening);
}

math::Vec2 total_momentum(const std::vector<Body2D>& bodies)
{
    math::Vec2 momentum{};
    for (const Body2D& body : bodies)
    {
        momentum += body.mass * body.velocity;
    }
    return momentum;
}

math::Vec2 center_of_mass(const std::vector<Body2D>& bodies)
{
    math::Vec2 weighted_position{};
    math::Real total_mass = 0.0;
    for (const Body2D& body : bodies)
    {
        weighted_position += body.mass * body.position;
        total_mass += body.mass;
    }
    if (total_mass > math::Real{0})
    {
        return weighted_position / total_mass;
    }
    return math::Vec2{};
}

math::Real total_angular_momentum(const std::vector<Body2D>& bodies)
{
    math::Real angular = 0.0;
    for (const Body2D& body : bodies)
    {
        angular += body.mass *
                   (body.position.x * body.velocity.y - body.position.y * body.velocity.x);
    }
    return angular;
}
} // namespace malloy::nbody
