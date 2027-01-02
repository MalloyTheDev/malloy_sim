#include <malloy/nbody/nbody.hpp>

#include <cmath>
#include <cstddef>
#include <utility>
#include <vector>

#include <malloy/math/math.hpp>
#include <malloy/sim_core/sim_core.hpp>

namespace malloy::nbody
{
bool Body3D::is_valid() const
{
    return mass > math::Real{0} && math::is_finite(mass) &&
           math::is_squarable(position) && math::is_squarable(velocity);
}

NBody3DWorld::NBody3DWorld(sim_core::SimulationSettings simulation_settings,
                           NBodySettings nbody_settings, std::vector<Body3D> bodies)
    : simulation_settings_{simulation_settings},
      nbody_settings_{nbody_settings},
      bodies_{std::move(bodies)},
      step_{time::FixedStep::create(simulation_settings.dt)}
{
}

sim_core::StepStatus NBody3DWorld::validate() const
{
    if (!simulation_settings_.is_valid()) // dt > 0, finite
    {
        return sim_core::StepStatus::InvalidSettings;
    }
    if (!nbody_settings_.is_valid()) // G, softening, and its square
    {
        return sim_core::StepStatus::InvalidSettings;
    }
    for (const Body3D& body : bodies_)
    {
        if (!body.is_valid())
        {
            return sim_core::StepStatus::InvalidState;
        }
    }
    return sim_core::StepStatus::Ok;
}

std::vector<math::Vec3> NBody3DWorld::compute_accelerations() const
{
    const std::size_t count = bodies_.size();
    std::vector<math::Vec3> accelerations(count); // cleared to zero

    const math::Real g = nbody_settings_.g;
    const math::Real softening_squared =
        nbody_settings_.softening * nbody_settings_.softening;

    // Ascending pair order, so a run repeats (docs/04). Both members of a pair
    // are written in the same visit, which makes the forces exactly equal and
    // opposite and is what keeps momentum and angular momentum exact.
    for (std::size_t i = 0; i < count; ++i)
    {
        for (std::size_t j = i + 1; j < count; ++j)
        {
            // The pull on i scales with m_j and the pull on j with m_i. A pair
            // with both couplings zero (g == 0) contributes nothing at any
            // separation, and is skipped before 1/r^3 is formed: below about
            // 1.8e-103 apart that overflows to +inf, and zero times inf is NaN
            // (issue #49). Otherwise exact, since the skipped terms are zeros.
            const math::Real pull_on_i = g * bodies_[j].mass;
            const math::Real pull_on_j = g * bodies_[i].mass;
            if (pull_on_i == math::Real{0} && pull_on_j == math::Real{0})
            {
                continue;
            }
            const math::Vec3 delta = bodies_[j].position - bodies_[i].position;
            const math::Real r2 = math::dot(delta, delta) + softening_squared;
            if (!(r2 > math::Real{0}))
            {
                continue; // coincident with no softening: no direction to pull
            }
            const math::Real inv_r = math::Real{1} / std::sqrt(r2);
            const math::Real inv_r3 = inv_r * inv_r * inv_r;

            accelerations[i] += delta * (pull_on_i * inv_r3);
            accelerations[j] -= delta * (pull_on_j * inv_r3);
        }
    }

    return accelerations;
}

sim_core::StepStatus NBody3DWorld::add(const Body3D& body)
{
    if (!body.is_valid())
    {
        return sim_core::StepStatus::InvalidState;
    }
    bodies_.push_back(body);
    return sim_core::StepStatus::Ok;
}

sim_core::StepStatus NBody3DWorld::remove(std::size_t index)
{
    if (index >= bodies_.size())
    {
        return sim_core::StepStatus::InvalidState;
    }
    bodies_.erase(bodies_.begin() + static_cast<std::ptrdiff_t>(index));
    return sim_core::StepStatus::Ok;
}

sim_core::StepStatus NBody3DWorld::replace(std::size_t index, const Body3D& body)
{
    if (index >= bodies_.size() || !body.is_valid())
    {
        return sim_core::StepStatus::InvalidState;
    }
    bodies_[index] = body;
    return sim_core::StepStatus::Ok;
}

sim_core::StepStatus NBody3DWorld::set_nbody_settings(const NBodySettings& settings)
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

bool NBody3DWorld::apply_impulse(std::size_t index, const math::Vec3& impulse)
{
    if (index >= bodies_.size())
    {
        return false;
    }
    Body3D body = bodies_[index];
    body.velocity += impulse / body.mass;
    if (!body.is_valid())
    {
        return false;
    }
    bodies_[index] = body;
    return true;
}

sim_core::StepResult NBody3DWorld::step()
{
    const sim_core::StepStatus status = validate();
    if (status != sim_core::StepStatus::Ok)
    {
        return sim_core::StepResult{status}; // leave state unchanged
    }

    previous_ = bodies_;

    // Half the move, the pull at the middle of the step, the other half.
    const math::Real dt = simulation_settings_.dt;
    const math::Real half = dt * math::Real{0.5};
    for (Body3D& body : bodies_)
    {
        body.position += body.velocity * half;
    }
    const std::vector<math::Vec3> accelerations = compute_accelerations();
    for (std::size_t i = 0; i < bodies_.size(); ++i)
    {
        bodies_[i].velocity += accelerations[i] * dt;
    }
    for (Body3D& body : bodies_)
    {
        body.position += body.velocity * half;
    }

    for (const Body3D& body : bodies_)
    {
        if (!body.is_valid())
        {
            bodies_.swap(previous_);
            return sim_core::StepResult{sim_core::StepStatus::InvalidState};
        }
    }

    step_->advance();
    return sim_core::StepResult{sim_core::StepStatus::Ok};
}

math::Vec3 total_momentum(const std::vector<Body3D>& bodies)
{
    math::Vec3 momentum{};
    for (const Body3D& body : bodies)
    {
        momentum += body.velocity * body.mass;
    }
    return momentum;
}

math::Real total_kinetic_energy(const std::vector<Body3D>& bodies)
{
    math::Real kinetic = 0.0;
    for (const Body3D& body : bodies)
    {
        kinetic += math::Real{0.5} * body.mass * math::dot(body.velocity, body.velocity);
    }
    return kinetic;
}

math::Real total_potential_energy(const std::vector<Body3D>& bodies, math::Real g,
                                  math::Real softening)
{
    const math::Real softening_squared = softening * softening;

    math::Real potential = 0.0;
    for (std::size_t i = 0; i < bodies.size(); ++i)
    {
        for (std::size_t j = i + 1; j < bodies.size(); ++j)
        {
            const math::Vec3 delta = bodies[j].position - bodies[i].position;
            const math::Real r = std::sqrt(math::dot(delta, delta) + softening_squared);
            // The same guard as compute_accelerations, so a pair contributing
            // no force contributes no potential energy either (docs/04).
            if (!(r > math::Real{0}))
            {
                continue;
            }
            potential -= g * bodies[i].mass * bodies[j].mass / r;
        }
    }
    return potential;
}

math::Real total_energy(const std::vector<Body3D>& bodies, math::Real g,
                        math::Real softening)
{
    return total_kinetic_energy(bodies) + total_potential_energy(bodies, g, softening);
}

math::Vec3 total_angular_momentum(const std::vector<Body3D>& bodies)
{
    math::Vec3 angular{};
    for (const Body3D& body : bodies)
    {
        angular += math::cross(body.position, body.velocity) * body.mass;
    }
    return angular;
}

math::Vec3 circular_velocity(const Body3D& center, math::Real mass, const math::Vec3& position,
                             const math::Vec3& axis, const NBodySettings& settings)
{
    const math::Vec3 away = position - center.position;
    const math::Real r = math::length(away);
    const math::Vec3 out = math::normalize(away);
    // Each pulls on the other, so what bends the path between them is the sum of both.
    const math::Real softened = std::hypot(r, settings.softening);
    const math::Real speed = std::sqrt(settings.g * (center.mass + mass) / softened) * (r / softened);
    if (!(r > math::Real{0}) || !math::is_finite(speed))
    {
        return center.velocity;
    }
    math::Vec3 ahead = math::cross(math::normalize(axis), out);
    if (!(math::length(ahead) > math::Real{1e-9}))
    {
        // The axis points at the body, or there is none: any plane leans as much.
        const bool along_x = std::abs(out.x) > math::Real{0.8};
        ahead = math::cross(along_x ? math::Vec3{0.0, 0.0, 1.0} : math::Vec3{1.0, 0.0, 0.0}, out);
    }
    return center.velocity + math::normalize(ahead) * speed;
}
} // namespace malloy::nbody
