#include <malloy/springs/springs.hpp>

#include <cmath>
#include <cstddef>
#include <utility>
#include <vector>

#include <malloy/math/math.hpp>
#include <malloy/sim_core/sim_core.hpp>
#include <malloy/springs/detail/spring_stability.hpp>

namespace malloy::springs
{
bool Spring::is_valid() const
{
    return a != b && rest_length >= math::Real{0} && stiffness >= math::Real{0} &&
           damping >= math::Real{0} && math::is_finite(rest_length) &&
           math::is_finite(stiffness) && math::is_finite(damping);
}

bool SpringBody2D::is_valid() const
{
    return mass > math::Real{0} && math::is_finite(mass) &&
           math::is_squarable(position) && math::is_squarable(velocity);
}

SpringId SpringNetwork::add(const Spring& spring)
{
    springs_.push_back(spring);
    return springs_.size() - 1;
}

bool SpringNetwork::remove(SpringId id)
{
    if (id >= springs_.size())
    {
        return false;
    }
    // erase rather than swap-and-pop: the relative order of the remaining
    // springs is part of the contract, because it decides accumulation order.
    springs_.erase(springs_.begin() + static_cast<std::ptrdiff_t>(id));
    return true;
}

bool SpringNetwork::is_valid_for(std::size_t body_count) const
{
    for (const Spring& s : springs_)
    {
        if (!s.is_valid() || s.a >= body_count || s.b >= body_count)
        {
            return false;
        }
    }
    return true;
}

void accumulate_spring_forces(const SpringNetwork& network,
                              const std::vector<SpringBody2D>& bodies,
                              std::vector<math::Vec2>& forces)
{
    const std::size_t count = bodies.size();
    if (forces.size() != count)
    {
        return; // caller error: the buffer must already match the bodies
    }

    // Network order, deliberately. See the header: the traversal order is
    // observable because floating-point addition is not associative.
    for (const Spring& spring : network.springs())
    {
        if (!spring.is_valid() || spring.a >= count || spring.b >= count)
        {
            continue;
        }

        const SpringBody2D& a = bodies[spring.a];
        const SpringBody2D& b = bodies[spring.b];

        const math::Vec2 delta = b.position - a.position;
        const math::Real length_squared = math::dot(delta, delta);
        if (!(length_squared > math::Real{0}) || !math::is_finite(length_squared))
        {
            // Coincident endpoints have no axis, so there is no direction in
            // which this spring could act. Contribute nothing rather than
            // inventing one.
            continue;
        }

        const math::Real length = std::sqrt(length_squared);
        const math::Vec2 axis = delta / length;        // a toward b
        const math::Real extension = length - spring.rest_length;
        // Axial relative velocity, not the full relative speed: a damper
        // resists motion along its own axis, and the sign is what makes it
        // oppose rather than drive the motion.
        const math::Real axial_speed = math::dot(b.velocity - a.velocity, axis);

        const math::Vec2 force =
            axis * (spring.stiffness * extension + spring.damping * axial_speed);

        // Equal and opposite by construction, so a spring network cannot change
        // total momentum. ADDED, so a body shared by several springs collects
        // every contribution.
        forces[spring.a] += force;
        forces[spring.b] -= force;
    }
}

SpringWorld::SpringWorld(sim_core::SimulationSettings simulation_settings,
                         SpringNetwork network, std::vector<SpringBody2D> bodies)
    : simulation_settings_{simulation_settings},
      network_{std::move(network)},
      // Copy the input storage so a retained pointer cannot change a cached mass.
      bodies_{bodies},
      forces_(bodies_.size()),
      step_{time::FixedStep::create(simulation_settings.dt)},
      stability_{detail::check_stability(simulation_settings_, network_, bodies_)}
{
}

SpringWorld& SpringWorld::operator=(const SpringWorld& other)
{
    if (this != &other)
    {
        // Copy before changing this world so allocation failure cannot leave
        // a cached stability result paired with different settings or inputs.
        SpringWorld copy(other);
        swap(copy);
    }
    return *this;
}

SpringWorld::SpringWorld(SpringWorld&& other) noexcept
{
    swap(other);
}

SpringWorld& SpringWorld::operator=(SpringWorld&& other) noexcept
{
    SpringWorld moved(std::move(other));
    swap(moved);
    return *this;
}

void SpringWorld::swap(SpringWorld& other) noexcept
{
    using std::swap;
    swap(simulation_settings_, other.simulation_settings_);
    swap(network_, other.network_);
    swap(bodies_, other.bodies_);
    swap(forces_, other.forces_);
    swap(previous_, other.previous_);
    swap(step_, other.step_);
    swap(stability_, other.stability_);
}

sim_core::StepStatus SpringWorld::validate() const
{
    return detail::validate_world(simulation_settings_, network_, bodies_, stability_);
}

sim_core::StepStatus SpringWorld::take(SpringNetwork network, std::vector<SpringBody2D> bodies,
                                       std::vector<math::Vec2> forces)
{
    const auto stability = detail::check_stability(simulation_settings_, network, bodies);
    const sim_core::StepStatus status =
        detail::validate_world(simulation_settings_, network, bodies, stability);
    if (status == sim_core::StepStatus::Ok)
    {
        network_ = std::move(network);
        bodies_ = std::move(bodies);
        forces_ = std::move(forces);
        stability_ = stability;
    }
    return status;
}

sim_core::StepStatus SpringWorld::add(const SpringBody2D& body)
{
    std::vector<SpringBody2D> bodies = bodies_;
    bodies.push_back(body);
    std::vector<math::Vec2> forces = forces_;
    forces.emplace_back();
    return take(network_, std::move(bodies), std::move(forces));
}

sim_core::StepStatus SpringWorld::remove(std::size_t index)
{
    if (index >= bodies_.size())
    {
        return sim_core::StepStatus::InvalidState;
    }
    const auto offset = static_cast<std::ptrdiff_t>(index);
    std::vector<SpringBody2D> bodies = bodies_;
    bodies.erase(bodies.begin() + offset);
    std::vector<math::Vec2> forces = forces_;
    forces.erase(forces.begin() + offset);
    SpringNetwork network;
    for (Spring spring : network_.springs())
    {
        if (spring.a == index || spring.b == index)
        {
            continue;
        }
        spring.a -= spring.a > index ? 1 : 0;
        spring.b -= spring.b > index ? 1 : 0;
        network.add(spring);
    }
    return take(std::move(network), std::move(bodies), std::move(forces));
}

sim_core::StepStatus SpringWorld::replace(std::size_t index, const SpringBody2D& body)
{
    if (index >= bodies_.size())
    {
        return sim_core::StepStatus::InvalidState;
    }
    std::vector<SpringBody2D> bodies = bodies_;
    bodies[index] = body;
    return take(network_, std::move(bodies), forces_);
}

sim_core::StepStatus SpringWorld::set_network(const SpringNetwork& network)
{
    return take(network, bodies_, forces_);
}

bool SpringWorld::apply_impulse(std::size_t index, const math::Vec2& impulse)
{
    if (index >= bodies_.size())
    {
        return false;
    }
    SpringBody2D body = bodies_[index];
    body.velocity += impulse / body.mass;
    if (!body.is_valid())
    {
        return false;
    }
    bodies_[index] = body;
    return true;
}

sim_core::StepResult SpringWorld::step()
{
    const sim_core::StepStatus status = validate();
    if (status != sim_core::StepStatus::Ok)
    {
        return sim_core::StepResult{status}; // leave state unchanged
    }

    previous_ = bodies_;

    const math::Real dt = simulation_settings_.dt;
    const std::size_t count = bodies_.size();

    // (1) clear the accumulator.
    forces_.assign(count, math::Vec2{});

    // (2) and (3) evaluate springs in network order, accumulating equal and
    //     opposite endpoint forces.
    accumulate_spring_forces(network_, bodies_, forces_);

    // (4) integrate in stable index order. Semi-implicit (symplectic) Euler:
    //     acceleration, then velocity, then position from the UPDATED velocity,
    //     as in the particle and rigid worlds.
    //
    //     These few lines duplicate ParticleWorld deliberately (ADR 0008). If a
    //     third domain needs the same path, extract a shared integrator.
    for (std::size_t i = 0; i < count; ++i)
    {
        const math::Vec2 acceleration = forces_[i] / bodies_[i].mass;
        bodies_[i].velocity += acceleration * dt;
    }
    for (std::size_t i = 0; i < count; ++i)
    {
        bodies_[i].position += bodies_[i].velocity * dt;
    }

    for (const SpringBody2D& body : bodies_)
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

math::Vec2 total_momentum(const std::vector<SpringBody2D>& bodies)
{
    math::Vec2 momentum{};
    for (const SpringBody2D& body : bodies)
    {
        momentum += body.mass * body.velocity;
    }
    return momentum;
}

math::Real total_kinetic_energy(const std::vector<SpringBody2D>& bodies)
{
    math::Real kinetic = 0.0;
    for (const SpringBody2D& body : bodies)
    {
        kinetic += math::Real{0.5} * body.mass * math::dot(body.velocity, body.velocity);
    }
    return kinetic;
}

math::Real total_elastic_energy(const SpringNetwork& network,
                                const std::vector<SpringBody2D>& bodies)
{
    const std::size_t count = bodies.size();
    math::Real elastic = 0.0;
    for (const Spring& spring : network.springs())
    {
        if (!spring.is_valid() || spring.a >= count || spring.b >= count)
        {
            continue;
        }
        const math::Real length =
            math::distance(bodies[spring.b].position, bodies[spring.a].position);
        const math::Real extension = length - spring.rest_length;
        elastic += math::Real{0.5} * spring.stiffness * extension * extension;
    }
    return elastic;
}
} // namespace malloy::springs
