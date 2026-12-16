#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <optional>
#include <utility>
#include <vector>

#include <malloy/math/math.hpp>
#include <malloy/sim_core/sim_core.hpp>
#include <malloy/springs/spring.hpp>

namespace malloy::springs::detail
{
using sim_core::StepStatus;
using StabilityCheck = std::pair<StepStatus, std::optional<SpringId>>;

inline constexpr math::Real score_limit{4.0};

inline math::Real round_up(math::Real value)
{
    return std::nextafter(value, std::numeric_limits<math::Real>::infinity());
}

inline math::Real cap_score(math::Real value)
{
    // Saturate a nonfinite result as well. A bound must be strictly below 4.
    return value < score_limit ? value : score_limit;
}

inline math::Real add_scores(math::Real a, math::Real b)
{
    const math::Real sum = a + b;
    return a == 0.0 || b == 0.0 ? sum : cap_score(round_up(sum));
}

struct ScaledPositive
{
    math::Real fraction{};
    int exponent{};
};

inline ScaledPositive decompose(math::Real value)
{
    int exponent{};
    const math::Real fraction = std::frexp(value, &exponent);
    return {fraction, exponent};
}

inline ScaledPositive multiply_up(ScaledPositive a, ScaledPositive b)
{
    if (a.fraction == 0.0 || b.fraction == 0.0)
    {
        return {};
    }
    return {round_up(a.fraction * b.fraction), a.exponent + b.exponent};
}

inline math::Real divide_by_mass(ScaledPositive term, ScaledPositive mass)
{
    if (term.fraction == 0.0)
    {
        return 0.0;
    }

    // Evaluate h^2*k/m and 2*h*c/m without requiring any intermediate
    // physical quantity to fit a double. The bounded mantissa products and
    // division are normal, and exponents of finite doubles fit in an int.
    const auto [fraction, shift] = decompose(round_up(term.fraction / mass.fraction));
    const int exponent = term.exponent - mass.exponent + shift;
    if (exponent >= 3) // a normalized fraction in [0.5, 1) times 2^3 is at least 4
    {
        return score_limit;
    }
    constexpr int min_subnormal_exponent =
        std::numeric_limits<math::Real>::min_exponent -
        std::numeric_limits<math::Real>::digits;
    if (exponent <= min_subnormal_exponent)
    {
        return std::numeric_limits<math::Real>::denorm_min();
    }
    return cap_score(round_up(std::scalbn(fraction, exponent)));
}

template <class Body>
StabilityCheck check_stability(sim_core::SimulationSettings settings,
                               const SpringNetwork& network,
                               const std::vector<Body>& bodies)
{
    if (!settings.is_valid())
    {
        return {StepStatus::InvalidSettings, std::nullopt};
    }
    if (std::any_of(bodies.begin(), bodies.end(), [](const Body& body) {
            return !(body.mass > 0.0) || !math::is_finite(body.mass);
        }) ||
        !network.is_valid_for(bodies.size()))
    {
        return {StepStatus::InvalidState, std::nullopt};
    }
    if (network.size() == 0)
    {
        return {StepStatus::Ok, std::nullopt};
    }

    struct Row
    {
        math::Real edge_sum{};
        math::Real mass_sum{};
    };
    std::vector<Row> rows(bodies.size());
    const ScaledPositive step = decompose(settings.dt);
    const ScaledPositive step_squared = multiply_up(step, step);
    const ScaledPositive twice_step{step.fraction, step.exponent + 1};

    for (SpringId id = 0; id < network.size(); ++id)
    {
        const Spring& spring = network.springs()[id];
        const math::Real ma = bodies[spring.a].mass;
        const math::Real mb = bodies[spring.b].mass;

        // Preserve the reduced-mass validity check from #36. The actual
        // timestep calculation uses the endpoint masses directly.
        const math::Real reduced = 1.0 / (1.0 / ma + 1.0 / mb);
        if (!(reduced > 0.0) || !math::is_finite(reduced))
        {
            return {StepStatus::InvalidState, id};
        }
        if (spring.stiffness == 0.0 && spring.damping == 0.0)
        {
            continue;
        }

        const ScaledPositive elastic = multiply_up(step_squared, decompose(spring.stiffness));
        const ScaledPositive damping = multiply_up(twice_step, decompose(spring.damping));
        const ScaledPositive mass_a = decompose(ma);
        const ScaledPositive mass_b = decompose(mb);
        const math::Real qa = add_scores(divide_by_mass(elastic, mass_a),
                                        divide_by_mass(damping, mass_a));
        const math::Real qb = add_scores(divide_by_mass(elastic, mass_b),
                                        divide_by_mass(damping, mass_b));
        const math::Real edge_score = add_scores(qa, qb);
        const math::Real row_a = cap_score(2.0 * qa);
        const math::Real row_b = cap_score(2.0 * qb);
        if (edge_score == score_limit && std::max(row_a, row_b) == score_limit)
        {
            // Both estimates have failed for this pair alone. Retain the edge
            // index to preserve the ordering of pair and separation failures.
            return {StepStatus::InvalidSettings, id};
        }

        rows[spring.a].edge_sum = add_scores(rows[spring.a].edge_sum, edge_score);
        rows[spring.b].edge_sum = add_scores(rows[spring.b].edge_sum, edge_score);
        rows[spring.a].mass_sum = add_scores(rows[spring.a].mass_sum, row_a);
        rows[spring.b].mass_sum = add_scores(rows[spring.b].mass_sum, row_b);
    }

    // The bounds apply to the same mass-normalized h^2*K + 2*h*C matrix.
    // Take the smaller of the two whole-network maxima (docs/04).
    Row maxima{};
    for (const Row& row : rows)
    {
        maxima.edge_sum = std::max(maxima.edge_sum, row.edge_sum);
        maxima.mass_sum = std::max(maxima.mass_sum, row.mass_sum);
    }
    const bool admissible = std::min(maxima.edge_sum, maxima.mass_sum) < score_limit;
    return {admissible ? StepStatus::Ok : StepStatus::InvalidSettings, std::nullopt};
}

template <class Body>
StepStatus validate_world(sim_core::SimulationSettings settings, const SpringNetwork& network,
                          const std::vector<Body>& bodies, const StabilityCheck& stability)
{
    if (!settings.is_valid())
    {
        return StepStatus::InvalidSettings;
    }
    for (const Body& body : bodies)
    {
        if (!body.is_valid())
        {
            return StepStatus::InvalidState;
        }
    }

    const auto [status, rejected_edge] = stability;
    if (status == StepStatus::InvalidState && !rejected_edge)
    {
        return StepStatus::InvalidState;
    }

    for (SpringId id = 0; id < network.size(); ++id)
    {
        const Spring& spring = network.springs()[id];
        // A growing separation can become unsquarable even when both
        // positions remain valid. The force kernel would skip that spring.
        const auto delta = bodies[spring.b].position - bodies[spring.a].position;
        if (!math::is_finite(math::dot(delta, delta)))
        {
            return StepStatus::InvalidState;
        }
        if (rejected_edge && id == *rejected_edge)
        {
            return status;
        }
    }

    return status;
}
} // namespace malloy::springs::detail
