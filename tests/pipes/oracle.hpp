#pragma once

// The laws of pipes once more, written apart from the library, by halving where the library
// uses slopes. Slow, and easy to check by eye.
#include <cmath>
#include <numbers>

#include <malloy/pipes/pipe.hpp>
#include <malloy/pipes/pipe_settings.hpp>

namespace oracle
{
inline constexpr double kPi = std::numbers::pi;

// The x between `low` and `high` where a rising f crosses 0.
template <class F> double zero_of(F&& f, double low, double high)
{
    for (int i = 0; i < 90; ++i)
    {
        const double middle = 0.5 * (low + high);
        (f(middle) > 0 ? high : low) = middle;
    }
    return 0.5 * (low + high);
}

inline double colebrook(double reynolds, double rough)
{
    // 1/sqrt(f) = -2 log10(rough/3.7 + 2.51/(Re sqrt(f))), for x = 1/sqrt(f).
    const double x = zero_of(
        [&](double t) { return t + 2 * std::log10(rough / 3.7 + 2.51 * t / reynolds); }, 1e-3, 1e3);
    return 1 / (x * x);
}

inline double friction(double reynolds, double rough)
{
    if (reynolds <= 2000)
    {
        return 64 / reynolds;
    }
    if (reynolds >= 4000)
    {
        return colebrook(reynolds, rough);
    }
    // Hermite's four cubics.
    const double t = (reynolds - 2000) / 2000;
    const double h = 0.01;
    const double slope = (colebrook(4000 + h, rough) - colebrook(4000 - h, rough)) / (2 * h);
    return (1 + 2 * t) * (1 - t) * (1 - t) * 0.032 +
           t * (1 - t) * (1 - t) * 2000 * (-0.032 / 2000) +
           t * t * (3 - 2 * t) * colebrook(4000, rough) + t * t * (t - 1) * 2000 * slope;
}

inline double area(double diameter)
{
    return kPi * diameter * diameter / 4;
}

// Head lost along a pipe at a flow above 0, without what the way out costs.
inline double loss(const malloy::pipes::PipeSettings& s, const malloy::pipes::Pipe& p, double flow)
{
    const double v = flow / area(p.diameter);
    const double re = s.density * v * p.diameter / s.viscosity;
    return (friction(re, p.roughness / p.diameter) * p.length / p.diameter + p.loss) * v * v /
           (2 * s.gravity);
}

// The flow that a head drives through it, with `exits` speed heads lost on the way out.
inline double flow_at(const malloy::pipes::PipeSettings& s, const malloy::pipes::Pipe& p,
                      double head, double exits)
{
    if (head < 0)
    {
        return -flow_at(s, p, -head, exits);
    }
    return zero_of(
        [&](double q)
        {
            const double v = q / area(p.diameter);
            return loss(s, p, q) + exits * v * v / (2 * s.gravity) - head;
        },
        1e-15, 1e3);
}
} // namespace oracle
