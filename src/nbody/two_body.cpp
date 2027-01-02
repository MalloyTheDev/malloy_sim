#include <malloy/nbody/orbit.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>

namespace malloy::nbody
{
using math::Real;
using math::Vec3;

namespace
{
// The functions that make up the two-body solution (Stiefel and Scheifele 1971, in the
// notation of Mikkola and Aarseth): G_n(b, s) = s^n c_n(b s^2), with b twice the energy for
// each unit of mass, and its sign turned. They are sines and cosines on a closed path and
// their hyperbolic kin on an open one.
struct Gauss
{
    Real g0{1};
    Real g1{0};
    Real g2{0};
    Real g3{0};
};

Gauss gauss(Real b, Real s)
{
    const Real x = b * s * s;
    Real c2 = 0;
    Real c3 = 0;
    if (std::abs(x) < Real{1})
    {
        // The series, where the closed forms would take small numbers from large ones.
        Real two = Real{0.5};
        Real three = Real{1} / 6;
        for (int n = 1; n <= 14; ++n)
        {
            c2 += two;
            c3 += three;
            two *= -x / static_cast<Real>((2 * n + 1) * (2 * n + 2));
            three *= -x / static_cast<Real>((2 * n + 2) * (2 * n + 3));
        }
    }
    else if (x > Real{0})
    {
        const Real w = std::sqrt(x);
        const Real half = std::sin(w / 2);
        c2 = Real{2} * half * half / x;
        c3 = (w - std::sin(w)) / (w * x);
    }
    else
    {
        const Real w = std::sqrt(-x);
        const Real half = std::sinh(w / 2);
        c2 = Real{2} * half * half / -x;
        c3 = (std::sinh(w) - w) / (w * -x);
    }
    return {Real{1} - x * c2, s * (Real{1} - x * c3), s * s * c2, s * s * s * c3};
}
} // namespace

std::optional<RelativeMotion> two_body_motion(const RelativeMotion& start, Real strength, Real time)
{
    const Real r0 = math::length(start.position);
    const Real outward = math::dot(start.position, start.velocity);
    const Real b = Real{2} * strength / r0 - math::length_squared(start.velocity);
    if (!(r0 > Real{0}) || !std::isfinite(b) || !std::isfinite(outward) || !std::isfinite(time))
    {
        return std::nullopt;
    }
    // Two that pull each other and hardly pass each other meet, or come so near that no
    // number of digits is enough.
    const Real turning = math::length_squared(math::cross(start.position, start.velocity));
    if (strength > Real{0} && !(turning > Real{1e-12} * strength * r0))
    {
        return std::nullopt;
    }

    // On a closed path whole rounds change nothing.
    Real t = time;
    if (b > Real{0} && strength > Real{0})
    {
        t = std::fmod(t, Real{2} * std::numbers::pi_v<Real> * strength / (b * std::sqrt(b)));
    }
    // Time as a function of s, which grows all the way, because the distance is its slope.
    const Real way = t < Real{0} ? Real{-1} : Real{1};
    const auto time_at = [&](const Gauss& g) {
        return r0 * g.g1 + outward * g.g2 + strength * g.g3;
    };
    const auto distance_at = [&](const Gauss& g) {
        return r0 * g.g0 + outward * g.g1 + strength * g.g2;
    };
    Real low = 0;
    Real high = std::abs(t) / r0;
    if (b < Real{0})
    {
        high = std::min(high, Real{1} / std::sqrt(-b)); // time grows like exp(s sqrt(-b)) there
    }
    for (int i = 0; i < 2000; ++i)
    {
        const Gauss g = gauss(b, way * high);
        const Real there = way * time_at(g);
        if (!std::isfinite(there))
        {
            return std::nullopt;
        }
        if (there >= std::abs(t))
        {
            break;
        }
        low = high;
        high = high > Real{0} ? high * Real{1.5} : Real{1};
    }
    Real s = (low + high) / 2;
    bool found = false;
    for (int i = 0; i < 200 && !found; ++i)
    {
        const Gauss g = gauss(b, way * s);
        const Real off = way * time_at(g) - std::abs(t);
        (off > Real{0} ? high : low) = s;
        const Real slope = distance_at(g);
        Real next = slope > Real{0} ? s - off / slope : low;
        if (!(next > low && next < high))
        {
            next = (low + high) / 2;
        }
        constexpr Real close = 4 * std::numeric_limits<Real>::epsilon();
        found = std::abs(next - s) <= close * s || high - low <= close * high;
        s = next;
    }
    if (!found)
    {
        return std::nullopt;
    }
    const Gauss g = gauss(b, way * s);
    const Real r = distance_at(g);
    if (!(r > Real{0}) || !std::isfinite(r))
    {
        return std::nullopt;
    }
    const Real f = Real{1} - strength * g.g2 / r0;
    const Real h = r0 * g.g1 + outward * g.g2;
    const Real df = -strength * g.g1 / (r * r0);
    const Real dh = Real{1} - strength * g.g2 / r;
    RelativeMotion out{start.position * f + start.velocity * h,
                       start.position * df + start.velocity * dh};
    if (!math::is_finite(out.position) || !math::is_finite(out.velocity))
    {
        return std::nullopt;
    }
    return out;
}
} // namespace malloy::nbody
