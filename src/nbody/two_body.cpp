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
constexpr Real pi = std::numbers::pi_v<Real>;

// Two that pull each other meet when the square of what turns them, |r x v|^2, is not above
// this share of strength times distance.
constexpr Real least_turning = Real{1e-12};

// What is smaller than this beside 1 is rounding, and has no direction.
constexpr Real rounding = 16 * std::numeric_limits<Real>::epsilon();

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

// An angle from -2 pi to 2 pi as the same one from 0 up to 2 pi, and never -0.
Real from_0(Real angle)
{
    const Real up = angle < Real{0} ? angle + 2 * pi : std::abs(angle);
    return up < 2 * pi ? up : up - 2 * pi;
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
    if (strength > Real{0} && !(turning > least_turning * strength * r0))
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

std::optional<RelativeMotion> on_orbit(const OrbitShape& shape, Real strength)
{
    const Real e = shape.eccentricity;
    if (!(e >= Real{0}) || !(shape.semi_major > Real{0}) || !(strength > Real{0}))
    {
        return std::nullopt;
    }
    const Real nearest = e < Real{1} ? shape.semi_major * (Real{1} - e) : shape.semi_major;
    const Real p = nearest * (Real{1} + e);
    // 1 + cos of the true anomaly, which keeps its digits at the far end, where the two sums
    // below are small.
    const Real half = std::cos(shape.true_anomaly / 2);
    const Real ahead = Real{2} * half * half;
    const Real closing = (Real{1} - e) + e * ahead; // 1 + e cos
    const Real r = p / closing;
    const Real speed = std::sqrt(strength / p);
    if (!(r > Real{0}) || !(speed > Real{0}))
    {
        return std::nullopt;
    }
    const Real sine = std::sin(shape.true_anomaly);
    const Real x = r * std::cos(shape.true_anomaly);
    const Real y = r * sine;
    const Real vx = -speed * sine;
    const Real vy = speed * (ahead - (Real{1} - e)); // e + cos

    // The path's own axes: to the nearest point, and a quarter turn on from there.
    const Real cos_node = std::cos(shape.node);
    const Real sin_node = std::sin(shape.node);
    const Real cos_tilt = std::cos(shape.inclination);
    const Real sin_tilt = std::sin(shape.inclination);
    const Real cos_arg = std::cos(shape.argument);
    const Real sin_arg = std::sin(shape.argument);
    const Vec3 to_nearest{cos_node * cos_arg - sin_node * sin_arg * cos_tilt,
                          sin_node * cos_arg + cos_node * sin_arg * cos_tilt, sin_arg * sin_tilt};
    const Vec3 quarter_on{-cos_node * sin_arg - sin_node * cos_arg * cos_tilt,
                          -sin_node * sin_arg + cos_node * cos_arg * cos_tilt, cos_arg * sin_tilt};
    const RelativeMotion out{to_nearest * x + quarter_on * y, to_nearest * vx + quarter_on * vy};
    if (!math::is_finite(out.position) || !math::is_finite(out.velocity))
    {
        return std::nullopt;
    }
    return out;
}

std::optional<Real> true_anomaly(Real eccentricity, Real mean_anomaly)
{
    const Real e = eccentricity;
    if (!(e >= Real{0} && e < Real{1}) || !std::isfinite(mean_anomaly))
    {
        return std::nullopt;
    }
    // Kepler's equation, E - e sin E = M, for the half round after the nearest point. The one
    // before it is its mirror image.
    const Real in_round = std::remainder(mean_anomaly, 2 * pi);
    const Real m = std::abs(in_round);
    // Written as a sum of two parts above 0, so that no digits go at a small E and an e near 1.
    // (gauss(1, E).g3 is E - sin E.)
    const auto mean_at = [e](Real at) { return (Real{1} - e) * at + e * gauss(Real{1}, at).g3; };
    // None of these is below the answer, the cube root because E - sin E >= E^3 / pi^2 up to pi.
    // The curve bends upward, so Newton's method comes down to the answer from there without
    // ever passing it, until rounding stops it. It has not been seen to take more than 8 steps.
    Real at = std::min({pi, m + e, m / (Real{1} - e)});
    if (e > Real{0})
    {
        at = std::min(at, std::cbrt(pi * pi * m / e));
    }
    for (int i = 0; i < 20; ++i)
    {
        const Real half = std::sin(at / 2);
        const Real slope = (Real{1} - e) + Real{2} * e * half * half; // 1 - e cos E
        const Real next = at - (mean_at(at) - m) / slope;
        if (!(next < at))
        {
            break;
        }
        at = next;
    }
    // The true anomaly is E + 2 atan(b sin E / (1 - b cos E)). What it is ahead of the mean one
    // is the same in every round.
    const Real root = std::sqrt((Real{1} - e) * (Real{1} + e));
    const Real b = e / (Real{1} + root);
    const Real less = (Real{1} - e + root) / (Real{1} + root); // 1 - b
    const Real half = std::sin(at / 2);
    const Real more =
        (at - m) + Real{2} * std::atan2(b * std::sin(at), less + Real{2} * b * half * half);
    return mean_anomaly + std::copysign(more, in_round);
}

std::optional<OrbitShape> orbit_shape(const RelativeMotion& motion, Real strength)
{
    const Real r = math::length(motion.position);
    const Vec3 turning = math::cross(motion.position, motion.velocity);
    const Real turn = math::length(turning);
    const Real p = turn * turn / strength;
    if (!(strength > Real{0}) || !(p > least_turning * r))
    {
        return std::nullopt;
    }
    OrbitShape shape;
    // The eccentricity times the cosine and the sine of the true anomaly.
    const Real along = p / r - Real{1};
    const Real across = math::dot(motion.position, motion.velocity) / r * (turn / strength);
    const Real e = std::hypot(along, across);
    const bool round = e < rounding;
    shape.eccentricity = round ? Real{0} : e;
    shape.semi_major = p / (Real{1} + shape.eccentricity);
    if (shape.eccentricity < Real{1})
    {
        shape.semi_major /= Real{1} - shape.eccentricity;
    }

    // The direction of the node, and the one a quarter turn on from it along the path.
    const Real side = std::hypot(turning.x, turning.y);
    Vec3 axis = turning / turn;
    Vec3 node{1, 0, 0};
    if (side > rounding * turn)
    {
        node = Vec3{-turning.y, turning.x, 0} / side;
        shape.inclination = std::atan2(side, turning.z);
        shape.node = from_0(std::atan2(turning.x, -turning.y));
    }
    else
    {
        axis = Vec3{0, 0, turning.z > Real{0} ? Real{1} : Real{-1}};
        shape.inclination = turning.z > Real{0} ? Real{0} : pi;
    }
    const Real from_node = std::atan2(math::dot(motion.position, math::cross(axis, node)),
                                      math::dot(motion.position, node));
    shape.true_anomaly = round ? from_node : std::atan2(across, along);
    shape.argument = from_0(from_node - shape.true_anomaly);
    if (!(shape.semi_major > Real{0})) // 0 or not a number when something went out of range
    {
        return std::nullopt;
    }
    return shape;
}

std::optional<Real> orbit_period(Real semi_major, Real strength)
{
    // Not by way of a^3, which leaves the range first.
    const Real time = 2 * pi * semi_major * std::sqrt(semi_major / strength);
    if (!(semi_major > Real{0}) || !(strength > Real{0}) || !(time > Real{0}) ||
        !std::isfinite(time))
    {
        return std::nullopt;
    }
    return time;
}
} // namespace malloy::nbody
