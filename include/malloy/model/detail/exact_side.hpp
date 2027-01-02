#pragma once

#include <array>
#include <cfloat>
#include <cmath>
#include <cstddef>
#include <limits>

#include <malloy/math/real.hpp>
#include <malloy/math/vec3.hpp>

// On which side of a plane a point lies, without rounding. Written from the method of
// Shewchuk 1997, "Adaptive Precision Floating-Point Arithmetic and Fast Robust Geometric
// Predicates": a number is kept as a sum of doubles that don't overlap, smallest first, so
// sums and products come out whole. Not for users of the library.
//
// It needs doubles that are rounded to 53 bits after every operation, never fused and never
// kept in wider registers, which is how this project is built (docs/04). It calls no
// std::fma for that reason: nothing here then depends on how a library makes one.
//
// The sign is exact as long as every coordinate is 0 or has a size from 1e-70 to 1e70. With
// smaller ones the last parts of a product can fall below the smallest double and be lost,
// so the answer can be 0 or wrong. With larger ones, or one that is not finite, a product
// can be infinite, and the answer is then 0. A model has nothing larger than max_number.
namespace malloy::model::detail
{
using math::Real;
using math::Vec3;

static_assert(std::numeric_limits<Real>::is_iec559 && std::numeric_limits<Real>::digits == 53);
static_assert(FLT_EVAL_METHOD == 0, "results have to be rounded to doubles after every step");

// A sum or product as it is rounded, and what rounding took away: both together are exact.
struct Exact
{
    Real value{0.0};
    Real rest{0.0};
};

inline Exact two_sum(Real a, Real b) // Knuth, in any order of size
{
    const Real x = a + b;
    const Real b_part = x - a;
    const Real a_part = x - b_part;
    return {x, (a - a_part) + (b - b_part)};
}

inline Exact two_diff(Real a, Real b)
{
    return two_sum(a, -b);
}

// Into two halves of 26 bits, whose products are exact (Veltkamp, in Dekker 1971).
inline Exact split(Real a)
{
    constexpr Real splitter = 134217729.0; // 2^27 + 1
    const Real c = splitter * a;
    const Real high = c - (c - a);
    return {high, a - high};
}

inline Exact two_product(Real a, Real b) // Dekker 1971
{
    const Real x = a * b;
    const Exact p = split(a);
    const Exact q = split(b);
    const Real rest =
        ((p.value * q.value - x) + p.value * q.rest + p.rest * q.value) + p.rest * q.rest;
    return {x, rest};
}

// A number as a sum of at most N doubles that don't overlap, smallest first and none of them
// 0. No parts is 0.
template <std::size_t N>
struct Sum
{
    std::array<Real, N> part{};
    std::size_t count{0};

    void push(Real value)
    {
        if (value != 0.0)
        {
            part[count] = value;
            ++count;
        }
    }

    // Shewchuk's grow-expansion, with the zeros left out. There has to be a place left.
    void add(Real value)
    {
        const std::size_t before = count;
        count = 0;
        for (std::size_t i = 0; i < before; ++i)
        {
            const Exact sum = two_sum(value, part[i]);
            push(sum.rest); // never past part i, which has been read
            value = sum.value;
        }
        push(value);
    }

    // The largest part outweighs all the others together.
    int sign() const
    {
        return count == 0 ? 0 : part[count - 1] > 0.0 ? 1 : part[count - 1] < 0.0 ? -1 : 0;
    }
};

template <std::size_t N, std::size_t M>
Sum<N + M> plus(const Sum<N>& a, const Sum<M>& b)
{
    Sum<N + M> out;
    for (std::size_t i = 0; i < a.count; ++i)
    {
        out.push(a.part[i]);
    }
    for (std::size_t i = 0; i < b.count; ++i)
    {
        out.add(b.part[i]);
    }
    return out;
}

// Times one double, added to what is there.
template <std::size_t N, std::size_t M>
void add_product(Sum<N>& to, const Sum<M>& a, Real b)
{
    for (std::size_t i = 0; i < a.count; ++i)
    {
        const Exact product = two_product(a.part[i], b);
        to.add(product.rest);
        to.add(product.value);
    }
}

// a b, and -a b for a factor of -1.
template <std::size_t N, std::size_t M>
Sum<2 * N * M> times(const Sum<N>& a, const Sum<M>& b, Real factor = 1.0)
{
    Sum<2 * N * M> out;
    for (std::size_t i = 0; i < b.count; ++i)
    {
        add_product(out, a, factor * b.part[i]);
    }
    return out;
}

inline Sum<2> difference(Real a, Real b)
{
    const Exact d = two_diff(a, b);
    Sum<2> out;
    out.push(d.rest);
    out.push(d.value);
    return out;
}

// z (p q' - p' q)
inline Sum<64> slab(const Sum<2>& z, const Sum<2>& p, const Sum<2>& q_other,
                    const Sum<2>& p_other, const Sum<2>& q)
{
    return times(plus(times(p, q_other), times(p_other, q, -1.0)), z);
}

// The determinant of a - d, b - d and c - d, with no shortcut.
inline int exact_side(const Vec3& a, const Vec3& b, const Vec3& c, const Vec3& d)
{
    const Sum<2> ax = difference(a.x, d.x);
    const Sum<2> ay = difference(a.y, d.y);
    const Sum<2> az = difference(a.z, d.z);
    const Sum<2> bx = difference(b.x, d.x);
    const Sum<2> by = difference(b.y, d.y);
    const Sum<2> bz = difference(b.z, d.z);
    const Sum<2> cx = difference(c.x, d.x);
    const Sum<2> cy = difference(c.y, d.y);
    const Sum<2> cz = difference(c.z, d.z);
    return plus(plus(slab(az, bx, cy, cx, by), slab(bz, cx, ay, ax, cy)),
                slab(cz, ax, by, bx, ay))
        .sign();
}

// The side of the plane through a, b and c that d is on: 1 when a, b and c run clockwise as
// seen from d, -1 when they run the other way, 0 when d lies on the plane.
inline int side(const Vec3& a, const Vec3& b, const Vec3& c, const Vec3& d)
{
    const Real ax = a.x - d.x;
    const Real ay = a.y - d.y;
    const Real az = a.z - d.z;
    const Real bx = b.x - d.x;
    const Real by = b.y - d.y;
    const Real bz = b.z - d.z;
    const Real cx = c.x - d.x;
    const Real cy = c.y - d.y;
    const Real cz = c.z - d.z;
    const Real value =
        az * (bx * cy - cx * by) + bz * (cx * ay - ax * cy) + cz * (ax * by - bx * ay);
    const Real size = std::abs(az) * (std::abs(bx * cy) + std::abs(cx * by)) +
                      std::abs(bz) * (std::abs(cx * ay) + std::abs(ax * cy)) +
                      std::abs(cz) * (std::abs(ax * by) + std::abs(bx * ay));
    // Most answers are plain. This is the most that rounding can change the sum above in, in
    // this order of its terms (docs/research/model/SCOPE.md has the derivation).
    constexpr Real epsilon = 0.5 * std::numeric_limits<Real>::epsilon();
    constexpr Real bound = (7.0 + 56.0 * epsilon) * epsilon;
    if (std::abs(value) > bound * size)
    {
        return value > 0.0 ? 1 : -1;
    }
    return math::is_finite(size) ? exact_side(a, b, c, d) : 0;
}
} // namespace malloy::model::detail
