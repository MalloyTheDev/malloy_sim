#include <malloy/formula/formula.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

// Working a formula out, with its slopes or without them.
namespace malloy::formula
{
using detail::Op;
using math::Real;

namespace
{
constexpr Real not_a_number = std::numeric_limits<Real>::quiet_NaN();

// A slope of 0 stays 0, also where the function has a corner or a wall, as sqrt has at 0.
Real chain(Real outer, Real inner) { return inner == 0.0 ? 0.0 : outer * inner; }

// Each of these is not a number when one of the two is not, where std::fmin() and
// std::pow() would hide it.
Real smaller(Real a, Real b)
{
    return std::isnan(a) || std::isnan(b) ? not_a_number : (b < a ? b : a);
}
Real larger(Real a, Real b)
{
    return std::isnan(a) || std::isnan(b) ? not_a_number : (b > a ? b : a);
}
Real to_the_power(Real a, Real b)
{
    return std::isnan(a) || std::isnan(b) ? not_a_number : std::pow(a, b);
}

Real compared(Op op, Real a, Real b)
{
    if (std::isnan(a) || std::isnan(b))
    {
        return not_a_number;
    }
    const bool yes = op == Op::Less         ? a < b
                     : op == Op::Greater    ? a > b
                     : op == Op::LessOrSame ? a <= b
                                            : a >= b;
    return yes ? 1.0 : 0.0;
}
} // namespace

bool Formula::uses(std::size_t name) const
{
    return std::find(used_.begin(), used_.end(), name) != used_.end();
}

Real Formula::value(std::span<const Real> values) const
{
    return values.size() == names_ && !steps_.empty() ? run<false>(values, nullptr) : not_a_number;
}

Real Formula::value(std::span<const Real> values, std::span<Real> slopes) const
{
    std::fill(slopes.begin(), slopes.end(), 0.0);
    return values.size() == names_ && slopes.size() == names_ && !steps_.empty()
               ? run<true>(values, slopes.data())
               : not_a_number;
}

// Every value that waits takes one place, and with slopes one more for each name used.
template <bool with_slopes>
Real Formula::run(std::span<const Real> values, [[maybe_unused]] Real* slopes) const
{
    // A text of 500 characters cannot make more than 250 values wait.
    std::array<Real, max_text / 2 + 1> v; // each place is written before it is read
    v[0] = Real{0};                       // as this one is too, which not every compiler sees
    [[maybe_unused]] std::array<Real, with_slopes ? 1024 : 1> few;
    [[maybe_unused]] std::vector<Real> many;
    [[maybe_unused]] Real* d = few.data();
    [[maybe_unused]] const std::size_t width = used_.size();
    if constexpr (with_slopes)
    {
        if (depth_ * width > few.size())
        {
            many.resize(depth_ * width);
            d = many.data();
        }
    }
    std::size_t n = 0; // how many wait
    [[maybe_unused]] const auto slope = [&](std::size_t place) { return d + place * width; };
    // The slopes of the value at `place` from those of it and the one after it.
    const auto mix = [&]([[maybe_unused]] std::size_t place, [[maybe_unused]] Real by_a,
                         [[maybe_unused]] Real by_b)
    {
        if constexpr (with_slopes)
        {
            Real* const a = slope(place);
            const Real* const b = slope(place + 1);
            for (std::size_t i = 0; i < width; ++i)
            {
                a[i] = chain(by_a, a[i]) + chain(by_b, b[i]);
            }
        }
    };
    const auto scale = [&]([[maybe_unused]] Real by)
    {
        if constexpr (with_slopes)
        {
            Real* const a = slope(n - 1);
            for (std::size_t i = 0; i < width; ++i)
            {
                a[i] = chain(by, a[i]);
            }
        }
    };
    const auto copy = [&]([[maybe_unused]] std::size_t from, [[maybe_unused]] std::size_t to)
    {
        if constexpr (with_slopes)
        {
            std::copy_n(slope(from), width, slope(to));
        }
    };

    for (const detail::Step& step : steps_)
    {
        switch (step.op)
        {
        case Op::Number:
        case Op::Name:
            v[n++] = step.op == Op::Number ? step.number : values[step.name];
            if constexpr (with_slopes)
            {
                for (std::size_t i = 0; i < width; ++i)
                {
                    slope(n - 1)[i] = step.op == Op::Name && used_[i] == step.name ? 1.0 : 0.0;
                }
            }
            break;
        case Op::Negative:
            v[n - 1] = -v[n - 1];
            scale(-1.0);
            break;
        case Op::Square:
            scale(2.0 * v[n - 1]);
            v[n - 1] = v[n - 1] * v[n - 1];
            break;
        case Op::Cube:
            scale(3.0 * v[n - 1] * v[n - 1]);
            v[n - 1] = v[n - 1] * v[n - 1] * v[n - 1];
            break;
        case Op::PowerOf:
            if constexpr (with_slopes)
            {
                scale(step.number == 0.0 ? 0.0
                                         : step.number * std::pow(v[n - 1], step.number - 1.0));
            }
            v[n - 1] = to_the_power(v[n - 1], step.number);
            break;
        case Op::Abs:
            scale(v[n - 1] > 0.0 ? 1.0 : v[n - 1] < 0.0 ? -1.0 : 0.0);
            v[n - 1] = std::abs(v[n - 1]);
            break;
        case Op::Sqrt:
            v[n - 1] = std::sqrt(v[n - 1]);
            scale(0.5 / v[n - 1]);
            break;
        case Op::Exp:
            v[n - 1] = std::exp(v[n - 1]);
            scale(v[n - 1]);
            break;
        case Op::Log:
            scale(1.0 / v[n - 1]);
            v[n - 1] = std::log(v[n - 1]);
            break;
        case Op::Sin:
            if constexpr (with_slopes)
            {
                scale(std::cos(v[n - 1]));
            }
            v[n - 1] = std::sin(v[n - 1]);
            break;
        case Op::Cos:
            if constexpr (with_slopes)
            {
                scale(-std::sin(v[n - 1]));
            }
            v[n - 1] = std::cos(v[n - 1]);
            break;
        case Op::Tan:
            v[n - 1] = std::tan(v[n - 1]);
            scale(1.0 + v[n - 1] * v[n - 1]);
            break;
        case Op::Add:
        case Op::Subtract:
        {
            const Real sign = step.op == Op::Add ? 1.0 : -1.0;
            --n;
            mix(n - 1, 1.0, sign);
            v[n - 1] = v[n - 1] + sign * v[n];
            break;
        }
        case Op::Multiply:
            --n;
            mix(n - 1, v[n], v[n - 1]);
            v[n - 1] = v[n - 1] * v[n];
            break;
        case Op::Divide:
        {
            --n;
            const Real q = v[n - 1] / v[n];
            mix(n - 1, 1.0 / v[n], -q / v[n]);
            v[n - 1] = q;
            break;
        }
        case Op::Power:
        {
            --n;
            const Real a = v[n - 1];
            const Real b = v[n];
            const Real p = to_the_power(a, b);
            if constexpr (with_slopes)
            {
                mix(n - 1, b == 0.0 ? 0.0 : b * std::pow(a, b - 1.0),
                    p == 0.0 ? 0.0 : p * std::log(a));
            }
            v[n - 1] = p;
            break;
        }
        case Op::Atan2:
        {
            --n;
            const Real y = v[n - 1];
            const Real x = v[n];
            if constexpr (with_slopes)
            {
                // Divided twice, as the square of the distance may not fit in a number.
                const Real r = std::hypot(x, y);
                mix(n - 1, x / r / r, -y / r / r);
            }
            v[n - 1] = std::atan2(y, x);
            break;
        }
        case Op::Min:
        case Op::Max:
        {
            --n;
            const Real a = v[n - 1];
            const Real b = v[n];
            v[n - 1] = step.op == Op::Min ? smaller(a, b) : larger(a, b);
            if (step.op == Op::Min ? b < a : b > a)
            {
                copy(n, n - 1);
            }
            break;
        }
        case Op::Less:
        case Op::Greater:
        case Op::LessOrSame:
        case Op::GreaterOrSame:
            --n;
            v[n - 1] = compared(step.op, v[n - 1], v[n]);
            break;
        case Op::Clamp:
        {
            n -= 2;
            const Real x = v[n - 1];
            const Real low = v[n];
            const Real high = v[n + 1];
            const Real raised = larger(x, low);
            v[n - 1] = low <= high ? smaller(raised, high) : not_a_number;
            if (raised > high)
            {
                copy(n + 1, n - 1);
            }
            else if (low > x)
            {
                copy(n, n - 1);
            }
            break;
        }
        case Op::If:
            n -= 2;
            if (std::isnan(v[n - 1]))
            {
                break; // stays not a number
            }
            copy(v[n - 1] != 0.0 ? n : n + 1, n - 1);
            v[n - 1] = v[n - 1] != 0.0 ? v[n] : v[n + 1];
            break;
        }
    }
    if constexpr (with_slopes)
    {
        for (std::size_t i = 0; i < width; ++i)
        {
            slopes[used_[i]] = slope(0)[i];
        }
    }
    return v[0];
}
} // namespace malloy::formula
