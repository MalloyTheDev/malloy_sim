#include <malloy/pipes/detail/law.hpp>

#include <limits>
#include <numbers>

namespace malloy::pipes::detail
{
using math::Real;

namespace
{
constexpr Real kSmoothUpTo = 2000.0; // Reynolds numbers
constexpr Real kRoughFrom = 4000.0;
constexpr Real kTiniest = 1e-150;  // m3/s
constexpr int kColebrookSteps = 3; // from Haaland's start, each squares the error

// Colebrook and White: 1/sqrt(f) = -2 log10(rough / 3.7 + 2.51 / (Re sqrt(f))). With X for
// 1/sqrt(f) the gap X + 2 log10(...) rises with X and bends one way, so Newton is safe.
Curve colebrook(Real reynolds, Real rough)
{
    const Real a = rough / 3.7;
    const Real b = 2.51 / reynolds;
    if (!(a > Real{0}) && !(b > Real{0}))
    {
        return {}; // no viscosity and a smooth wall
    }
    const Real per_log = 2 / std::numbers::ln10_v<Real>;
    Real x = -1.8 * std::log10(std::pow(a, 1.11) + 6.9 / reynolds); // Haaland 1983
    for (int i = 0; i < kColebrookSteps; ++i)
    {
        const Real inside = a + b * x;
        x -= (x + per_log * std::log(inside)) / (1 + per_log * b / inside);
    }
    const Real pull = per_log * b / (a + b * x);
    // dX/dRe = (pull X / Re) / (1 + pull), and f = X^-2.
    const Real f = 1 / (x * x);
    return {f, reynolds < std::numeric_limits<Real>::infinity()
                   ? -2 * f * pull / ((1 + pull) * reynolds)
                   : Real{0}};
}
} // namespace

Curve friction(Real reynolds, Real rough)
{
    if (reynolds >= kRoughFrom)
    {
        return colebrook(reynolds, rough);
    }
    const Real smooth = 64 / reynolds;
    if (reynolds <= kSmoothUpTo)
    {
        return {smooth, -smooth / reynolds};
    }
    // The cubic through both ends with their slopes (Hermite).
    const Real width = kRoughFrom - kSmoothUpTo;
    const Real t = (reynolds - kSmoothUpTo) / width;
    const Real low = 64 / kSmoothUpTo;
    const Real low_slope = -low / kSmoothUpTo * width;
    const Curve high = colebrook(kRoughFrom, rough);
    const Real high_slope = high.slope * width;
    const Real rise = high.value - low;
    const Real c2 = 3 * rise - 2 * low_slope - high_slope;
    const Real c3 = low_slope + high_slope - 2 * rise;
    return {low + t * (low_slope + t * (c2 + t * c3)),
            (low_slope + t * (2 * c2 + 3 * t * c3)) / width};
}

Resistance::Resistance(const PipeSettings& settings, const Pipe& pipe, bool forwards,
                       bool into_junction)
{
    const Real bore = pipe.bore();
    const Real speed_head = 1 / (2 * settings.gravity * bore * bore); // v^2 / 2g = this y^2
    reynolds_per_flow = settings.density * pipe.diameter / (settings.viscosity * bore);
    rough = pipe.roughness / pipe.diameter;
    wall_factor = pipe.wall_friction * pipe.length / pipe.diameter * speed_head;
    fitting = (pipe.loss + valve_loss(pipe.opening)) * speed_head;
    if (!into_junction)
    {
        const bool jet = forwards && pipe.jet_diameter > Real{0};
        const Real narrow = jet ? pipe.diameter / pipe.jet_diameter : Real{1};
        exit = narrow * narrow * narrow * narrow * speed_head;
    }
    if (forwards && pipe.has_pump())
    {
        // The laws of likeness: at another speed the flows go with it and the lifts with its
        // square, for the same shape of curve.
        pump_exponent = pipe.pump_exponent;
        pump_rest = pipe.pump_head * pipe.pump_speed * pipe.pump_speed;
        pump_factor = pump_rest > Real{0}
                          ? pump_rest / std::pow(pipe.pump_speed * pipe.pump_flow, pump_exponent)
                          : Real{0};
        // Water that is driven through faster than the pump can lift it finds it in the way,
        // like a bend: that goes with the square of the flow. It joins the curve there with
        // its slope, and is all that is left when the pump stands still.
        pump_ends = pipe.pump_speed * pipe.pump_flow;
        pump_square = pump_exponent / 2 * pipe.pump_head / (pipe.pump_flow * pipe.pump_flow);
    }
}

Curve Resistance::wall(Real y) const
{
    if (!(wall_factor > Real{0}))
    {
        return {};
    }
    if (!(reynolds_per_flow * y > kSmoothUpTo)) // and so at y = 0, without viscosity too
    {
        const Real slope = wall_factor * 64 / reynolds_per_flow;
        return {slope * y, slope};
    }
    const Curve f = friction(reynolds_per_flow * y, rough);
    const Real slope = f.slope == Real{0} ? Real{0} : f.slope * reynolds_per_flow;
    return {wall_factor * f.value * y * y, wall_factor * y * (2 * f.value + slope * y)};
}

Curve Resistance::pump(Real y) const
{
    if (!(pump_square > Real{0}))
    {
        return {};
    }
    if (!(y < pump_ends))
    {
        return {pump_rest * (1 - pump_exponent / 2) + pump_square * y * y, 2 * pump_square * y};
    }
    if (pump_exponent == Real{2})
    {
        return {pump_factor * y * y, 2 * pump_factor * y};
    }
    const Real slope = pump_exponent * pump_factor * std::pow(y, pump_exponent - 1);
    return {slope * y / pump_exponent, slope};
}

Curve Resistance::total(Real y) const
{
    const Curve along = wall(y);
    const Curve lift = pump(y);
    const Real square = fitting + exit;
    return {along.value + square * y * y + lift.value, along.slope + 2 * square * y + lift.slope};
}

Real Resistance::flow_for(Real inertia, Real push, Real guess) const
{
    if (!(push > Real{0}))
    {
        return 0;
    }
    Real low = 0.0;
    Real high = push / inertia;
    if (high < kTiniest)
    {
        return push / (inertia + total(0.0).slope); // the square of such a flow cannot be written
    }
    // Start from the answer for a loss that goes with the square, as seen at the guess.
    const Real at = guess > kTiniest ? std::min(guess, high) : high;
    const Real square = total(at).value / (at * at);
    Real y = 2 * push / (inertia + std::sqrt(inertia * inertia + 4 * square * push));
    y = std::min(y, high);
    for (int i = 0; i < 200; ++i)
    {
        const Curve cost = total(y);
        const Real gap = inertia * y + cost.value - push;
        (gap > Real{0} ? high : low) = y;
        Real next = y - gap / (inertia + cost.slope);
        if (!(next > low && next < high))
        {
            next = gap == Real{0} ? y : low + (high - low) / 2;
        }
        const Real moved = std::abs(next - y);
        y = next;
        if (moved <= 4 * std::numeric_limits<Real>::epsilon() * y)
        {
            break;
        }
    }
    return y;
}
} // namespace malloy::pipes::detail
