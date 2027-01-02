#include <malloy/cars/measures.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

namespace malloy::cars
{
using math::Real;

Real road_load(const Car& car, Real speed)
{
    return car.drag_constant + (car.drag_linear + car.drag_square * speed) * speed;
}

Real drive_limit(const Car& car, Real speed)
{
    if (car.power == Real{0})
    {
        return 0.0; // also at a stand, or it would push without ever moving
    }
    if (speed == Real{0})
    {
        return car.drive_force; // a push at a stand takes no power
    }
    return car.drive_force * speed > car.power ? car.power / speed : car.drive_force;
}

Real grip_limit(const Car& car, Slope slope, Real gravity, Real push)
{
    return std::max(Real{0}, gravity * (car.grip * car.moving_mass() * slope.cosine -
                                        push * car.turning_mass * slope.sine));
}

Real tire_load(const Car& car, Slope slope, Real gravity)
{
    return car.mass * gravity * slope.cosine;
}

namespace
{
// Everything that slows a car going forwards, as a + b v + c v^2. `a` is below 0 on a
// hill that pulls harder than the constant parts hold.
struct Slowing
{
    Real a{0.0};
    Real b{0.0};
    Real c{0.0};
    Real parts{0.0}; // the sizes of what `a` is the sum of

    Real at(Real speed) const { return a + (b + c * speed) * speed; }
};

Slowing slowing(const Car& car, Slope slope, Real gravity, Real brake)
{
    const Real held = car.drag_constant + brake * grip_limit(car, slope, gravity, -1.0);
    const Real hill = car.mass * gravity * slope.sine;
    return Slowing{held + hill, car.drag_linear, car.drag_square, held + std::abs(hill)};
}

// Whether the car gets from one speed down to the other: something has to slow it at
// every speed between. The force is least at v = -b / 2c, or at the lower end.
bool gets_there(const Slowing& force, Real from, Real to)
{
    if (!(to >= Real{0}) || !(from >= to) || !math::is_finite(from))
    {
        return false;
    }
    const Real weakest =
        force.c > Real{0} ? std::clamp(-force.b / (2 * force.c), to, from) : to;
    // A force that is only what rounding has left of its parts is none. A car with the
    // lowest B there is would take for ever there.
    constexpr Real lost = 1e-12;
    return force.at(weakest) > lost * (force.parts + (std::abs(force.b) + force.c * weakest) *
                                                         weakest);
}

// The integral of dv / (a + b v + c v^2): the time per unit of mass.
//
// The textbook form is a difference of two arc tangents over sqrt(4ac - b^2), which
// goes complex when b^2 is the larger and 0/0 when they are equal or c is 0. Joined
// by the addition theorem for the tangent, c cancels, and one line serves every case:
//
//     T = (2 / r) atan(r (v0 - v1) / w),  w = 2a + b (v0 + v1) + 2c v0 v1
//
// with r^2 = 4ac - b^2. Below 0 it is atanh of the same with r^2 = b^2 - 4ac, and at 0
// both are 2 (v0 - v1) / w. atan2, because w may be below 0 when r^2 is above.
Real time_per_mass(const Slowing& force, Real from, Real to)
{
    const Real w = 2 * force.a + force.b * (from + to) + 2 * force.c * from * to;
    const Real square = 4 * force.a * force.c - force.b * force.b;
    const Real r = std::sqrt(std::abs(square));
    const Real x = r * (from - to);
    if (square > Real{0})
    {
        return 2 * std::atan2(x, w) / r;
    }
    if (square < Real{0})
    {
        return 2 * std::atanh(x / w) / r;
    }
    return 2 * (from - to) / w;
}
} // namespace

std::optional<Real> coast_time(const Car& car, Real from, Real to, Real grade, Real gravity)
{
    const Slowing force = slowing(car, slope_of(grade), gravity, 0.0);
    if (!gets_there(force, from, to))
    {
        return std::nullopt;
    }
    return car.moving_mass() * time_per_mass(force, from, to);
}

namespace
{
// The integral of v dv / (a + b v + c v^2): the distance per unit of mass.
//
// It has a closed form, a logarithm less b times the time. That is a difference of two
// nearly equal numbers when the drag is small, and comes out as 0 m for a small enough
// c. So it is added up with eight points of Gauss and Legendre's rule, on pieces over
// which the force changes by less than a quarter. Each is then good to rounding.
Real distance_per_mass(const Slowing& force, Real from, Real to)
{
    const Real middle = to + (from - to) / 2;
    const Real change = (std::abs(force.b) + force.c * (from + to)) * (from - to);
    if (change > Real{0.25} * std::min(force.at(from), force.at(to)) && to < middle &&
        middle < from)
    {
        return distance_per_mass(force, from, middle) + distance_per_mass(force, middle, to);
    }
    constexpr std::array<std::array<Real, 2>, 4> points{{{0.1834346424956498, 0.3626837833783620},
                                                         {0.5255324099163290, 0.3137066458778873},
                                                         {0.7966664774136267, 0.2223810344533745},
                                                         {0.9602898564975363, 0.1012285362903763}}};
    const Real half = (from - to) / 2;
    Real sum = 0.0;
    for (const auto& [place, weight] : points)
    {
        for (const Real speed : {middle - half * place, middle + half * place})
        {
            sum += weight * speed / force.at(speed);
        }
    }
    return half * sum;
}

std::optional<Real> slowing_distance(const Slowing& force, Real mass, Real from, Real to)
{
    if (!gets_there(force, from, to))
    {
        return std::nullopt;
    }
    return mass * distance_per_mass(force, from, to);
}
} // namespace

std::optional<Real> coast_distance(const Car& car, Real from, Real to, Real grade, Real gravity)
{
    return slowing_distance(slowing(car, slope_of(grade), gravity, 0.0), car.moving_mass(), from,
                            to);
}

std::optional<Real> stopping_distance(const Car& car, Real from, Real grade, Real gravity,
                                      Real brake)
{
    return slowing_distance(slowing(car, slope_of(grade), gravity, brake), car.moving_mass(), from,
                            0.0);
}

std::optional<Real> top_speed(const Car& car, Real grade, Real gravity, Real throttle)
{
    const Slope slope = slope_of(grade);
    const Slowing force = slowing(car, slope, gravity, 0.0);
    const Real grip = grip_limit(car, slope, gravity, 1.0);
    const auto gains = [&](Real speed, Real pedal)
    { return std::min(pedal * drive_limit(car, speed), grip) > force.at(speed); };

    // The speed at which a car that gains at `low` stops gaining.
    const auto settles = [&](Real low, Real pedal)
    {
        Real high = std::max(Real{1}, 2 * low);
        while (gains(high, pedal))
        {
            high *= 2;
            if (!math::is_finite(high))
            {
                return high;
            }
        }
        for (Real middle = low + (high - low) / 2; low < middle && middle < high;
             middle = low + (high - low) / 2)
        {
            (gains(middle, pedal) ? low : high) = middle;
        }
        return high;
    };

    if (!gains(0.0, throttle))
    {
        return std::nullopt;
    }
    const Real speed = settles(0.0, throttle);
    if (car.speed_limit == Real{0} || speed <= car.speed_limit)
    {
        return speed;
    }
    // The limit takes the drive away, but a hill may still push past it.
    return gains(car.speed_limit, 0.0) ? settles(car.speed_limit, 0.0) : car.speed_limit;
}

Real holding_force(const Car& car, Real speed, Real grade, Real gravity)
{
    return slowing(car, slope_of(grade), gravity, 0.0).at(speed);
}

Real kinetic_energy(const Car& car)
{
    return Real{0.5} * car.moving_mass() * car.velocity * car.velocity;
}

Real potential_energy(const Car& car, const RoadProfile& road, Real gravity)
{
    return car.mass * gravity * road.height(car.position);
}

Real total_energy(const std::vector<Car>& cars, const RoadProfile& road, Real gravity)
{
    Real energy = 0.0;
    for (const Car& car : cars)
    {
        energy += kinetic_energy(car) + potential_energy(car, road, gravity);
    }
    return energy;
}
} // namespace malloy::cars
