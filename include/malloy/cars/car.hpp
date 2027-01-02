#pragma once

#include <malloy/math/real.hpp>

namespace malloy::cars
{
// A car on a road, seen from the side and as one mass: no steering, no gears, no
// tires that slip. SI units: m, s, kg, N, W.
//
// Every member is a Real, so two cars can be compared bit for bit.
struct Car
{
    math::Real position{0.0}; // along the road
    math::Real velocity{0.0}; // along the road, negative when rolling back

    math::Real mass{1.0};         // everything that stands on the wheels
    math::Real turning_mass{0.0}; // wheels and other turning parts, as the extra mass
                                  // that they are to a change of speed (I / r^2)

    // The road load A + B |v| + C v^2, as coast-down tests publish it: everything
    // that slows a car rolling free on a level road, air and tires together.
    // Published fits often have a B below 0.
    math::Real drag_constant{0.0}; // A, N
    math::Real drag_linear{0.0};   // B, N s/m
    math::Real drag_square{0.0};   // C, N s^2/m^2

    math::Real drive_force{0.0}; // the most push, at the road
    math::Real power{0.0};       // the most power, at the road

    // The drive stops pushing here. The car's own limit, or a speed the driver
    // holds. It never brakes, so a hill can push the car past it. 0 is no limit, as
    // radius 0 is no collider: a file cannot hold infinity.
    math::Real speed_limit{0.0};

    math::Real grip{1.0}; // the hardest stop the four tires give on a level road, in g

    math::Real throttle{0.0}; // 0 to 1, a share of what the drive can give
    math::Real brake{0.0};    // 0 to 1, a share of the grip limit

    // What resists a change of speed. Gravity acts on `mass` alone.
    math::Real moving_mass() const { return mass + turning_mass; }

    // Valid when the mass is above 0, no other mass, force, power or grip is below
    // 0, the pedals are in [0, 1], the position and velocity are squarable
    // (docs/04), the kinetic energy and road load are finite, and the road load
    // is not below 0 at ANY speed: B >= -2 sqrt(A C).
    bool is_valid() const;
};

// What one car has done since it joined the world.
struct CarTally
{
    math::Real distance{0.0};   // driven, either way: an odometer
    math::Real drive_work{0.0}; // by the drive, at the road. Below 0 while the car
                                // rolls back against it
    math::Real road_heat{0.0};  // lost to the road load
    math::Real brake_heat{0.0}; // lost in the brakes

    bool is_finite() const;
};
} // namespace malloy::cars
