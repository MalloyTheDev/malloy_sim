#pragma once

#include <optional>
#include <vector>

#include <malloy/cars/car.hpp>
#include <malloy/cars/road.hpp>
#include <malloy/math/real.hpp>

// What can be said about a car without running it, and its energy. Pure functions.
// The car and the gravity are taken to be valid, and a grade is rise over run.
namespace malloy::cars
{
// --- Forces, N ---

// A + B v + C v^2, for a speed of 0 or more.
math::Real road_load(const Car& car, math::Real speed);

// The push at full throttle, for a speed of 0 or more: the most force or the most power,
// whichever is less. None without power. The grip and the speed limit are not asked here.
math::Real drive_limit(const Car& car, math::Real speed);

// The most push the brakes or the drive can give before the tires slip, forwards
// (push 1) or backwards (push -1). The tires pass on grip * mass * g * cosine to the
// car. The brakes also stop the turning parts, which the tires never feel, so:
//
//     grip M g cosine - push mt g sine,  M = moving_mass(), mt = turning_mass
//
// With it a stop at the limit slows the car by exactly g (grip cosine + sine), and a
// car holds on a slope up to a grade of exactly `grip`.
math::Real grip_limit(const Car& car, Slope slope, math::Real gravity, math::Real push);

// What all four tires carry together, mass * g * cosine.
math::Real tire_load(const Car& car, Slope slope, math::Real gravity);

// --- Slowing down, driving forwards on one grade with the drive off ---
//
// From one speed to a lower one, both 0 or more. Nothing when the car never gets
// there, as on a hill steep enough to keep it rolling, also when it is at that speed
// already. Good to about 1e-12 of itself.

std::optional<math::Real> coast_time(const Car& car, math::Real from, math::Real to,
                                     math::Real grade = 0.0,
                                     math::Real gravity = kStandardGravity);
std::optional<math::Real> coast_distance(const Car& car, math::Real from, math::Real to,
                                         math::Real grade = 0.0,
                                         math::Real gravity = kStandardGravity);

// To a stand, with this much of the grip limit in place of the car's own pedal.
std::optional<math::Real> stopping_distance(const Car& car, math::Real from, math::Real grade = 0.0,
                                            math::Real gravity = kStandardGravity,
                                            math::Real brake = 1.0);

// --- Going steadily ---

// Where the speed settles from a standstill, with this much throttle and no brake. At
// throttle 0 that is the speed a hill rolls the car to. Nothing when it does not pull
// away, and infinity when nothing holds it back. A car whose B is near its lowest can have
// more than one such speed on very little power, and this may then give another than the
// first.
std::optional<math::Real> top_speed(const Car& car, math::Real grade = 0.0,
                                    math::Real gravity = kStandardGravity,
                                    math::Real throttle = 1.0);

// The push that holds a speed, N. It is also the energy per metre at the road: times
// 1609.344 / 3600 that is Wh per mile. Below 0 where the hill does more than enough.
math::Real holding_force(const Car& car, math::Real speed, math::Real grade = 0.0,
                         math::Real gravity = kStandardGravity);

// --- Energy, J ---
//
// For a car left alone, kinetic + potential + road_heat + brake_heat - drive_work is
// constant (see CarWorld::step()).

math::Real kinetic_energy(const Car& car); // the turning parts included
math::Real potential_energy(const Car& car, const RoadProfile& road, math::Real gravity);
math::Real total_energy(const std::vector<Car>& cars, const RoadProfile& road,
                        math::Real gravity); // kinetic and potential
} // namespace malloy::cars
