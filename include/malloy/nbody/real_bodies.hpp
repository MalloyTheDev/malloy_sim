#pragma once

#include <span>
#include <string_view>

#include <malloy/math/real.hpp>

// The Sun, its eight planets and the Moon, in kilograms and meters.
//
// What is measured well is G M, the pull of a body, and not M. These are the values that go
// with JPL's planetary ephemeris DE440 (https://ssd.jpl.nasa.gov/astro_par.html), each divided
// by the G that the library uses in SI, 6.67430e-11, so that the two together pull as the real
// body does. From Mars on a planet's value is that of the planet with its moons.
//
// The distances and places of the planets are the mean elements at the start of the year 2000
// of JPL's "Approximate Positions of the Planets" (https://ssd.jpl.nasa.gov/planets/
// approx_pos.html, table 1): the semi-major axis and the mean longitude. The Moon's distance
// is its semi-major axis (https://ssd.jpl.nasa.gov/sats/elem/).
namespace malloy::nbody
{
struct RealBody
{
    std::string_view id;   // to find it by, and never changed: "earth"
    std::string_view name; // for a person: "Earth"
    math::Real mass{0.0};  // kg
    math::Real distance{0.0};  // m, on average, from the Sun, or the Moon's from the Earth
    math::Real longitude{0.0}; // rad, along the ecliptic, of a planet
};

inline constexpr math::Real astronomical_unit = 149597870700.0; // m, by definition

// The Sun, the planets from the nearest to it on, and the Moon.
std::span<const RealBody> real_bodies();

// One of them by its id, or nothing.
const RealBody* real_body(std::string_view id);
} // namespace malloy::nbody
