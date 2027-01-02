#pragma once

#include <span>
#include <string_view>

#include <malloy/cars/car.hpp>
#include <malloy/math/real.hpp>

// A few real cars, with the numbers that the US Environmental Protection Agency prints
// for them, in its units, and a Car made from each.
//
// Road load numbers: US EPA, Data on Cars used for Testing Fuel Economy. Not endorsed by
// EPA or the makers. By EPA's data licence its data is in the public domain
// (https://edg.epa.gov/EPA_Data_License.html).
namespace malloy::cars
{
// One line of EPA's list. All of it is published. Nothing here is a guess.
struct RealCar
{
    std::string_view id;   // to find it by, and never changed: "ford_focus_2007"
    std::string_view name; // for a person: "2007 Ford Focus 2.0"
    int year{0};           // the model year

    // Which line it is: maker, model, engine, and the gearbox as the list writes it.
    std::string_view listed_as;
    std::string_view source; // the list it stands in
    std::string_view source_url;

    // The equivalent test weight: the car WITH its driver and load, rounded to a step of
    // the test. It is not the weight that the maker prints.
    math::Real test_weight_lb{0.0};

    // The road load: the list's TARGET coefficients. The SET coefficients beside them
    // are for the test machine and leave out the car's own losses.
    math::Real drag_constant_lbf{0.0};
    math::Real drag_linear_lbf_per_mph{0.0};
    math::Real drag_square_lbf_per_mph2{0.0};

    math::Real rated_power_hp{0.0}; // of the engine, not at the road

    // Rolling free from 55 to 45 mph on the test machine, which turns one axle. With
    // 1.5 % of the test weight as turning mass the road load gives the same time. On a
    // road every wheel turns, so what make_car() gives takes 1.48 % longer. That is no
    // error.
    math::Real coast_time_s{0.0};
};

// --- What the list does not say ---
//
// GUESSES, the same for every car. Whoever shows a number that rests on one has to
// say so.

// The turning parts, as a share of the test weight. The usual figure for all wheels:
// ICCT, coast-down white paper of 2016, page 24, and TNO 2015 R10955, page 14, which
// calls it low for real cars.
inline constexpr math::Real kGuessedTurningShare = 0.03;

// The most push, as the acceleration of the whole car, in g. Fitted to the times of one
// car at full throttle, a 2013 Volkswagen Jetta TDI on a track of the US Department of
// Energy.
inline constexpr math::Real kGuessedPush = 0.42;

// The power that reaches the road, as a share of the rated power. Between what two cars
// of that test ask for, the Jetta and a 2013 Chevrolet Malibu Eco. Both are ordinary
// family cars. A far stronger one needs a guess of its own.
inline constexpr math::Real kGuessedPowerShare = 0.70;

// The grip on dry asphalt, in g. NHTSA measured 0.86 to 0.95.
inline constexpr math::Real kGuessedGrip = 0.90;

// The cars, in a fixed order. The table lives as long as the program.
std::span<const RealCar> real_cars();

// The one with this id, or nullptr.
const RealCar* find_real_car(std::string_view id);

// The car in SI units, with the guesses above, at rest at position 0 with both pedals
// up. It has no speed limit, because none is published.
Car make_car(const RealCar& listed);
} // namespace malloy::cars
