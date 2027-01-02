#include <malloy/cars/real_cars.hpp>

#include <array>

#include <malloy/cars/road.hpp>

namespace malloy::cars
{
using math::Real;

namespace
{
// Each of these is exact by definition.
constexpr Real kPound = 0.45359237;                     // kg
constexpr Real kPoundForce = kPound * kStandardGravity; // N
constexpr Real kMilePerHour = 0.44704;                  // m/s
constexpr Real kHorsepower = 550 * 0.3048 * kPoundForce; // W, 550 foot-pounds a second

constexpr std::string_view kList2005 =
    "US EPA, Data on Cars used for Testing Fuel Economy, model year 2005";
constexpr std::string_view kList2005Url =
    "https://www.epa.gov/sites/default/files/2016-07/05tstcar.csv";
constexpr std::string_view kList2007 =
    "US EPA, Data on Cars used for Testing Fuel Economy, model year 2007";
constexpr std::string_view kList2007Url =
    "https://www.epa.gov/sites/default/files/2016-07/07tstcar.csv";

// The last line of each car is the list's own numbers, with the digits that it prints:
// test weight (lb), A (lbf), B (lbf/mph), C (lbf/mph^2), rated power (hp), and the time
// from 55 to 45 mph (s).
constexpr std::array kRealCars{
    RealCar{"ford_focus_2007", "2007 Ford Focus 2.0", 2007,
            "Ford FOCUS FWD, 2.0 L (121 cu in), L4", kList2007, kList2007Url,
            3000, 27.660, 0.28920, 0.01723, 136, 16.32},
    RealCar{"ford_fusion_2007", "2007 Ford Fusion 2.3", 2007,
            "Ford FUSION, 2.3 L (140 cu in), L5", kList2007, kList2007Url,
            3625, 28.740, 0.50690, 0.01653, 160, 17.61},
    RealCar{"ford_explorer_2007", "2007 Ford Explorer 4WD", 2007,
            "Ford EXPLORER 4WD, 4.0 L (244 cu in), L5", kList2007, kList2007Url,
            5000, 31.450, 0.90330, 0.02631, 210, 16.29},
    RealCar{"ford_f150_2005", "2005 Ford F150 pickup", 2005,
            "Ford F150 PICKUP 2WD, 4.2 L (256 cu in), L4", kList2005, kList2005Url,
            5000, 27.200, 0.90400, 0.027700, 205, 16.38},
    RealCar{"dodge_caravan_2005", "2005 Dodge Caravan minivan", 2005,
            "Chrysler (Dodge) CARAVAN 2WD, 3.3 L (201 cu in), L4", kList2005, kList2005Url,
            4500, 34.460, 0.38670, 0.023140, 180, 18.71},
    RealCar{"ford_expedition_2005", "2005 Ford Expedition", 2005,
            "Ford EXPEDITION 2WD, 5.4 L (330 cu in), L4", kList2005, kList2005Url,
            6000, 33.240, 1.20780, 0.025500, 300, 17.68},
    RealCar{"jeep_wrangler_2005", "2005 Jeep Wrangler", 2005,
            "Chrysler (Jeep) WRANGLER/TJ 4WD, 2.4 L (148 cu in), M6", kList2005, kList2005Url,
            3625, 37.790, 0.56310, 0.039870, 150, 10.17},
    RealCar{"ford_e150_2005", "2005 Ford E150 van", 2005,
            "Ford E150 ECONOLINE 2WD, 5.4 L (330 cu in), L4", kList2005, kList2005Url,
            5250, 32.540, 1.08700, 0.031850, 255, 14.63},
};
} // namespace

std::span<const RealCar> real_cars()
{
    return kRealCars;
}

const RealCar* find_real_car(std::string_view id)
{
    for (const RealCar& listed : kRealCars)
    {
        if (listed.id == id)
        {
            return &listed;
        }
    }
    return nullptr;
}

Car make_car(const RealCar& listed)
{
    Car car;
    car.mass = listed.test_weight_lb * kPound;
    car.turning_mass = kGuessedTurningShare * car.mass;
    car.drag_constant = listed.drag_constant_lbf * kPoundForce;
    car.drag_linear = listed.drag_linear_lbf_per_mph * (kPoundForce / kMilePerHour);
    car.drag_square =
        listed.drag_square_lbf_per_mph2 * (kPoundForce / (kMilePerHour * kMilePerHour));
    car.drive_force = kGuessedPush * kStandardGravity * car.moving_mass();
    car.power = kGuessedPowerShare * listed.rated_power_hp * kHorsepower;
    car.grip = kGuessedGrip;
    return car;
}
} // namespace malloy::cars
