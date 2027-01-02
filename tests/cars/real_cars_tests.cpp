// The cars that ship, and the lines of EPA's list. EPA's time was most likely worked out
// from the same A, B and C, so a fit shows that a line was copied whole, that the units are
// right and that the step adds up. It does not show that the car coasts like that on a
// road.

#include <malloy/cars/cars.hpp>

#include "epa_table.hpp"
#include "oracle.hpp"

#include <test_check.hpp>

#include <cmath>
#include <cstddef>
#include <iterator>
#include <limits>
#include <string>

using namespace malloy::cars;
using oracle::kMph;

namespace
{
constexpr double kNan = std::numeric_limits<double>::quiet_NaN();

// Seconds until a run passes a speed, straight between the ends of the step.
double passes(CarWorld& world, double speed)
{
    while (world.elapsed_time() < 600)
    {
        const double before = world.cars()[0].velocity;
        if (!world.step().ok())
        {
            return kNan;
        }
        const double after = world.cars()[0].velocity;
        if ((before < speed) != (after < speed))
        {
            return world.elapsed_time() -
                   world.simulation_settings().dt * (after - speed) / (after - before);
        }
    }
    return kNan;
}

// Rolling free from 55 to 45 mph as EPA's machine has it, in per cent of its time. The
// machine turns one axle: 1.5 % of the weight.
double off_by(Car car, double seconds)
{
    car.turning_mass = 0.015 * car.mass;
    car.velocity = 57 * kMph;
    CarWorld world{{1.0 / 60}, {}, {car}};
    const double start = passes(world, 55 * kMph);
    return 100 * ((passes(world, 45 * kMph) - start) / seconds - 1);
}

int epa_list()
{
    for (const epa::Line& line : epa::kLines)
    {
        const auto made = oracle::from_epa(line.pounds, 0.0, line.a, line.b, line.c);
        Car car;
        car.mass = made.m;
        car.drag_constant = made.A;
        car.drag_linear = made.B;
        car.drag_square = made.C;
        MALLOY_CHECK_TRUE(car.is_valid());
        if (line.fits > 0)
        {
            MALLOY_CHECK_TRUE(std::abs(off_by(car, line.seconds)) > 0.2);
            car.mass = line.fits * oracle::kLb;
        }
        MALLOY_CHECK_NEAR(off_by(car, line.seconds), 0.0, 0.2);
    }
    return 0;
}

// The same eight lines, read from EPA's files a second time and written down apart from the
// table. A digit that changes in the table is within every other check here.
struct Line
{
    const char* id;
    double pounds, a, b, c, horsepower, seconds;
};
constexpr Line kRead[] = {
    {"ford_focus_2007", 3000, 27.66, 0.2892, 0.01723, 136, 16.32},
    {"ford_fusion_2007", 3625, 28.74, 0.5069, 0.01653, 160, 17.61},
    {"ford_explorer_2007", 5000, 31.45, 0.9033, 0.02631, 210, 16.29},
    {"ford_f150_2005", 5000, 27.2, 0.904, 0.0277, 205, 16.38},
    {"dodge_caravan_2005", 4500, 34.46, 0.3867, 0.02314, 180, 18.71},
    {"ford_expedition_2005", 6000, 33.24, 1.2078, 0.0255, 300, 17.68},
    {"jeep_wrangler_2005", 3625, 37.79, 0.5631, 0.03987, 150, 10.17},
    {"ford_e150_2005", 5250, 32.54, 1.087, 0.03185, 255, 14.63},
};

int shipped_cars()
{
    MALLOY_CHECK_EQ(real_cars().size(), std::size(kRead));
    for (const Line& line : kRead)
    {
        const RealCar* const listed = find_real_car(line.id);
        MALLOY_CHECK_TRUE(listed != nullptr);
        MALLOY_CHECK_TRUE(listed->test_weight_lb == line.pounds);
        MALLOY_CHECK_TRUE(listed->drag_constant_lbf == line.a);
        MALLOY_CHECK_TRUE(listed->drag_linear_lbf_per_mph == line.b);
        MALLOY_CHECK_TRUE(listed->drag_square_lbf_per_mph2 == line.c);
        MALLOY_CHECK_TRUE(listed->rated_power_hp == line.horsepower);
        MALLOY_CHECK_TRUE(listed->coast_time_s == line.seconds);
    }
    for (const RealCar& listed : real_cars())
    {
        // Each can be found, and says which line of which list it is.
        MALLOY_CHECK_TRUE(find_real_car(listed.id) == &listed);
        const std::string year = std::to_string(listed.year);
        MALLOY_CHECK_TRUE(listed.id.ends_with("_" + year) && listed.name.starts_with(year + " "));
        MALLOY_CHECK_TRUE(listed.source.starts_with("US EPA, ") && listed.source.ends_with(year));
        MALLOY_CHECK_TRUE(listed.source_url.starts_with("https://www.epa.gov/") &&
                          listed.source_url.ends_with("/" + year.substr(2) + "tstcar.csv"));
        MALLOY_CHECK_FALSE(listed.listed_as.empty());

        const Car car = make_car(listed);
        MALLOY_CHECK_TRUE(car.is_valid());
        MALLOY_CHECK_NEAR(off_by(car, listed.coast_time_s), 0.0, 0.2);

        // The numbers in SI units.
        const auto made = oracle::from_epa(listed.test_weight_lb, 0.03, listed.drag_constant_lbf,
                                           listed.drag_linear_lbf_per_mph,
                                           listed.drag_square_lbf_per_mph2);
        MALLOY_CHECK_NEAR(car.mass, made.m, 1e-12 * made.m);
        MALLOY_CHECK_NEAR(car.turning_mass, made.mt, 1e-12 * made.mt);
        MALLOY_CHECK_NEAR(car.drag_constant, made.A, 1e-12 * made.A);
        MALLOY_CHECK_NEAR(car.drag_linear, made.B, 1e-12 * made.B);
        MALLOY_CHECK_NEAR(car.drag_square, made.C, 1e-12 * made.C);
        // The guesses: 0.42 g for all that moves, 0.70 of the engine, 0.90 of grip.
        MALLOY_CHECK_NEAR(car.drive_force / (car.mass * 1.03), 0.42 * 9.80665, 1e-12 * 4);
        MALLOY_CHECK_NEAR(car.power / listed.rated_power_hp, 0.70 * 745.69987158227022,
                          1e-12 * 522);
        MALLOY_CHECK_TRUE(car.grip == 0.90 && car.speed_limit == 0);
        MALLOY_CHECK_TRUE(car.position == 0 && car.velocity == 0 && car.throttle == 0 &&
                          car.brake == 0);

        // On a road all wheels turn, and it takes 1.03 / 1.015 as long.
        Car on_rollers = car;
        on_rollers.turning_mass = 0.015 * car.mass;
        MALLOY_CHECK_NEAR(*coast_time(car, 55 * kMph, 45 * kMph) /
                              *coast_time(on_rollers, 55 * kMph, 45 * kMph),
                          1.03 / 1.015, 1e-12);

        // From rest to 60 mph as an ordinary car of its time does it. The guesses decide
        // this, so no more can be asked.
        Car fast = car;
        fast.throttle = 1;
        CarWorld world{{1.0 / 60}, {}, {fast}};
        const double seconds = passes(world, 60 * kMph);
        MALLOY_CHECK_TRUE(seconds > 8 && seconds < 11);
    }
    MALLOY_CHECK_TRUE(find_real_car("") == nullptr && find_real_car("ford_focus") == nullptr);

    // One in numbers: 3000 lb, 27.660 lbf, 0.28920 lbf/mph, 0.01723 lbf/mph^2 and 136 hp.
    const RealCar* const focus = find_real_car("ford_focus_2007");
    MALLOY_CHECK_TRUE(focus != nullptr);
    const Car car = make_car(*focus);
    MALLOY_CHECK_NEAR(car.mass, 1360.77711, 1e-9);
    MALLOY_CHECK_NEAR(car.turning_mass, 40.8233133, 1e-9);
    MALLOY_CHECK_NEAR(car.drag_constant, 123.0378, 5e-5);
    MALLOY_CHECK_NEAR(car.drag_linear, 2.877652, 5e-7);
    MALLOY_CHECK_NEAR(car.drag_square, 0.3835120, 5e-8);
    MALLOY_CHECK_NEAR(car.drive_force, 5772.9, 0.05);
    MALLOY_CHECK_NEAR(car.power, 70991.0, 0.5);
    return 0;
}
} // namespace

int real_cars_tests(); // called by main() in car_world_tests.cpp

int real_cars_tests()
{
    return epa_list() != 0 || shipped_cars() != 0 ? 1 : 0;
}
