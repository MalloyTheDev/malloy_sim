#include <malloy/nbody/nbody.hpp>
#include <malloy/nbody/orbit.hpp>
#include <malloy/nbody/real_bodies.hpp>

#include <malloy/math/math.hpp>
#include <test_check.hpp>

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstdint>
#include <limits>
#include <numbers>
#include <optional>
#include <random>
#include <vector>

// Orbits as people write them down (orbit.hpp). The expected numbers are from published
// examples, which the tests name, or were worked out apart from the library with 70-digit
// decimal numbers, from series for the sine and the cosine.

namespace
{
using malloy::math::cross;
using malloy::math::dot;
using malloy::math::length;
using malloy::math::Vec3;
using malloy::nbody::on_orbit;
using malloy::nbody::orbit_period;
using malloy::nbody::orbit_shape;
using malloy::nbody::OrbitShape;
using malloy::nbody::RelativeMotion;
using malloy::nbody::true_anomaly;
using malloy::nbody::two_body_motion;

constexpr double pi = std::numbers::pi;
constexpr double eps = std::numeric_limits<double>::epsilon();
constexpr double inf = std::numeric_limits<double>::infinity();
constexpr double nan = std::numeric_limits<double>::quiet_NaN();

double rad(double degrees)
{
    return degrees * pi / 180;
}
double deg(double radians)
{
    return radians * 180 / pi;
}

// How far two angles are apart, whole turns left out.
double apart(double a, double b)
{
    return std::abs(std::remainder(a - b, 2 * pi));
}

bool near(const Vec3& a, const Vec3& b, double most)
{
    return std::abs(a.x - b.x) <= most && std::abs(a.y - b.y) <= most &&
           std::abs(a.z - b.z) <= most;
}

// Textbooks. Each tolerance is half a unit of the last digit that is printed, unless it says
// otherwise. Kilometers and seconds.
int test_published_examples()
{
    // H. D. Curtis, "Orbital Mechanics for Engineering Students", example 4.7, an open path:
    // h = 80,000 km^2/s, e = 1.4, i = 30, node 40, argument 60, true anomaly 30 degrees, with
    // 398,600 km^3/s^2.
    {
        const double p = 80000.0 * 80000.0 / 398600.0;
        const auto at = on_orbit({p / 2.4, 1.4, rad(30), rad(40), rad(60), rad(30)}, 398600.0);
        MALLOY_CHECK_TRUE(at.has_value());
        MALLOY_CHECK_TRUE(near(at->position, {-4040, 4815, 3629}, 0.5));
        MALLOY_CHECK_NEAR(at->velocity.x, -10.39, 0.005);
        MALLOY_CHECK_NEAR(at->velocity.y, -4.772, 0.0005);
        MALLOY_CHECK_NEAR(at->velocity.z, 1.744, 0.0005);
        const auto back = orbit_shape(*at, 398600.0);
        MALLOY_CHECK_TRUE(back.has_value());
        MALLOY_CHECK_NEAR(back->semi_major, p / 2.4, 1e-9);
        MALLOY_CHECK_NEAR(back->eccentricity, 1.4, 1e-13);
    }
    // The same book, example 4.3, the other way round, with the digits that the program
    // poliastro prints for it (https://poliastro-py.readthedocs.io/en/latest/api/core/
    // elements.html, rv2coe). It runs backward, with 398,600.4418 km^3/s^2.
    {
        const auto path =
            orbit_shape({{-6045.0, -3490.0, 2500.0}, {-3.457, 6.618, 2.533}}, 398600.4418);
        MALLOY_CHECK_TRUE(path.has_value());
        const double e = 0.17121118195416898;
        MALLOY_CHECK_NEAR(path->eccentricity, e, 1e-14);
        MALLOY_CHECK_NEAR(path->semi_major * (1 - e * e), 8530.47436396927, 1e-10);
        MALLOY_CHECK_NEAR(deg(path->inclination), 153.2492285182475, 1e-12);
        MALLOY_CHECK_NEAR(deg(path->node), 255.27928533439618, 1e-12);
        MALLOY_CHECK_NEAR(deg(path->argument), 20.068139973005366, 1e-11);
        MALLOY_CHECK_NEAR(deg(path->true_anomaly), 28.445804984192122, 1e-11);
        // And by the book: 8788 km and 2.278 hours once round, rounded on the way.
        MALLOY_CHECK_NEAR(path->semi_major, 8788.0, 0.5);
        MALLOY_CHECK_NEAR(*orbit_period(path->semi_major, 398600.4418) / 3600, 2.278, 0.001);
    }
    // D. A. Vallado, "Fundamentals of Astrodynamics and Applications", examples 2-6 (with the
    // corrected answer) and 2-5, as the tests of the program satkit quote them
    // (https://docs.rs/crate/satkit/0.18.0/source/src/kepler.rs).
    {
        const double e = 0.83285;
        const auto at = on_orbit({11067.790 / (1 - e * e), e, rad(87.87), rad(227.89), rad(53.38),
                                  rad(92.335)},
                                 398600.4418);
        MALLOY_CHECK_TRUE(at.has_value());
        MALLOY_CHECK_TRUE(near(at->position, {6525.368, 6861.532, 6449.119}, 0.0005));
        MALLOY_CHECK_TRUE(near(at->velocity, {4.902279, 5.533140, -1.975710}, 0.0000005));

        const auto path = orbit_shape(
            {{6524.834, 6862.875, 6448.296}, {4.901327, 5.533756, -1.976341}}, 398600.4418);
        MALLOY_CHECK_TRUE(path.has_value());
        // The places are given to a meter, which leaves 0.01 km in a length near 36,000.
        MALLOY_CHECK_NEAR(path->semi_major, 36127.343, 0.01);
        MALLOY_CHECK_NEAR(path->eccentricity, 0.83285, 0.000005);
        MALLOY_CHECK_NEAR(deg(path->inclination), 87.87, 0.005);
        MALLOY_CHECK_NEAR(deg(path->node), 227.89, 0.01);
        MALLOY_CHECK_NEAR(deg(path->argument), 53.38, 0.005);
        MALLOY_CHECK_NEAR(deg(path->true_anomaly), 92.335, 0.0005);
    }
    // The manual of MathWorks' Aerospace Toolbox, ijk2keplerian, nearly round. In meters.
    {
        const auto path = orbit_shape(
            {{-2981784.0, 5207055.0, 3161595.0}, {-3384.0, -4887.0, 4843.0}}, 3.986004418e14);
        MALLOY_CHECK_TRUE(path.has_value());
        MALLOY_CHECK_NEAR(path->semi_major, 6.7845e6, 50.0);
        MALLOY_CHECK_NEAR(path->eccentricity, 9.1950e-4, 0.5e-8);
        MALLOY_CHECK_NEAR(deg(path->inclination), 51.7528, 0.00005);
        MALLOY_CHECK_NEAR(deg(path->node), 95.2570, 0.00005);
        MALLOY_CHECK_NEAR(deg(path->argument), 106.4005, 0.0001);
        MALLOY_CHECK_NEAR(deg(path->true_anomaly) + 360, 290.0096, 0.0001);
    }
    // "Introduction to Orbital Mechanics" of the University of Colorado, chapter 3, examples 1
    // and 3, with 398,600.5 km^3/s^2 (https://colorado.pressbooks.pub/introorbitalmechanics).
    // The first goes over the poles, and the second is in the xy plane, where the book counts
    // the nearest point from x.
    {
        const auto polar = orbit_shape({{0, 0, 10000}, {6, 0, 0}}, 398600.5);
        MALLOY_CHECK_TRUE(polar.has_value());
        MALLOY_CHECK_NEAR(polar->semi_major, 9117.0, 0.5);
        MALLOY_CHECK_NEAR(polar->eccentricity, 0.0968, 0.00005);
        MALLOY_CHECK_NEAR(deg(polar->inclination), 90.0, 1e-12);
        MALLOY_CHECK_NEAR(deg(polar->node), 180.0, 1e-12);
        MALLOY_CHECK_NEAR(deg(polar->argument), 270.0, 1e-12);
        MALLOY_CHECK_NEAR(deg(apart(polar->true_anomaly, pi)), 0.0, 1e-12);

        const auto flat = orbit_shape({{0, -7000, 0}, {9, 0, 0}}, 398600.5);
        MALLOY_CHECK_TRUE(flat.has_value());
        MALLOY_CHECK_NEAR(flat->semi_major, 12120.0, 1.0); // printed without rounding up
        MALLOY_CHECK_NEAR(flat->eccentricity, 0.422, 0.0005);
        MALLOY_CHECK_EQ(flat->inclination, 0.0);
        MALLOY_CHECK_EQ(flat->node, 0.0);
        MALLOY_CHECK_NEAR(deg(flat->argument), 270.0, 1e-12);
        MALLOY_CHECK_NEAR(flat->true_anomaly, 0.0, 1e-15);
    }
    // Curtis again, examples 3.1 and 3.2: 9,600 by 21,000 km takes 18,834 s, and 3 hours after
    // the nearest point, at a mean anomaly of 3.6029, the true one is 193.2 degrees.
    MALLOY_CHECK_NEAR(*orbit_period((9600.0 + 21000.0) / 2, 398600.0), 18834.0, 0.5);
    MALLOY_CHECK_NEAR(deg(*true_anomaly(0.37255, 3.6029)), 193.2, 0.05);
    return 0;
}

// Worked out with 70 digits.
int test_reference_numbers()
{
    struct Row
    {
        double eccentricity;
        double mean;
        double expected;
    };
    for (const Row& row : {
             Row{0, 1, 1},
             Row{0.1, 1, 1.1794692626997687},
             Row{0.4, -0.5, -1.123705180708847},
             Row{0.5, 3, 3.0870395788713636},
             Row{0.5, 10, 9.6498897733206697},
             Row{0.5, -20, -21.010319989555096},
             Row{0.9, 0.1, 1.9160557773451994},
             Row{0.967, 0.01, 1.4894180889769746},
             Row{0.99, -2, -3.0984845302333914},
             Row{0.9999, 1e-9, 0.0014141777352470266},
             Row{0.999999, 1e-12, 0.0014142127373550353},
             Row{0.999999, 1e-6, 2.9853137303954056},
             Row{0.999999, 0.3, 3.1396294371425011},
             Row{0.999999, 1, 3.1406178225263757},
             Row{0.999999, 3.1, 3.1415779472949659},
             Row{0.999999, -7, -9.4235449533940763},
             Row{0.99999999999, 1e-3, 3.1415435940635361},
             Row{0x1.fffffffffffffp-1, 3.6e-16, 3.1392871494339021}, // the last one below 1
             Row{0x1.fffffffffffffp-1, 0.1, 3.1415926208287726},
         })
    {
        const auto found = true_anomaly(row.eccentricity, row.mean);
        MALLOY_CHECK_TRUE(found.has_value());
        MALLOY_CHECK_NEAR(*found / row.expected, 1.0, 1e-15);
    }

    // Near the far end of a path that is all but open, where r = p / (1 + e cos) divides by a
    // millionth and more. 1 + e cos is 2.3e-6 there, and a rounding of the angle is 4e-16.
    const auto far = on_orbit({3, 0.999999, 0.7, 2, 4, 3.14}, 2.0);
    MALLOY_CHECK_TRUE(far.has_value());
    MALLOY_CHECK_TRUE(near(far->position, {-2.111177724254401, 0.93878468725776854,
                                           1.2878725741124828}, 3e-12));
    MALLOY_CHECK_TRUE(near(far->velocity, {-0.73407109343420329, 0.3251669452523604,
                                           0.44824209049061275}, 3e-12));
    // Right on the edge, where the length is the nearest distance.
    const auto edge = on_orbit({1.5, 1, 2.5, 0.3, 5, -2}, 4.0);
    MALLOY_CHECK_TRUE(edge.has_value());
    MALLOY_CHECK_TRUE(near(edge->position, {-4.687986306080437, -2.058243402396402,
                                            0.43396044974778492}, 2e-14));
    MALLOY_CHECK_TRUE(near(edge->velocity, {0.70904576020196874, 0.9032943728981998,
                                            -0.48811387507187348}, 2e-15));

    // The Moon on 2000-01-01.5 by the mean elements of JPL (https://ssd.jpl.nasa.gov/sats/elem/):
    // 384,400 km, 0.0554, argument 318.15, mean anomaly 135.27, tilt 5.16 and node 125.08.
    const double pull = 6.67430e-11 * (malloy::nbody::real_body("earth")->mass +
                                       malloy::nbody::real_body("moon")->mass);
    const auto turned = true_anomaly(0.0554, rad(135.27));
    MALLOY_CHECK_TRUE(turned.has_value());
    MALLOY_CHECK_NEAR(deg(*turned), 139.524025948836, 1e-12);
    const auto moon =
        on_orbit({384400000.0, 0.0554, rad(5.16), rad(125.08), rad(318.15), *turned}, pull);
    MALLOY_CHECK_TRUE(moon.has_value());
    MALLOY_CHECK_TRUE(near(moon->position, {-292453880.058343, -270671919.860572,
                                            35659873.3080016}, 1e-6));
    MALLOY_CHECK_TRUE(near(moon->velocity, {639.820991062631, -746.975211303018,
                                            -8.51527561594453}, 1e-11));
    return 0;
}

// From 2 pi sqrt(a^3 / (G (M + m))) with the masses and distances that the library has, against
// the years that come from how fast JPL has each planet's mean longitude grow
// (https://ssd.jpl.nasa.gov/planets/approx_pos.html, table 1, degrees in a century).
int test_real_years()
{
    struct Planet
    {
        const char* id;
        double rate;
        double off; // the other planets' pull, which a round of two bodies leaves out
    };
    const double sun = malloy::nbody::real_body("sun")->mass;
    for (const Planet& planet :
         {Planet{"mercury", 149472.67411175, 1e-5}, Planet{"venus", 58517.81538729, 1e-5},
          Planet{"earth", 35999.37244981, 1e-5}, Planet{"mars", 19140.30268499, 5e-5},
          Planet{"jupiter", 3034.74612775, 5e-5}, Planet{"saturn", 1222.49362201, 5e-5},
          Planet{"uranus", 428.48202785, 1e-3}, Planet{"neptune", 218.45945325, 1e-3}})
    {
        const malloy::nbody::RealBody& body = *malloy::nbody::real_body(planet.id);
        const auto year = orbit_period(body.distance, 6.67430e-11 * (sun + body.mass));
        MALLOY_CHECK_TRUE(year.has_value());
        MALLOY_CHECK_NEAR(*year / (360 / planet.rate * 36525 * 86400), 1.0, planet.off);
    }
    // A month is 27.3217 days by NASA's Moon fact sheet, and the Sun makes it 0.14 per cent
    // longer than the Earth and the Moon alone would.
    const malloy::nbody::RealBody& moon = *malloy::nbody::real_body("moon");
    const auto month = orbit_period(
        moon.distance, 6.67430e-11 * (malloy::nbody::real_body("earth")->mass + moon.mass));
    MALLOY_CHECK_NEAR(*month / (27.3217 * 86400), 1.0, 0.002);
    return 0;
}

// Random numbers from the raw output of a generator that the standard spells out, so that they
// are the same everywhere.
struct Chance
{
    std::mt19937_64 source{20270102};

    double from(double low, double high)
    {
        return low + (high - low) * (static_cast<double>(source() >> 11) * 0x1p-53);
    }
    std::uint64_t one_of(std::uint64_t count) { return source() % count; }
};

OrbitShape any_shape(Chance& chance)
{
    OrbitShape shape;
    shape.semi_major = std::pow(10.0, chance.from(-3, 13));
    switch (chance.one_of(8))
    {
    case 0: shape.eccentricity = 0; break;
    case 1: shape.eccentricity = std::pow(10.0, chance.from(-13, -1)); break;
    case 2: shape.eccentricity = 1 - std::pow(10.0, chance.from(-6, -1)); break;
    case 3: shape.eccentricity = 1; break;
    case 4: shape.eccentricity = 1 + std::pow(10.0, chance.from(-6, 1)); break;
    default: shape.eccentricity = chance.from(0, 1); break;
    }
    switch (chance.one_of(8))
    {
    case 0: shape.inclination = 0; break;
    case 1: shape.inclination = pi; break;
    case 2: shape.inclination = std::pow(10.0, chance.from(-13, -1)); break;
    case 3: shape.inclination = pi - std::pow(10.0, chance.from(-13, -1)); break;
    default: shape.inclination = chance.from(0, pi); break;
    }
    shape.node = chance.from(0, 2 * pi);
    shape.argument = chance.from(0, 2 * pi);
    // An open path ends where 1 + e cos is 0.
    const double most =
        shape.eccentricity < 1 ? pi : 0.99 * std::acos(-1 / shape.eccentricity);
    shape.true_anomaly = chance.from(-most, most);
    return shape;
}

// From numbers to a place and back, and from there to the same place.
//
// How near they have to be. A number of a path is good to a few times eps, and so is 1 + e cos,
// which a length is divided by. It is as small as 1 - e at the far end, so what comes from it is
// good to a few times eps / (1 + e cos). 200 is "a few": the product of some 20 roundings, with
// the cross product's own loss where the two nearly fly apart along one line.
int test_round_trips()
{
    Chance chance;
    int closed = 0;
    int open = 0;
    for (int i = 0; i < 200000; ++i)
    {
        const OrbitShape shape = any_shape(chance);
        const double e = shape.eccentricity;
        const double strength = std::pow(10.0, chance.from(-5, 20));
        const auto at = on_orbit(shape, strength);
        MALLOY_CHECK_TRUE(at.has_value());
        const auto path = orbit_shape(*at, strength);
        MALLOY_CHECK_TRUE(path.has_value());

        const double reach = 1 + e * std::cos(shape.true_anomaly);
        const double most = 200 * eps * (1 + e) / std::min(reach, 1.0);
        MALLOY_CHECK_NEAR(path->eccentricity, e, most);
        const double nearest = e < 1 ? shape.semi_major * (1 - e) : shape.semi_major;
        const double nearest_found = path->eccentricity < 1
                                         ? path->semi_major * (1 - path->eccentricity)
                                         : path->semi_major;
        MALLOY_CHECK_NEAR(nearest_found / nearest, 1.0, most);
        if (e < 1)
        {
            MALLOY_CHECK_NEAR(path->semi_major / shape.semi_major, 1.0, most / (1 - e));
        }
        MALLOY_CHECK_NEAR(path->inclination, shape.inclination, most);
        MALLOY_CHECK_TRUE(path->node >= 0 && path->node < 2 * pi);
        MALLOY_CHECK_TRUE(path->argument >= 0 && path->argument < 2 * pi);
        MALLOY_CHECK_TRUE(std::abs(path->true_anomaly) <= pi);

        // Each angle is as good as what it is counted from.
        const double lean = std::sin(shape.inclination);
        if (lean > 1e-12)
        {
            MALLOY_CHECK_TRUE(apart(path->node, shape.node) * lean <= most);
            MALLOY_CHECK_TRUE(apart(path->argument + path->true_anomaly,
                                    shape.argument + shape.true_anomaly) *
                                  lean <=
                              most);
        }
        if (e > 1e-12)
        {
            MALLOY_CHECK_TRUE(apart(path->true_anomaly, shape.true_anomaly) * std::min(e, 1.0) <=
                              most);
        }

        const auto again = on_orbit(*path, strength);
        MALLOY_CHECK_TRUE(again.has_value());
        const double fastest = std::sqrt(strength / nearest * (1 + e));
        MALLOY_CHECK_TRUE(length(again->position - at->position) <= most * length(at->position));
        MALLOY_CHECK_TRUE(length(again->velocity - at->velocity) <= most * fastest);
        ++(e < 1 ? closed : open);
    }
    MALLOY_CHECK_TRUE(closed > 100000 && open > 40000);
    return 0;
}

// The path by its definition, asked of the place and the velocity alone.
int test_what_a_path_is()
{
    Chance chance;
    for (int i = 0; i < 20000; ++i)
    {
        OrbitShape shape = any_shape(chance);
        shape.eccentricity = std::min(shape.eccentricity, 5.0);
        const double e = shape.eccentricity;
        const double reach = e < 1 ? pi : 0.9 * std::acos(-1 / e);
        shape.true_anomaly = chance.from(-std::min(reach, 2.5), std::min(reach, 2.5));
        shape.semi_major = 2;
        const double strength = 3;
        const auto at = on_orbit(shape, strength);
        MALLOY_CHECK_TRUE(at.has_value());
        const Vec3 r = at->position;
        const Vec3 v = at->velocity;
        // 1 + e cos is above 1 - cos(2.5) / e there, so 1e-13 is enough, but for the long
        // thin ones, whose energy is a small rest.
        const double energy = dot(v, v) / 2 - strength / length(r);
        const double expected = e < 1 ? -strength / 4 : (e - 1) * strength / 4;
        MALLOY_CHECK_NEAR(energy, expected, 1e-13 * (1 + strength / length(r)));
        // Which way it turns: up through the plane at the node, and tilted from z.
        const Vec3 h = cross(r, v);
        MALLOY_CHECK_NEAR(h.z / length(h), std::cos(shape.inclination), 1e-13);
        MALLOY_CHECK_NEAR(h.x / length(h), std::sin(shape.inclination) * std::sin(shape.node),
                          1e-13);
        MALLOY_CHECK_NEAR(h.y / length(h), -std::sin(shape.inclination) * std::cos(shape.node),
                          1e-13);
        // The nearest point, by the vector that always points to it.
        const Vec3 to_near = cross(v, h) / strength - r / length(r);
        MALLOY_CHECK_NEAR(length(to_near), e, 1e-13 * (1 + e));
        MALLOY_CHECK_NEAR(dot(to_near, r) / length(r), e * std::cos(shape.true_anomaly),
                          1e-13 * (1 + e));
        const Vec3 node{std::cos(shape.node), std::sin(shape.node), 0};
        MALLOY_CHECK_NEAR(dot(to_near, node), e * std::cos(shape.argument), 1e-13 * (1 + e));
    }
    return 0;
}

// The mean anomaly grows by the same angle in the same time, so a path gone along by it is the
// one of two_body_motion(), which knows nothing of these numbers.
int test_moving_along()
{
    Chance chance;
    for (int i = 0; i < 20000; ++i)
    {
        OrbitShape shape = any_shape(chance);
        const double strength = std::pow(10.0, chance.from(-5, 20));
        if (shape.eccentricity >= 1)
        {
            // An open one: what does not change along it does not.
            shape.eccentricity = std::min(shape.eccentricity, 4.0);
            shape.true_anomaly = chance.from(-1.5, 1.5);
            const auto start = on_orbit(shape, strength);
            const double time = chance.from(-3, 3) * length(start->position) /
                                length(start->velocity);
            const auto later = two_body_motion(*start, strength, time);
            MALLOY_CHECK_TRUE(later.has_value());
            const auto path = orbit_shape(*later, strength);
            MALLOY_CHECK_TRUE(path.has_value());
            MALLOY_CHECK_NEAR(path->eccentricity, shape.eccentricity, 1e-12);
            MALLOY_CHECK_NEAR(path->inclination, shape.inclination, 1e-12);
            MALLOY_CHECK_TRUE((path->true_anomaly > shape.true_anomaly) == (time > 0));
            continue;
        }
        shape.eccentricity = std::min(shape.eccentricity, 0.95);
        const double e = shape.eccentricity;
        const double mean = chance.from(-10, 10);
        const double share = chance.from(-1.5, 1.5);
        shape.true_anomaly = *true_anomaly(e, mean);
        const auto start = on_orbit(shape, strength);
        const auto period = orbit_period(shape.semi_major, strength);
        MALLOY_CHECK_TRUE(start.has_value() && period.has_value());
        const auto later = two_body_motion(*start, strength, *period * share);
        shape.true_anomaly = *true_anomaly(e, mean + 2 * pi * share);
        const auto expected = on_orbit(shape, strength);
        MALLOY_CHECK_TRUE(later.has_value() && expected.has_value());
        // A rounding of the start is one of a few eps / (1 - e) in the length, and so in the
        // time once round. The place at the near end is passed at a speed of up to
        // sqrt((1 + e) / (1 - e)) a round over 2 pi.
        const double most = 300 * eps / std::pow(1 - e, 1.5);
        MALLOY_CHECK_TRUE(length(later->position - expected->position) <=
                          most * shape.semi_major);
    }
    return 0;
}

// Kepler's equation put the other way round, which needs no solving.
double mean_of(double e, double angle)
{
    const double s = std::sin(angle / 2);
    const double c = std::cos(angle / 2);
    const double at = 2 * std::atan2(std::sqrt(1 - e) * s, std::sqrt(1 + e) * c);
    return at - e * std::sin(at);
}

int test_keplers_equation()
{
    Chance chance;
    const double shapes[] = {0,      1e-300, 1e-9,     0.01,         0.3,
                             0.7,    0.99,   0.999999, 1 - 1e-12, std::nextafter(1.0, 0.0)};
    for (const double e : shapes)
    {
        double before = -inf;
        for (int i = -3000; i <= 3000; ++i)
        {
            // Three rounds, and it grows all the way.
            const double mean = pi * i / 1000;
            const auto found = true_anomaly(e, mean);
            MALLOY_CHECK_TRUE(found.has_value());
            MALLOY_CHECK_TRUE(*found >= before);
            MALLOY_CHECK_TRUE(std::abs(*found - mean) < pi);
            before = *found;
        }
        // The near end, the far end and the near end again.
        MALLOY_CHECK_EQ(*true_anomaly(e, 0.0), 0.0);
        MALLOY_CHECK_NEAR(*true_anomaly(e, pi), pi, 4e-16);
        MALLOY_CHECK_NEAR(*true_anomaly(e, -pi), -pi, 4e-16);
    }
    for (int i = 0; i < 200000; ++i)
    {
        const double e = chance.one_of(2) == 0 ? chance.from(0, 1)
                                                : 1 - std::pow(10.0, chance.from(-9, 0));
        const double mean = chance.one_of(2) == 0 ? chance.from(-pi, pi)
                                                   : std::pow(10.0, chance.from(-15, 0));
        const auto found = true_anomaly(e, mean);
        MALLOY_CHECK_TRUE(found.has_value());
        MALLOY_CHECK_TRUE(std::abs(*found) <= pi && (*found > 0) == (mean > 0));
        // A rounding of the true anomaly is so much of the mean one: its slope is
        // (1 - e^2)^1.5 / (1 + e cos)^2.
        const double half = std::cos(*found / 2);
        const double reach = (1 - e) + 2 * e * half * half;
        const double slope = std::pow((1 - e) * (1 + e), 1.5) / (reach * reach);
        MALLOY_CHECK_NEAR(mean_of(e, *found), mean, 8 * eps * (1 + slope * pi));
    }
    // The same place in each round, as far as the digits go.
    MALLOY_CHECK_NEAR(*true_anomaly(0.5, 3 + 2000 * pi) - 2000 * pi, 3.0870395788713636, 4e-12);
    MALLOY_CHECK_TRUE(std::isfinite(*true_anomaly(0.5, 1e300)));
    // No path that is round changes an angle.
    for (const double mean : {1e-310, 0.1, -2.5, 7.0, 1e9})
    {
        MALLOY_CHECK_EQ(*true_anomaly(0.0, mean), mean);
    }

    for (const double e : {-1e-9, 1.0, 1.5, inf, nan})
    {
        MALLOY_CHECK_FALSE(true_anomaly(e, 1.0).has_value());
    }
    for (const double mean : {inf, -inf, nan})
    {
        MALLOY_CHECK_FALSE(true_anomaly(0.5, mean).has_value());
    }
    return 0;
}

// Whatever numbers they are handed, they give numbers or nothing.
int test_any_bits()
{
    Chance chance;
    const auto any = [&chance] {
        // Half of them of any size at all, infinite and not a number among them.
        return chance.one_of(2) == 0 ? std::bit_cast<double>(chance.source())
                                     : std::pow(10.0, chance.from(-20, 20)) *
                                           (chance.one_of(4) == 0 ? -1 : 1);
    };
    int paths = 0;
    int places = 0;
    for (int i = 0; i < 300000; ++i)
    {
        const double strength = any();
        const double e = chance.one_of(2) == 0 ? chance.from(0, 1) : any();
        const auto path = orbit_shape({{any(), any(), any()}, {any(), any(), any()}}, strength);
        if (path)
        {
            ++paths;
            MALLOY_CHECK_TRUE(std::isfinite(path->semi_major) && path->semi_major > 0);
            MALLOY_CHECK_TRUE(std::isfinite(path->eccentricity) && path->eccentricity >= 0);
            MALLOY_CHECK_TRUE(path->inclination >= 0 && path->inclination <= pi);
            MALLOY_CHECK_TRUE(path->node >= 0 && path->node < 2 * pi);
            MALLOY_CHECK_TRUE(path->argument >= 0 && path->argument < 2 * pi);
            MALLOY_CHECK_TRUE(std::abs(path->true_anomaly) <= pi);
        }
        if (const auto at = on_orbit({any(), e, any(), any(), any(), any()}, strength))
        {
            ++places;
            MALLOY_CHECK_TRUE(malloy::math::is_finite(at->position));
            MALLOY_CHECK_TRUE(malloy::math::is_finite(at->velocity));
            const Vec3 v = at->velocity;
            MALLOY_CHECK_TRUE(v.x != 0 || v.y != 0 || v.z != 0);
        }
        if (const auto angle = true_anomaly(e, any()))
        {
            MALLOY_CHECK_TRUE(std::isfinite(*angle));
        }
        if (const auto time = orbit_period(any(), strength))
        {
            MALLOY_CHECK_TRUE(std::isfinite(*time) && *time > 0);
        }
    }
    MALLOY_CHECK_TRUE(paths > 1000 && places > 1000);
    return 0;
}

int test_edges()
{
    // Round and flat: along x, going toward y.
    const auto plain = on_orbit({2, 0, 0, 0, 0, 0}, 8.0);
    MALLOY_CHECK_TRUE(plain.has_value());
    MALLOY_CHECK_TRUE(near(plain->position, {2, 0, 0}, 0.0));
    MALLOY_CHECK_TRUE(near(plain->velocity, {0, 2, 0}, 0.0));
    const auto plain_shape = orbit_shape(*plain, 8.0);
    MALLOY_CHECK_EQ(plain_shape->semi_major, 2.0);
    for (const double angle : {plain_shape->eccentricity, plain_shape->inclination,
                               plain_shape->node, plain_shape->argument,
                               plain_shape->true_anomaly})
    {
        MALLOY_CHECK_EQ(angle, 0.0);
        MALLOY_CHECK_FALSE(std::signbit(angle));
    }

    // A round path has no nearest point: all of the way from the node is the true anomaly.
    const auto round = orbit_shape(*on_orbit({5, 0, 1, 2, 0.5, 1.5}, 3.0), 3.0);
    MALLOY_CHECK_EQ(round->eccentricity, 0.0);
    MALLOY_CHECK_EQ(round->argument, 0.0);
    MALLOY_CHECK_NEAR(round->true_anomaly, 2.0, 1e-15);
    MALLOY_CHECK_NEAR(round->node, 2.0, 1e-15);
    // A flat one has no node. Turned over, the argument is counted from x by the left hand, so
    // the nearest point is at 2 - 0.5.
    const auto flat = orbit_shape(*on_orbit({5, 0.3, 0, 2, 0.5, 1.5}, 3.0), 3.0);
    MALLOY_CHECK_EQ(flat->inclination, 0.0);
    MALLOY_CHECK_EQ(flat->node, 0.0);
    MALLOY_CHECK_NEAR(flat->argument, 2.5, 1e-14);
    MALLOY_CHECK_NEAR(flat->true_anomaly, 1.5, 1e-14);
    const auto over = orbit_shape(*on_orbit({5, 0.3, pi, 2, 0.5, 1.5}, 3.0), 3.0);
    MALLOY_CHECK_EQ(over->inclination, pi);
    MALLOY_CHECK_EQ(over->node, 0.0);
    MALLOY_CHECK_NEAR(over->argument, 2 * pi - 1.5, 1e-14);
    MALLOY_CHECK_NEAR(over->true_anomaly, 1.5, 1e-14);
    // Both at once.
    const auto both = orbit_shape({{0, 3, 0}, {1, 0, 0}}, 3.0);
    MALLOY_CHECK_EQ(both->inclination, pi);
    MALLOY_CHECK_EQ(both->argument, 0.0);
    MALLOY_CHECK_NEAR(both->true_anomaly, -pi / 2, 1e-15);

    // A node a hair before x is at x, as no number below 2 pi is nearer, and it is never -0.
    for (const double hair : {-0.0, -1e-17})
    {
        const auto path = orbit_shape({{1, hair, 0}, {0, 1, 1}}, 3.0);
        MALLOY_CHECK_TRUE(path.has_value());
        MALLOY_CHECK_EQ(path->node, 0.0);
        MALLOY_CHECK_FALSE(std::signbit(path->node));
    }

    // The place does not jump where the eccentricity passes 1, when the nearest distance stays.
    const auto inside = on_orbit({2 / 1e-12, 1 - 1e-12, 1, 2, 3, 2}, 5.0);
    const auto on_it = on_orbit({2, 1, 1, 2, 3, 2}, 5.0);
    const auto outside = on_orbit({2, 1 + 1e-12, 1, 2, 3, 2}, 5.0);
    MALLOY_CHECK_TRUE(inside.has_value() && on_it.has_value() && outside.has_value());
    // 1 - (1 - 1e-12) is off from 1e-12 by up to 1e-4 of it, and so is the length.
    MALLOY_CHECK_NEAR(length(inside->position - on_it->position) / length(on_it->position), 0.0,
                      2e-4);
    MALLOY_CHECK_NEAR(length(outside->position - on_it->position) / length(on_it->position), 0.0,
                      1e-11);

    // An open path never gets as far round as where it leads to.
    const double last = std::acos(-1 / 1.5);
    MALLOY_CHECK_TRUE(on_orbit({1, 1.5, 0, 0, 0, last - 1e-6}, 1.0).has_value());
    MALLOY_CHECK_TRUE(on_orbit({1, 1.5, 0, 0, 0, 1e-6 - last}, 1.0).has_value());
    MALLOY_CHECK_FALSE(on_orbit({1, 1.5, 0, 0, 0, last + 1e-6}, 1.0).has_value());
    MALLOY_CHECK_FALSE(on_orbit({1, 1.5, 0, 0, 0, pi}, 1.0).has_value());
    MALLOY_CHECK_TRUE(on_orbit({1, 0.999999, 0, 0, 0, pi}, 1.0).has_value());

    // What is no path.
    const OrbitShape good{2, 0.5, 0.1, 0.2, 0.3, 0.4};
    MALLOY_CHECK_TRUE(on_orbit(good, 1.0).has_value());
    for (const double bad : {0.0, -1.0, inf, -inf, nan})
    {
        MALLOY_CHECK_FALSE(on_orbit(good, bad).has_value());
        MALLOY_CHECK_FALSE(orbit_shape({{1, 0, 0}, {0, 1, 0}}, bad).has_value());
        MALLOY_CHECK_FALSE(orbit_period(bad, 1.0).has_value());
        MALLOY_CHECK_FALSE(orbit_period(1.0, bad).has_value());
        OrbitShape shape = good;
        shape.semi_major = bad;
        MALLOY_CHECK_FALSE(on_orbit(shape, 1.0).has_value());
        shape.eccentricity = 2;
        MALLOY_CHECK_FALSE(on_orbit(shape, 1.0).has_value());
    }
    for (const double bad : {-1e-9, inf, nan})
    {
        OrbitShape shape = good;
        shape.eccentricity = bad;
        MALLOY_CHECK_FALSE(on_orbit(shape, 1.0).has_value());
    }
    for (double OrbitShape::*const angle : {&OrbitShape::inclination, &OrbitShape::node,
                                            &OrbitShape::argument, &OrbitShape::true_anomaly})
    {
        OrbitShape shape = good;
        shape.*angle = inf;
        MALLOY_CHECK_FALSE(on_orbit(shape, 1.0).has_value());
        shape.*angle = nan;
        MALLOY_CHECK_FALSE(on_orbit(shape, 1.0).has_value());
    }
    MALLOY_CHECK_FALSE(on_orbit({1e300, 0, 0, 0, 0, 0}, 1e-300).has_value()); // it stands still
    MALLOY_CHECK_FALSE(on_orbit({1e-300, 0, 0, 0, 0, 0}, 1e300).has_value());

    // A straight fall, one that is straight to rounding, one place, and no numbers.
    MALLOY_CHECK_FALSE(orbit_shape({{1, 0, 0}, {}}, 1.0).has_value());
    MALLOY_CHECK_FALSE(orbit_shape({{1, 2, 3}, {-1, -2, -3}}, 1.0).has_value());
    MALLOY_CHECK_FALSE(orbit_shape({{1, 0, 0}, {-1, 0.9e-6, 0}}, 1.0).has_value());
    MALLOY_CHECK_TRUE(orbit_shape({{1, 0, 0}, {-1, 1.1e-6, 0}}, 1.0).has_value());
    MALLOY_CHECK_FALSE(orbit_shape({{}, {0, 1, 0}}, 1.0).has_value());
    MALLOY_CHECK_FALSE(orbit_shape({{inf, 0, 0}, {0, 1, 0}}, 1.0).has_value());
    MALLOY_CHECK_FALSE(orbit_shape({{1, 0, 0}, {0, nan, 0}}, 1.0).has_value());
    MALLOY_CHECK_FALSE(orbit_shape({{1, 0, 0}, {0, 1e200, 0}}, 1.0).has_value());
    MALLOY_CHECK_FALSE(orbit_shape({{1e200, 0, 0}, {0, 1e-200, 0}}, 1e-300).has_value());
    MALLOY_CHECK_FALSE(orbit_shape({{1e-150, 0, 0}, {0, 1e240, 0}}, 1.0).has_value());

    // The cube of these lengths is out of range, and the time is not.
    MALLOY_CHECK_NEAR(*orbit_period(1e120, 1e200) / (2 * pi * 1e80), 1.0, 1e-15);
    MALLOY_CHECK_NEAR(*orbit_period(1e-120, 1e-200) / (2 * pi * 1e-80), 1.0, 1e-15);
    return 0;
}

// A world of two bodies that starts on a tilted path, with both of them moving on.
int test_in_a_world()
{
    using malloy::nbody::Body3D;
    const double g = 1.5;
    const Vec3 start_at{3, -4, 5};
    const Vec3 drift{0.2, -0.1, 0.05};
    const double heavy = 5;
    const double light = 2;
    const double strength = g * (heavy + light);
    const double mean = 0.8;
    OrbitShape shape{2, 0.4, 1.1, 2.2, 0.7, *true_anomaly(0.4, mean)};
    const RelativeMotion from = *on_orbit(shape, strength);
    const double period = *orbit_period(shape.semi_major, strength);

    const auto off = [&](int steps) {
        const double rounds = 1.3;
        Body3D first;
        first.mass = heavy;
        first.position = start_at - from.position * (light / (heavy + light));
        first.velocity = drift - from.velocity * (light / (heavy + light));
        Body3D second;
        second.mass = light;
        second.position = first.position + from.position;
        second.velocity = first.velocity + from.velocity;
        malloy::nbody::NBody3DWorld world{{rounds * period / steps}, {g, 0.0}, {first, second}};
        for (int i = 0; i < steps; ++i)
        {
            if (!world.step().ok())
            {
                return inf;
            }
        }
        OrbitShape then = shape;
        then.true_anomaly = *true_anomaly(shape.eccentricity, mean + 2 * pi * rounds);
        const RelativeMotion expected = *on_orbit(then, strength);
        const Vec3 apart_now = world.bodies()[1].position - world.bodies()[0].position;
        return length(apart_now - expected.position) / shape.semi_major;
    };
    // docs/04 has 1.9e-4 for a longer path, of eccentricity 0.5, with 1600 steps a round over
    // 1.3 rounds. This is 2000 a round, and a step half as long leaves a fourth.
    const double coarse = off(2600);
    const double fine = off(5200);
    MALLOY_CHECK_TRUE(coarse < 1.9e-4);
    MALLOY_CHECK_TRUE(coarse > 0);
    MALLOY_CHECK_NEAR(coarse / fine, 4.0, 0.02);
    return 0;
}
} // namespace

int test_orbits()
{
    return test_published_examples() != 0 || test_reference_numbers() != 0 ||
                   test_real_years() != 0 || test_round_trips() != 0 ||
                   test_what_a_path_is() != 0 || test_moving_along() != 0 ||
                   test_keplers_equation() != 0 || test_any_bits() != 0 || test_edges() != 0 ||
                   test_in_a_world() != 0
               ? 1
               : 0;
}
