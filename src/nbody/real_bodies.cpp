#include <malloy/nbody/real_bodies.hpp>

#include <algorithm>
#include <array>
#include <numbers>

namespace malloy::nbody
{
namespace
{
using math::Real;

// From G M in km^3/s^2, as JPL prints it.
constexpr Real kilograms(Real pull)
{
    return pull * Real{1e9} / Real{6.67430e-11};
}
constexpr Real radians(Real degrees)
{
    return degrees * std::numbers::pi_v<Real> / Real{180};
}

constexpr Real au = astronomical_unit;
constexpr std::array kRealBodies{
    RealBody{"sun", "Sun", kilograms(132712440041.279419), 0.0, 0.0},
    RealBody{"mercury", "Mercury", kilograms(22031.868551), 0.38709927 * au,
             radians(252.25032350)},
    RealBody{"venus", "Venus", kilograms(324858.592), 0.72333566 * au, radians(181.97909950)},
    RealBody{"earth", "Earth", kilograms(398600.435507), 1.00000261 * au, radians(100.46457166)},
    RealBody{"mars", "Mars", kilograms(42828.375816), 1.52371034 * au, radians(-4.55343205)},
    RealBody{"jupiter", "Jupiter", kilograms(126712764.1), 5.20288700 * au,
             radians(34.39644051)},
    RealBody{"saturn", "Saturn", kilograms(37940584.8418), 9.53667594 * au,
             radians(49.95424423)},
    RealBody{"uranus", "Uranus", kilograms(5794556.4), 19.18916464 * au, radians(313.23810451)},
    RealBody{"neptune", "Neptune", kilograms(6836527.10058), 30.06992276 * au,
             radians(-55.12002969)},
    RealBody{"moon", "Moon", kilograms(4902.800118), 384400000.0, 0.0},
};
} // namespace

std::span<const RealBody> real_bodies()
{
    return kRealBodies;
}

const RealBody* real_body(std::string_view id)
{
    const auto found = std::find_if(kRealBodies.begin(), kRealBodies.end(),
                                    [id](const RealBody& one) { return one.id == id; });
    return found == kRealBodies.end() ? nullptr : &*found;
}
} // namespace malloy::nbody
