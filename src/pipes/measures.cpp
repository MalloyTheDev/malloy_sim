#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <numbers>

#include <malloy/pipes/measures.hpp>

#include <malloy/pipes/detail/law.hpp>

namespace malloy::pipes
{
using math::Real;

namespace
{
constexpr Real kLargestRoughness = 0.05; // of the diameter: the end of Moody's chart
constexpr Real kHoleLength = 0.85;       // of its diameter: the water that a hole sets moving,
                                         // 8 / 3 pi, half of it on each side
constexpr Real kSteepest = 20.0;         // the largest exponent of a pump's curve
constexpr Real kHottest = 99.975;        // C: water boils at one atmosphere

bool is_amount(Real value)
{
    return value >= Real{0} && math::is_finite(value);
}

bool is_positive(Real value)
{
    return value > Real{0} && math::is_finite(value);
}

struct Term
{
    Real factor;
    Real power;
};

template <std::size_t N> Real sum_of(const std::array<Term, N>& terms, Real x)
{
    Real sum = 0;
    for (const Term& term : terms)
    {
        sum += term.factor * std::pow(x, term.power);
    }
    return sum;
}
} // namespace

// --- What is valid ---

bool Vessel::is_valid() const
{
    if (!math::is_finite(elevation) || !math::is_finite(inflow))
    {
        return false;
    }
    if (kind == VesselKind::Tank)
    {
        return is_positive(area) && is_positive(height) && is_amount(level) &&
               math::is_finite(area * surface() * surface());
    }
    const bool no_tank = area == Real{0} && height == Real{0} && level == Real{0};
    return no_tank && (kind == VesselKind::Junction || inflow == Real{0});
}

Real Pipe::bore() const
{
    return std::numbers::pi_v<Real> / 4 * diameter * diameter;
}

bool Pipe::is_valid() const
{
    return math::is_finite(from.height) && math::is_finite(to.height) && is_positive(length) &&
           is_positive(diameter) && is_positive(bore() * bore()) &&
           math::is_finite(length / (bore() * bore())) && is_positive(length / bore()) &&
           roughness >= Real{0} && roughness <= kLargestRoughness * diameter &&
           is_amount(wall_friction) && is_amount(loss) && opening >= Real{0} &&
           opening <= Real{1} && (opening == Real{0} || math::is_finite(valve_loss(opening))) &&
           jet_diameter >= Real{0} && jet_diameter <= diameter && is_amount(pump_head) &&
           (pump_head == Real{0} ? is_amount(pump_flow) : is_positive(pump_flow)) &&
           is_amount(pump_speed) && math::is_finite(pump_head * pump_speed * pump_speed) &&
           pump_exponent >= Real{1} && pump_exponent <= kSteepest && pump_efficiency > Real{0} &&
           pump_efficiency <= Real{1} &&
           // A parabola that is 0 before the lift is would ask for endless power there.
           (pump_best_flow == Real{0} ||
            (is_positive(pump_best_flow) && 2 * pump_best_flow >= pump_flow)) &&
           math::is_finite(flow * flow) && !(is_one_way() && flow < Real{0});
}

bool PipeSettings::is_valid() const
{
    return is_positive(gravity) && is_positive(density) && is_amount(viscosity) &&
           is_amount(vapor_pressure) && is_amount(air_pressure);
}

// --- Makers ---

Pipe hole(End from, End to, Real diameter, Real discharge)
{
    Pipe pipe;
    pipe.from = from;
    pipe.to = to;
    pipe.length = kHoleLength * diameter;
    pipe.diameter = diameter;
    pipe.wall_friction = 0;
    if (!(discharge > Real{0} && discharge <= Real{1}))
    {
        pipe.diameter = 0; // and so not valid
    }
    else if (to.vessel == kOutside)
    {
        pipe.jet_diameter = diameter * std::sqrt(discharge);
    }
    else
    {
        // With the speed that is lost past it, this makes the same flow.
        pipe.loss = 1 / (discharge * discharge) - 1;
    }
    return pipe;
}

Pipe drill(const std::vector<Vessel>& vessels, std::size_t tank, Real height, Real diameter,
           Real discharge)
{
    const Real floor = tank < vessels.size() ? vessels[tank].elevation : Real{0};
    return hole({tank, height}, {kOutside, floor + height}, diameter, discharge);
}

void fit_pump(Pipe& pipe, Real rated_head, Real rated_flow, Real efficiency)
{
    pipe.pump_head = 4 * rated_head / 3;
    pipe.pump_flow = 2 * rated_flow;
    pipe.pump_exponent = 2;
    pipe.pump_efficiency = efficiency;
    pipe.pump_best_flow = rated_flow;
}

bool fit_pump(Pipe& pipe, Real head_at_no_flow, PumpPoint middle, PumpPoint far)
{
    // head_at_no_flow - head = factor flow^exponent through both.
    const Real first = head_at_no_flow - middle.head;
    const Real second = head_at_no_flow - far.head;
    const Real exponent = std::log(second / first) / std::log(far.flow / middle.flow);
    if (!(middle.flow > Real{0} && far.flow > middle.flow && first > Real{0} &&
          exponent >= Real{1} && exponent <= kSteepest && head_at_no_flow > Real{0}))
    {
        return false;
    }
    const Real most = far.flow * std::pow(head_at_no_flow / second, 1 / exponent);
    if (!is_positive(most))
    {
        return false;
    }
    pipe.pump_head = head_at_no_flow;
    pipe.pump_flow = most;
    pipe.pump_exponent = exponent;
    pipe.pump_best_flow = 0; // one of an earlier pump may not fit this curve
    return true;
}

// --- Water ---

std::optional<PipeSettings> water_at(Real celsius)
{
    if (!(celsius >= Real{0} && celsius <= kHottest))
    {
        return std::nullopt;
    }
    const Real kelvin = celsius + 273.15;
    // IAPWS SR6-08(2011), tables 5 to 7 and equations for 0.1 MPa: the volume of a kilogram
    // as sums of powers of 10 K / (593 K - T) and 10 K / (T - 232 K), and the viscosity.
    constexpr std::array<Term, 6> hot{{{1.93763157e-2, 0},
                                       {6.74458446e3, 4},
                                       {-2.22521604e5, 5},
                                       {1.00231247e8, 7},
                                       {-1.63552118e9, 8},
                                       {8.32299658e9, 9}}};
    constexpr std::array<Term, 6> cold{{{5.78545292e-3, 1},
                                        {-1.53195665e-2, 2},
                                        {3.11337859e-2, 3},
                                        {-4.23546241e-2, 4},
                                        {3.38713507e-2, 5},
                                        {-1.19946761e-2, 6}}};
    constexpr std::array<Term, 4> sticky{
        {{280.68, -1.9}, {511.45, -7.7}, {61.131, -19.6}, {0.45903, -40.0}}};
    const Real volume = 461.51805 * 10 / 1.0e5 *
                        (sum_of(hot, 10 / (593 - kelvin)) + sum_of(cold, 10 / (kelvin - 232)));
    // Wagner and Pruss 1993, equation 1.
    constexpr Real critical = 647.096;
    constexpr std::array<Term, 6> steam{{{-7.85951783, 1.0},
                                         {1.84408259, 1.5},
                                         {-11.7866497, 3.0},
                                         {22.6807411, 3.5},
                                         {-15.9618719, 4.0},
                                         {1.80122502, 7.5}}};
    PipeSettings water;
    water.density = 1 / volume;
    water.viscosity = 1e-6 * sum_of(sticky, kelvin / 300);
    water.vapor_pressure =
        22.064e6 * std::exp(critical / kelvin * sum_of(steam, 1 - kelvin / critical));
    return water;
}

// --- Water at rest ---

Real pressure_at_depth(const PipeSettings& settings, Real depth)
{
    return settings.density * settings.gravity * depth;
}

std::optional<WallPush> wall_push(const PipeSettings& settings, Real top, Real slant, Real width,
                                  Real tilt)
{
    const Real down = slant * std::cos(tilt); // the depth gained along the wall
    if (!is_amount(top) || !is_positive(slant) || !is_positive(width) || !(top + down >= Real{0}))
    {
        return std::nullopt;
    }
    const Real middle = top + down / 2;
    WallPush push;
    push.force = pressure_at_depth(settings, middle) * slant * width;
    // The middle, and below it by the spread of the wall over the depth of its middle.
    push.along = slant / 2 + (middle > Real{0} ? slant * down / (12 * middle) : Real{0});
    return push;
}

Real hoop_stress(Real pressure, Real diameter, Real wall)
{
    return pressure * diameter / (2 * wall);
}

Real suction_limit(const PipeSettings& settings)
{
    return (settings.air_pressure - settings.vapor_pressure) /
           (settings.density * settings.gravity);
}

// --- Water in pipes ---

Real friction_factor(Real reynolds, Real roughness)
{
    return detail::friction(reynolds, roughness).value;
}

Real flow_speed(const Pipe& pipe, Real flow)
{
    return flow / pipe.bore();
}

Real reynolds_number(const PipeSettings& settings, const Pipe& pipe, Real flow)
{
    return settings.density * std::abs(flow_speed(pipe, flow)) * pipe.diameter / settings.viscosity;
}

Real pump_lift(const Pipe& pipe, Real flow)
{
    if (!pipe.has_pump())
    {
        return 0;
    }
    const detail::Resistance law{{}, pipe, true, false};
    return law.pump_rest - law.pump(flow).value;
}

Real pump_power(const PipeSettings& settings, const Pipe& pipe, Real flow)
{
    const Real lift = std::max(Real{0}, pump_lift(pipe, flow));
    const Real weight = settings.density * settings.gravity;
    const Real best = pipe.pump_speed * pipe.pump_best_flow;
    if (!(best > Real{0}))
    {
        return weight * lift * flow / pipe.pump_efficiency;
    }
    // efficiency = best of all (1 - ((flow - best) / best)^2), and a flow cancels.
    const Real left = 2 - flow / best;
    if (left > Real{0} && lift > Real{0})
    {
        return weight * lift * best / (pipe.pump_efficiency * left);
    }
    // Past its last lift. Where the efficiency ends at the same flow, both went to 0 together, and
    // the shaft goes on as it was.
    const bool together = 2 * pipe.pump_best_flow <= pipe.pump_flow;
    return together ? weight * best * pump_lift(pipe, 0) * pipe.pump_exponent /
                          (2 * pipe.pump_efficiency)
                    : Real{0};
}

Real valve_loss(Real opening)
{
    // Weisbach: the stream narrows behind the gap and then fills the bore again (Borda and
    // Carnot), which costs the square of the speed it has to give up.
    const Real narrow = opening * (0.63 + 0.37 * opening * opening * opening);
    const Real excess = 1 / narrow - 1;
    return excess * excess;
}

Real jet_speed(const Pipe& pipe, Real flow)
{
    const Real wide = pipe.jet_diameter > Real{0} ? pipe.jet_diameter : pipe.diameter;
    return flow / (std::numbers::pi_v<Real> / 4 * wide * wide);
}

Real jet_force(const PipeSettings& settings, Real flow, Real speed)
{
    return settings.density * flow * speed;
}

Real hammer_pressure(const PipeSettings& settings, Real speed, Real sound)
{
    return settings.density * sound * speed;
}

// --- What is stored ---

Real ground_height(const std::vector<Vessel>& vessels)
{
    constexpr Real far_up = 50.0; // m
    Real lowest = std::numeric_limits<Real>::infinity();
    for (const Vessel& vessel : vessels)
    {
        lowest = vessel.kind == VesselKind::Lake ? lowest : std::min(lowest, vessel.elevation);
    }
    return lowest > far_up && math::is_finite(lowest) ? lowest : Real{0};
}

Real mouth_depth(const std::vector<Vessel>& vessels, const std::vector<Pipe>& pipes,
                 std::size_t lake)
{
    const Real surface = vessels[lake].elevation;
    Real highest = -std::numeric_limits<Real>::infinity();
    for (const Pipe& pipe : pipes)
    {
        highest = pipe.from.vessel == lake ? std::max(highest, pipe.from.height) : highest;
        highest = pipe.to.vessel == lake ? std::max(highest, pipe.to.height) : highest;
    }
    return surface - (math::is_finite(highest) ? highest : ground_height(vessels));
}

bool is_main(const std::vector<Vessel>& vessels, const std::vector<Pipe>& pipes,
             std::size_t vessel)
{
    return vessels[vessel].kind == VesselKind::Lake &&
           mouth_depth(vessels, pipes, vessel) >= main_depth;
}

Real stored_volume(const std::vector<Vessel>& vessels)
{
    Real volume = 0;
    for (const Vessel& vessel : vessels)
    {
        volume += vessel.area * vessel.level; // 0 but for a tank
    }
    return volume;
}

Real potential_energy(const PipeSettings& settings, const std::vector<Vessel>& vessels)
{
    Real sum = 0;
    for (const Vessel& vessel : vessels)
    {
        sum += vessel.area * vessel.level * (vessel.elevation + vessel.level / 2);
    }
    return settings.density * settings.gravity * sum;
}

Real kinetic_energy(const PipeSettings& settings, const std::vector<Pipe>& pipes)
{
    Real sum = 0;
    for (const Pipe& pipe : pipes)
    {
        sum += pipe.length / pipe.bore() * pipe.flow * pipe.flow;
    }
    return settings.density / 2 * sum;
}
} // namespace malloy::pipes
