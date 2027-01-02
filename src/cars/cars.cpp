#include <malloy/cars/cars.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <optional>
#include <utility>
#include <vector>

namespace malloy::cars
{
using math::Real;
using sim_core::StepStatus;

namespace
{
bool is_amount(Real value)
{
    return value >= Real{0} && math::is_finite(value);
}

bool is_share(Real value)
{
    return value >= Real{0} && value <= Real{1};
}
} // namespace

bool Car::is_valid() const
{
    return mass > Real{0} && math::is_finite(mass) && is_amount(turning_mass) &&
           math::is_finite(position * position) && math::is_finite(velocity * velocity) &&
           is_amount(drag_constant) && is_amount(drag_square) && math::is_finite(drag_linear) &&
           // Two roots, since the product of two large numbers need not be finite.
           drag_linear >= Real{-2} * std::sqrt(drag_constant) * std::sqrt(drag_square) &&
           is_amount(drive_force) && is_amount(power) && is_amount(speed_limit) &&
           is_amount(grip) && is_share(throttle) && is_share(brake) &&
           math::is_finite(kinetic_energy(*this)) &&
           math::is_finite(road_load(*this, std::abs(velocity)));
}

bool CarTally::is_finite() const
{
    return math::is_finite(distance) && math::is_finite(drive_work) &&
           math::is_finite(road_heat) && math::is_finite(brake_heat);
}

CarWorld::CarWorld(sim_core::SimulationSettings simulation_settings, RoadSettings road_settings,
                   std::vector<Car> cars)
    : simulation_settings_{simulation_settings},
      road_settings_{std::move(road_settings)},
      road_is_valid_{road_settings_.is_valid()},
      road_{road_settings_.stretches},
      cars_{std::move(cars)},
      tallies_(cars_.size()),
      step_{time::FixedStep::create(simulation_settings.dt)}
{
}

bool CarWorld::accepts(const Car& car) const
{
    return car.is_valid() &&
           simulation_settings_.dt *
                   (std::abs(car.drag_linear) + 2 * car.drag_square * std::abs(car.velocity)) <
               car.moving_mass();
}

StepStatus CarWorld::validate_with(bool road_is_valid) const
{
    if (!simulation_settings_.is_valid() || !road_is_valid)
    {
        return StepStatus::InvalidSettings;
    }
    for (const Car& car : cars_)
    {
        if (!accepts(car))
        {
            return StepStatus::InvalidState;
        }
    }
    return StepStatus::Ok;
}

StepStatus CarWorld::validate() const
{
    return validate_with(road_is_valid_);
}

StepStatus CarWorld::add(const Car& car)
{
    if (!accepts(car))
    {
        return StepStatus::InvalidState;
    }
    cars_.push_back(car);
    tallies_.push_back({});
    return StepStatus::Ok;
}

StepStatus CarWorld::remove(std::size_t index)
{
    if (index >= cars_.size())
    {
        return StepStatus::InvalidState;
    }
    cars_.erase(cars_.begin() + static_cast<std::ptrdiff_t>(index));
    tallies_.erase(tallies_.begin() + static_cast<std::ptrdiff_t>(index));
    return StepStatus::Ok;
}

StepStatus CarWorld::replace(std::size_t index, const Car& car)
{
    if (index >= cars_.size() || !accepts(car))
    {
        return StepStatus::InvalidState;
    }
    cars_[index] = car;
    return StepStatus::Ok;
}

StepStatus CarWorld::set_road_settings(const RoadSettings& settings)
{
    const StepStatus status = validate_with(settings.is_valid());
    if (status == StepStatus::Ok)
    {
        road_settings_ = settings;
        road_is_valid_ = true;
        road_ = RoadProfile{road_settings_.stretches};
    }
    return status;
}

bool CarWorld::apply_impulse(std::size_t index, Real impulse)
{
    if (index >= cars_.size())
    {
        return false;
    }
    Car car = cars_[index];
    car.velocity += impulse / car.moving_mass();
    if (!accepts(car))
    {
        return false;
    }
    cars_[index] = car;
    return true;
}

namespace
{
struct Forces
{
    Real drive{0.0}; // forwards
    Real brake{0.0}; // against the motion, as the next
    Real road{0.0};
    Real net{0.0}; // forwards
};

// The forces on a car that goes `direction` at `speed`, in a piece of its way that it began
// at the velocity `from`. Below its speed limit the drive gives what it can, above it
// nothing, and at the limit what holds the car there, if it has that much.
Forces stage_forces(const Car& car, Slope slope, Real gravity, Real direction, Real speed,
                    Real from)
{
    Forces f;
    f.brake = car.brake * grip_limit(car, slope, gravity, -direction);
    f.road = road_load(car, speed);
    const Real others = -car.mass * gravity * slope.sine - direction * (f.road + f.brake);
    f.drive =
        std::min(car.throttle * drive_limit(car, speed), grip_limit(car, slope, gravity, 1.0));
    if (car.speed_limit > Real{0} && from >= car.speed_limit)
    {
        f.drive = from > car.speed_limit ? Real{0} : std::clamp(-others, Real{0}, f.drive);
    }
    f.net = others + f.drive;
    return f;
}

// The forces that a piece of `duration` from the car's present speed is driven with:
// those at its middle, found with the forces of its start.
Forces middle_forces(const Car& car, Slope slope, Real gravity, Real direction, Real duration)
{
    const Real from = car.velocity;
    const Forces start = stage_forces(car, slope, gravity, direction, std::abs(from), from);
    const Real middle = from + start.net / car.moving_mass() * (duration / 2);
    // A car that stops before the middle does not go the other way there.
    return stage_forces(car, slope, gravity, direction, std::max(Real{0}, middle * direction),
                        from);
}

// What the drive and the hill together do to a car at rest, forwards.
Real pull_at_rest(const Car& car, Slope slope, Real gravity)
{
    return std::min(car.throttle * drive_limit(car, 0.0), grip_limit(car, slope, gravity, 1.0)) -
           car.mass * gravity * slope.sine;
}

// Whether a car at rest starts to go forwards (1) or back (-1) on a slope. The brake
// and the constant part of the road load hold it as long as they can.
Real starts(const Car& car, Slope slope, Real gravity)
{
    const Real pull = pull_at_rest(car, slope, gravity);
    const Real way = pull > Real{0} ? 1.0 : -1.0;
    return std::abs(pull) <= car.drag_constant + car.brake * grip_limit(car, slope, gravity, -way)
               ? Real{0}
               : way;
}

// Moves one car for a step of `left`, in pieces. A piece ends where the road changes its
// slope, where the car comes to rest and where it reaches its speed limit, so each has one
// slope, one direction and one rule for the drive.
void advance(Car& car, CarTally& tally, const RoadProfile& road, Real gravity, Real left)
{
    const std::vector<RoadProfile::Piece>& pieces = road.pieces();
    const Real mass = car.moving_mass();
    std::size_t ahead = road.index(car.position);
    bool rested = false;

    while (left > Real{0})
    {
        // At a join a car that goes back is on the stretch before it.
        std::size_t behind = ahead;
        while (behind > 0 && car.position <= pieces[behind].start)
        {
            --behind;
        }
        Real direction = car.velocity > Real{0} ? 1.0 : -1.0;
        if (car.velocity == Real{0})
        {
            // It starts once in a step: from rest, or again after it stopped. At the bottom
            // of a dip it would otherwise stop and start without end, a hair to each side.
            const bool forwards = starts(car, pieces[ahead].slope, gravity) > Real{0};
            const bool backwards = starts(car, pieces[behind].slope, gravity) < Real{0};
            if (rested || (!forwards && !backwards))
            {
                return;
            }
            rested = true;
            direction = forwards ? 1.0 : -1.0;
        }
        const std::size_t here = direction > Real{0} ? ahead : behind;
        const Slope slope = pieces[here].slope;

        const Real from = car.velocity;
        Forces f = middle_forces(car, slope, gravity, direction, left);
        Real to = from + f.net / mass * left;
        Real time = left;
        const Real limit = car.speed_limit;
        if (limit > Real{0} && from >= Real{0} &&
            ((from < limit && to > limit) || (from > limit && to < limit)))
        {
            // Only as long as it takes to the limit. What comes after is for the next piece:
            // the drive holds the limit, or a hill carries the car past it.
            time = std::min(left, (limit - from) * mass / f.net);
            to = limit;
        }
        else if (to * direction < Real{0})
        {
            time = std::min(left, -from * mass / f.net); // it comes to rest on the way
            to = 0.0;
        }

        // Every force works over the same distance, and that distance is the mean speed
        // times the time. That is what makes the works add up to the change of
        // (1/2) M v^2, whatever dt is.
        Real moved = Real{0.5} * (from + to) * time;

        const bool has_end = direction > Real{0} ? here + 1 < pieces.size() : here > 0;
        const Real end =
            has_end ? pieces[direction > Real{0} ? here + 1 : here].start : car.position;
        const bool leaves = has_end && (car.position + moved - end) * direction > Real{0};
        if (leaves)
        {
            // Only as far as the join: v^2 = v0^2 + 2 a d. The force is taken again at the
            // middle of this shorter piece. A road with a join in every step would
            // otherwise be first order.
            moved = end - car.position;
            const auto square = [&](const Forces& g)
            { return from * from + 2 * g.net / mass * moved; };
            const auto speed = [&](const Forces& g)
            { return direction * std::sqrt(std::max(Real{0}, square(g))); };
            const Forces again = middle_forces(car, slope, gravity, direction,
                                               std::min(left, 2 * moved / (from + speed(f))));
            if (square(again) >= Real{0}) // or it would stop just short of the join
            {
                f = again;
            }
            to = speed(f);
            if (limit > Real{0} && from < limit && to > limit)
            {
                // The force of the shorter piece is not quite the same, so the drive gives a
                // little less. It never carries a car past its limit.
                const Real less = std::min(f.drive, (to * to - limit * limit) * mass / (2 * moved));
                f.drive -= less;
                f.net -= less;
                to = speed(f);
            }
            time = std::min(left, 2 * moved / (from + to));
        }

        car.position = leaves ? end : car.position + moved;
        car.velocity = to;
        tally.distance += std::abs(moved);
        tally.drive_work += f.drive * moved;
        tally.road_heat += f.road * std::abs(moved);
        tally.brake_heat += f.brake * std::abs(moved);
        left -= time;

        ahead = here;
        while (ahead + 1 < pieces.size() && car.position >= pieces[ahead + 1].start)
        {
            ++ahead;
        }
    }
}
} // namespace

std::optional<CarForces> CarWorld::forces(std::size_t index) const
{
    if (index >= cars_.size() || !simulation_settings_.is_valid() || !road_is_valid_ ||
        !accepts(cars_[index]))
    {
        return std::nullopt;
    }
    const Car& car = cars_[index];
    const Real gravity = road_settings_.gravity;
    const std::vector<RoadProfile::Piece>& pieces = road_.pieces();
    std::size_t here = road_.index(car.position);
    // At a join a car that goes back is on the stretch before it, as in the step.
    const std::size_t behind = here > 0 && car.position == pieces[here].start ? here - 1 : here;
    Real direction = car.velocity > Real{0} ? 1.0 : car.velocity < Real{0} ? -1.0 : 0.0;
    if (direction == Real{0})
    {
        direction = starts(car, pieces[here].slope, gravity) > Real{0}     ? 1.0
                    : starts(car, pieces[behind].slope, gravity) < Real{0} ? -1.0
                                                                           : 0.0;
    }

    CarForces now;
    if (direction == Real{0})
    {
        // At the foot of a hill the slope holds too, with what is needed and no more.
        const auto hill = [&](std::size_t piece)
        { return -car.mass * gravity * pieces[piece].slope.sine; };
        const auto [low, high] = std::minmax({hill(here), hill(behind)});
        now.drive = pull_at_rest(car, pieces[here].slope, gravity) - hill(here);
        now.hill = std::clamp(-now.drive, low, high);
        const Real pull = now.drive + now.hill;
        now.drag_constant = -std::clamp(pull, -car.drag_constant, car.drag_constant);
        now.brake = -(pull + now.drag_constant);
        return now;
    }
    here = direction > Real{0} ? here : behind;
    const Slope slope = pieces[here].slope;
    now.hill = -car.mass * gravity * slope.sine;
    const Forces f = stage_forces(car, slope, gravity, direction, std::abs(car.velocity),
                                  car.velocity);
    now.drive = f.drive;
    now.drag_constant = -direction * car.drag_constant;
    now.drag_linear = -car.drag_linear * car.velocity;
    now.drag_square = -car.drag_square * car.velocity * std::abs(car.velocity);
    now.brake = -direction * f.brake;
    return now;
}

sim_core::StepResult CarWorld::step()
{
    const StepStatus status = validate();
    if (status != StepStatus::Ok)
    {
        return sim_core::StepResult{status}; // leave state unchanged
    }

    previous_cars_ = cars_;
    previous_tallies_ = tallies_;

    for (std::size_t i = 0; i < cars_.size(); ++i)
    {
        advance(cars_[i], tallies_[i], road_, road_settings_.gravity, simulation_settings_.dt);
        if (!accepts(cars_[i]) || !tallies_[i].is_finite())
        {
            cars_.swap(previous_cars_);
            tallies_.swap(previous_tallies_);
            return sim_core::StepResult{StepStatus::InvalidState};
        }
    }

    step_->advance();
    return sim_core::StepResult{StepStatus::Ok};
}
} // namespace malloy::cars
