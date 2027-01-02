#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

#include <malloy/cars/car.hpp>
#include <malloy/cars/road.hpp>
#include <malloy/math/real.hpp>
#include <malloy/sim_core/sim_core.hpp>
#include <malloy/time/fixed_step.hpp>

namespace malloy::cars
{
// What pushes a car along the road, N, forwards above 0.
struct CarForces
{
    math::Real drive{0.0};
    math::Real hill{0.0};
    math::Real drag_constant{0.0}; // the three parts of the road load
    math::Real drag_linear{0.0};
    math::Real drag_square{0.0};
    math::Real brake{0.0};

    math::Real road() const { return drag_constant + drag_linear + drag_square; }
    math::Real net() const { return drive + hill + road() + brake; }
};

// Cars on one straight road of hills (ADR 0024). They do not meet: one passes through
// another.
// Concrete and derived from nothing, like every world here (ADR 0006).
class CarWorld
{
public:
    CarWorld(sim_core::SimulationSettings simulation_settings, RoadSettings road_settings,
             std::vector<Car> cars);

    // Ok, or InvalidSettings (dt, the road) / InvalidState. A car is refused when it
    // is not valid, and when it is too fast for dt: dt (|B| + 2 C |v|) / M must be
    // below 1, or the drag of one step could not be worked out from its middle.
    sim_core::StepStatus validate() const;

    // Advance by exactly one fixed step. Cars do not affect each other.
    //
    // NOT the semi-implicit Euler of the other worlds (docs/04). The forces are taken
    // at the middle of the step (explicit midpoint) and the car moves with the mean of
    // its old and new speed. A step is cut where the road changes its slope, where the car
    // comes to rest and where it reaches its speed limit. So:
    // - position and velocity are second order, and belong to the SAME moment;
    // - at any dt and on any road, the works of all forces add up to the change of
    //   kinetic energy and height, to rounding;
    // - a car that stops does so at the right place. For the rest of that step it
    //   stands, or starts to roll the other way.
    //
    // A step costs one search of the road for each car and a little for each join that
    // it crosses.
    sim_core::StepResult step();

    // --- Changing a world between steps (ADR 0020) ---
    //
    // Each call refuses what validate() would refuse about what it is handed, with
    // the same status, and then leaves the world exactly as it was. An index that is
    // out of range is InvalidState. The tick goes on. A new car goes to the end with
    // an empty tally, and removing one moves the later ones down by one. A replaced
    // car keeps its tally, so its pedals can be moved that way. A new road leaves
    // every car at its distance, and so perhaps at another height.
    sim_core::StepStatus add(const Car& car);
    sim_core::StepStatus remove(std::size_t index);
    sim_core::StepStatus replace(std::size_t index, const Car& car);
    sim_core::StepStatus set_road_settings(const RoadSettings& settings);

    // Changes the velocity by impulse / moving_mass(): the wheels have to be turned
    // faster too. Along the road, N s. Returns false and changes nothing when the
    // index is out of range or the car would not be valid afterwards.
    bool apply_impulse(std::size_t index, math::Real impulse);

    // References valid for the world's lifetime; pointers into them are not, past a
    // step or a change (docs/04). One tally for each car, in the same order.
    const std::vector<Car>& cars() const { return cars_; }
    const std::vector<CarTally>& tallies() const { return tallies_; }

    const RoadProfile& road() const { return road_; }

    // The forces on a car now, as the next step begins with them, each with its sign
    // along the road. They add up to moving_mass() times the acceleration. For a car
    // that is held at rest, the road load and then the brake give just what is needed.
    // Nothing when the index is out of range, or when this car, the road or dt is not
    // valid.
    std::optional<CarForces> forces(std::size_t index) const;

    std::uint64_t tick_count() const { return step_ ? step_->tick_count() : 0; }
    math::Real elapsed_time() const { return step_ ? step_->elapsed_time() : math::Real{0}; }

    const sim_core::SimulationSettings& simulation_settings() const { return simulation_settings_; }
    const RoadSettings& road_settings() const { return road_settings_; }

private:
    bool accepts(const Car& car) const;
    sim_core::StepStatus validate_with(bool road_is_valid) const;

    sim_core::SimulationSettings simulation_settings_;
    RoadSettings road_settings_;
    bool road_is_valid_; // asked once per road, not per step: it can be long
    RoadProfile road_;
    std::vector<Car> cars_;
    std::vector<CarTally> tallies_;
    std::vector<Car> previous_cars_;
    std::vector<CarTally> previous_tallies_;
    std::optional<time::FixedStep> step_;
};
} // namespace malloy::cars
