#pragma once

#include <cstddef>
#include <vector>

#include <malloy/math/real.hpp>

namespace malloy::cars
{
inline constexpr math::Real kStandardGravity = 9.80665; // m/s^2

// A straight piece of road with one slope.
struct Stretch
{
    math::Real length{1.0}; // m, measured along the road
    math::Real grade{0.0};  // rise over run, 0.06 for a 6 % climb

    bool is_valid() const; // length above 0 and finite, the grade squarable (docs/04)
};

struct RoadSettings
{
    math::Real gravity{kStandardGravity}; // m/s^2, 0 or more

    // One after the other from position 0 and height 0. The road is level before
    // the first and after the last, so no stretches is a level road.
    std::vector<Stretch> stretches;

    // Valid when the gravity is finite and not below 0, every stretch is valid, the whole
    // length is finite, and no stretch is lost in rounding: one of 1e-12 m that starts at
    // 1e6 m ends where it starts.
    bool is_valid() const;
};

// The sine and cosine of a slope. The cosine carries the weight on the tires.
struct Slope
{
    math::Real sine{0.0};
    math::Real cosine{1.0};
};

Slope slope_of(math::Real grade);

// Where a road goes, worked out once from its stretches. Each question is a binary
// search. At a join the answer is the stretch AFTER it.
class RoadProfile
{
public:
    // One stretch, with what it starts from.
    struct Piece
    {
        math::Real start{0.0};
        math::Real height{0.0}; // at `start`
        math::Real run{0.0};    // at `start`
        math::Real grade{0.0};
        Slope slope{};
    };

    RoadProfile() : RoadProfile(std::vector<Stretch>{}) {}

    // Takes invalid stretches too, and then answers nonsense without crashing:
    // RoadSettings::is_valid() is the judge.
    explicit RoadProfile(const std::vector<Stretch>& stretches);

    math::Real height(math::Real position) const;
    math::Real run(math::Real position) const; // horizontal distance from position 0
    math::Real position(math::Real run) const; // and back
    math::Real grade(math::Real position) const;

    // The level road before the start, the stretches, the level road after them: two
    // more than there are stretches. The first has no start of its own (its `start` is
    // where it ends), and each other one ends where the next starts.
    const std::vector<Piece>& pieces() const { return pieces_; }
    std::size_t index(math::Real position) const; // into pieces()

private:
    std::vector<Piece> pieces_;
};
} // namespace malloy::cars
