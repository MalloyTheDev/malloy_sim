#include <malloy/cars/road.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>

namespace malloy::cars
{
using math::Real;

Slope slope_of(Real grade)
{
    // A square root is the same on every computer. Arc tangents and hypot are not.
    const Real slant = std::sqrt(Real{1} + grade * grade);
    return Slope{grade / slant, Real{1} / slant};
}

bool Stretch::is_valid() const
{
    return length > Real{0} && math::is_finite(length) && math::is_finite(grade * grade);
}

bool RoadSettings::is_valid() const
{
    if (!(gravity >= Real{0}) || !math::is_finite(gravity))
    {
        return false;
    }
    Real length = 0.0;
    for (const Stretch& stretch : stretches)
    {
        if (!stretch.is_valid())
        {
            return false;
        }
        if (!(length + stretch.length > length))
        {
            return false;
        }
        length += stretch.length;
    }
    return math::is_finite(length);
}

RoadProfile::RoadProfile(const std::vector<Stretch>& stretches)
{
    pieces_.reserve(stretches.size() + 2);
    pieces_.push_back({}); // before the start: level, through height 0 at position 0
    Piece next{};
    for (const Stretch& stretch : stretches)
    {
        next.grade = stretch.grade;
        next.slope = slope_of(stretch.grade);
        pieces_.push_back(next);
        next.start += stretch.length;
        next.height += stretch.length * next.slope.sine;
        next.run += stretch.length * next.slope.cosine;
    }
    next.grade = 0.0;
    next.slope = Slope{};
    pieces_.push_back(next); // after the end: level
}

std::size_t RoadProfile::index(Real position) const
{
    // The first piece has no start of its own, so the search begins at the second.
    const auto after = std::upper_bound(
        pieces_.begin() + 1, pieces_.end(), position,
        [](Real value, const Piece& piece) { return value < piece.start; });
    return static_cast<std::size_t>(after - pieces_.begin()) - 1;
}

Real RoadProfile::height(Real position) const
{
    const Piece& piece = pieces_[index(position)];
    return piece.height + (position - piece.start) * piece.slope.sine;
}

Real RoadProfile::run(Real position) const
{
    const Piece& piece = pieces_[index(position)];
    return piece.run + (position - piece.start) * piece.slope.cosine;
}

Real RoadProfile::position(Real run) const
{
    const auto after = std::upper_bound(
        pieces_.begin() + 1, pieces_.end(), run,
        [](Real value, const Piece& piece) { return value < piece.run; });
    const Piece& piece = *(after - 1);
    return piece.start + (run - piece.run) / piece.slope.cosine;
}

Real RoadProfile::grade(Real position) const
{
    return pieces_[index(position)].grade;
}
} // namespace malloy::cars
