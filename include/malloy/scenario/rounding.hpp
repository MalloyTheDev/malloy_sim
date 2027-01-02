#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include <malloy/math/real.hpp>
#include <malloy/math/vec3.hpp>

// Things that are too far out to be calculated well (issue #109, ADR 0029). The
// positions a number can hold lie further apart the further out they are: 0.1 mm at
// 1e12, and 16 at 1e17. A small move is then lost, or comes out twice as long, and no
// readout shows it, since all of them are worked out from the speed.
namespace malloy::scenario
{
// Adds up, for each thing of a world that can move, the most that rounding can have
// taken from its moves, and marks those for which it is too much. It reads the world
// and changes nothing in it.
//
// It holds one sum for each thing, in the order of the world's list, so whoever changes
// that list says so here. It is a plain value: a copy of a world and a copy of this go
// on to the same marks at the same steps.
//
// The functions that take a world take each of the eleven.
class Rounding
{
public:
    // A mark that stays on a thing until it is placed again.
    struct Mark
    {
        std::uint64_t tick{0}; // where it was seen
        // How far apart the positions are where the thing was placed, when that alone is
        // too much. 0 when it is the moves since.
        math::Real spacing{0.0};
    };

    Rounding() = default;
    template <class World>
    explicit Rounding(const World& world);

    // After each step of the world that did not fail.
    template <class World>
    void add_step(const World& world);

    // After a thing was added at the end of the list, or its position was set.
    template <class World>
    void placed(const World& world, std::size_t index);
    // After it was pushed, or its velocity was set.
    void pushed(std::size_t index, std::uint64_t tick);
    void removed(std::size_t index);

    std::size_t size() const { return sums_.size(); }
    std::size_t bytes() const { return sums_.size() * sizeof(Sum); } // of a copy's list
    // The most that rounding can have taken from the moves of a thing since it was placed.
    math::Real lost(std::size_t index) const;
    const std::optional<Mark>& mark(std::size_t index) const { return sums_[index].mark; }
    // The things that have a mark, in the order of the list.
    std::vector<std::size_t> marked() const;

private:
    struct Sum
    {
        math::Vec3 lost{};      // along each axis, since it was placed
        math::Vec3 before{};    // as much of that as was there at the last push
        math::Real way{0.0};    // how far it has gone since it was placed or pushed
        math::Real all{0.0};    // and since it was placed
        math::Real asked{0.0};  // what was lost when its neighbors were last looked for
        std::uint64_t since{0}; // the tick at which it was placed or pushed
        std::optional<Mark> mark;
    };
    std::vector<Sum> sums_;
};

// What a mark says, after the name of the thing: "has lost up to 0.98 m to rounding. ..."
// `middle` is what it is far from, such as "0, 0, 0", and `unit` the unit of a length, or
// empty.
std::string rounding_text(const Rounding::Mark& mark, math::Real lost, const std::string& middle,
                          const std::string& unit);

// The warning about a run, or empty when nothing in it has a mark:
//
//   warning: Body 1 has lost up to 0.98 to rounding. It is so far from 0, 0, 0 that
//   small moves do not come out right. Build it nearer. First seen in step 20.
template <class World>
std::string rounding_warning(const Rounding& rounding, const World& world);
} // namespace malloy::scenario
