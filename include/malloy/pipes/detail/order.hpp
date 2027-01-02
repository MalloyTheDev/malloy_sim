#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

#include <malloy/math/real.hpp>
#include <malloy/pipes/pipe.hpp>
#include <malloy/pipes/vessel.hpp>

namespace malloy::pipes::detail
{
// The matrix of a network, in the order in which its unknowns are taken out. Not part of
// the public interface.
//
// Every entry off the diagonal is at most 0 and every column adds up to at least 0, because
// a pipe takes from one vessel what it gives to another. What a column adds up to is kept in
// place of its diagonal. Then the elimination only ever adds numbers of one sign, and no digit
// is lost even where a tap as fine as a hair hangs on a town's mains (the idea is that of
// Grassmann, Taksar and Heyman, 1985). A column of nothing but zeros at its turn is a part of
// the network that is cut off, and is seen exactly.
class Order
{
public:
    Order(const std::vector<Vessel>& vessels, const std::vector<Pipe>& pipes);

    static constexpr std::size_t kNone = static_cast<std::size_t>(-1);
    // Where a pipe's two entries are kept, or kNone when it joins fewer than two unknowns.
    struct Place
    {
        std::size_t slot{kNone};
        bool from_first{true}; // `from` is taken out before `to`
    };

    std::size_t slots() const { return after_.size(); }
    // How many numbers factor() changes. A few for each vessel in a street, and far more where
    // everything is joined to everything.
    std::uint64_t cost() const { return cost_; }
    Place place(std::size_t pipe) const { return places_[pipe]; }
    bool is_unknown(std::size_t vessel) const { return turn_[vessel] != kNone; }

    // `first[slot]` is the entry in the row of the vessel that goes first, `second` the one in the
    // row of the other, both without their sign. `excess` is what each vessel's column adds up to.
    struct Matrix
    {
        std::vector<math::Real> first;
        std::vector<math::Real> second;
        std::vector<math::Real> excess; // for each vessel
        std::vector<math::Real> pivot;  // made by factor()
        void clear(std::size_t slots, std::size_t vessels);
    };
    void factor(Matrix& matrix) const;
    // Puts the answer in place of `x`. A part that is cut off has none when more flows into it
    // than out. Its heads then all move by `kick`, up or down, which may open a way, and the
    // call returns true. What is left over is taken for 0 when it is not above `small` times what
    // made it up, for which `sizes` has the numbers that `x` was added up from.
    bool solve(const Matrix& matrix, std::vector<math::Real>& x, math::Real kick, math::Real small,
               std::vector<math::Real> sizes) const;

private:
    std::vector<std::size_t> turn_;    // of each vessel, kNone for a lake
    std::vector<std::size_t> vessels_; // in their turn
    std::vector<std::size_t> start_;   // of each turn's slots in after_
    std::vector<std::size_t> after_;   // the turns of its neighbors that come later, rising
    std::vector<Place> places_;
    std::uint64_t cost_{0};
};
} // namespace malloy::pipes::detail
