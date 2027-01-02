#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

#include <malloy/math/real.hpp>
#include <malloy/pipes/pipe.hpp>
#include <malloy/pipes/pipe_settings.hpp>
#include <malloy/pipes/vessel.hpp>

#include <malloy/pipes/detail/law.hpp>
#include <malloy/pipes/detail/order.hpp>

namespace malloy::pipes::detail
{
// The flows and heads of one step: what runs through each pipe over the whole of it, and
// the heads that it does so at. Each is taken at a share `weight` of the way from the start
// of the step to its end: x = x0 + weight (x1 - x0).
struct Solution
{
    std::vector<math::Real> head;          // m, for each vessel
    std::vector<math::Real> rise;          // the same, above the surface at the start of the step,
                                           // or above a junction. Keeps the digits that a head of
                                           // many meters has no room for
    std::vector<math::Real> vessel_weight; // 1/2 to 1
    std::vector<math::Real> inflow;        // m3/s that `inflow` really gave or took
    std::vector<math::Real> spill;         // m3/s over the rim
    std::vector<math::Real> flow;          // m3/s, for each pipe
    std::vector<math::Real> pipe_weight;
    std::vector<char> starved;
    std::vector<char> jolted;        // the pipes that something done all at once reaches,
    std::vector<char> vessel_jolted; // and the junctions
    std::vector<char> unknown;       // the junctions whose pressure nothing fixes
};

// Where a step is given up, in PipeWorld::last_work()'s units. Of all that were tried, 10,000 pipes
// joined at random took most, an eighth of this, and a liquid as thick as rock has no end.
constexpr std::uint64_t kMostWork = 2'000'000'000;

enum class Outcome
{
    Found,
    NotFound, // in the tries that it has. A shorter step is easier
    None      // water is made to go in where it cannot get out, at any pressure
};

class Solver
{
public:
    Solver(const PipeSettings& settings, const std::vector<Vessel>& vessels,
           const std::vector<Pipe>& pipes, const Order& order, math::Real dt);

    // `heads` is where to begin.
    Outcome solve(const std::vector<math::Real>& heads, Solution& answer);

    // The flow at the end of the step.
    math::Real flow_after(const Solution& s, std::size_t pipe) const;

    // One end of a pipe as the solver sees it.
    struct Mouth
    {
        enum class Kind
        {
            Junction,
            Tank,
            Lake,
            Air
        };
        Kind kind{Kind::Air};
        std::size_t vessel{kOutside};
        math::Real height{0.0}; // m, from the level that the world shares
        math::Real depth{0.0};  // m under the surface at the start of the step

        // The head that water leaving the pipe here comes out at.
        math::Real seen(const Solution& s) const { return is_under(s) ? s.head[vessel] : height; }
        bool is_under(const Solution& s) const
        {
            return kind == Kind::Junction || (kind != Kind::Air && depth + s.rise[vessel] > 0);
        }
    };
    struct Line
    {
        Mouth from;
        Mouth to;
        math::Real inertia; // length / (g bore), s2/m2
        Resistance forwards;
        Resistance backwards;
    };
    const Line& line(std::size_t pipe) const { return lines_[pipe]; }
    // A junction that more water is put into than can get away.
    std::optional<std::size_t> trapped() { return trapped_at(ways_); }
    // What solve() has cost so far, in PipeWorld::last_work()'s units.
    std::uint64_t work() const;

private:
    std::optional<std::size_t> trapped_at(std::uint64_t& ways) const;
    void place(Solution& s, std::size_t vessel, math::Real rise) const;
    bool balance(Solution& s);
    // `in_turn`: after each kick the rest of the network moves first. Where one of the two ways
    // creeps the other one often does not. `boldly`: every step is taken whole.
    bool search(Solution& s, bool in_turn, bool boldly);
    void settle(Solution& s); // with the weights as they are
    void work_out(Solution& s,
                  bool fresh); // flows, and what is left over at each vessel
    void work_out_pipe(Solution& s, std::size_t pipe);
    // What `inflow` and the rim do at this head, m3/s, and how fast that changes.
    struct Outside
    {
        Curve inflow;
        Curve spill;
    };
    Outside outside(std::size_t vessel, math::Real rise) const;
    void work_out_vessel(Solution& s, std::size_t vessel);
    void factor(const Solution& s);
    void move(Solution& s, math::Real share) const;
    bool is_answer(const Solution& s) const;
    math::Real moved(const Mouth& mouth) const;
    math::Real digits_of(const Solution& s, std::size_t pipe) const;
    bool is_level(const Solution& s, std::size_t pipe) const;
    bool hold_valves(const Solution& s); // true when there is a new one
    bool keeps_law(const Solution& s, std::size_t pipe) const;
    bool keeps_vessel(const Solution& s, std::size_t vessel) const;
    void choose_weights(Solution& s) const;
    // A junction balances what runs at the weighted moment. What runs at the end of the step adds
    // up there as well only when all its pipes have one weight, and did so at the start. Without
    // that the gap would change its sign in every step for ever, and the pressure with it. So all
    // that hangs together through junctions gets one weight, the largest, and 1 when a flow was
    // stopped, taken or joined since the last step. A tank that is small for the step is much like
    // a junction, so its pipes are taken no earlier than its level. True when a weight had to be
    // raised.
    bool share_weights(Solution& s) const;
    // What runs in more than out at each vessel as the step starts, and all that runs there.
    struct Start
    {
        std::vector<math::Real> gap;
        std::vector<math::Real> size;
    };
    Start start_of(const Solution& s) const;
    bool is_junction(std::size_t vessel) const;
    bool runs(const Solution& s, std::size_t pipe) const;
    void mark_jolts(Solution& s) const;
    math::Real place_loose_parts(Solution& s) const; // how far it moved the furthest, m
    // For what ends the step where it cannot be. True when one had to be raised.
    bool raise_weights(Solution& s) const;

    const std::vector<Vessel>& vessels_;
    const std::vector<Pipe>& pipes_;
    const Order& order_;
    math::Real dt_;
    std::vector<Line> lines_;
    // How much more goes through when the head rises at `from`, and how much less when it does
    // at `to`.
    std::vector<math::Real> by_from_;
    std::vector<math::Real> by_to_;
    std::vector<math::Real> by_spill_;
    std::vector<math::Real> by_inflow_;
    std::vector<math::Real> rest_; // m3/s that come in more than go out
    // All flows at each vessel together. What is left over there is rounding below 1e-14 of them,
    // and not of those elsewhere: a tank that runs over in a nanosecond must not hide a drip.
    std::vector<math::Real> scale_;
    std::vector<std::vector<std::size_t>> at_; // the pipes at each vessel, when settle() asks
    std::vector<char> holds_;                  // the one-way pipes that are held shut
    Order::Matrix matrix_;
    std::vector<math::Real> change_; // m, what Newton wants the heads to move by
    Solution trial_;
    std::uint64_t factored_{0}; // how often
    std::uint64_t flows_{0};    // that were worked out, one for each time and pipe
    std::uint64_t ways_{0};     // that were followed by trapped()
};
} // namespace malloy::pipes::detail
