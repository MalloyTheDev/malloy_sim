#include <malloy/pipes/detail/solver.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>

namespace malloy::pipes::detail
{
using math::Real;
using Kind = Solver::Mouth::Kind;

namespace
{
// The most that an opening can take in a step, in units of what stands over it in a tank. It
// leaves a film of 1/1000 of what the step brings, and makes the last of a tank go quickly.
constexpr Real kDraw = 1000.0;
// Water that is taken at a junction comes in full from this head on, m, and less below it.
constexpr Real kFullDrawHead = 0.1;

constexpr Real kExact = 1e-14;      // of all flows together: a flow below this is rounding,
constexpr Real kNothing = 1e-20;    // m3/s: and so is this, a grain of 0.07 mm in a year
constexpr Real kHeadDigits = 1e-14; // of the heads: closer than this is the same
constexpr int kMostIterations = 60;
constexpr Real kShorter = 0.4; // every third step of a bold search, or it may go in a circle
constexpr int kMostHalvings = 60;
constexpr Real kTurned = 0.3;       // of the first pull: a way is walked well enough from here on
constexpr Real kBalanced = 1e-9;    // of the flows at a junction: they add up, to this
constexpr Real kJolt = 0.05;        // and from here on it was one change, and not a slow one
constexpr Real kFelt = 0.01;        // m: the last drops of a tank stop without a jolt
constexpr Real kOffTheEdge = 1e-11; // m, and of the heads
constexpr Real kFarOff = 1000;      // m
constexpr Real kTrapped = 1e-13;    // of what is put in: less than that is rounding
constexpr int kMostRounds = 8;
constexpr int kMostDetours = 8;
constexpr std::size_t kMostSettled = 3000; // pipes, one by one, before each search
constexpr Real kLargestKick = 1e15;        // m: no way opens up to this head

Solver::Mouth make_mouth(const End& end, const std::vector<Vessel>& vessels)
{
    if (end.vessel == kOutside)
    {
        return {Kind::Air, kOutside, end.height, 0.0};
    }
    const Vessel& vessel = vessels[end.vessel];
    switch (vessel.kind)
    {
    case VesselKind::Junction:
        return {Kind::Junction, end.vessel, vessel.elevation, 0.0};
    case VesselKind::Lake:
        return {Kind::Lake, end.vessel, end.height, vessel.elevation - end.height};
    case VesselKind::Tank:
        break;
    }
    return {Kind::Tank, end.vessel, vessel.elevation + end.height, vessel.level - end.height};
}
} // namespace

void Solver::place(Solution& s, std::size_t n, Real rise) const
{
    s.rise[n] = rise;
    s.head[n] = vessels_[n].surface() + rise;
}

Solver::Solver(const PipeSettings& settings, const std::vector<Vessel>& vessels,
               const std::vector<Pipe>& pipes, const Order& order, Real dt)
    : vessels_{vessels},
      pipes_{pipes},
      order_{order},
      dt_{dt}
{
    lines_.reserve(pipes.size());
    for (const Pipe& pipe : pipes)
    {
        const Mouth from = make_mouth(pipe.from, vessels);
        const Mouth to = make_mouth(pipe.to, vessels);
        lines_.push_back({from, to, pipe.length / (settings.gravity * pipe.bore()),
                          Resistance{settings, pipe, true, to.kind == Kind::Junction},
                          Resistance{settings, pipe, false, from.kind == Kind::Junction}});
    }
    by_from_.resize(pipes.size());
    by_to_.resize(pipes.size());
    by_spill_.resize(vessels.size());
    by_inflow_.resize(vessels.size());
    rest_.resize(vessels.size());
    scale_.resize(vessels.size());
}

void Solver::work_out_pipe(Solution& s, std::size_t p)
{
    const Pipe& pipe = pipes_[p];
    const Line& line = lines_[p];
    s.flow[p] = 0;
    s.starved[p] = 0;
    by_from_[p] = 0;
    by_to_[p] = 0;
    if (pipe.opening == Real{0})
    {
        return;
    }
    const Real inertia = line.inertia / (s.pipe_weight[p] * dt_);
    const Real push = line.from.seen(s) - line.to.seen(s) + inertia * pipe.flow;
    // A pipe where nothing pushes is open all the same: it would give way at once.
    const bool forwards = push + line.forwards.pump_rest >= Real{0};
    if (pipe.is_one_way() && (!forwards || (holds_[p] != 0 && is_level(s, p))))
    {
        return;
    }
    const Resistance& law = forwards ? line.forwards : line.backwards;
    const Mouth& source = forwards ? line.from : line.to;
    const Real way = forwards ? Real{1} : Real{-1};
    Real& by_source = forwards ? by_from_[p] : by_to_[p];
    Real& by_target = forwards ? by_to_[p] : by_from_[p];
    const Real force = way * push + law.pump_rest;
    const Mouth& target = forwards ? line.to : line.from;
    if (!source.is_under(s))
    {
        s.starved[p] = 1;
        if (holds_[p] == 0 && target.is_under(s) && !pipe.is_one_way() && is_level(s, p))
        {
            // The same as with nothing that pushes: it gives way at once to what comes from
            // the other side.
            by_target =
                1 / (inertia + (forwards ? line.backwards : line.forwards).total(0.0).slope);
        }
        return;
    }
    if (source.kind == Kind::Tank)
    {
        const Real most_per_head = kDraw * vessels_[source.vessel].area / dt_;
        const Real most = most_per_head * (source.depth + s.rise[source.vessel]);
        if (inertia * most + law.total(most).value < force)
        {
            s.flow[p] = way * most;
            s.starved[p] = 1;
            by_source = most_per_head;
            return;
        }
    }
    const Real flow = law.flow_for(inertia, force, std::abs(pipe.flow));
    s.flow[p] = way * flow;
    by_source = 1 / (inertia + law.total(flow).slope);
    by_target = target.is_under(s) ? by_source : Real{0};
}

Solver::Outside Solver::outside(std::size_t n, Real rise) const
{
    const Vessel& vessel = vessels_[n];
    const bool tank = vessel.kind == VesselKind::Tank;
    const Real most_per_head = kDraw * vessel.area / dt_;
    Outside all{{vessel.inflow, 0.0}, {}};
    if (vessel.inflow < Real{0})
    {
        const Real over = vessel.level + rise; // the floor of a tank, or a junction
        const Real per_head = tank ? most_per_head : -vessel.inflow / kFullDrawHead;
        if (!(over > Real{0}))
        {
            all.inflow = {};
        }
        else if (per_head * over < -vessel.inflow)
        {
            all.inflow = {-per_head * over, per_head};
        }
    }
    const Real over = (vessel.level - vessel.height) + rise;
    if (tank && over > Real{0})
    {
        all.spill = {most_per_head * over, most_per_head};
    }
    return all;
}

void Solver::work_out_vessel(Solution& s, std::size_t n)
{
    const Outside all = outside(n, s.rise[n]);
    s.inflow[n] = all.inflow.value;
    s.spill[n] = all.spill.value;
    by_inflow_[n] = all.inflow.slope; // less of it is taken at a lower head
    by_spill_[n] = all.spill.slope;
}

// Measured on networks of 1 to 10,000 pipes, in streets, in rings and joined at random.
std::uint64_t Solver::work() const
{
    constexpr std::uint64_t for_a_solver = 200;
    constexpr std::uint64_t for_a_look = 20; // at each pipe, in each round of search()
    constexpr std::uint64_t for_a_flow = 12;
    return for_a_solver +
           factored_ * (order_.cost() / 8 + for_a_look * (pipes_.size() + vessels_.size())) +
           for_a_flow * flows_ + ways_;
}

// Fills rest_ from the flows in `s`, which it works out from the heads first when asked.
void Solver::work_out(Solution& s, bool fresh)
{
    flows_ += pipes_.size();
    std::fill(scale_.begin(), scale_.end(), Real{0});
    for (std::size_t n = 0; n < vessels_.size(); ++n)
    {
        if (vessels_[n].kind == VesselKind::Lake)
        {
            rest_[n] = 0;
            continue;
        }
        if (fresh)
        {
            work_out_vessel(s, n);
        }
        rest_[n] = s.inflow[n] - s.spill[n];
        scale_[n] += std::abs(s.inflow[n]) + s.spill[n];
        if (vessels_[n].kind == VesselKind::Tank)
        {
            const Real store = vessels_[n].area / (s.vessel_weight[n] * dt_);
            const Real filled = store * s.rise[n];
            rest_[n] -= filled;
            scale_[n] += std::abs(filled);
        }
    }
    for (std::size_t p = 0; p < pipes_.size(); ++p)
    {
        if (fresh)
        {
            work_out_pipe(s, p);
        }
        if (pipes_[p].from.vessel != kOutside)
        {
            rest_[pipes_[p].from.vessel] -= s.flow[p];
            scale_[pipes_[p].from.vessel] += std::abs(s.flow[p]);
        }
        if (pipes_[p].to.vessel != kOutside)
        {
            rest_[pipes_[p].to.vessel] += s.flow[p];
            scale_[pipes_[p].to.vessel] += std::abs(s.flow[p]);
        }
    }
    for (std::size_t n = 0; n < vessels_.size(); ++n)
    {
        if (vessels_[n].kind == VesselKind::Lake)
        {
            rest_[n] = 0; // it takes what comes
        }
    }
}

void Solver::factor(const Solution& s)
{
    matrix_.clear(order_.slots(), vessels_.size());
    for (std::size_t n = 0; n < vessels_.size(); ++n)
    {
        matrix_.excess[n] = by_inflow_[n] + by_spill_[n];
        if (vessels_[n].kind == VesselKind::Tank)
        {
            matrix_.excess[n] += vessels_[n].area / (s.vessel_weight[n] * dt_);
        }
    }
    for (std::size_t p = 0; p < pipes_.size(); ++p)
    {
        const Order::Place place = order_.place(p);
        if (place.slot != Order::kNone)
        {
            // In the row of `to` and the column of `from`, and the other way round.
            matrix_.second[place.slot] += place.from_first ? by_from_[p] : by_to_[p];
            matrix_.first[place.slot] += place.from_first ? by_to_[p] : by_from_[p];
            continue;
        }
        // Only one end is unknown: it takes the whole of it.
        if (pipes_[p].from.vessel != kOutside)
        {
            matrix_.excess[pipes_[p].from.vessel] += by_from_[p];
        }
        if (pipes_[p].to.vessel != kOutside)
        {
            matrix_.excess[pipes_[p].to.vessel] += by_to_[p];
        }
    }
    order_.factor(matrix_);
    ++factored_;
}

Real Solver::moved(const Mouth& mouth) const
{
    return mouth.kind == Kind::Tank || mouth.kind == Kind::Junction ? change_[mouth.vessel]
                                                                    : Real{0};
}

// What is left of a push of 0 after rounding.
Real Solver::digits_of(const Solution& s, std::size_t p) const
{
    const Line& line = lines_[p];
    const Real inertia = line.inertia / (s.pipe_weight[p] * dt_);
    return kHeadDigits *
           (std::abs(line.from.seen(s)) + std::abs(line.to.seen(s)) + std::abs(line.from.height) +
            std::abs(line.to.height) + std::abs(inertia * s.flow[p]) +
            std::abs(inertia * pipes_[p].flow) + line.forwards.pump_rest);
}

bool Solver::is_level(const Solution& s, std::size_t p) const
{
    const Line& line = lines_[p];
    const Real push = line.from.seen(s) - line.to.seen(s) +
                      line.inertia / (s.pipe_weight[p] * dt_) * pipes_[p].flow;
    return std::abs(push + line.forwards.pump_rest) <= digits_of(s, p);
}

// A valve with the same head on both sides, as far as heads can be written down, is open or
// shut as the rest of the network has it. It starts as open, and where that would run water
// through it backwards, it is held shut. So is a pipe that would take water from a dry mouth.
bool Solver::hold_valves(const Solution& s)
{
    bool is_new = false;
    for (std::size_t p = 0; p < pipes_.size(); ++p)
    {
        const Mouth& source = s.flow[p] > Real{0} ? lines_[p].from : lines_[p].to;
        if (holds_[p] == 0 && s.flow[p] != Real{0} &&
            (!source.is_under(s) || (s.flow[p] < Real{0} && pipes_[p].is_one_way())) &&
            is_level(s, p))
        {
            holds_[p] = 1;
            is_new = true;
        }
    }
    return is_new;
}

// Whether the flow and the heads of a pipe fit together, as well as heads can be written down,
// and it still does what its slopes were taken for.
bool Solver::keeps_law(const Solution& s, std::size_t p) const
{
    const Pipe& pipe = pipes_[p];
    if (pipe.opening == Real{0})
    {
        return true;
    }
    const Line& line = lines_[p];
    const Real flow = s.flow[p];
    const Real inertia = line.inertia / (s.pipe_weight[p] * dt_);
    const Real from = line.from.seen(s);
    const Real to = line.to.seen(s);
    const Real push = from - to + inertia * pipe.flow;
    const Real digits = digits_of(s, p);
    // No water to speak of at an end: what it could give is less than what counts.
    Real around = 0;
    for (const std::size_t n : {pipe.from.vessel, pipe.to.vessel})
    {
        around = std::max(around, n != kOutside ? scale_[n] : Real{0});
    }
    const Real nothing = std::max(kNothing, kExact * around);
    const auto is_dry = [&](const Mouth& mouth)
    {
        return !mouth.is_under(s) ||
               (mouth.kind == Kind::Tank &&
                kDraw * vessels_[mouth.vessel].area / dt_ * (mouth.depth + s.rise[mouth.vessel]) <=
                    nothing);
    };
    const bool forwards = flow > Real{0};
    const bool can =
        (forwards ? line.from : line.to).is_under(s) && (forwards || !pipe.is_one_way());
    if (std::abs(flow) <= nothing && (!can || flow == Real{0}))
    {
        return (is_dry(line.from) || push + line.forwards.pump_rest <= digits) &&
               (is_dry(line.to) || pipe.is_one_way() || push >= -digits);
    }
    if (!can)
    {
        return false;
    }
    const Resistance& law = forwards ? line.forwards : line.backwards;
    const Real gap = inertia * std::abs(flow) + law.total(std::abs(flow)).value -
                     (forwards ? push : -push) - law.pump_rest;
    return gap <= digits && (gap >= -digits || s.starved[p] != 0);
}

bool Solver::keeps_vessel(const Solution& s, std::size_t n) const
{
    const Vessel& vessel = vessels_[n];
    const Outside all = outside(n, s.rise[n]);
    const Real digits = kHeadDigits * (std::abs(s.head[n]) + std::abs(s.rise[n]) + vessel.level);
    return std::abs(all.inflow.value - s.inflow[n]) <=
               digits * std::max(all.inflow.slope, by_inflow_[n]) &&
           std::abs(all.spill.value - s.spill[n]) <=
               digits * std::max(all.spill.slope, by_spill_[n]);
}

// Moves the heads, and the flows with them along their straight lines.
void Solver::move(Solution& s, Real share) const
{
    for (std::size_t n = 0; n < vessels_.size(); ++n)
    {
        if (vessels_[n].kind != VesselKind::Lake)
        {
            place(s, n, s.rise[n] + share * change_[n]);
            s.inflow[n] -= share * by_inflow_[n] * change_[n];
            s.spill[n] += share * by_spill_[n] * change_[n];
        }
    }
    for (std::size_t p = 0; p < pipes_.size(); ++p)
    {
        s.flow[p] +=
            share * (by_from_[p] * moved(lines_[p].from) - by_to_[p] * moved(lines_[p].to));
    }
}

bool Solver::is_answer(const Solution& s) const
{
    for (std::size_t n = 0; n < vessels_.size(); ++n)
    {
        if (vessels_[n].kind != VesselKind::Lake && !keeps_vessel(s, n))
        {
            return false;
        }
    }
    for (std::size_t p = 0; p < pipes_.size(); ++p)
    {
        if (!keeps_law(s, p))
        {
            return false;
        }
    }
    return true;
}

// One vessel at a time: the head at which as much comes in as goes out, while the others stay as
// they are. What comes in never rises with the head, so it is found by halving. Taken in turn,
// the vessels come nearer to the answer from wherever they are, as long as more head at one vessel
// never takes water from another (Rheinboldt 1970). It is slow. But it gets Newton away from
// the places where the flow has a corner and it goes round in circles.
void Solver::settle(Solution& s)
{
    if (at_.empty())
    {
        at_.resize(vessels_.size());
        for (std::size_t p = 0; p < pipes_.size(); ++p)
        {
            for (const End* end : {&pipes_[p].from, &pipes_[p].to})
            {
                if (end->vessel != kOutside)
                {
                    at_[end->vessel].push_back(p);
                }
            }
        }
    }
    for (std::size_t n = 0; n < vessels_.size(); ++n)
    {
        if (vessels_[n].kind == VesselKind::Lake)
        {
            continue;
        }
        const auto coming_in = [&](Real rise)
        {
            place(s, n, rise);
            work_out_vessel(s, n);
            Real sum = s.inflow[n] - s.spill[n];
            if (vessels_[n].kind == VesselKind::Tank)
            {
                sum -= vessels_[n].area / (s.vessel_weight[n] * dt_) * rise;
            }
            flows_ += at_[n].size() + 1;
            for (const std::size_t p : at_[n])
            {
                work_out_pipe(s, p);
                sum += pipes_[p].to.vessel == n ? s.flow[p] : -s.flow[p];
            }
            return sum;
        };
        const Real start = s.rise[n];
        const Real first = coming_in(start);
        if (!(std::abs(first) > kExact * scale_[n]))
        {
            continue;
        }
        const Real way = first > Real{0} ? Real{1} : Real{-1};
        Real near = start;
        Real step = 1e-9;
        while (step < kLargestKick && way * coming_in(start + way * step) > Real{0})
        {
            near = start + way * step;
            step *= 8;
        }
        Real far = start + way * step;
        for (int i = 0; i < 60; ++i)
        {
            const Real middle = near + (far - near) / 2;
            (way * coming_in(middle) > Real{0} ? near : far) = middle;
        }
        coming_in(near);
    }
}

bool Solver::balance(Solution& s)
{
    bool found = search(s, false, false);
    std::size_t sweeps = 1;
    for (int i = 1; i <= kMostDetours && !found && work() <= kMostWork; ++i)
    {
        for (std::size_t j = 0; j < sweeps; ++j)
        {
            settle(s);
        }
        sweeps = std::min(3 * sweeps, 1 + kMostSettled / (1 + pipes_.size()));
        found = search(s, i % 2 != 0, i % 4 >= 2);
    }
    return found;
}

// Whether all the water that is put into junctions can get out again, and if not, a place where it
// is too much. Enough pressure gets it through any way that is open, so the only question is how
// much the takers take. A largest flow (Ford and Fulkerson 1956): send what comes in along one way
// after the other, and where that fails, along ways that send some of the rest elsewhere.
std::optional<std::size_t> Solver::trapped_at(std::uint64_t& ways) const
{
    const auto is_source = [](const Vessel& vessel)
    { return vessel.kind == VesselKind::Junction && vessel.inflow > Real{0}; };
    if (std::none_of(vessels_.begin(), vessels_.end(), is_source))
    {
        return std::nullopt;
    }
    std::vector<std::vector<std::size_t>> at(vessels_.size());
    std::vector<char> is_way_out(vessels_.size());
    std::vector<Real> takes(vessels_.size());
    std::vector<Real> sent(pipes_.size(), 0.0);
    for (std::size_t n = 0; n < vessels_.size(); ++n)
    {
        is_way_out[n] = vessels_[n].kind != VesselKind::Junction ? char{1} : char{0};
        takes[n] = std::max(Real{0}, -vessels_[n].inflow);
    }
    for (std::size_t p = 0; p < pipes_.size(); ++p)
    {
        const Pipe& pipe = pipes_[p];
        if (pipe.opening == Real{0} || pipe.from.vessel == kOutside) // from outside comes nothing
        {
            if (pipe.opening > Real{0} && pipe.to.vessel != kOutside && !pipe.is_one_way())
            {
                is_way_out[pipe.to.vessel] = 1;
            }
            continue;
        }
        if (pipe.to.vessel == kOutside)
        {
            is_way_out[pipe.from.vessel] = 1;
            continue;
        }
        at[pipe.from.vessel].push_back(p);
        at[pipe.to.vessel].push_back(p);
    }
    std::vector<std::size_t> reached;
    std::vector<std::size_t> by(vessels_.size()); // the pipe that it was reached through
    std::vector<char> is_reached(vessels_.size());
    for (std::size_t source = 0; source < vessels_.size(); ++source)
    {
        if (!is_source(vessels_[source]))
        {
            continue;
        }
        Real left = vessels_[source].inflow;
        while (left > kTrapped * vessels_[source].inflow)
        {
            ways += vessels_.size() / 64 + 1;
            reached.assign(1, source);
            std::fill(is_reached.begin(), is_reached.end(), char{0});
            is_reached[source] = 1;
            std::size_t end = kOutside;
            for (std::size_t i = 0; i < reached.size() && end == kOutside; ++i)
            {
                const std::size_t here = reached[i];
                ways += at[here].size() + 1;
                if (is_way_out[here] != 0 || takes[here] > Real{0})
                {
                    end = here;
                    break;
                }
                for (const std::size_t p : at[here])
                {
                    const bool along = pipes_[p].from.vessel == here;
                    const std::size_t next = along ? pipes_[p].to.vessel : pipes_[p].from.vessel;
                    if (is_reached[next] == 0 &&
                        (along || !pipes_[p].is_one_way() || sent[p] > Real{0}))
                    {
                        is_reached[next] = 1;
                        by[next] = p;
                        reached.push_back(next);
                    }
                }
            }
            if (end == kOutside)
            {
                return source;
            }
            Real share = is_way_out[end] != 0 ? left : std::min(left, takes[end]);
            const auto back_along = [&](auto&& act)
            {
                for (std::size_t n = end; n != source;)
                {
                    const Pipe& pipe = pipes_[by[n]];
                    const bool along = pipe.to.vessel == n;
                    act(by[n], along);
                    n = along ? pipe.from.vessel : pipe.to.vessel;
                }
            };
            back_along(
                [&](std::size_t p, bool along)
                {
                    if (!along && pipes_[p].is_one_way())
                    {
                        share = std::min(share, sent[p]);
                    }
                });
            back_along([&](std::size_t p, bool along) { sent[p] += along ? share : -share; });
            takes[end] = std::max(Real{0}, takes[end] - share);
            left -= share;
        }
    }
    return std::nullopt;
}

bool Solver::search(Solution& s, bool in_turn, bool boldly)
{
    Real kick = 1.0; // m
    bool has_moved = false;
    std::vector<Real> start;
    holds_.assign(pipes_.size(), 0);
    work_out(s, true);
    for (int i = 0; i < kMostIterations; ++i)
    {
        if (work() > kMostWork)
        {
            return false;
        }
        factor(s);
        change_ = rest_;
        const bool stuck = order_.solve(matrix_, change_, 0.0, kExact, scale_);
        if (stuck && has_moved)
        {
            // Everything else has had its turn, and water still comes into a part that it
            // cannot leave, or is asked for where none comes in. So its heads go up or down by
            // themselves until a way opens.
            if (kick > kLargestKick)
            {
                return false;
            }
            const std::vector<Real> rest = change_;
            change_ = rest_;
            order_.solve(matrix_, change_, kick, kExact, scale_);
            for (std::size_t n = 0; n < vessels_.size(); ++n)
            {
                change_[n] -= rest[n];
            }
        }
        if (!stuck)
        {
            trial_ = s;
            move(trial_, 1.0);
            if (is_answer(trial_))
            {
                // Once more, for the rounding of the first time.
                s = trial_;
                work_out(s, false);
                change_ = rest_;
                order_.solve(matrix_, change_, 0.0, 0.0, scale_);
                move(s, 1.0);
                return true;
            }
            if (hold_valves(trial_))
            {
                work_out(s, true);
                continue;
            }
        }
        // How much the vessels still want to go on along the way. It falls as they do.
        const auto pull = [&]
        {
            Real sum = 0;
            for (std::size_t n = 0; n < vessels_.size(); ++n)
            {
                sum += rest_[n] * change_[n];
            }
            return sum;
        };
        const auto go = [&](Real share)
        {
            for (std::size_t n = 0; n < vessels_.size(); ++n)
            {
                if (vessels_[n].kind != VesselKind::Lake)
                {
                    place(s, n, start[n] + share * change_[n]);
                }
            }
            work_out(s, true);
            return pull();
        };
        start = s.rise;
        const Real first = pull();
        Real low = 0;
        Real at_low = first;
        Real high = 1;
        Real at_high = go(boldly && i % 3 == 2 ? kShorter : Real{1});
        if (stuck && has_moved)
        {
            kick = at_high > Real{0} ? 4 * kick : Real{1};
        }
        has_moved = !in_turn || !(stuck && has_moved);
        for (int j = 0;
             !boldly && first > Real{0} && j < kMostHalvings && at_high < -kTurned * first; ++j)
        {
            // Too far: it wants to go back. A straight line between the two says where to
            // the first time, and then the middle, since there may be a corner.
            const Real share =
                low + (high - low) * (j % 2 == 0 ? at_low / (at_low - at_high) : Real{0.5});
            const Real here = go(share);
            if (here >= Real{0})
            {
                low = share;
                at_low = here;
                if (here <= kTurned * first)
                {
                    break;
                }
            }
            else
            {
                high = share;
                at_high = here;
            }
        }
    }
    return false;
}

Real Solver::flow_after(const Solution& s, std::size_t p) const
{
    return pipes_[p].flow + (s.flow[p] - pipes_[p].flow) / s.pipe_weight[p];
}

namespace
{
// The share of the step to take a thing at that gives way at this rate (times dt). It is the
// middle while that does not ring, and then just as late as keeps the sign: the part that is
// left of a difference after the step, (1 - (1 - w) z) / (1 + w z), is never below 0.
Real weight_for(Real z)
{
    return z > Real{2} ? 1 - 1 / z : Real{0.5};
}
} // namespace

void Solver::choose_weights(Solution& s) const
{
    std::vector<Real> gives(vessels_.size(),
                            0.0); // m2/s, flow per head of all pipes at a vessel
    for (std::size_t p = 0; p < pipes_.size(); ++p)
    {
        const Line& line = lines_[p];
        const Real flow = s.flow[p];
        if (flow == Real{0} || s.starved[p] != 0)
        {
            s.pipe_weight[p] = 1;
        }
        else
        {
            const Real slope =
                (flow > Real{0} ? line.forwards : line.backwards).total(std::abs(flow)).slope;
            s.pipe_weight[p] = weight_for(dt_ * slope / line.inertia);
        }
        if (pipes_[p].from.vessel != kOutside)
        {
            gives[pipes_[p].from.vessel] += by_from_[p];
        }
        if (pipes_[p].to.vessel != kOutside)
        {
            gives[pipes_[p].to.vessel] += by_to_[p];
        }
    }
    for (std::size_t n = 0; n < vessels_.size(); ++n)
    {
        if (vessels_[n].kind == VesselKind::Tank)
        {
            const Real all = gives[n] + by_spill_[n] + by_inflow_[n];
            s.vessel_weight[n] = weight_for(dt_ * all / vessels_[n].area);
        }
    }
}

namespace
{
// Which of the vessels hang together.
class Groups
{
public:
    explicit Groups(std::size_t count)
        : up_(count)
    {
        std::iota(up_.begin(), up_.end(), std::size_t{0});
    }
    std::size_t of(std::size_t n)
    {
        while (up_[n] != n)
        {
            up_[n] = up_[up_[n]];
            n = up_[n];
        }
        return n;
    }
    void join(std::size_t a, std::size_t b) { up_[of(a)] = of(b); }

private:
    std::vector<std::size_t> up_;
};
} // namespace

bool Solver::is_junction(std::size_t n) const
{
    return n != kOutside && vessels_[n].kind == VesselKind::Junction;
}

bool Solver::runs(const Solution& s, std::size_t p) const
{
    return s.flow[p] != Real{0} || pipes_[p].flow != Real{0};
}

Solver::Start Solver::start_of(const Solution& s) const
{
    Start start{s.inflow, s.inflow};
    for (Real& size : start.size)
    {
        size = std::abs(size);
    }
    for (const Pipe& pipe : pipes_)
    {
        if (pipe.from.vessel != kOutside)
        {
            start.gap[pipe.from.vessel] -= pipe.flow;
            start.size[pipe.from.vessel] += std::abs(pipe.flow);
        }
        if (pipe.to.vessel != kOutside)
        {
            start.gap[pipe.to.vessel] += pipe.flow;
            start.size[pipe.to.vessel] += std::abs(pipe.flow);
        }
    }
    return start;
}

bool Solver::share_weights(Solution& s) const
{
    Groups groups{vessels_.size()};
    for (std::size_t p = 0; p < pipes_.size(); ++p)
    {
        if (is_junction(pipes_[p].from.vessel) && is_junction(pipes_[p].to.vessel) && runs(s, p))
        {
            groups.join(pipes_[p].from.vessel, pipes_[p].to.vessel);
        }
    }
    const Start start = start_of(s);
    std::vector<Real> weight(vessels_.size(), 0.5);
    for (std::size_t n = 0; n < vessels_.size(); ++n)
    {
        if (is_junction(n) && std::abs(start.gap[n]) > kBalanced * start.size[n])
        {
            weight[groups.of(n)] = 1;
        }
    }
    bool raised = false;
    for (std::size_t p = 0; p < pipes_.size(); ++p)
    {
        for (const std::size_t n : {pipes_[p].from.vessel, pipes_[p].to.vessel})
        {
            if (n != kOutside && vessels_[n].kind == VesselKind::Tank && runs(s, p) &&
                s.vessel_weight[n] > s.pipe_weight[p])
            {
                s.pipe_weight[p] = s.vessel_weight[n];
                raised = true;
            }
        }
    }
    const auto at_junctions = [&](std::size_t p, auto&& act)
    {
        for (const std::size_t n : {pipes_[p].from.vessel, pipes_[p].to.vessel})
        {
            if (is_junction(n) && runs(s, p))
            {
                act(weight[groups.of(n)]);
            }
        }
    };
    for (std::size_t p = 0; p < pipes_.size(); ++p)
    {
        at_junctions(p, [&](Real& shared) { shared = std::max(shared, s.pipe_weight[p]); });
    }
    for (std::size_t p = 0; p < pipes_.size(); ++p)
    {
        at_junctions(p,
                     [&](Real shared)
                     {
                         raised = raised || shared > s.pipe_weight[p];
                         s.pipe_weight[p] = std::max(s.pipe_weight[p], shared);
                     });
    }
    return raised;
}

// Where the pressure of this step, and what the step cost, come from something that was done all
// at once: a valve shut in running water, a tap turned, a pipe joined on, a mouth fallen dry.
void Solver::mark_jolts(Solution& s) const
{
    s.jolted.assign(pipes_.size(), 0);
    s.vessel_jolted.assign(vessels_.size(), 0);
    Groups groups{vessels_.size()};
    const Start start = start_of(s);
    std::vector<char> is_jolted(vessels_.size());
    for (std::size_t n = 0; n < vessels_.size(); ++n)
    {
        is_jolted[n] =
            is_junction(n) && std::abs(start.gap[n]) > kJolt * start.size[n] ? char{1} : char{0};
    }
    for (std::size_t p = 0; p < pipes_.size(); ++p)
    {
        const Pipe& pipe = pipes_[p];
        const Real before = std::abs(pipe.flow);
        const Real change = std::abs(flow_after(s, p) - pipe.flow);
        const bool fell_dry = s.starved[p] != 0 && change > kJolt * before &&
                              lines_[p].inertia / dt_ * change > kFelt;
        s.jolted[p] = fell_dry ? char{1} : char{0};
        for (const std::size_t n : {pipe.from.vessel, pipe.to.vessel})
        {
            if (!is_junction(n))
            {
                continue;
            }
            const bool shut = pipe.opening == Real{0} && before > kJolt * start.size[n];
            const bool starts = before == Real{0} && start.size[n] > Real{0} &&
                                std::abs(s.flow[p]) > kJolt * start.size[n];
            is_jolted[n] = is_jolted[n] != 0 || fell_dry || shut || starts ? char{1} : char{0};
        }
        if (is_junction(pipe.from.vessel) && is_junction(pipe.to.vessel) &&
            pipe.opening > Real{0} && runs(s, p))
        {
            groups.join(pipe.from.vessel, pipe.to.vessel);
        }
    }
    for (std::size_t n = 0; n < vessels_.size(); ++n)
    {
        if (is_jolted[n] != 0)
        {
            s.vessel_jolted[groups.of(n)] = 1;
        }
    }
    for (std::size_t n = 0; n < vessels_.size(); ++n)
    {
        s.vessel_jolted[n] = s.vessel_jolted[groups.of(n)];
    }
    for (std::size_t p = 0; p < pipes_.size(); ++p)
    {
        for (const std::size_t n : {pipes_[p].from.vessel, pipes_[p].to.vessel})
        {
            s.jolted[p] =
                s.jolted[p] != 0 || (is_junction(n) && s.vessel_jolted[n] != 0) ? char{1} : char{0};
        }
    }
}

// Where no open way ties a part of the network to a surface or to the air, any pressure in a whole
// range gives the same flows, and the search stops wherever it comes in. A real check valve leaves
// it at the least that keeps the valve shut, so that is what it gets. With nothing that holds it
// from below it gets the most that lets nothing out. And where there is neither, as in a closed
// ring, the pressure is not known. Then the lowest in the part is put at 0.
Real Solver::place_loose_parts(Solution& s) const
{
    Groups groups{vessels_.size()};
    enum class Hold : char
    {
        Loose,
        Known,
        Unknown
    };
    std::vector<Hold> hold(vessels_.size(), Hold::Loose);
    struct Limit // shift[above] >= shift[below] + least. kOutside is what does
                 // not shift
    {
        std::size_t above;
        std::size_t below;
        Real least;
    };
    std::vector<Limit> limits;
    std::vector<std::size_t> tied;
    const auto vessel_of = [&](const Mouth& mouth)
    { return mouth.kind == Kind::Junction ? mouth.vessel : kOutside; };
    for (std::size_t p = 0; p < pipes_.size(); ++p)
    {
        const Line& line = lines_[p];
        const std::size_t from = vessel_of(line.from);
        const std::size_t to = vessel_of(line.to);
        if ((from == kOutside && to == kOutside) || pipes_[p].opening == Real{0})
        {
            continue;
        }
        const Real flow = s.flow[p];
        const Real inertia = line.inertia / (s.pipe_weight[p] * dt_);
        const Real push = line.from.seen(s) - line.to.seen(s) + inertia * pipes_[p].flow;
        const bool both_wet = line.from.is_under(s) && line.to.is_under(s);
        if (flow != Real{0} && s.starved[p] != 0 &&
            (flow > Real{0} ? line.from : line.to).kind == Kind::Tank)
        {
            // No more of it comes however low the other end is.
            const bool forwards = flow > Real{0};
            const Resistance& law = forwards ? line.forwards : line.backwards;
            const Real spare = (forwards ? push : -push) + law.pump_rest -
                               inertia * std::abs(flow) - law.total(std::abs(flow)).value;
            limits.push_back({kOutside, forwards ? to : from, -spare});
        }
        else if (flow != Real{0} || (both_wet && !pipes_[p].is_one_way()))
        {
            if (from != kOutside && to != kOutside)
            {
                groups.join(from, to);
            }
            else
            {
                tied.push_back(from != kOutside ? from : to);
            }
        }
        else if (pipes_[p].is_one_way())
        {
            if (line.from.is_under(s)) // a dry mouth gives nothing whatever pulls at it
            {
                limits.push_back({to, from, push + line.forwards.pump_rest});
            }
        }
        else // a mouth in the air above: it would pour out at more than that
        {
            limits.push_back(
                {kOutside, from != kOutside ? from : to, from != kOutside ? push : -push});
        }
    }
    std::vector<Real> demand(vessels_.size(), -std::numeric_limits<Real>::infinity());
    for (std::size_t n = 0; n < vessels_.size(); ++n)
    {
        if (is_junction(n) && vessels_[n].inflow < Real{0})
        {
            if (s.inflow[n] == Real{0})
            {
                limits.push_back({kOutside, n, s.rise[n]}); // more, and the tap would run
            }
            else if (s.inflow[n] > vessels_[n].inflow)
            {
                tied.push_back(n);
            }
            else
            {
                demand[groups.of(n)] = std::max(demand[groups.of(n)], kFullDrawHead - s.rise[n]);
            }
        }
    }
    for (const std::size_t n : tied)
    {
        hold[groups.of(n)] = Hold::Known;
    }
    bool is_loose = false;
    std::vector<Real> lowest(vessels_.size(), std::numeric_limits<Real>::infinity());
    std::vector<Real> size(vessels_.size(), 0.0);
    for (std::size_t n = 0; n < vessels_.size(); ++n)
    {
        if (is_junction(n))
        {
            is_loose = is_loose || hold[groups.of(n)] == Hold::Loose;
            lowest[groups.of(n)] = std::min(lowest[groups.of(n)], s.rise[n]);
            size[groups.of(n)] =
                std::max(size[groups.of(n)], std::abs(s.head[n]) + std::abs(vessels_[n].elevation));
        }
    }
    if (!is_loose)
    {
        return 0;
    }
    for (Limit& limit : limits)
    {
        limit.above = limit.above == kOutside ? kOutside : groups.of(limit.above);
        limit.below = limit.below == kOutside ? kOutside : groups.of(limit.below);
    }
    std::vector<Real> shift(vessels_.size(), 0.0);
    std::vector<Real> next(vessels_.size());
    // From what is placed, along the limits, upwards or downwards, until nothing is new.
    const auto spread = [&](bool from_below)
    {
        const Real none = from_below ? -std::numeric_limits<Real>::infinity()
                                     : std::numeric_limits<Real>::infinity();
        std::fill(next.begin(), next.end(), none);
        std::vector<char> is_unknown(vessels_.size());
        bool changed = true;
        for (std::size_t round = 0; changed && round <= vessels_.size(); ++round)
        {
            changed = false;
            for (const Limit& limit : limits)
            {
                const std::size_t source = from_below ? limit.below : limit.above;
                const std::size_t target = from_below ? limit.above : limit.below;
                if (target == kOutside || source == target || hold[target] != Hold::Loose)
                {
                    continue;
                }
                const bool is_placed = source == kOutside || hold[source] != Hold::Loose;
                const Real at = source == kOutside ? Real{0}
                                : is_placed        ? shift[source]
                                                   : next[source];
                const Real here = from_below ? at + limit.least : at - limit.least;
                if (at != none && (from_below ? here > next[target] : here < next[target]))
                {
                    next[target] = here;
                    is_unknown[target] =
                        source != kOutside && (is_placed ? hold[source] == Hold::Unknown
                                                         : is_unknown[source] != 0)
                            ? char{1}
                            : char{0};
                    changed = true;
                }
            }
        }
        bool any = false;
        for (std::size_t n = 0; n < vessels_.size(); ++n)
        {
            if (is_junction(n) && groups.of(n) == n && hold[n] == Hold::Loose && next[n] != none)
            {
                // Just off the limit, so that the next search does not begin on the edge between
                // two answers. But not past where it is now, 0, since a limit from the other side may
                // be there.
                const Real off = kOffTheEdge * (1 + size[n]);
                shift[n] =
                    std::max(from_below ? std::max(next[n], std::min(Real{0}, next[n] + off))
                                        : std::min(next[n], std::max(Real{0}, next[n] - off)),
                             demand[n]);
                hold[n] = is_unknown[n] != 0 ? Hold::Unknown : Hold::Known;
                any = true;
            }
        }
        return any;
    };
    const auto spread_all = [&]
    {
        while (spread(true) || spread(false))
        {
        }
    };
    spread_all();
    for (std::size_t n = 0; n < vessels_.size(); ++n)
    {
        if (is_junction(n) && groups.of(n) == n && hold[n] == Hold::Loose)
        {
            shift[n] = std::max(-lowest[n], demand[n]);
            hold[n] = Hold::Unknown;
            spread_all();
        }
    }
    Real furthest = 0;
    for (std::size_t n = 0; n < vessels_.size(); ++n)
    {
        if (is_junction(n))
        {
            place(s, n, s.rise[n] + shift[groups.of(n)]);
            s.unknown[n] = hold[groups.of(n)] == Hold::Unknown ? char{1} : char{0};
            furthest = std::max(furthest, std::abs(shift[groups.of(n)]));
        }
    }
    return furthest;
}

bool Solver::raise_weights(Solution& s) const
{
    bool raised = false;
    const auto raise = [&](Real& weight)
    {
        raised = raised || weight < Real{1};
        weight = 1;
    };
    const auto rise_after = [&](std::size_t n) { return s.rise[n] / s.vessel_weight[n]; };

    for (std::size_t p = 0; p < pipes_.size(); ++p)
    {
        const Line& line = lines_[p];
        const Real flow = s.flow[p];
        const Mouth& source = flow > Real{0} ? line.from : line.to;
        if (flow != Real{0} && source.kind == Kind::Tank &&
            (s.starved[p] != 0 || source.depth + rise_after(source.vessel) < Real{0}))
        {
            raise(s.vessel_weight[source.vessel]);
        }
        const Real after = flow_after(s, p);
        if (flow == Real{0} || s.starved[p] != 0 ||
            // It ends the step running a way that it cannot.
            (after < Real{0} && (pipes_[p].is_one_way() || !line.to.is_under(s))) ||
            (after > Real{0} && !line.from.is_under(s)))
        {
            raise(s.pipe_weight[p]);
        }
    }
    for (std::size_t n = 0; n < vessels_.size(); ++n)
    {
        const Vessel& vessel = vessels_[n];
        if (vessel.kind == VesselKind::Tank &&
            (s.spill[n] > Real{0} || (vessel.level - vessel.height) + rise_after(n) > Real{0} ||
             vessel.level + rise_after(n) < Real{0}))
        {
            raise(s.vessel_weight[n]);
        }
    }
    return raised;
}

Outcome Solver::solve(const std::vector<Real>& heads, Solution& s)
{
    s.head.assign(vessels_.size(), 0.0);
    s.rise.assign(vessels_.size(), 0.0);
    s.inflow.assign(vessels_.size(), 0.0);
    s.spill.assign(vessels_.size(), 0.0);
    s.vessel_weight.assign(vessels_.size(), 1.0);
    s.flow.assign(pipes_.size(), 0.0);
    s.pipe_weight.assign(pipes_.size(), 1.0);
    s.starved.assign(pipes_.size(), 0);
    s.unknown.assign(vessels_.size(), 0);
    for (std::size_t n = 0; n < vessels_.size(); ++n)
    {
        const bool junction = vessels_[n].kind == VesselKind::Junction;
        place(s, n, junction ? heads[n] - vessels_[n].elevation : Real{0});
    }
    // Everything as at the end of the step. That never rings and never oversteps a limit, so it
    // is an answer if all else fails. It is also only first order, and damps what swings.
    if (trapped())
    {
        return Outcome::None;
    }
    if (!balance(s))
    {
        return Outcome::NotFound;
    }
    Solution better = s;
    choose_weights(better);
    share_weights(better);
    bool settled = false;
    for (int i = 0; i < kMostRounds && !settled; ++i)
    {
        if (!balance(better))
        {
            break;
        }
        const bool raised = raise_weights(better);
        settled = !share_weights(better) && !raised;
    }
    if (settled)
    {
        s = better;
    }
    // A search that had to push a part up by kilometers has lost the last digits of what runs in
    // it. From where it belongs it finds them again.
    if (place_loose_parts(s) > kFarOff)
    {
        Solution again = s;
        if (balance(again))
        {
            s = again;
            place_loose_parts(s);
        }
    }
    mark_jolts(s);
    return Outcome::Found;
}
} // namespace malloy::pipes::detail
