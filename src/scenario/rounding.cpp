#include <malloy/scenario/rounding.hpp>

#include <algorithm>
#include <bit>
#include <cmath>
#include <limits>
#include <type_traits>

#include <malloy/cars/cars.hpp>
#include <malloy/charges/charges.hpp>
#include <malloy/nbody/nbody.hpp>
#include <malloy/particles/particles.hpp>
#include <malloy/rigid/rigid.hpp>
#include <malloy/scenario/inspect.hpp>
#include <malloy/scenario/quantity.hpp>
#include <malloy/springs/springs.hpp>

namespace malloy::scenario
{
namespace
{
using math::Real;
using math::Vec3;

// Too much is a thousandth of the size of a thing, or of the distance to the nearest.
constexpr Real share = 1000.0;
// And a billionth of the way it has gone. Two things that pass through one point would be
// marked anywhere without it.
constexpr Real least_of_way = 1e-9;
// And, for what one that is alone has lost since a push, of all the way it has gone.
constexpr Real least_of_all = 1e-12;
// A thing that is alone is looked at once it has been moving for so many steps.
constexpr std::uint64_t steps_alone = 1000;
// The sums are compared at every tenth step.
constexpr std::uint64_t steps_between = 10;
// The neighbors of a thing are looked for again once its sum has grown by a tenth, after
// something was placed, and at every thousandth step, for when another comes near. So a scene that
// rests or runs for long hardly pays for it.
constexpr Real growth = 1.1;
constexpr std::uint64_t steps_between_all = 1000;
// How many others a thing is compared with at most, to either side (Neighbors).
constexpr std::size_t max_compared = 500;

// --- What the eleven worlds have in common, by the names of their members ---

template <class World>
const auto& moving(const World& world)
{
    if constexpr (requires { world.particles(); })
    {
        return world.particles();
    }
    else if constexpr (requires { world.cars(); })
    {
        return world.cars();
    }
    else
    {
        return world.bodies();
    }
}

Vec3 spread(const Vec3& v) { return v; }
Vec3 spread(const math::Vec2& v) { return {v.x, v.y, 0.0}; }
Vec3 spread(Real along) { return {along, 0.0, 0.0}; }

template <class Body>
Vec3 place(const Body& body)
{
    if constexpr (std::is_same_v<Body, rigid::RigidBody2D>)
    {
        return spread(rigid::center_of_mass(body)); // what a step moves
    }
    else
    {
        return spread(body.position);
    }
}

template <class Body>
bool can_move(const Body& body)
{
    if constexpr (requires { body.is_static(); })
    {
        return !body.is_static();
    }
    else
    {
        return true;
    }
}

// The smallest half width of a box, the radius of a ball, and 0 for a point.
template <class Body>
Real size_of(const Body& body)
{
    if constexpr (requires { body.half_extents; })
    {
        const auto& half = body.half_extents;
        if constexpr (requires { half.z; })
        {
            if (half.x > 0 && half.y > 0 && half.z > 0)
            {
                return std::min({half.x, half.y, half.z});
            }
        }
        else if (half.x > 0 && half.y > 0)
        {
            return std::min(half.x, half.y);
        }
    }
    if constexpr (requires { body.radius; })
    {
        return body.radius;
    }
    else
    {
        return 0.0;
    }
}

// Gravity and charges move in two halves a step, and each of them is rounded.
template <class World>
constexpr Real moves_in_a_step()
{
    return std::is_same_v<World, nbody::NBodyWorld> ||
                   std::is_same_v<World, nbody::NBody3DWorld> ||
                   std::is_same_v<World, charges::ChargeWorld> ||
                   std::is_same_v<World, charges::Charge3DWorld>
               ? 2.0
               : 1.0;
}

// How far it is from a finite number to the next one away from 0.
Real spacing(Real x)
{
    const Real size = std::abs(x);
    return std::bit_cast<Real>(std::bit_cast<std::uint64_t>(size) + 1) - size;
}

Real spacing(const Vec3& at)
{
    return std::max({spacing(at.x), spacing(at.y), spacing(at.z)});
}

// --- Who is near whom ---

// Says whether another thing is within a distance, without comparing everything with
// everything. The things are in the order of their places along a slanted line, where two
// of them are never further apart than they are in space. A lattice that is not turned has
// no rows across this line, so few of its things share a place on it.
class Neighbors
{
public:
    template <class Bodies>
    explicit Neighbors(const Bodies& bodies)
    {
        line_.reserve(bodies.size());
        for (std::size_t i = 0; i < bodies.size(); ++i)
        {
            const Vec3 at = place(bodies[i]);
            line_.push_back({along(at), at, i});
        }
        std::sort(line_.begin(), line_.end(), [](const Stop& a, const Stop& b) {
            return a.along < b.along || (a.along == b.along && a.index < b.index);
        });
        seat_.resize(line_.size());
        for (std::size_t i = 0; i < line_.size(); ++i)
        {
            seat_[line_[i].index] = i;
        }
    }

    // Whether one is nearer than `reach` to the thing. One on exactly the same spot is not
    // counted when a thing is placed, and is when it has moved.
    bool within(std::size_t index, Real reach, bool same_spot_counts) const
    {
        const std::size_t here = seat_[index];
        const Stop& me = line_[here];
        const Real size = std::abs(me.at.x) + std::abs(me.at.y) + std::abs(me.at.z);
        const Real window = reach / 2 + 8 * std::numeric_limits<Real>::epsilon() * (size + reach);
        const auto near = [&](const Stop& other) {
            const Real d = distance(me.at, other.at);
            return d < reach && (d > 0 || same_spot_counts);
        };
        // Compared from the nearest on the line outward. In a crowd of tens of thousands that
        // is far out, some have more than max_compared closer on the line, and get no mark.
        // Others do, so the run says it all the same.
        for (std::size_t n = 1; n <= max_compared && n <= here; ++n)
        {
            const Stop& other = line_[here - n];
            if (me.along - other.along > window)
            {
                break;
            }
            if (near(other))
            {
                return true;
            }
        }
        for (std::size_t n = 1; n <= max_compared && here + n < line_.size(); ++n)
        {
            const Stop& other = line_[here + n];
            if (other.along - me.along > window)
            {
                break;
            }
            if (near(other))
            {
                return true;
            }
        }
        return false;
    }

private:
    struct Stop
    {
        Real along;
        Vec3 at;
        std::size_t index;
    };

    // A direction of half length, so that the largest numbers stay finite.
    static Real along(const Vec3& at)
    {
        return 0.15915494309 * at.x + 0.28860783245 * at.y + 0.37 * at.z;
    }

    std::vector<Stop> line_;
    std::vector<std::size_t> seat_; // where each thing is in line_
};

// What a place is measured from.
const char* middle_of(const Vec3&) { return "0, 0, 0"; }
const char* middle_of(const math::Vec2&) { return "0, 0"; }
const char* middle_of(Real) { return "the start of its road"; }

const char* noun(const nbody::NBodyWorld&) { return body_noun(ScenarioType::NBody); }
const char* noun(const nbody::NBody3DWorld&) { return body_noun(ScenarioType::NBody3D); }
const char* noun(const particles::ParticleWorld&) { return body_noun(ScenarioType::Particles); }
const char* noun(const particles::ParticleWorld3D&)
{
    return body_noun(ScenarioType::Particles3D);
}
const char* noun(const rigid::RigidWorld&) { return body_noun(ScenarioType::Rigid); }
const char* noun(const rigid::Rigid3DWorld&) { return body_noun(ScenarioType::Rigid3D); }
const char* noun(const springs::SpringWorld&) { return body_noun(ScenarioType::Springs); }
const char* noun(const springs::SpringWorld3D&) { return body_noun(ScenarioType::Springs3D); }
const char* noun(const charges::ChargeWorld&) { return body_noun(ScenarioType::Charges); }
const char* noun(const charges::Charge3DWorld&) { return body_noun(ScenarioType::Charges3D); }
const char* noun(const cars::CarWorld&) { return body_noun(ScenarioType::Cars); }
} // namespace

template <class World>
Rounding::Rounding(const World& world)
{
    const auto& bodies = moving(world);
    sums_.resize(bodies.size());
    const Neighbors neighbors(bodies);
    for (std::size_t i = 0; i < bodies.size(); ++i)
    {
        sums_[i].since = world.tick_count();
        if (!can_move(bodies[i]))
        {
            continue;
        }
        const Real apart = spacing(place(bodies[i]));
        const Real size = size_of(bodies[i]);
        if ((size > 0 && share * apart > size) || neighbors.within(i, share * apart, false))
        {
            sums_[i].mark = Mark{world.tick_count(), apart};
        }
    }
}

template <class World>
void Rounding::placed(const World& world, std::size_t index)
{
    const auto& bodies = moving(world);
    sums_.resize(bodies.size());
    Sum sum;
    sum.since = world.tick_count();
    if (can_move(bodies[index]))
    {
        const Vec3 here = place(bodies[index]);
        const Real apart = spacing(here);
        const Real size = size_of(bodies[index]);
        bool coarse = size > 0 && share * apart > size;
        for (std::size_t i = 0; i < bodies.size() && !coarse; ++i)
        {
            const Real d = distance(here, place(bodies[i]));
            coarse = d > 0 && d < share * apart;
        }
        if (coarse)
        {
            sum.mark = Mark{world.tick_count(), apart};
        }
    }
    sums_[index] = sum;
    for (Sum& each : sums_)
    {
        each.asked = 0.0; // it may have come near to any of them
    }
}

void Rounding::pushed(std::size_t index, std::uint64_t tick)
{
    Sum& sum = sums_[index];
    sum.before = sum.lost;
    sum.way = 0.0;
    sum.since = tick;
}

void Rounding::removed(std::size_t index)
{
    sums_.erase(sums_.begin() + static_cast<std::ptrdiff_t>(index));
}

Real Rounding::lost(std::size_t index) const { return math::length(sums_[index].lost); }

std::vector<std::size_t> Rounding::marked() const
{
    std::vector<std::size_t> out;
    for (std::size_t i = 0; i < sums_.size(); ++i)
    {
        if (sums_[i].mark)
        {
            out.push_back(i);
        }
    }
    return out;
}

template <class World>
void Rounding::add_step(const World& world)
{
    constexpr Real moves = moves_in_a_step<World>();
    const auto& bodies = moving(world);
    const Real dt = world.simulation_settings().dt;
    const Real time = dt / moves;
    for (std::size_t i = 0; i < bodies.size(); ++i)
    {
        if (!can_move(bodies[i]))
        {
            continue;
        }
        const Vec3 at = place(bodies[i]);
        const Vec3 speed = spread(bodies[i].velocity);
        // Half the space between two positions, or the whole move where that is less.
        // One that stands still is not asked for the space: next to 0 that is the smallest
        // number there is, and processors take ten times as long over those.
        const auto taken = [&](Real x, Real v) {
            return v == 0 ? Real{0} : moves * std::min(spacing(x) / 2, std::abs(v) * time);
        };
        Sum& sum = sums_[i];
        sum.lost += Vec3{taken(at.x, speed.x), taken(at.y, speed.y), taken(at.z, speed.z)};
        const Real moved = math::length(speed) * dt;
        sum.way += moved;
        sum.all += moved;
    }

    const std::uint64_t tick = world.tick_count();
    if (tick % steps_between != 0)
    {
        return;
    }
    std::optional<Neighbors> neighbors; // made when the first one asks
    for (std::size_t i = 0; i < bodies.size(); ++i)
    {
        const Real gone = math::length(sums_[i].lost);
        if (sums_[i].mark || !(gone > least_of_way * sums_[i].way))
        {
            continue;
        }
        const Real size = size_of(bodies[i]);
        bool too_much = size > 0 && share * gone > size;
        if (!too_much && bodies.size() == 1)
        {
            // Against the way since the last push, and so what was lost since then: one that
            // has come far and is stopped is not wrong for standing still. Pushes that stop it
            // can leave a speed of 1e-17, and that is no move that anybody misses.
            const Sum& sum = sums_[i];
            const Real since_then = math::length(sum.lost - sum.before);
            too_much = size == 0 && tick - sum.since >= steps_alone &&
                       share * since_then > sum.way && since_then > least_of_all * sum.all;
        }
        else if (!too_much &&
                 (gone >= growth * sums_[i].asked || tick % steps_between_all == 0))
        {
            if (!neighbors)
            {
                neighbors.emplace(bodies);
            }
            too_much = neighbors->within(i, share * gone, true);
            sums_[i].asked = gone;
        }
        if (too_much)
        {
            sums_[i].mark = Mark{tick, 0.0};
        }
    }
}

std::string rounding_text(const Rounding::Mark& mark, Real lost, const std::string& middle,
                          const std::string& unit)
{
    const std::string after = unit.empty() ? unit : ' ' + unit;
    const std::string advice = " Build it nearer.";
    if (mark.spacing > 0)
    {
        return "is so far from " + middle + " that it can only be at places " +
               format_number(mark.spacing, 2) + after + " apart." + advice;
    }
    return "has lost up to " + format_number(lost, 2) + after + " to rounding. It is so far from " +
           middle + " that small moves do not come out right." + advice;
}

template <class World>
std::string rounding_warning(const Rounding& rounding, const World& world)
{
    const std::vector<std::size_t> marked = rounding.marked();
    if (marked.empty())
    {
        return {};
    }
    const std::size_t first = *std::min_element(
        marked.begin(), marked.end(), [&](std::size_t a, std::size_t b) {
            return rounding.mark(a)->tick < rounding.mark(b)->tick;
        });
    std::string out = std::string{"warning: "} + noun(world) + ' ' + std::to_string(first) + ' ' +
                      rounding_text(*rounding.mark(first), rounding.lost(first),
                                    middle_of(moving(world)[first].position), {}) +
                      " First seen in step " + std::to_string(rounding.mark(first)->tick) + '.';
    if (marked.size() > 1)
    {
        out += " The same goes for " + std::to_string(marked.size() - 1) + " more.";
    }
    return out;
}

// The eleven worlds.
#define MALLOY_ROUNDING_FOR(World)                                                                 \
    template Rounding::Rounding(const World&);                                                     \
    template void Rounding::add_step(const World&);                                                \
    template void Rounding::placed(const World&, std::size_t);                                     \
    template std::string rounding_warning(const Rounding&, const World&)
MALLOY_ROUNDING_FOR(nbody::NBodyWorld);
MALLOY_ROUNDING_FOR(nbody::NBody3DWorld);
MALLOY_ROUNDING_FOR(particles::ParticleWorld);
MALLOY_ROUNDING_FOR(particles::ParticleWorld3D);
MALLOY_ROUNDING_FOR(rigid::RigidWorld);
MALLOY_ROUNDING_FOR(rigid::Rigid3DWorld);
MALLOY_ROUNDING_FOR(springs::SpringWorld);
MALLOY_ROUNDING_FOR(springs::SpringWorld3D);
MALLOY_ROUNDING_FOR(charges::ChargeWorld);
MALLOY_ROUNDING_FOR(charges::Charge3DWorld);
MALLOY_ROUNDING_FOR(cars::CarWorld);
#undef MALLOY_ROUNDING_FOR
} // namespace malloy::scenario
