#pragma once

#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <string>
#include <vector>

#include <malloy/math/real.hpp>
#include <malloy/sim_core/sim_core.hpp>

// What every world promises about being changed between steps (ADR 0020), asked
// of each of them in its own domain's tests. The checks return what went
// wrong, or nothing, so a test can say which world it was.
namespace world_changes
{
using malloy::sim_core::StepStatus;

// Bit for bit, so 0.0 and -0.0 differ. Only for types that are all Reals, which
// every body and every tally is.
template <class T>
bool same_bits(const T& a, const T& b)
{
    static_assert(sizeof(T) % sizeof(malloy::math::Real) == 0);
    using Words = std::array<std::uint64_t, sizeof(T) / sizeof(std::uint64_t)>;
    return std::bit_cast<Words>(a) == std::bit_cast<Words>(b);
}

template <class T>
bool same_bits(const std::vector<T>& a, const std::vector<T>& b)
{
    bool same = a.size() == b.size();
    for (std::size_t i = 0; same && i < a.size(); ++i)
    {
        same = same_bits(a[i], b[i]);
    }
    return same;
}

template <class Contact>
bool same_contact(const Contact& p, const Contact& q)
{
    return p.a == q.a && p.b == q.b && p.ground == q.ground && p.key == q.key &&
           same_bits(p.local, q.local) && same_bits(p.normal_impulse, q.normal_impulse) &&
           same_bits(p.tangent_impulse, q.tangent_impulse);
}

template <class World>
const auto& objects(const World& world)
{
    if constexpr (requires { world.bodies(); })
    {
        return world.bodies();
    }
    else if constexpr (requires { world.cars(); })
    {
        return world.cars();
    }
    else
    {
        return world.particles();
    }
}

// What an impulse is divided by. A car has wheels to turn faster as well.
template <class Object>
malloy::math::Real moved_mass(const Object& object)
{
    if constexpr (requires { object.turning_mass; })
    {
        return object.mass + object.turning_mass;
    }
    else
    {
        return object.mass;
    }
}

// Everything that decides what a world does next, and what it has counted.
template <class World>
bool same_state(const World& a, const World& b)
{
    bool same = a.tick_count() == b.tick_count() && same_bits(objects(a), objects(b));
    if constexpr (requires { a.warm_contacts(); })
    {
        same = same && a.warm_contacts().size() == b.warm_contacts().size();
        for (std::size_t i = 0; same && i < a.warm_contacts().size(); ++i)
        {
            same = same_contact(a.warm_contacts()[i], b.warm_contacts()[i]);
        }
    }
    if constexpr (requires { a.random_state(); })
    {
        same = same && a.random_state() == b.random_state() &&
               same_bits(a.wall_impulse(), b.wall_impulse()) &&
               same_bits(a.wall_heat(), b.wall_heat());
    }
    if constexpr (requires { a.tallies(); })
    {
        same = same && same_bits(a.tallies(), b.tallies());
    }
    if constexpr (requires { a.network(); })
    {
        const auto& p = a.network().springs();
        const auto& q = b.network().springs();
        same = same && p.size() == q.size();
        for (std::size_t i = 0; same && i < p.size(); ++i)
        {
            same = p[i].a == q[i].a && p[i].b == q[i].b &&
                   same_bits(p[i].rest_length, q[i].rest_length) &&
                   same_bits(p[i].stiffness, q[i].stiffness) &&
                   same_bits(p[i].damping, q[i].damping);
        }
    }
    return same;
}

template <class World>
bool same_future(World a, World b, int steps = 50)
{
    for (int i = 0; i < steps; ++i)
    {
        if (!same_state(a, b) || !a.step().ok() || !b.step().ok())
        {
            return false;
        }
    }
    return same_state(a, b);
}

// `make` builds a valid world from a list of objects, `extra` fits into it and
// `refused` is not valid.
template <class Make, class Object>
std::string check_object_changes(const Make& make, const std::vector<Object>& start,
                                 const Object& extra, const Object& refused)
{
    using World = decltype(make(start));

    // Before the first step, a change gives the world that had it from the start.
    {
        World changed = make(start);
        std::vector<Object> expected = start;
        expected.push_back(extra);
        if (changed.add(extra) != StepStatus::Ok || !same_future(changed, make(expected)))
        {
            return "add";
        }
        if (changed.remove(start.size()) != StepStatus::Ok || !same_future(changed, make(start)))
        {
            return "remove what was added";
        }
    }
    for (std::size_t i = 0; i < start.size(); ++i)
    {
        World changed = make(start);
        std::vector<Object> expected = start;
        expected.erase(expected.begin() + static_cast<std::ptrdiff_t>(i));
        if (changed.remove(i) != StepStatus::Ok || !same_future(changed, make(expected)))
        {
            return "remove " + std::to_string(i);
        }
        changed = make(start);
        expected = start;
        expected[i] = extra;
        if (changed.replace(i, extra) != StepStatus::Ok || !same_future(changed, make(expected)))
        {
            return "replace " + std::to_string(i);
        }
    }

    // A refusal leaves a running world as it was, what it remembers included.
    World world = make(start);
    for (int i = 0; i < 20; ++i)
    {
        if (!world.step().ok())
        {
            return "the start does not run";
        }
    }
    const World before = world;
    const std::size_t count = start.size();
    bool refusals = world.add(refused) == StepStatus::InvalidState &&
                    world.remove(count) == StepStatus::InvalidState &&
                    world.replace(count, extra) == StepStatus::InvalidState;
    for (std::size_t i = 0; i < count; ++i)
    {
        refusals = refusals && world.replace(i, refused) == StepStatus::InvalidState;
    }
    if (!refusals)
    {
        return "a wrong status for a refusal";
    }
    if (!same_future(world, before))
    {
        return "a refusal changed the world";
    }

    // The clock goes on, and an object can be replaced by one of the world's own.
    if (world.add(objects(world).front()) != StepStatus::Ok ||
        !same_bits(objects(world).back(), objects(world).front()) ||
        world.replace(0, objects(world).back()) != StepStatus::Ok ||
        world.tick_count() != before.tick_count() || world.remove(count) != StepStatus::Ok ||
        !same_bits(objects(world), objects(before)))
    {
        return "a change from the world's own list";
    }

    // A push is J / m of velocity and nothing else, and for a car both are one number,
    // along its road. Of the rigid worlds the domain asks more: where it is applied
    // matters there.
    if constexpr (requires { world.apply_impulse(0, objects(world)[0].velocity); })
    {
        for (std::size_t i = 0; i < count; ++i)
        {
            Object pushed = objects(world)[i];
            const auto impulse = pushed.velocity * 2.0 + objects(world)[0].position;
            World other = world;
            pushed.velocity += impulse / moved_mass(pushed);
            if (!world.apply_impulse(i, impulse) || other.replace(i, pushed) != StepStatus::Ok ||
                !same_future(world, other))
            {
                return "an impulse";
            }
        }
        const World pushed = world;
        const auto sane = objects(world)[0].velocity;
        auto endless = sane;
        if constexpr (requires { endless.x; })
        {
            endless.x = std::numeric_limits<malloy::math::Real>::infinity();
        }
        else
        {
            endless = std::numeric_limits<malloy::math::Real>::infinity();
        }
        if (world.apply_impulse(count, sane) || world.apply_impulse(0, endless) ||
            !same_state(world, pushed))
        {
            return "a refused impulse";
        }
        world = before;
    }

    // Down to nothing and up again.
    while (!objects(world).empty())
    {
        if (world.remove(0) != StepStatus::Ok || !world.step().ok())
        {
            return "remove all";
        }
    }
    if (world.add(extra) != StepStatus::Ok || !world.step().ok() ||
        world.tick_count() != before.tick_count() + count + 1)
    {
        return "add to an empty world";
    }
    return {};
}

// `change` edits a copy of the settings, `refuse` makes one that is not valid.
// `get` and `set` are the world's own accessor and call.
template <class World, class Get, class Set, class Change, class Refuse>
std::string check_settings_change(World world, Get get, Set set, Change change, Refuse refuse)
{
    for (int i = 0; i < 20; ++i)
    {
        if (!world.step().ok())
        {
            return "the start does not run";
        }
    }
    const World before = world;
    auto settings = (world.*get)();
    refuse(settings);
    if ((world.*set)(settings) != StepStatus::InvalidSettings || !same_future(world, before))
    {
        return "a refused setting";
    }
    if ((world.*set)((world.*get)()) != StepStatus::Ok || !same_future(world, before))
    {
        return "the world's own settings";
    }
    settings = (world.*get)();
    change(settings);
    if ((world.*set)(settings) != StepStatus::Ok || !same_state(world, before))
    {
        return "a setting";
    }
    if (same_future(world, before))
    {
        return "a setting that does nothing";
    }
    // And back: nothing of the detour is left.
    if ((world.*set)((before.*get)()) != StepStatus::Ok || !same_future(world, before))
    {
        return "a setting put back";
    }
    return {};
}
} // namespace world_changes
