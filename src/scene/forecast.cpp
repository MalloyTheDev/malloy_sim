#include <malloy/scene/forecast.hpp>

#include <algorithm>

namespace malloy::scene
{
namespace
{
template <class Bodies>
Motion read(const Bodies& bodies, std::size_t index)
{
    const auto& body = bodies[index];
    return Motion{body.position, body.velocity, body.mass};
}
} // namespace

std::optional<Motion> motion_of(const Worlds& worlds, Id id)
{
    const std::optional<scenario::Entity> where = worlds.seat(id);
    if (!where || where->kind != scenario::EntityKind::Body)
    {
        return std::nullopt;
    }
    if (const auto* world = worlds.nbody())
    {
        return read(world->bodies(), where->index);
    }
    if (const auto* world = worlds.particles())
    {
        return read(world->particles(), where->index);
    }
    if (const auto* world = worlds.rigid())
    {
        return read(world->bodies(), where->index);
    }
    if (const auto* world = worlds.springs())
    {
        return read(world->bodies(), where->index);
    }
    if (const auto* world = worlds.charges())
    {
        return read(world->particles(), where->index);
    }
    return std::nullopt;
}

math::Vec3 straight_on(const Motion& now, Real time)
{
    return now.position + now.velocity * time;
}

math::Vec3 velocity_to(const Motion& now, const math::Vec3& place, Real time)
{
    return (place - now.position) / time;
}

Throw throw_at(Id id, const Motion& now, const math::Vec3& velocity)
{
    return Throw{Push{id, (velocity - now.velocity) * now.mass, {}}, math::length(velocity)};
}

Forecast::Forecast(const Worlds& now, const std::optional<Change>& first, Id id,
                   std::uint64_t steps)
    : worlds_{now}, id_{id}, left_{steps}, every_{std::max<std::uint64_t>((steps + 598) / 599, 1)}
{
    if (first && !worlds_.apply(*first).empty())
    {
        left_ = 0;
        return;
    }
    note();
}

void Forecast::note()
{
    if (const std::optional<Motion> there = motion_of(worlds_, id_))
    {
        path_.push_back(there->position);
    }
}

bool Forecast::step()
{
    if (left_ == 0 || path_.empty() || !worlds_.step().ok())
    {
        left_ = 0;
        return false;
    }
    --left_;
    if (left_ % every_ == 0)
    {
        note();
    }
    return true;
}
} // namespace malloy::scene
