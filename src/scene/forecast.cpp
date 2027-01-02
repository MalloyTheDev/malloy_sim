#include <malloy/scene/forecast.hpp>

#include <algorithm>
#include <cmath>

#include <malloy/cars/car_world.hpp>
#include <malloy/scenario/draft.hpp>
#include <malloy/scenario/run.hpp>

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
    if (const auto* world = worlds.pipes())
    {
        const std::optional<scenario::Object> there = worlds.object(id);
        const auto at = scenario::values_of(*there, "px");
        return Motion{{at[0], at[1], world->vessels()[where->index].elevation}, {}, Real{0}};
    }
    if (const auto* world = worlds.cars())
    {
        const cars::Car& car = world->cars()[where->index];
        const cars::RoadProfile& road = world->road();
        const cars::Slope slope = road.pieces()[road.index(car.position)].slope;
        return Motion{scenario::place_on_road(road, car.position),
                      math::Vec3{slope.cosine, 0.0, slope.sine} * car.velocity, car.mass};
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

Set put_at(const Worlds& worlds, Id id, const math::Vec3& place)
{
    if (worlds.pipes() != nullptr)
    {
        return Set{id, "px", {place.x, place.y}}; // in the picture, and not its height
    }
    if (const auto* world = worlds.cars())
    {
        return Set{id, "position", {world->road().position(place.x)}};
    }
    return Set{id, "px", {place.x, place.y, place.z}};
}

Throw throw_at(const Worlds& worlds, Id id, const Motion& now, const math::Vec3& velocity)
{
    if (const auto* world = worlds.cars())
    {
        const cars::RoadProfile& road = world->road();
        const std::size_t here = road.index(road.position(now.position.x));
        const Real speed = velocity.x / road.pieces()[here].slope.cosine;
        return Throw{Set{id, "velocity", {speed}}, std::abs(speed)};
    }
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
