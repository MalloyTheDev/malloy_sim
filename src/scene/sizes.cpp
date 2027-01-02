#include <malloy/scene/sizes.hpp>

#include <cmath>

#include <malloy/math/quat.hpp>
#include <malloy/particles/particle3d_world.hpp>
#include <malloy/rigid/rigid3d_world.hpp>

namespace malloy::scene
{
namespace
{
using math::Vec3;

constexpr std::array<Vec3, 3> directions{Vec3{1.0, 0.0, 0.0}, Vec3{0.0, 1.0, 0.0},
                                         Vec3{0.0, 0.0, 1.0}};

Size ball(const Vec3& center, Real radius)
{
    const Real across = Real{2} * radius;
    return Size{center, directions, {across, across, across}, true};
}

std::vector<Change> changes(const Size& now, Id id, const std::array<Real, 3>& across,
                            const Vec3& center)
{
    std::vector<Change> group;
    if (now.round)
    {
        group.push_back(Set{id, "radius", {across[0] * Real{0.5}}});
    }
    else
    {
        group.push_back(Set{id,
                            "hx",
                            {across[0] * Real{0.5}, across[1] * Real{0.5}, across[2] * Real{0.5}}});
    }
    group.push_back(Set{id, "px", {center.x, center.y, center.z}});
    return group;
}
} // namespace

std::optional<Size> size_of(const Worlds& worlds, Id id)
{
    const std::optional<scenario::Entity> where = worlds.seat(id);
    if (!where || where->kind != scenario::EntityKind::Body)
    {
        return std::nullopt;
    }
    if (const auto* const world = worlds.particles())
    {
        const auto& particle = world->particles()[where->index];
        return ball(particle.position, particle.radius);
    }
    if (const auto* const world = worlds.rigid())
    {
        const rigid::RigidBody3D& body = world->bodies()[where->index];
        const Vec3& half = body.half_extents;
        if (worlds.body_kind(id) == scenario::ObjectKind::Shape3)
        {
            return std::nullopt;
        }
        if (half.x > Real{0} && half.y > Real{0} && half.z > Real{0})
        {
            Size size;
            size.center = body.position;
            for (std::size_t i = 0; i < 3; ++i)
            {
                size.sides[i] = math::rotate(body.orientation, directions[i]);
            }
            size.across = {Real{2} * half.x, Real{2} * half.y, Real{2} * half.z};
            return size;
        }
        if (body.radius > Real{0})
        {
            return ball(body.position, body.radius);
        }
    }
    return std::nullopt;
}

std::vector<Change> with_side(const Size& now, Id id, std::size_t side, Real outward, Real across)
{
    std::array<Real, 3> wanted = now.across;
    if (now.round)
    {
        wanted = {across, across, across};
    }
    else
    {
        wanted[side] = across;
    }
    const Real further = (across - now.across[side]) * Real{0.5};
    return changes(now, id, wanted, now.center + now.sides[side] * (outward * further));
}

Vec3 place_on(const Size& now, const Vec3& part)
{
    return now.center + now.sides[0] * (part.x * now.across[0] * Real{0.5}) +
           now.sides[1] * (part.y * now.across[1] * Real{0.5}) +
           now.sides[2] * (part.z * now.across[2] * Real{0.5});
}

std::array<Real, 3> facing(const Size& now, const Vec3& eye)
{
    std::array<Real, 3> out{};
    for (std::size_t i = 0; i < out.size(); ++i)
    {
        out[i] = math::dot(now.sides[i], eye - now.center) < Real{0} ? Real{-1} : Real{1};
    }
    return out;
}

Vec3 foot(const Size& now)
{
    Real below = now.round ? now.across[0] * Real{0.5} : Real{0}; // from the center down
    for (std::size_t i = 0; i < 3 && !now.round; ++i)
    {
        below += std::abs(now.sides[i].z) * now.across[i] * Real{0.5};
    }
    return now.center - Vec3{0.0, 0.0, below};
}

std::vector<Change> scaled(const Size& now, Id id, Real factor)
{
    std::array<Real, 3> wanted = now.across;
    for (Real& across : wanted)
    {
        across *= factor;
    }
    return changes(now, id, wanted,
                   now.center + (now.center - foot(now)) * (factor - Real{1}));
}
} // namespace malloy::scene
