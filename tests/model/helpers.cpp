#include "helpers.hpp"

#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <iostream>
#include <limits>
#include <numbers>
#include <string>
#include <vector>

#include <malloy/math/math.hpp>

namespace model_tests
{
namespace math = malloy::math;

namespace
{
int failed = 0;
}

int failures()
{
    return failed;
}

void fail(const char* what, const std::string& why)
{
    ++failed;
    std::cerr << what << " failed: " << why << '\n';
}

Mesh box(Real x, Real y, Real z, const Vec3& center)
{
    Mesh mesh;
    act(mesh, {Tool::Box, {}, {}, {}, {x, y, z, center.x, center.y, center.z}});
    return mesh;
}

void act(Mesh& mesh, const Step& step)
{
    std::string problem = apply(mesh, step);
    problem = problem.empty() ? mesh.broken_rule() : problem;
    if (!problem.empty())
    {
        fail(tool_name(step.tool), problem);
    }
}

Mesh made_with(const Mesh& mesh, const Modifier& modifier)
{
    Made made = apply(mesh, modifier);
    const std::string problem = made.ok() ? made.mesh.broken_rule() : made.problem;
    if (!problem.empty())
    {
        fail("a modifier", problem);
    }
    return made.mesh;
}

std::vector<Id> facing(const Mesh& mesh, const Vec3& normal,
                       const std::function<bool(const Vec3&)>& where)
{
    std::vector<Id> out;
    for (const Id f : all_faces(mesh))
    {
        if (math::dot(mesh.normal(f), normal) > 0.999 && where(mesh.middle(f)))
        {
            out.push_back(f);
        }
    }
    return out;
}

Id edge_near(const Mesh& mesh, const Vec3& place)
{
    Id best = none;
    Real least = std::numeric_limits<Real>::infinity();
    for (Id e = 0; e < mesh.marks().size(); ++e)
    {
        if (mesh.edge_alive(e))
        {
            const Vec3 a = mesh.at(mesh.halves()[2 * e].point);
            const Vec3 b = mesh.at(mesh.halves()[2 * e + 1].point);
            const Real off = math::distance((a + b) * 0.5, place);
            if (off < least)
            {
                least = off;
                best = e;
            }
        }
    }
    return best;
}

std::vector<Id> all_points(const Mesh& mesh)
{
    std::vector<Id> out;
    for (Id p = 0; p < mesh.points().size(); ++p)
    {
        if (mesh.point_alive(p))
        {
            out.push_back(p);
        }
    }
    return out;
}

std::vector<Id> all_faces(const Mesh& mesh)
{
    std::vector<Id> out;
    for (Id f = 0; f < mesh.faces().size(); ++f)
    {
        if (mesh.face_alive(f))
        {
            out.push_back(f);
        }
    }
    return out;
}

Weight weight_of(const Mesh& mesh, std::uint8_t main)
{
    return weigh(mesh, look_for_trouble(mesh), densities, main);
}

Real volume_of(const Mesh& mesh)
{
    const Weight w = weight_of(mesh);
    if (!w.known)
    {
        fail("the weight", w.reason);
    }
    return w.volume;
}

Real volume_of(const Triangles& all)
{
    Real sum = 0.0;
    const Vec3 o = all.points.empty() ? Vec3{} : all.points.front();
    for (const auto& i : all.triangles)
    {
        sum += math::dot(all.points[i.v0] - o,
                         math::cross(all.points[i.v1] - o, all.points[i.v2] - o));
    }
    return sum / 6.0;
}

int euler(const Mesh& mesh)
{
    return static_cast<int>(mesh.point_count()) - static_cast<int>(mesh.edge_count()) +
           static_cast<int>(mesh.face_count());
}

Real solid_angle(const Triangles& all, const Vec3& point)
{
    Real sum = 0.0;
    for (const auto& i : all.triangles)
    {
        const Vec3 a = all.points[i.v0] - point;
        const Vec3 b = all.points[i.v1] - point;
        const Vec3 c = all.points[i.v2] - point;
        const Real la = math::length(a);
        const Real lb = math::length(b);
        const Real lc = math::length(c);
        sum += 2.0 * std::atan2(math::dot(a, math::cross(b, c)),
                                la * lb * lc + math::dot(a, b) * lc + math::dot(b, c) * la +
                                    math::dot(c, a) * lb);
    }
    return sum / (4.0 * std::numbers::pi_v<Real>);
}

bool same_bits(const Mesh& a, const Mesh& b)
{
    bool same = a == b;
    for (std::size_t p = 0; same && p < a.points().size(); ++p)
    {
        const Vec3 u = a.points()[p].at;
        const Vec3 v = b.points()[p].at;
        same = std::bit_cast<std::uint64_t>(u.x) == std::bit_cast<std::uint64_t>(v.x) &&
               std::bit_cast<std::uint64_t>(u.y) == std::bit_cast<std::uint64_t>(v.y) &&
               std::bit_cast<std::uint64_t>(u.z) == std::bit_cast<std::uint64_t>(v.z);
    }
    return same;
}
} // namespace model_tests
