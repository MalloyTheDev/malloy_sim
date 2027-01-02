#include <malloy/model/detail/editing.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <string>
#include <vector>

#include <malloy/math/math.hpp>

// What a model can start from.
namespace malloy::model::detail
{
namespace
{
// Why a shape of this half size around a center can't be there, empty when it can.
std::string judge(const Mesh& mesh, const Vec3& center, const Vec3& half, std::size_t edges,
                  std::size_t faces)
{
    if (!in_reach(center + half) || !in_reach(center - half))
    {
        return out_of_reach;
    }
    return has_room(mesh, edges, faces) ? std::string{} : no_room;
}

std::string add_box(Mesh& mesh, const Step& step)
{
    const Vec3 size = three(step, 0);
    const Vec3 c = three(step, 3);
    if (!(size.x > 0.0 && size.y > 0.0 && size.z > 0.0))
    {
        return "A box needs three sizes above 0.";
    }
    const std::string problem = judge(mesh, c, size * 0.5, 12, 6);
    if (!problem.empty())
    {
        return problem;
    }
    std::array<Id, 8> p{};
    for (unsigned i = 0; i < 8; ++i)
    {
        p[i] = mesh.add_point(Vec3{c.x + ((i & 1U) != 0 ? 0.5 : -0.5) * size.x,
                                   c.y + ((i & 2U) != 0 ? 0.5 : -0.5) * size.y,
                                   c.z + ((i & 4U) != 0 ? 0.5 : -0.5) * size.z});
    }
    constexpr std::array<std::array<unsigned, 4>, 6> sides{
        {{0, 4, 6, 2}, {1, 3, 7, 5}, {0, 1, 5, 4}, {2, 6, 7, 3}, {0, 2, 3, 1}, {4, 5, 7, 6}}};
    for (const auto& q : sides)
    {
        mesh.add_face(std::array{p[q[0]], p[q[1]], p[q[2]], p[q[3]]});
    }
    return {};
}

std::string add_cylinder(Mesh& mesh, const Step& step)
{
    const Real radius = step.numbers[0];
    const Real height = step.numbers[1];
    const Vec3 c = three(step, 3);
    if (!(radius > 0.0 && height > 0.0))
    {
        return "A cylinder needs a radius and a height above 0.";
    }
    if (!is_whole(step.numbers[2], 3, max_sides))
    {
        return "A cylinder has from 3 to 1,024 sides.";
    }
    const int n = static_cast<int>(step.numbers[2]);
    const auto sides = static_cast<std::size_t>(n);
    const std::string problem =
        judge(mesh, c, Vec3{radius, radius, 0.5 * height}, 3 * sides, sides + 2);
    if (!problem.empty())
    {
        return problem;
    }
    std::vector<Id> low;
    std::vector<Id> high;
    for (int i = 0; i < n; ++i)
    {
        const Real a = 2.0 * pi * i / n;
        low.push_back(mesh.add_point(
            Vec3{c.x + radius * std::cos(a), c.y + radius * std::sin(a), c.z - 0.5 * height}));
    }
    for (const Id below : low)
    {
        const Vec3 p = mesh.at(below);
        high.push_back(mesh.add_point(Vec3{p.x, p.y, c.z + 0.5 * height}));
    }
    for (std::size_t i = 0; i < low.size(); ++i)
    {
        const std::size_t j = (i + 1) % low.size();
        mesh.add_face(std::array{low[i], low[j], high[j], high[i]});
    }
    mesh.add_face(high);
    std::reverse(low.begin(), low.end());
    mesh.add_face(low);
    return {};
}

std::string add_ball(Mesh& mesh, const Step& step)
{
    const Real radius = step.numbers[0];
    const Vec3 c = three(step, 3);
    if (!(radius > 0.0))
    {
        return "A ball needs a radius above 0.";
    }
    if (!is_whole(step.numbers[1], 2, max_rings) || !is_whole(step.numbers[2], 3, max_sides))
    {
        return "A ball has from 2 to 512 rings and from 3 to 1,024 sectors.";
    }
    const int rings = static_cast<int>(step.numbers[1]);
    const int sectors = static_cast<int>(step.numbers[2]);
    const auto faces = static_cast<std::size_t>(rings) * static_cast<std::size_t>(sectors);
    const std::string problem = judge(mesh, c, Vec3{radius, radius, radius}, 2 * faces, faces);
    if (!problem.empty())
    {
        return problem;
    }
    const Id south = mesh.add_point(Vec3{c.x, c.y, c.z - radius});
    std::vector<std::vector<Id>> ring;
    for (int r = 1; r < rings; ++r)
    {
        const Real b = pi * r / rings;
        ring.emplace_back();
        for (int i = 0; i < sectors; ++i)
        {
            const Real a = 2.0 * pi * i / sectors;
            ring.back().push_back(mesh.add_point(Vec3{c.x + radius * std::sin(b) * std::cos(a),
                                                      c.y + radius * std::sin(b) * std::sin(a),
                                                      c.z - radius * std::cos(b)}));
        }
    }
    const Id north = mesh.add_point(Vec3{c.x, c.y, c.z + radius});
    for (std::size_t i = 0; i < ring[0].size(); ++i)
    {
        const std::size_t j = (i + 1) % ring[0].size();
        mesh.add_face(std::array{south, ring[0][j], ring[0][i]});
        for (std::size_t r = 0; r + 1 < ring.size(); ++r)
        {
            mesh.add_face(std::array{ring[r][i], ring[r][j], ring[r + 1][j], ring[r + 1][i]});
        }
        mesh.add_face(std::array{ring.back()[i], ring.back()[j], north});
    }
    return {};
}
} // namespace

std::string add_shape(Mesh& mesh, const Step& step)
{
    return step.tool == Tool::Box      ? add_box(mesh, step)
         : step.tool == Tool::Cylinder ? add_cylinder(mesh, step)
                                       : add_ball(mesh, step);
}
} // namespace malloy::model::detail
