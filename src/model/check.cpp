#include <malloy/model/check.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <map>
#include <optional>
#include <span>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include <malloy/math/math.hpp>

namespace malloy::model
{
namespace
{
// Pairs of crossing triangles that are looked for. With more the answer is the same: the mass
// is not known.
constexpr std::size_t max_crossings{100'000};
// Faces on a wrong side that are looked for, for the same reason.
constexpr std::size_t max_wrong{100'000};
// Triangles whose two sides are asked about in a model that crosses nowhere.
constexpr std::size_t samples{20'000};
} // namespace

std::vector<Id> pieces_of(const Mesh& mesh, std::size_t& count)
{
    std::vector<Id> piece(mesh.faces().size(), none);
    std::vector<Id> waiting;
    count = 0;
    for (Id f = 0; f < piece.size(); ++f)
    {
        if (!mesh.faces()[f].alive || piece[f] != none)
        {
            continue;
        }
        piece[f] = static_cast<Id>(count);
        waiting.push_back(f);
        while (!waiting.empty())
        {
            const Id g = waiting.back();
            waiting.pop_back();
            const Id first = mesh.faces()[g].half;
            Id h = first;
            do
            {
                const Id to = mesh.halves()[Mesh::twin(h)].face;
                if (to != none && piece[to] == none)
                {
                    piece[to] = static_cast<Id>(count);
                    waiting.push_back(to);
                }
                h = mesh.halves()[h].next;
            } while (h != first);
        }
        ++count;
    }
    return piece;
}

std::string Trouble::sentence() const
{
    std::ostringstream out;
    const auto count = [](std::size_t n, const char* one, const char* many) {
        return std::to_string(n) + ' ' + (n == 1 ? one : many);
    };
    if (!open_edges.empty())
    {
        out << "The model is open: " << count(open_edges.size(), "edge has", "edges have")
            << " a face on one side only. ";
    }
    if (!crossing.empty())
    {
        out << count(crossing.size(), "pair of faces goes", "pairs of faces go")
            << " through each other. ";
    }
    if (!through_itself.empty())
    {
        out << count(through_itself.size(), "face goes through itself. ",
                     "faces go through themselves. ");
    }
    if (!inside_out.empty())
    {
        out << count(inside_out.size(), "face is", "faces are") << " inside out. ";
    }
    if (!doubled.empty() && crossing.empty())
    {
        out << count(doubled.size(), "face lies", "faces lie") << " inside another piece. ";
    }
    if (!too_fine.empty())
    {
        out << count(too_fine.size(), "face belongs", "faces belong")
            << " to a piece with sides too small to be checked. ";
    }
    if (!hidden.empty())
    {
        out << count(hidden.size(), "wall is", "walls are") << " hidden inside. ";
    }
    std::string text = out.str();
    if (!text.empty())
    {
        text.pop_back(); // the last space
    }
    return text;
}

Trouble look_for_trouble(const Mesh& mesh)
{
    return look_for_trouble(mesh, std::numeric_limits<std::uint64_t>::max()).value_or(Trouble{});
}

std::optional<Trouble> look_for_trouble(const Mesh& mesh, std::uint64_t most_steps)
{
    Steps steps{most_steps};
    Trouble out;
    for (Id e = 0; e < mesh.marks().size(); ++e)
    {
        if (mesh.edge_alive(e) &&
            (mesh.halves()[2 * e].face == none || mesh.halves()[2 * e + 1].face == none))
        {
            out.open_edges.push_back(e);
        }
    }
    for (Id f = 0; f < mesh.faces().size(); ++f)
    {
        if (mesh.faces()[f].alive && mesh.faces()[f].corners > 3)
        {
            const Vec3 n = mesh.normal(f);
            const Vec3 m = mesh.middle(f);
            Real off = 0.0;
            Real size = 0.0;
            for (const Id p : mesh.corners(f))
            {
                off = std::max(off, std::abs(math::dot(mesh.at(p) - m, n)));
                size = std::max(size, math::distance(mesh.at(p), m));
            }
            if (off > 0.05 * size)
            {
                out.bent.push_back(f);
            }
        }
    }
    const Triangles t = triangulate(mesh);
    const Tree tree(t);
    const Tree::Meetings meetings = tree.meetings(max_crossings, steps);
    if (steps.too_many())
    {
        return std::nullopt;
    }
    for (const auto& [x, y] : meetings.crossing)
    {
        const Id a = t.face[x];
        const Id b = t.face[y];
        if (a != b)
        {
            out.crossing.emplace_back(std::min(a, b), std::max(a, b));
        }
        else if (out.through_itself.empty() || out.through_itself.back() != a)
        {
            out.through_itself.push_back(a); // the triangles of a face follow each other
        }
    }
    std::sort(out.crossing.begin(), out.crossing.end());
    out.crossing.erase(std::unique(out.crossing.begin(), out.crossing.end()),
                       out.crossing.end());
    if (!out.open_edges.empty())
    {
        return out; // without a closed surface there is no inside to ask about
    }
    // Just under every triangle there has to be solid, and just above it none.
    // The answer changes only where the surface meets itself, and one that crosses nothing can
    // still lie in the same plane as another. So a big model is only sampled, evenly over all
    // of it, with at least one triangle of every piece and every one that touches another.
    const std::vector<Id> piece = pieces_of(mesh, out.pieces);
    std::vector<std::uint8_t> asked(out.pieces, 0);
    // A piece is judged by its own size, since it can be tiny beside the whole model. Never
    // by less than what rounding does to its places.
    std::vector<Box> boxes(out.pieces);
    Real reach = 0.0;
    for (std::size_t i = 0; i < t.triangles.size(); ++i)
    {
        const std::size_t own = piece[t.face[i]];
        for (const std::size_t v : {t.triangles[i].v0, t.triangles[i].v1, t.triangles[i].v2})
        {
            const Vec3& p = t.points[v];
            Box& b = boxes[own];
            const bool is_first = asked[own] == 0;
            asked[own] = 1;
            b.low = is_first ? p
                             : Vec3{std::min(b.low.x, p.x), std::min(b.low.y, p.y),
                                    std::min(b.low.z, p.z)};
            b.high = is_first ? p
                              : Vec3{std::max(b.high.x, p.x), std::max(b.high.y, p.y),
                                     std::max(b.high.z, p.z)};
            reach = std::max({reach, std::abs(p.x), std::abs(p.y), std::abs(p.z)});
        }
    }
    asked.assign(out.pieces, 0);
    std::vector<Real> area(out.pieces, 0.0);
    std::vector<Real> too_small(out.pieces, 0.0); // the part of it that can't be asked about
    std::vector<std::uint8_t> seen(mesh.faces().size(), 0);
    const std::size_t stride = out.crossing.empty() ? 1 + t.triangles.size() / samples : 1;
    std::size_t wrong = 0;
    for (std::size_t i = 0; i < t.triangles.size() && wrong < max_wrong; ++i)
    {
        const bool touches = meetings.touching[i] != 0;
        const std::size_t own = piece[t.face[i]];
        const Vec3 a = t.points[t.triangles[i].v0];
        const Vec3 b = t.points[t.triangles[i].v1];
        const Vec3 c = t.points[t.triangles[i].v2];
        const Vec3 n = math::cross(b - a, c - a);
        const Real size = math::length(n);
        const Real wide = boxes[own].size();
        area[own] += size;
        if (!(size > 1e-14 * wide * wide))
        {
            too_small[own] += size;
            continue;
        }
        if (i % stride != 0 && asked[own] != 0 && !touches)
        {
            continue;
        }
        asked[own] = 1;
        const Real step = std::max(1e-7 * wide, Real{0x1p-49} * reach);
        const Vec3 down = n * (step / size);
        const Id f = t.face[i];
        if ((stride == 1 || touches) && seen[f] == 0)
        {
            // Close to its corners too, for a piece that reaches into another by a corner only.
            const Vec3 m = (a + b + c) / 3.0;
            for (const Vec3& corner : {a, b, c})
            {
                if (tree.winding(corner + (m - corner) * 1e-3 - down, steps).value_or(1) > 1)
                {
                    seen[f] = 1;
                    ++wrong;
                    out.doubled.push_back(f);
                    break;
                }
            }
        }
        // In the middle, or beside it when that lies just on the side of something else.
        std::optional<int> under;
        std::optional<int> over;
        for (const Vec3& share : {Vec3{1, 1, 1}, Vec3{0.9, 1.3, 0.8}, Vec3{1.2, 0.7, 1.1},
                                  Vec3{0.5, 0.9, 1.6}})
        {
            const Vec3 m = (a * share.x + b * share.y + c * share.z) / 3.0;
            under = tree.winding(m - down, steps);
            over = tree.winding(m + down, steps);
            if (under && over)
            {
                break;
            }
        }
        if (steps.too_many())
        {
            return std::nullopt;
        }
        // Nothing to go by counts as an overlap, so that no mass is called known by mistake.
        if ((under == 1 && over == 0) || seen[f] != 0)
        {
            continue;
        }
        seen[f] = 1;
        wrong += under == 1 && over == 1 ? 0 : 1;
        (under == 1 && over == 1 ? out.hidden
         : under && *under < 1   ? out.inside_out
                                 : out.doubled)
            .push_back(f);
    }
    for (Id f = 0; f < mesh.faces().size(); ++f)
    {
        if (mesh.faces()[f].alive && wrong < max_wrong &&
            too_small[piece[f]] >= 1e-4 * area[piece[f]])
        {
            out.too_fine.push_back(f);
        }
    }
    return out;
}

namespace
{
constexpr const char* not_all_walls =
    "Not every face has a piece of wall of its own, so the walls can't be weighed in several "
    "materials. Put Hollow last in the list, with nothing solid beside it.";
constexpr const char* overlapping_wall =
    "Pieces of the wall overlap, so it can't be weighed in several materials. A thinner wall can "
    "help.";

// Why there is no weight without a density for this material, empty when there is one.
std::string judge_density(std::span<const Real> densities, std::uint8_t material)
{
    if (material >= densities.size())
    {
        return "There is no density for material " + std::to_string(material) + ".";
    }
    return densities[material] > 0.0 && math::is_finite(densities[material])
             ? std::string{}
             : "The density of material " + std::to_string(material) +
                   " has to be above 0 and finite.";
}

// A material and a group of pieces.
using Part = std::pair<std::uint8_t, std::size_t>;

// Pieces far apart are weighed one by one, since the sum of a solid loses more places the
// further its points are apart: two cubes of 1 cm that are 10 km apart would come out 16 %
// too light. A piece with a volume below 0 is the inside of a hollow one, and is weighed with
// the smallest piece that it can be inside of. Gives back the group of every piece.
std::vector<std::size_t> groups_of(const Triangles& t, const std::vector<Id>& piece,
                                   std::size_t count)
{
    std::vector<Box> boxes(count);
    std::vector<Vec3> start(count);
    std::vector<Real> six(count, 0.0); // times the volume, from a point of its own
    std::vector<std::uint8_t> met(count, 0);
    for (std::size_t i = 0; i < t.triangles.size(); ++i)
    {
        const std::size_t own = piece[t.face[i]];
        const std::array<Vec3, 3> p{t.points[t.triangles[i].v0], t.points[t.triangles[i].v1],
                                    t.points[t.triangles[i].v2]};
        if (met[own] == 0)
        {
            met[own] = 1;
            start[own] = p[0];
            boxes[own] = {p[0], p[0]};
        }
        Box& b = boxes[own];
        for (const Vec3& q : p)
        {
            b.low = {std::min(b.low.x, q.x), std::min(b.low.y, q.y), std::min(b.low.z, q.z)};
            b.high = {std::max(b.high.x, q.x), std::max(b.high.y, q.y),
                      std::max(b.high.z, q.z)};
        }
        six[own] += math::dot(p[0] - start[own],
                              math::cross(p[1] - start[own], p[2] - start[own]));
    }
    const auto within = [](const Box& in, const Box& out) {
        return in.low.x >= out.low.x && in.low.y >= out.low.y && in.low.z >= out.low.z &&
               in.high.x <= out.high.x && in.high.y <= out.high.y && in.high.z <= out.high.z;
    };
    // Along x, so that only those near a piece are looked at.
    std::vector<std::size_t> solid;
    Real widest = 0.0;
    for (std::size_t i = 0; i < count; ++i)
    {
        if (six[i] > 0.0)
        {
            solid.push_back(i);
            widest = std::max(widest, boxes[i].high.x - boxes[i].low.x);
        }
    }
    const auto before = [&](std::size_t a, std::size_t b) {
        return boxes[a].low.x != boxes[b].low.x ? boxes[a].low.x < boxes[b].low.x : a < b;
    };
    std::sort(solid.begin(), solid.end(), before);
    std::vector<std::size_t> group(count);
    std::vector<Real> left = six; // of a group, when its insides are taken off
    for (std::size_t i = 0; i < count; ++i)
    {
        group[i] = i;
        const auto last = std::partition_point(
            solid.begin(), solid.end(),
            [&](std::size_t j) { return boxes[j].low.x <= boxes[i].low.x; });
        for (auto j = last; j != solid.begin() && !(six[i] > 0.0);)
        {
            --j;
            if (boxes[*j].low.x + widest < boxes[i].low.x)
            {
                break;
            }
            if (within(boxes[i], boxes[*j]) &&
                (group[i] == i || boxes[*j].size() < boxes[group[i]].size()))
            {
                group[i] = *j;
            }
        }
        if (group[i] != i)
        {
            left[group[i]] += six[i];
        }
    }
    for (std::size_t i = 0; i < count; ++i)
    {
        if (group[i] == i && !(left[i] > 0.0))
        {
            return std::vector<std::size_t>(count, 0); // all together then
        }
    }
    return group;
}

// The triangles of each group as a solid of its own, of density 1.
std::map<std::size_t, rigid::SolidMesh> solids_of(const Triangles& t,
                                                  const std::vector<Id>& piece,
                                                  const std::vector<std::size_t>& group)
{
    std::vector<std::pair<std::size_t, std::size_t>> order; // group and triangle
    order.reserve(t.triangles.size());
    for (std::size_t i = 0; i < t.triangles.size(); ++i)
    {
        order.emplace_back(group[piece[t.face[i]]], i);
    }
    std::sort(order.begin(), order.end());
    std::map<std::size_t, rigid::SolidMesh> out;
    // The place of a point in a solid, and in which one. Two pieces can share a point.
    std::vector<std::pair<std::size_t, std::size_t>> place(t.points.size(),
                                                           {group.size(), 0});
    for (const auto& [number, i] : order)
    {
        rigid::SolidMesh& solid = out[number];
        const auto at = [&, own = number](std::size_t p) {
            if (place[p].first != own)
            {
                place[p] = {own, solid.vertices.size()};
                solid.vertices.push_back(t.points[p]);
            }
            return place[p].second;
        };
        const std::size_t a = at(t.triangles[i].v0);
        const std::size_t b = at(t.triangles[i].v1);
        solid.triangles.push_back({a, b, at(t.triangles[i].v2)});
    }
    return out;
}

// The wall behind every face, from its outer side to its inner side, by material and group. Blocks next
// to each other share a side cut along the same diagonal, so they have no gap between them.
// They fill the wall exactly as long as none is turned over (turned_over() below).
std::map<Part, rigid::SolidMesh> wall_blocks(const Mesh& mesh, std::uint8_t main,
                                             const std::vector<Id>& piece,
                                             const std::vector<std::size_t>& group)
{
    std::map<Part, rigid::SolidMesh> blocks;
    for (Id f = 0; f < mesh.faces().size(); ++f)
    {
        const Face& face = mesh.faces()[f];
        if (!face.alive || face.partner == none || face.partner < f)
        {
            continue;
        }
        rigid::SolidMesh& b =
            blocks[{face.material == 0 ? main : face.material, group[piece[f]]}];
        const auto outer = mesh.corners(f);
        const auto inner = mesh.corners(face.partner);
        const std::size_t n = outer.size();
        const std::size_t o = b.vertices.size();
        std::vector<Vec3> at;
        for (const Id p : outer)
        {
            at.push_back(mesh.at(p));
            b.vertices.push_back(mesh.at(p));
        }
        for (std::size_t i = 0; i < n; ++i)
        {
            b.vertices.push_back(mesh.at(inner[(n - i) % n])); // under corner i
        }
        for (const auto& q : triangulate(at, mesh.normal(f)))
        {
            b.triangles.push_back({o + q[0], o + q[1], o + q[2]});
            b.triangles.push_back({o + n + q[0], o + n + q[2], o + n + q[1]});
        }
        for (std::size_t i = 0; i < n; ++i)
        {
            const std::size_t j = (i + 1) % n;
            // Side under the edge i to j, seen from outside the block. The diagonal runs
            // from the outer point with the lower number, as it does for the neighbor.
            if (outer[i] < outer[j])
            {
                b.triangles.push_back({o + i, o + n + i, o + n + j});
                b.triangles.push_back({o + i, o + n + j, o + j});
            }
            else
            {
                b.triangles.push_back({o + i, o + n + i, o + j});
                b.triangles.push_back({o + j, o + n + i, o + n + j});
            }
        }
    }
    return blocks;
}

// The volume of the blocks that is turned over, m^3. Where a wall is folded into itself, or its
// inside was moved on its own, a piece of a block comes out with a volume below 0 and
// another one covers the same place twice. The sum is then still right, but which material is
// there is not. Each block is taken apart along the same diagonals as in wall_blocks().
Real turned_over(const Mesh& mesh)
{
    Real sum = 0.0;
    for (Id f = 0; f < mesh.faces().size(); ++f)
    {
        const Face& face = mesh.faces()[f];
        if (!face.alive || face.partner == none || face.partner < f)
        {
            continue;
        }
        const auto outer = mesh.corners(f);
        const auto inner = mesh.corners(face.partner);
        const std::size_t n = outer.size();
        std::vector<Vec3> at;
        for (const Id p : outer)
        {
            at.push_back(mesh.at(p));
        }
        for (const auto& q : triangulate(at, mesh.normal(f)))
        {
            // By number, lowest first. An odd number of swaps turns the triangle round.
            std::array<std::size_t, 3> c{q[0], q[1], q[2]};
            Real way = 1.0;
            for (const auto& [i, j] : {std::pair{0U, 1U}, std::pair{1U, 2U}, std::pair{0U, 1U}})
            {
                if (outer[c[i]] > outer[c[j]])
                {
                    std::swap(c[i], c[j]);
                    way = -way;
                }
            }
            std::array<Vec3, 3> o;
            std::array<Vec3, 3> u; // under each of them
            for (std::size_t i = 0; i < 3; ++i)
            {
                o[i] = at[c[i]];
                u[i] = mesh.at(inner[(n - c[i]) % n]);
            }
            for (const auto& [a, b, d, e] : {std::array{o[0], o[1], o[2], u[2]},
                                             std::array{o[0], o[1], u[2], u[1]},
                                             std::array{o[0], u[1], u[2], u[0]}})
            {
                const Real six = -way * math::dot(b - a, math::cross(d - a, e - a));
                sum += six < 0.0 ? -six / 6.0 : 0.0;
            }
        }
    }
    return sum;
}
} // namespace

Weight weigh(const Mesh& mesh, const Trouble& trouble, std::span<const Real> densities,
             std::uint8_t main)
{
    Weight w;
    if (mesh.face_count() == 0)
    {
        w.reason = "There is nothing to weigh yet.";
        return w;
    }
    if (!trouble.mass_known())
    {
        w.reason = trouble.sentence();
        return w;
    }
    if (!(bounds(mesh).size() > smallest_weighed))
    {
        w.reason = "The model is too small to be weighed.";
        return w;
    }
    bool all_walls = true;
    bool mixed = false;
    std::optional<std::uint8_t> first;
    for (const Face& f : mesh.faces())
    {
        if (f.alive)
        {
            all_walls = all_walls && (f.partner != none || f.rim);
            mixed = mixed || (first && f.material != *first);
            first = first.value_or(f.material);
        }
    }
    const bool walls = mesh.hollow();
    if (walls && !all_walls && mixed)
    {
        w.reason = not_all_walls;
        return w;
    }
    // One solid in one material: that of the whole wall, or the main one. What is painted on a
    // solid is only its look.
    const Triangles t = triangulate(mesh);
    std::size_t count = 0;
    const std::vector<Id> piece = pieces_of(mesh, count);
    const std::vector<std::size_t> group = groups_of(t, piece, count);
    std::map<std::size_t, rigid::SolidMesh> solids = solids_of(t, piece, group);
    std::map<Part, rigid::SolidMesh> parts;
    if (walls && mixed)
    {
        parts = wall_blocks(mesh, main, piece, group);
    }
    else
    {
        const std::uint8_t only = walls && first.value_or(0) != 0 ? *first : main;
        for (auto& [number, solid] : solids)
        {
            parts[{only, number}] = std::move(solid);
        }
    }
    for (auto& [part, solid] : parts)
    {
        const std::uint8_t material = part.first;
        w.reason = judge_density(densities, material);
        if (!w.reason.empty())
        {
            return w;
        }
        solid.density = densities[material];
    }
    Weight sum;
    for (const auto& [name, solid] : parts)
    {
        const rigid::MassProperties3D part = rigid::mass_properties_3d(solid);
        if (!(part.mass > 0.0))
        {
            w.reason = walls && mixed
                         ? overlapping_wall
                         : "The model has no volume that can be weighed.";
            return w;
        }
        if (sum.by_material.empty() || sum.by_material.back().first != name.first)
        {
            sum.by_material.emplace_back(name.first, 0.0);
        }
        sum.by_material.back().second += part.mass;
        sum.volume += part.mass / solid.density;
        sum.total = rigid::combine(sum.total, part);
    }
    if (!(sum.total.mass > 0.0) || !math::is_finite(sum.total.mass) ||
        !math::is_finite(sum.total.inertia))
    {
        w.reason = "The mass is too large to be worked out.";
        return w;
    }
    if (walls && mixed)
    {
        // Together the blocks have to be the whole model.
        Real volume = 0.0;
        for (const auto& [number, solid] : solids)
        {
            volume += rigid::mass_properties_3d(solid).mass;
        }
        if (!(std::abs(volume - sum.volume) <= 1e-6 * volume))
        {
            w.reason = not_all_walls;
            return w;
        }
        // What is there twice is at most wrong by the difference between two materials.
        Real light = std::numeric_limits<Real>::infinity();
        Real heavy = 0.0;
        for (const auto& [name, solid] : parts)
        {
            light = std::min(light, solid.density);
            heavy = std::max(heavy, solid.density);
        }
        if (!(turned_over(mesh) * (heavy - light) <= 1e-3 * sum.total.mass))
        {
            w.reason = overlapping_wall;
            return w;
        }
    }
    sum.known = true;
    return sum;
}

Wall wall_of(const Mesh& mesh, Real asked)
{
    // Of the two sides of a block the outer one was there first, so it has the lower number.
    Mesh outside = mesh;
    bool found = false;
    for (Id f = 0; f < mesh.faces().size(); ++f)
    {
        const Face& face = mesh.faces()[f];
        found = found || face.partner != none;
        if (face.alive && (face.partner == none || face.partner < f))
        {
            outside.remove_face(f);
        }
    }
    if (!found)
    {
        return {};
    }
    const Tree tree{triangulate(outside)};
    Wall wall;
    wall.thinnest = std::numeric_limits<Real>::infinity();
    Real all = 0.0;
    Real good = 0.0;
    for (Id f = 0; f < mesh.faces().size(); ++f)
    {
        const Face& face = mesh.faces()[f];
        if (!face.alive || face.partner == none || face.partner > f)
        {
            continue;
        }
        bool even = true;
        const auto corners = mesh.corners(f);
        for (const Id p : corners)
        {
            const Real d = tree.distance(mesh.at(p));
            wall.thinnest = std::min(wall.thinnest, d);
            wall.thickest = std::max(wall.thickest, d);
            even = even && std::abs(d - asked) < 0.1 * asked;
        }
        const Real area = math::length(mesh.area_normal(f));
        all += area;
        good += even ? area : 0.0;
    }
    wall.even = all > 0.0 ? good / all : 0.0;
    return wall;
}
} // namespace malloy::model
