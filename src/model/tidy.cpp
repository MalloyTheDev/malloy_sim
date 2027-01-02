#include <malloy/model/tidy.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <map>
#include <numeric>
#include <string>
#include <utility>
#include <vector>

#include <malloy/math/math.hpp>
#include <malloy/model/detail/editing.hpp>

namespace malloy::model
{
Loose to_loose(const Mesh& mesh)
{
    Loose out;
    std::vector<std::uint32_t> place(mesh.points().size(), 0);
    for (Id p = 0; p < place.size(); ++p)
    {
        if (mesh.points()[p].alive)
        {
            place[p] = static_cast<std::uint32_t>(out.points.size());
            out.points.push_back(mesh.at(p));
        }
    }
    for (Id f = 0; f < mesh.faces().size(); ++f)
    {
        if (mesh.faces()[f].alive)
        {
            out.faces.emplace_back();
            for (const Id p : mesh.corners(f))
            {
                out.faces.back().push_back(place[p]);
            }
            out.material.push_back(mesh.faces()[f].material);
        }
    }
    return out;
}

namespace
{
// Why these faces can't be worked on at all, empty when they can.
std::string judge(const Loose& loose, Real reach)
{
    if (!(reach >= 0.0 && reach <= max_number))
    {
        return "How near points are joined has to be from 0 to a billion meters.";
    }
    if (!loose.material.empty() && loose.material.size() != loose.faces.size())
    {
        return "There has to be one material for every face, or none at all.";
    }
    std::size_t corners = 0;
    for (const std::vector<std::uint32_t>& face : loose.faces)
    {
        if (face.size() > max_corners)
        {
            return "A face has more than 4,096 corners.";
        }
        corners += face.size();
    }
    return loose.faces.size() <= max_faces && corners <= max_edges &&
                   loose.points.size() <= max_edges
             ? std::string{}
             : "That is more than 4 million faces, or 12 million points or corners.";
}

// For every point the one that stands for it: the first that was kept within reach, or
// itself. Kept points are in a grid of cells at least as wide as the reach, so only the cells
// next to a point can hold one, and only a few of them each.
std::vector<std::uint32_t> join_near(const std::vector<Vec3>& points,
                                     const std::vector<std::uint8_t>& real, Real reach)
{
    std::vector<std::uint32_t> same(points.size());
    std::iota(same.begin(), same.end(), 0U);
    if (!(reach > 0.0))
    {
        return same;
    }
    const Real width = std::max(reach * 2.0, 1e-30);
    // Whole numbers, kept as Real because they can be larger than any integer type. Where
    // they are too large to count up by 1, only equal places are within reach.
    using Cell = std::array<Real, 3>;
    const auto cell_of = [&](const Vec3& v) {
        return Cell{std::floor(v.x / width), std::floor(v.y / width), std::floor(v.z / width)};
    };
    std::vector<Cell> cells;
    for (std::size_t p = 0; p < points.size(); ++p)
    {
        if (real[p] != 0)
        {
            cells.push_back(cell_of(points[p]));
        }
    }
    std::sort(cells.begin(), cells.end());
    cells.erase(std::unique(cells.begin(), cells.end()), cells.end());
    std::vector<std::vector<std::uint32_t>> kept(cells.size());
    const auto place = [&](const Cell& cell) { // of the first that is not before this one
        const auto it = std::partition_point(cells.begin(), cells.end(),
                                             [&](const Cell& other) { return other < cell; });
        return static_cast<std::size_t>(it - cells.begin());
    };
    for (std::uint32_t p = 0; p < points.size(); ++p)
    {
        if (real[p] == 0)
        {
            continue;
        }
        const Cell own = cell_of(points[p]);
        for (const Real dx : {-1.0, 0.0, 1.0})
        {
            for (const Real dy : {-1.0, 0.0, 1.0})
            {
                const Cell from{own[0] + dx, own[1] + dy, own[2] - 1.0};
                for (std::size_t c = place(from);
                     c < cells.size() && cells[c][0] == from[0] && cells[c][1] == from[1] &&
                     cells[c][2] <= own[2] + 1.0;
                     ++c)
                {
                    for (const std::uint32_t q : kept[c])
                    {
                        if (q < same[p] &&
                            math::distance_squared(points[q], points[p]) <= reach * reach)
                        {
                            same[p] = q;
                        }
                    }
                }
            }
        }
        if (same[p] == p)
        {
            kept[place(own)].push_back(p);
        }
    }
    return same;
}
struct Kept
{
    std::vector<std::uint32_t> loop; // the points that stand for its corners
    std::uint8_t material{0};
};

// The faces that have a loop of three or more different places.
std::vector<Kept> keep_faces(const Loose& loose, const std::vector<std::uint8_t>& real,
                             const std::vector<std::uint32_t>& same)
{
    std::vector<Kept> faces;
    for (std::size_t f = 0; f < loose.faces.size(); ++f)
    {
        std::vector<std::uint32_t> loop;
        bool fine = true;
        for (const std::uint32_t p : loose.faces[f])
        {
            if (p >= loose.points.size() || real[p] == 0)
            {
                fine = false;
                break;
            }
            if (loop.empty() || loop.back() != same[p])
            {
                loop.push_back(same[p]);
            }
        }
        while (loop.size() > 1 && loop.front() == loop.back())
        {
            loop.pop_back();
        }
        std::vector<std::uint32_t> s = loop;
        std::sort(s.begin(), s.end());
        if (!fine || loop.size() < 3 || std::adjacent_find(s.begin(), s.end()) != s.end())
        {
            continue;
        }
        faces.push_back(
            {std::move(loop), loose.material.empty() ? std::uint8_t{0} : loose.material[f]});
    }
    return faces;
}

// The same corners twice, whichever way they run, is one face too many. The first one stays.
void drop_doubles(std::vector<Kept>& faces)
{
    std::vector<std::vector<std::uint32_t>> signatures;
    for (const Kept& f : faces)
    {
        signatures.push_back(f.loop);
        std::sort(signatures.back().begin(), signatures.back().end());
    }
    std::vector<std::uint32_t> by(faces.size());
    std::iota(by.begin(), by.end(), 0U);
    std::sort(by.begin(), by.end(), [&](std::uint32_t a, std::uint32_t b) {
        return signatures[a] != signatures[b] ? signatures[a] < signatures[b] : a < b;
    });
    std::vector<std::uint8_t> gone(faces.size(), 0);
    for (std::size_t i = 1; i < by.size(); ++i)
    {
        if (signatures[by[i]] == signatures[by[i - 1]])
        {
            gone[by[i]] = 1;
        }
    }
    std::size_t to = 0;
    for (std::size_t i = 0; i < faces.size(); ++i)
    {
        if (gone[i] == 0)
        {
            if (to != i)
            {
                faces[to] = std::move(faces[i]);
            }
            ++to;
        }
    }
    faces.resize(to);
}

// By face: the neighbors, and whether each runs the wrong way. Only across edges with two
// faces.
using Neighbors = std::vector<std::vector<std::pair<std::uint32_t, bool>>>;

Neighbors find_neighbors(const std::vector<Kept>& faces, std::size_t& crowded_edges)
{
    struct Side
    {
        std::uint32_t a{0}; // the lower of its two points
        std::uint32_t b{0};
        std::uint32_t face{0};
        bool forward{false}; // from a to b
    };
    std::vector<Side> sides;
    for (std::uint32_t f = 0; f < faces.size(); ++f)
    {
        const auto& l = faces[f].loop;
        for (std::size_t i = 0; i < l.size(); ++i)
        {
            const std::uint32_t a = l[i];
            const std::uint32_t b = l[(i + 1) % l.size()];
            sides.push_back({std::min(a, b), std::max(a, b), f, a < b});
        }
    }
    std::sort(sides.begin(), sides.end(), [](const Side& x, const Side& y) {
        return x.a != y.a ? x.a < y.a : x.b != y.b ? x.b < y.b : x.face < y.face;
    });
    Neighbors next(faces.size());
    for (std::size_t i = 0; i < sides.size();)
    {
        std::size_t j = i;
        while (j < sides.size() && sides[j].a == sides[i].a && sides[j].b == sides[i].b)
        {
            ++j;
        }
        if (j - i == 2)
        {
            const bool wrong = sides[i].forward == sides[i + 1].forward;
            next[sides[i].face].emplace_back(sides[i + 1].face, wrong);
            next[sides[i + 1].face].emplace_back(sides[i].face, wrong);
        }
        crowded_edges += j - i > 2 ? std::size_t{1} : std::size_t{0};
        i = j;
    }
    return next;
}

// Turns the faces of each piece so that they agree, and so that the piece has a volume above 0.
void turn_faces(std::vector<Kept>& faces, const Neighbors& next,
                const std::vector<Vec3>& points, Tidied& out)
{
    std::vector<std::uint8_t> state(faces.size(), 0); // 1 as it is, 2 turned
    for (std::uint32_t f = 0; f < faces.size(); ++f)
    {
        if (state[f] != 0)
        {
            continue;
        }
        std::vector<std::uint32_t> piece{f};
        state[f] = 1;
        for (std::size_t i = 0; i < piece.size(); ++i)
        {
            for (const auto& [n, wrong] : next[piece[i]])
            {
                if (state[n] == 0)
                {
                    state[n] = wrong ? static_cast<std::uint8_t>(3 - state[piece[i]])
                                     : state[piece[i]];
                    piece.push_back(n);
                }
            }
        }
        // The smaller group is the one that was wrong, then the whole piece by its volume.
        std::size_t turned = 0;
        Real volume = 0.0;
        const Vec3 o = points[faces[f].loop[0]];
        for (const std::uint32_t g : piece)
        {
            turned += state[g] == 2 ? std::size_t{1} : std::size_t{0};
            const auto& l = faces[g].loop;
            Real v = 0.0;
            for (std::size_t i = 1; i + 1 < l.size(); ++i)
            {
                v += math::dot(points[l[0]] - o,
                               math::cross(points[l[i]] - o, points[l[i + 1]] - o));
            }
            volume += state[g] == 2 ? -v : v;
        }
        if (volume < 0.0)
        {
            turned = piece.size() - turned;
        }
        for (const std::uint32_t g : piece)
        {
            if ((state[g] == 2) != (volume < 0.0))
            {
                std::reverse(faces[g].loop.begin(), faces[g].loop.end());
            }
        }
        if (turned == piece.size())
        {
            ++out.turned_pieces;
        }
        else
        {
            out.turned_faces += turned;
        }
    }
}

// Without the points that only a refused face wanted.
Mesh without_strays(const Mesh& mesh)
{
    const Loose again = to_loose(mesh);
    Mesh clean;
    std::vector<std::uint8_t> used(again.points.size(), 0);
    for (const auto& l : again.faces)
    {
        for (const std::uint32_t p : l)
        {
            used[p] = 1;
        }
    }
    std::vector<Id> to(again.points.size(), none);
    for (std::size_t p = 0; p < to.size(); ++p)
    {
        to[p] = used[p] != 0 ? clean.add_point(again.points[p]) : none;
    }
    for (std::size_t f = 0; f < again.faces.size(); ++f)
    {
        std::vector<Id> loop;
        for (const std::uint32_t p : again.faces[f])
        {
            loop.push_back(to[p]);
        }
        clean.add_face(loop, again.material[f]);
    }
    return clean;
}
} // namespace

Tidied tidy(const Loose& loose, Real reach, bool turn)
{
    Tidied out;
    out.problem = judge(loose, reach);
    if (!out.ok())
    {
        return out;
    }
    std::vector<std::uint8_t> real(loose.points.size(), 0);
    for (std::size_t p = 0; p < real.size(); ++p)
    {
        real[p] = detail::in_reach(loose.points[p]) ? std::uint8_t{1} : std::uint8_t{0};
    }
    const std::vector<std::uint32_t> same = join_near(loose.points, real, reach);
    for (std::uint32_t p = 0; p < same.size(); ++p)
    {
        out.joined_points += same[p] != p ? std::size_t{1} : std::size_t{0};
    }
    std::vector<Kept> faces = keep_faces(loose, real, same);
    drop_doubles(faces);
    out.dropped_faces = loose.faces.size() - faces.size();
    const Neighbors next = find_neighbors(faces, out.crowded_edges);
    if (turn)
    {
        turn_faces(faces, next, loose.points, out);
    }

    std::vector<Id> place(loose.points.size(), none);
    std::size_t corners = 0;
    for (const Kept& f : faces)
    {
        corners += f.loop.size();
    }
    out.mesh.reserve(loose.points.size() - out.joined_points, corners / 2 + 16, faces.size());
    const auto get = [&](std::uint32_t p) {
        place[p] = place[p] == none ? out.mesh.add_point(loose.points[p]) : place[p];
        return place[p];
    };
    for (const Kept& f : faces)
    {
        std::vector<Id> loop;
        for (const std::uint32_t p : f.loop)
        {
            loop.push_back(get(p));
        }
        if (out.mesh.add_face(loop, f.material) == none)
        {
            for (std::size_t i = 0; i < loop.size(); ++i)
            {
                loop[i] = out.mesh.add_point(loose.points[f.loop[i]]);
            }
            out.mesh.add_face(loop, f.material);
            ++out.loose_faces;
        }
    }
    if (std::any_of(out.mesh.points().begin(), out.mesh.points().end(),
                    [](const Point& p) { return p.alive && p.first == none; }))
    {
        out.mesh = without_strays(out.mesh);
    }
    return out;
}

std::size_t merge_flat(Mesh& mesh, Real degrees)
{
    if (!(degrees >= 0.0 && degrees <= 180.0))
    {
        return 0;
    }
    const Real limit = std::cos(degrees * detail::pi / 180.0);
    const Real slack = 1e-6 * bounds(mesh).size();
    const std::size_t before = mesh.face_count();
    std::vector<Id> group(mesh.faces().size(), none);
    std::vector<std::vector<Id>> regions;
    for (Id f = 0; f < group.size(); ++f)
    {
        if (!mesh.faces()[f].alive || group[f] != none)
        {
            continue;
        }
        const Vec3 n = mesh.normal(f);
        const Vec3 o = mesh.middle(f);
        if (!(math::length_squared(n) > 0.0))
        {
            continue;
        }
        const auto id = static_cast<Id>(regions.size());
        std::vector<Id> region{f};
        group[f] = id;
        for (std::size_t i = 0; i < region.size(); ++i)
        {
            for (const Id h : mesh.loop(region[i]))
            {
                const Id g = mesh.halves()[Mesh::twin(h)].face;
                if (g == none || group[g] != none ||
                    mesh.faces()[g].material != mesh.faces()[f].material ||
                    mesh.marks()[Mesh::edge_of(h)].sharp ||
                    !(math::dot(mesh.normal(g), n) >= limit))
                {
                    continue;
                }
                bool flat = true;
                for (const Id p : mesh.corners(g))
                {
                    flat = flat && std::abs(math::dot(mesh.at(p) - o, n)) <= slack;
                }
                if (flat)
                {
                    group[g] = id;
                    region.push_back(g);
                }
            }
        }
        regions.push_back(std::move(region));
    }
    for (Id r = 0; r < regions.size(); ++r)
    {
        auto& region = regions[r];
        if (region.size() < 2)
        {
            continue;
        }
        std::map<Id, Id> after;
        bool simple = true;
        for (const Id f : region)
        {
            for (const Id h : mesh.loop(f))
            {
                const Id g = mesh.halves()[Mesh::twin(h)].face;
                if (g == none || g >= group.size() || group[g] != r)
                {
                    const Id from = mesh.halves()[h].point;
                    const Id to = mesh.halves()[Mesh::twin(h)].point;
                    simple = simple && after.try_emplace(from, to).second;
                }
            }
        }
        std::vector<Id> loop;
        if (simple && !after.empty())
        {
            Id p = after.begin()->first;
            do
            {
                loop.push_back(p);
                p = after[p];
            } while (p != after.begin()->first && loop.size() <= after.size());
        }
        if (loop.size() != after.size() || loop.size() < 3 || loop.size() > max_corners ||
            !detail::has_room(mesh, 0, 1))
        {
            continue; // as a ring around a hole does, it stays as it is
        }
        const std::uint8_t material = mesh.faces()[region[0]].material;
        std::vector<Id> edges;
        for (const Id f : region)
        {
            for (const Id h : mesh.loop(f))
            {
                edges.push_back(Mesh::edge_of(h));
            }
        }
        for (const Id f : region)
        {
            mesh.detach(f);
        }
        mesh.add_face(loop, material);
        for (const Id f : region)
        {
            mesh.remove_face(f);
        }
        mesh.tidy(edges);
    }
    return before - mesh.face_count();
}
} // namespace malloy::model
