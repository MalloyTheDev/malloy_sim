#include <malloy/model/modifiers.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <span>
#include <string>
#include <utility>
#include <vector>

#include <malloy/math/math.hpp>
#include <malloy/model/detail/editing.hpp>

namespace malloy::model
{
namespace
{
using namespace detail;

std::string mirror(Mesh& mesh, const Modifier& modifier)
{
    if (!is_whole(modifier.numbers[0], 1, 3) || std::abs(modifier.numbers[1]) != 1.0)
    {
        return "The axis is 1 for x, 2 for y or 3 for z, and the side to keep 1 or -1.";
    }
    const int axis = static_cast<int>(modifier.numbers[0]);
    const Real side = modifier.numbers[1];
    Vec3 n{};
    (axis == 1 ? n.x : axis == 2 ? n.y : n.z) = side;
    const Real slack = flat_slack(mesh);
    std::string problem = cut_by_plane(mesh, {}, n, slack, {});
    if (!problem.empty())
    {
        return problem;
    }
    std::vector<Id> keep;
    for (Id f = 0; f < mesh.faces().size(); ++f)
    {
        if (!mesh.faces()[f].alive)
        {
            continue;
        }
        bool behind = false;
        bool flat = true;
        for (const Id p : mesh.corners(f))
        {
            const Real d = math::dot(mesh.at(p), n);
            behind = behind || d < -slack;
            flat = flat && std::abs(d) <= slack;
        }
        if (behind || flat)
        {
            mesh.remove_face(f);
        }
        else
        {
            keep.push_back(f);
        }
    }
    if (keep.empty())
    {
        return "Nothing is on the side that is kept.";
    }
    if (!has_room(mesh, mesh.edge_count(), keep.size()))
    {
        return no_room;
    }
    const std::size_t points = mesh.points().size();
    std::vector<Id> image(points, none);
    for (Id p = 0; p < points; ++p)
    {
        if (!mesh.points()[p].alive)
        {
            continue;
        }
        const Vec3 at = mesh.at(p);
        const Real d = math::dot(at, n);
        image[p] = std::abs(d) <= slack ? p : mesh.add_point(at - n * (2.0 * d));
    }
    const std::size_t edges = mesh.marks().size();
    for (const Id f : keep)
    {
        std::vector<Id> loop = mesh.corners(f);
        std::reverse(loop.begin(), loop.end());
        for (Id& p : loop)
        {
            p = image[p];
        }
        if (mesh.add_face(loop, mesh.faces()[f].material) == none)
        {
            return "The model touches the middle plane along an edge, so its two halves would "
                   "share a knife edge there.";
        }
    }
    for (Id e = 0; e < edges; ++e)
    {
        if (mesh.edge_alive(e))
        {
            const Id a = image[mesh.halves()[2 * e].point];
            const Id b = image[mesh.halves()[2 * e + 1].point];
            const Id h = mesh.find(a, b);
            if (h != none)
            {
                mesh.set_mark(Mesh::edge_of(h), mesh.marks()[e]);
            }
        }
    }
    return {};
}

std::string repeat(Mesh& mesh, const Modifier& modifier)
{
    if (!is_whole(modifier.numbers[0], 1, max_copies))
    {
        return "From 1 to 1,000 copies.";
    }
    const int count = static_cast<int>(modifier.numbers[0]);
    const Vec3 by{modifier.numbers[1], modifier.numbers[2], modifier.numbers[3]};
    const std::size_t points = mesh.points().size();
    const std::size_t edges = mesh.marks().size();
    const std::size_t faces = mesh.faces().size();
    const auto more = static_cast<std::size_t>(count - 1);
    if (count > 1 && by.x == 0.0 && by.y == 0.0 && by.z == 0.0)
    {
        return "The copies need a way to go, or they would all be in one place.";
    }
    if (!has_room(mesh, mesh.edge_count() * more, mesh.face_count() * more))
    {
        return no_room;
    }
    for (int c = 1; c < count; ++c)
    {
        std::vector<Id> image(points, none);
        for (Id p = 0; p < points; ++p)
        {
            if (mesh.points()[p].alive)
            {
                image[p] = mesh.add_point(mesh.at(p) + by * static_cast<Real>(c));
            }
        }
        std::vector<Id> made(faces, none);
        for (Id f = 0; f < faces; ++f)
        {
            if (mesh.faces()[f].alive)
            {
                std::vector<Id> loop = mesh.corners(f);
                for (Id& p : loop)
                {
                    p = image[p];
                }
                made[f] = mesh.add_face(loop, mesh.faces()[f].material);
                const Id partner = mesh.faces()[f].partner;
                if (partner != none && made[partner] != none)
                {
                    mesh.set_partner(made[f], made[partner]);
                }
                if (mesh.faces()[f].rim)
                {
                    mesh.set_rim(made[f]);
                }
            }
        }
        for (Id e = 0; e < edges; ++e)
        {
            if (mesh.edge_alive(e))
            {
                const Id h = mesh.find(image[mesh.halves()[2 * e].point],
                                       image[mesh.halves()[2 * e + 1].point]);
                mesh.set_mark(Mesh::edge_of(h), mesh.marks()[e]);
            }
        }
    }
    return {};
}

// Whether the mesh stays small enough when it is smoothed this often. Each round puts a point
// on every edge and every face, and makes a face of every corner.
bool has_room_to_smooth(const Mesh& mesh, int rounds)
{
    std::size_t edges = mesh.edge_count();
    std::size_t corners = 0;
    for (const Face& f : mesh.faces())
    {
        corners += f.corners;
    }
    for (int i = 0; i < rounds; ++i)
    {
        if (!has_room(Mesh{}, 2 * edges + corners, corners))
        {
            return false;
        }
        edges = 2 * edges + corners;
        corners *= 4;
    }
    return true;
}

// Catmull and Clark 1978, with the sharp edges of Hoppe et al. 1994 and DeRose et al. 1998.
std::string smooth_once(Mesh& mesh)
{
    Mesh out;
    if (mesh.hollow())
    {
        out.set_hollow();
    }
    std::vector<Id> corner(mesh.points().size(), none);
    std::vector<Id> edge(mesh.marks().size(), none);
    std::vector<Id> face(mesh.faces().size(), none);
    const auto sharp = [&](Id e) {
        return mesh.marks()[e].sharp || mesh.halves()[2 * e].face == none ||
               mesh.halves()[2 * e + 1].face == none;
    };
    const auto middle = [&](Id e) {
        return (mesh.at(mesh.halves()[2 * e].point) + mesh.at(mesh.halves()[2 * e + 1].point)) *
               0.5;
    };
    for (Id p = 0; p < corner.size(); ++p)
    {
        if (!mesh.points()[p].alive)
        {
            continue;
        }
        const auto edges = mesh.edges_at(p);
        Vec3 ends{};
        int creases = 0;
        Vec3 mids{};
        Vec3 middles{};
        int touching = 0;
        for (const Id e : edges)
        {
            mids += middle(e);
            if (sharp(e))
            {
                ++creases;
                ends += middle(e) * 2.0 - mesh.at(p);
            }
            for (const Id h : {2 * e, 2 * e + 1})
            {
                if (mesh.halves()[h].point == p && mesh.halves()[h].face != none)
                {
                    middles += mesh.middle(mesh.halves()[h].face);
                    ++touching;
                }
            }
        }
        const Vec3 v = mesh.at(p);
        const auto n = static_cast<Real>(edges.size());
        Vec3 to = v;
        if (creases == 2)
        {
            to = (v * 6.0 + ends) * 0.125;
        }
        else if (creases < 2)
        {
            to = (middles / static_cast<Real>(touching) + mids * (2.0 / n) + v * (n - 3.0)) / n;
        }
        corner[p] = out.add_point(to);
    }
    for (Id e = 0; e < edge.size(); ++e)
    {
        if (!mesh.edge_alive(e))
        {
            continue;
        }
        Vec3 to = middle(e);
        if (!sharp(e))
        {
            to = (to * 2.0 + mesh.middle(mesh.halves()[2 * e].face) +
                  mesh.middle(mesh.halves()[2 * e + 1].face)) *
                 0.25;
        }
        edge[e] = out.add_point(to);
    }
    for (Id f = 0; f < face.size(); ++f)
    {
        if (mesh.faces()[f].alive)
        {
            face[f] = out.add_point(mesh.middle(f));
        }
    }
    for (Id f = 0; f < face.size(); ++f)
    {
        if (!mesh.faces()[f].alive)
        {
            continue;
        }
        for (const Id h : mesh.loop(f))
        {
            const Id before = mesh.halves()[h].prev;
            if (out.add_face(std::array{corner[mesh.halves()[h].point], edge[Mesh::edge_of(h)],
                                        face[f], edge[Mesh::edge_of(before)]},
                             mesh.faces()[f].material) == none)
            {
                return "These faces can't be smoothed.";
            }
        }
    }
    for (Id e = 0; e < edge.size(); ++e)
    {
        if (mesh.edge_alive(e) && mesh.marks()[e] != Mark{})
        {
            for (const Id h : {2 * e, 2 * e + 1})
            {
                const Id part = out.find(corner[mesh.halves()[h].point], edge[e]);
                out.set_mark(Mesh::edge_of(part), mesh.marks()[e]);
            }
        }
    }
    mesh = std::move(out);
    return {};
}

// Where a point goes when every face around it moves in by `wall`: least squares over the
// faces, each weighted by its angle at the point. The normal equations are held by a small
// term on the diagonal, for directions that no face cares about, and solved again a few times
// so that it leaves nothing behind (iterated Tikhonov regularization).
Vec3 inner_place(const Mesh& mesh, Id p, Real wall)
{
    std::vector<std::pair<Vec3, Real>> sides;
    for (Id h = mesh.points()[p].first; h != none; h = mesh.halves()[h].beside)
    {
        if (mesh.halves()[h].face == none)
        {
            continue;
        }
        const Vec3 at = mesh.at(p);
        const Vec3 a =
            math::normalize(mesh.at(mesh.halves()[mesh.halves()[h].next].point) - at);
        const Vec3 b =
            math::normalize(mesh.at(mesh.halves()[mesh.halves()[h].prev].point) - at);
        const Real angle = std::atan2(math::length(math::cross(a, b)), math::dot(a, b));
        sides.emplace_back(mesh.normal(mesh.halves()[h].face), std::max(angle, 1e-3));
    }
    Real scale = 0.0;
    std::array<std::array<Real, 3>, 3> a{};
    for (const auto& [n, w] : sides)
    {
        const std::array<Real, 3> v{n.x, n.y, n.z};
        for (std::size_t i = 0; i < 3; ++i)
        {
            for (std::size_t j = 0; j < 3; ++j)
            {
                a[i][j] += w * v[i] * v[j];
            }
        }
        scale += w;
    }
    const Real hold = 1e-6 * scale;
    for (std::size_t i = 0; i < 3; ++i)
    {
        a[i][i] += hold;
    }
    const Vec3 r0{a[0][0], a[0][1], a[0][2]};
    const Vec3 r1{a[1][0], a[1][1], a[1][2]};
    const Vec3 r2{a[2][0], a[2][1], a[2][2]};
    const Vec3 c0 = math::cross(r1, r2);
    const Vec3 c1 = math::cross(r2, r0);
    const Vec3 c2 = math::cross(r0, r1);
    const Real det = math::dot(r0, c0);
    Vec3 d{};
    for (int pass = 0; pass < 4; ++pass)
    {
        Vec3 right = d * hold;
        for (const auto& [n, w] : sides)
        {
            right += n * (-wall * w);
        }
        d = (c0 * right.x + c1 * right.y + c2 * right.z) / det;
    }
    const Real way = math::length(d);
    return mesh.at(p) + (way > 4.0 * wall ? d * (4.0 * wall / way) : d);
}

std::string hollow(Mesh& mesh, const Modifier& modifier)
{
    const Real wall = modifier.numbers[0];
    if (!(wall > 0.0))
    {
        return "The wall has to be thicker than 0.";
    }
    if (mesh.hollow())
    {
        return "This model is hollow already.";
    }
    if (wall < thinnest_wall * bounds(mesh).size())
    {
        return "A wall this thin can't be told from the surface it is on.";
    }
    std::size_t open_edges = 0;
    for (Id e = 0; e < mesh.marks().size(); ++e)
    {
        if (mesh.edge_alive(e) &&
            (mesh.halves()[2 * e].face == none || mesh.halves()[2 * e + 1].face == none))
        {
            ++open_edges;
        }
    }
    if (!has_room(mesh, mesh.edge_count() + 2 * open_edges, mesh.face_count() + open_edges))
    {
        return no_room;
    }
    const std::size_t points = mesh.points().size();
    const std::size_t faces = mesh.faces().size();
    const std::size_t edges = mesh.marks().size();
    std::vector<Id> inner(points, none);
    for (Id p = 0; p < points; ++p)
    {
        if (mesh.points()[p].alive)
        {
            inner[p] = mesh.add_point(inner_place(mesh, p, wall));
        }
    }
    // Where an inner edge runs the other way, the walls from both sides have met and passed.
    for (Id e = 0; e < edges; ++e)
    {
        if (!mesh.edge_alive(e))
        {
            continue;
        }
        const Id a = mesh.halves()[2 * e].point;
        const Id b = mesh.halves()[2 * e + 1].point;
        const Vec3 out = mesh.at(b) - mesh.at(a);
        if (!(math::dot(mesh.at(inner[b]) - mesh.at(inner[a]), out) >
              1e-9 * math::length_squared(out)))
        {
            return "There is no room for two walls of " + in_millimeters(wall) +
                   " in the thinnest part.";
        }
    }
    for (Id f = 0; f < faces; ++f)
    {
        if (!mesh.faces()[f].alive)
        {
            continue;
        }
        const std::vector<Id> c = mesh.corners(f);
        std::vector<Id> loop{inner[c[0]]};
        for (std::size_t i = c.size(); i-- > 1;)
        {
            loop.push_back(inner[c[i]]);
        }
        mesh.set_partner(f, mesh.add_face(loop, mesh.faces()[f].material));
    }
    for (Id e = 0; e < edges; ++e)
    {
        if (!mesh.edge_alive(e))
        {
            continue;
        }
        for (const Id h : {2 * e, 2 * e + 1})
        {
            if (mesh.halves()[h].face == none)
            {
                const Id a = mesh.halves()[h].point;
                const Id b = mesh.halves()[Mesh::twin(h)].point;
                const Id beside = mesh.halves()[Mesh::twin(h)].face;
                const Id rim = mesh.add_face(std::array{a, b, inner[b], inner[a]},
                                             mesh.faces()[beside].material);
                if (rim == none)
                {
                    return "The open edge touches itself, so it can't get a rim.";
                }
                mesh.set_rim(rim);
            }
        }
    }
    return {};
}

// Every edge that is marked for it, or sharper than the angle and not marked against it.
std::string round_by_rule(Mesh& mesh, const Modifier& modifier)
{
    const Real angle = modifier.numbers[2];
    if (!is_whole(modifier.numbers[1], 1, max_round_steps))
    {
        return "From 1 to 32 steps.";
    }
    if (!(angle >= 0.0 && angle <= 180.0))
    {
        return "The angle is from 0 to 180 degrees.";
    }
    std::vector<Id> edges;
    for (Id e = 0; e < mesh.marks().size(); ++e)
    {
        const RoundMark mark = mesh.marks()[e].round;
        if (!mesh.edge_alive(e) || mark == RoundMark::Never)
        {
            continue;
        }
        const Id a = mesh.halves()[2 * e].face;
        const Id b = mesh.halves()[2 * e + 1].face;
        if (a != none && b != none &&
            (mark == RoundMark::Always ||
             angle_between(mesh.normal(a), mesh.normal(b)) > angle * pi / 180.0))
        {
            edges.push_back(e);
        }
    }
    return edges.empty() ? std::string{}
                         : round_edges(mesh, std::move(edges), modifier.numbers[0],
                                       static_cast<int>(modifier.numbers[1]));
}

std::string smooth(Mesh& mesh, const Modifier& modifier)
{
    if (!is_whole(modifier.numbers[0], 1, max_smooth_rounds))
    {
        return "From 1 to 10 times.";
    }
    const int rounds = static_cast<int>(modifier.numbers[0]);
    if (!has_room_to_smooth(mesh, rounds))
    {
        return no_room;
    }
    std::string problem;
    for (int i = 0; i < rounds && problem.empty(); ++i)
    {
        problem = smooth_once(mesh);
    }
    return problem;
}

struct Kind
{
    const char* name;
    std::size_t numbers;
    std::string (*change)(Mesh&, const Modifier&); // may leave the mesh half done
};

constexpr std::array<Kind, rule_count> kinds{{
    {"Mirror", 2, mirror},
    {"Round edges", 3, round_by_rule},
    {"Repeat", 4, repeat},
    {"Smooth", 1, smooth},
    {"Hollow", 1, hollow},
}};
} // namespace

Made apply(const Mesh& from, const Modifier& modifier)
{
    if (static_cast<std::size_t>(modifier.rule) >= kinds.size())
    {
        return {from, "An unknown modifier."};
    }
    const Kind& kind = kinds[static_cast<std::size_t>(modifier.rule)];
    const std::string name = std::string{kind.name} + ": ";
    const std::vector<Real>& n = modifier.numbers;
    if (n.size() != kind.numbers)
    {
        return {from, name + "it takes " + std::to_string(kind.numbers) + " numbers, and has " +
                          std::to_string(n.size()) + "."};
    }
    if (!std::all_of(n.begin(), n.end(), is_number))
    {
        return {from, name + "every number has to be finite and at most a billion."};
    }
    Made made{from, {}};
    std::string problem = kind.change(made.mesh, modifier);
    if (problem.empty() && !all_in_reach(made.mesh))
    {
        problem = out_of_reach;
    }
    return problem.empty() ? made : Made{from, name + problem};
}

Made evaluate(const Mesh& base, std::span<const Modifier> stack)
{
    Made made{base, {}};
    for (const Modifier& modifier : stack)
    {
        if (modifier.on)
        {
            made = apply(made.mesh, modifier);
            if (!made.ok())
            {
                break;
            }
        }
    }
    return made;
}
} // namespace malloy::model
