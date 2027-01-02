#include <malloy/model/detail/editing.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <map>
#include <string>
#include <utility>
#include <vector>

#include <malloy/math/math.hpp>

// Pull and Inset: faces that move on, or shrink, and leave new faces behind them.
namespace malloy::model::detail
{
namespace
{
// The chosen faces as one region: for every corner, which fan of the region around its
// point it belongs to. Two fans that only meet at a point are kept apart.
struct Region
{
    std::vector<std::uint8_t> in; // per face
    std::map<Id, Id> fan;         // corner (a half-edge of the region) to the lowest of its fan
    std::vector<Id> rim;          // half-edges with no face of the region on the other side
};

Region make_region(const Mesh& mesh, const std::vector<Id>& faces)
{
    Region r;
    r.in.assign(mesh.faces().size(), 0);
    for (const Id f : faces)
    {
        r.in[f] = 1;
    }
    const auto inside = [&](Id h) {
        const Id face = mesh.halves()[h].face;
        return face != none && r.in[face] != 0;
    };
    for (const Id f : faces)
    {
        for (const Id h : mesh.loop(f))
        {
            if (!inside(Mesh::twin(h)))
            {
                r.rim.push_back(h);
            }
            if (r.fan.contains(h))
            {
                continue;
            }
            // Walk both ways round the point through region faces.
            std::vector<Id> fan{h};
            for (Id c = Mesh::twin(mesh.halves()[h].prev); c != h && inside(c);
                 c = Mesh::twin(mesh.halves()[c].prev))
            {
                fan.push_back(c);
            }
            for (Id c = h; inside(Mesh::twin(c));)
            {
                c = mesh.halves()[Mesh::twin(c)].next;
                if (c == h)
                {
                    break;
                }
                fan.push_back(c);
            }
            const Id lowest = *std::min_element(fan.begin(), fan.end());
            for (const Id c : fan)
            {
                r.fan[c] = lowest;
            }
        }
    }
    std::sort(r.rim.begin(), r.rim.end());
    return r;
}

// Gives the region's faces new points at their rim, keeps their numbers and the marks
// of edges that move along.
void relink(Mesh& mesh, const std::vector<Id>& faces, const Region& region,
            const std::map<Id, Id>& made)
{
    std::vector<std::vector<Id>> loops;
    std::vector<std::pair<std::pair<Id, Id>, Mark>> marks;
    for (const Id f : faces)
    {
        loops.emplace_back();
        const auto halves = mesh.loop(f);
        for (const Id h : halves)
        {
            const auto it = made.find(region.fan.at(h));
            loops.back().push_back(it == made.end() ? mesh.halves()[h].point : it->second);
        }
        for (std::size_t i = 0; i < halves.size(); ++i)
        {
            marks.push_back({{loops.back()[i], loops.back()[(i + 1) % halves.size()]},
                             mesh.marks()[Mesh::edge_of(halves[i])]});
        }
    }
    for (const Id f : faces)
    {
        mesh.detach(f);
    }
    for (std::size_t i = 0; i < faces.size(); ++i)
    {
        mesh.attach(faces[i], loops[i]);
    }
    for (const auto& [ends, mark] : marks)
    {
        const Id h = mesh.find(ends.first, ends.second);
        if (h != none)
        {
            mesh.set_mark(Mesh::edge_of(h), mark);
        }
    }
}

// Whether a place lies on the plane through 0 across an axis: 1 x, 2 y, 3 z. With 0 there is no
// plane, and nothing lies on it.
bool near_plane(const Vec3& place, int plane, Real slack)
{
    return plane != 0 && std::abs(plane == 1   ? place.x
                                  : plane == 2 ? place.y
                                               : place.z) <= slack;
}

bool on_plane(const Mesh& mesh, int plane, Real slack, Id p)
{
    return near_plane(mesh.at(p), plane, slack);
}
} // namespace

std::string pull(Mesh& mesh, const Step& step)
{
    if (step.faces.empty())
    {
        return "Choose one or more faces to pull.";
    }
    const Region region = make_region(mesh, step.faces);
    if (region.rim.empty())
    {
        return "Every face of this piece is chosen, so there is nothing to pull it from. Use "
               "Move.";
    }
    Vec3 direction = three(step, 1);
    if (!(math::length_squared(direction) > 0.0))
    {
        for (const Id f : step.faces)
        {
            direction += mesh.area_normal(f);
        }
    }
    const Real size = math::length(direction);
    if (!(size > 0.0))
    {
        return "These faces look in opposite directions, so straight out has no meaning. Pick "
               "a direction.";
    }
    const Vec3 by = direction * (step.numbers[0] / size);

    if (std::any_of(region.fan.begin(), region.fan.end(), [&](const auto& corner) {
            return !in_reach(mesh.at(mesh.halves()[corner.first].point) + by);
        }))
    {
        return out_of_reach;
    }
    if (!has_room(mesh, 4 * region.fan.size(), 2 * region.rim.size()))
    {
        return no_room;
    }

    // An open edge on the mirror plane gets no wall: Mirror puts the other half there.
    const int plane = static_cast<int>(step.numbers[4]);
    const Real slack = flat_slack(mesh);
    const auto in_the_middle = [&](Id h) {
        const Half& half = mesh.halves()[h];
        return mesh.halves()[Mesh::twin(h)].face == none &&
               on_plane(mesh, plane, slack, half.point) &&
               on_plane(mesh, plane, slack, mesh.halves()[half.next].point);
    };
    if (plane != 0 && !near_plane(by, plane, slack) &&
        std::any_of(region.rim.begin(), region.rim.end(), in_the_middle))
    {
        return "These faces reach the middle plane, so they can only be pulled along it.";
    }
    if (std::all_of(region.rim.begin(), region.rim.end(), in_the_middle))
    {
        return "These faces have nothing around them but the middle plane. Use Move.";
    }
    // Pushed in beside a face that lies flush with the way it goes, a wall would lie on that
    // face with its back to it. There the face is cut short instead.
    std::map<Id, Id> made;
    std::vector<Id> flush; // in order, as the rim is
    for (const Id h : region.rim)
    {
        const Id t = Mesh::twin(h);
        const Id g = mesh.halves()[t].face;
        if (g == none ||
            std::abs(math::dot(mesh.normal(g), by)) > 1e-9 * std::abs(step.numbers[0]))
        {
            continue;
        }
        // In g the rim runs b to a. Its edges before and after have to run along the pull.
        const Id b = mesh.halves()[t].point;
        const Id a = mesh.halves()[h].point;
        const Id c = mesh.halves()[mesh.halves()[t].prev].point;                     // c to b
        const Id d = mesh.halves()[mesh.halves()[mesh.halves()[t].next].next].point; // a to d
        const auto along = [&](Id from, Id to, Id half) {
            const Vec3 v = mesh.at(to) - mesh.at(from);
            const Id other = mesh.halves()[Mesh::twin(half)].face;
            return math::dot(v, by) > math::length_squared(by) * (1.0 + 1e-9) &&
                   math::length(math::cross(v, by)) <=
                       1e-9 * math::length(v) * math::length(by) &&
                   (other == none || region.in[other] == 0);
        };
        const Id fan_a = region.fan.at(h);
        const Id fan_b = region.fan.at(mesh.halves()[h].next);
        // An edge already cut short for the other side will do.
        const auto fits = [&](Id fan, Id from, Id to, Id half) {
            const auto it = made.find(fan);
            return it == made.end() ? along(from, to, half) : it->second == to;
        };
        if (c == d || !fits(fan_b, b, c, mesh.halves()[t].prev) ||
            !fits(fan_a, a, d, mesh.halves()[t].next))
        {
            continue;
        }
        const auto shorten = [&](Id from, Id to, Id fan) {
            if (!made.contains(fan))
            {
                const Vec3 place = mesh.at(from) + by;
                made[fan] = mesh.split_edge(Mesh::edge_of(mesh.find(from, to)), 0.5);
                mesh.move(made[fan], place);
            }
        };
        shorten(a, d, fan_a);
        shorten(b, c, fan_b);
        flush.push_back(h);
    }
    std::vector<Id> cut_off; // the pieces of those faces that go away
    for (const Id h : flush)
    {
        const Id g = mesh.halves()[Mesh::twin(h)].face;
        const Id pa = made[region.fan.at(h)];
        const Id pb = made[region.fan.at(mesh.halves()[h].next)];
        mesh.split_face(g, pa, pb); // g keeps the far part
        cut_off.push_back(mesh.halves()[Mesh::twin(h)].face);
    }
    const auto is_flush = [&](Id h) {
        return std::binary_search(flush.begin(), flush.end(), h);
    };

    // A new point for every fan on the rim. The points inside the region move.
    std::vector<std::array<Id, 4>> sides;
    std::vector<std::uint8_t> materials;
    for (const Id h : region.rim)
    {
        const Id ahead = mesh.halves()[h].next;
        if (in_the_middle(h) || is_flush(h))
        {
            continue;
        }
        for (const Id c : {h, ahead})
        {
            const Id fan = region.fan.at(c);
            if (!made.contains(fan))
            {
                made[fan] = mesh.add_point(mesh.at(mesh.halves()[c].point) + by);
            }
        }
        sides.push_back({mesh.halves()[h].point, mesh.halves()[ahead].point,
                         made[region.fan.at(ahead)], made[region.fan.at(h)]});
        materials.push_back(mesh.faces()[mesh.halves()[h].face].material);
    }
    std::vector<Id> moving;
    for (const auto& [corner, fan] : region.fan)
    {
        if (!made.contains(fan))
        {
            moving.push_back(mesh.halves()[corner].point);
        }
    }
    std::sort(moving.begin(), moving.end());
    moving.erase(std::unique(moving.begin(), moving.end()), moving.end());
    for (const Id p : moving)
    {
        mesh.move(p, mesh.at(p) + by);
    }
    const std::vector<Id> old = edges_of(mesh, step.faces);
    for (const Id f : cut_off)
    {
        mesh.remove_face(f);
    }
    relink(mesh, step.faces, region, made);
    for (std::size_t i = 0; i < sides.size(); ++i)
    {
        mesh.add_face(sides[i], materials[i]);
    }
    mesh.tidy(old);
    return {};
}

std::string inset(Mesh& mesh, const Step& step)
{
    const Real width = step.numbers[0];
    const int slide = static_cast<int>(step.numbers[1]);
    if (step.faces.empty())
    {
        return "Choose one or more faces first.";
    }
    if (!(width > 0.0))
    {
        return "The width has to be above 0.";
    }
    const Region region = make_region(mesh, step.faces);
    if (region.rim.empty())
    {
        return "Every face of this piece is chosen, so it has no rim.";
    }
    const Real slack = flat_slack(mesh);
    struct Corner
    {
        Vec3 in1{}; // the rim's two inward directions at this corner
        Vec3 in2{};
        Real w1{0.0}; // and how far to go along each
        Real w2{0.0};
        bool has1{false};
        bool has2{false};
        Id point{none};
    };
    std::map<Id, Corner> corners; // by fan
    std::map<Id, bool> sliding;   // by rim half-edge
    for (const Id h : region.rim)
    {
        const Id ahead = mesh.halves()[h].next;
        const Id a = mesh.halves()[h].point;
        const Id b = mesh.halves()[ahead].point;
        const bool slides = on_plane(mesh, slide, slack, a) && on_plane(mesh, slide, slack, b);
        sliding[h] = slides;
        const Vec3 along = math::normalize(mesh.at(b) - mesh.at(a));
        const Vec3 inward =
            math::normalize(math::cross(mesh.normal(mesh.halves()[h].face), along));
        Corner& from = corners[region.fan.at(h)];
        from.point = a;
        if (from.has2 || corners[region.fan.at(ahead)].has1)
        {
            return "The chosen faces touch themselves at a corner. Choose fewer.";
        }
        from.in2 = inward;
        from.w2 = slides ? 0.0 : width;
        from.has2 = true;
        Corner& to = corners[region.fan.at(ahead)];
        to.point = b;
        to.in1 = inward;
        to.w1 = slides ? 0.0 : width;
        to.has1 = true;
    }
    std::map<Id, Vec3> places;
    for (const auto& [fan, c] : corners)
    {
        if (!c.has1 || !c.has2)
        {
            return "The chosen faces have no clear rim here.";
        }
        if (c.w1 == 0.0 && c.w2 == 0.0)
        {
            continue; // both rims slide: the point stays
        }
        // d . in1 = w1 and d . in2 = w2, as short as it can be.
        const Real k = math::dot(c.in1, c.in2);
        const Real det = 1.0 - k * k;
        Vec3 d{};
        if (det > 1e-10)
        {
            d = c.in1 * ((c.w1 - k * c.w2) / det) + c.in2 * ((c.w2 - k * c.w1) / det);
        }
        else if (k > 0.0)
        {
            if (c.w1 != c.w2)
            {
                return "A rim on the middle plane runs straight on into one that is not. "
                       "Choose other faces.";
            }
            d = math::normalize(c.in1 + c.in2) * c.w1;
        }
        else
        {
            return "The chosen faces come to a point that is too thin to inset.";
        }
        places[fan] = mesh.at(c.point) + d;
    }
    const auto place = [&](Id corner) {
        const auto it = places.find(region.fan.at(corner));
        return it == places.end() ? mesh.at(mesh.halves()[corner].point) : it->second;
    };
    if (std::any_of(places.begin(), places.end(),
                    [](const auto& one) { return !in_reach(one.second); }))
    {
        return out_of_reach;
    }
    for (const Id f : step.faces)
    {
        const auto halves = mesh.loop(f);
        for (std::size_t i = 0; i < halves.size(); ++i)
        {
            const Id g = halves[(i + 1) % halves.size()];
            const Vec3 was =
                mesh.at(mesh.halves()[g].point) - mesh.at(mesh.halves()[halves[i]].point);
            const Vec3 is = place(g) - place(halves[i]);
            if (!(math::dot(was, is) > 1e-9 * math::length_squared(was)))
            {
                return "The width is too large for these faces.";
            }
        }
    }
    if (!has_room(mesh, 4 * region.fan.size(), region.rim.size()))
    {
        return no_room;
    }
    std::map<Id, Id> made;
    for (const auto& [fan, at] : places)
    {
        made[fan] = mesh.add_point(at);
    }
    std::vector<std::vector<Id>> ring;
    std::vector<std::uint8_t> materials;
    // By neighbor: after which half-edge, which points.
    std::map<Id, std::vector<std::pair<Id, std::vector<Id>>>> longer;
    for (const Id h : region.rim)
    {
        const Id ahead = mesh.halves()[h].next;
        const Id a = mesh.halves()[h].point;
        const Id b = mesh.halves()[ahead].point;
        const auto pa = made.find(region.fan.at(h));
        const auto pb = made.find(region.fan.at(ahead));
        if (sliding[h])
        {
            // The neighbor runs b to a. It gets the new points in between.
            std::vector<Id> between;
            if (pb != made.end())
            {
                between.push_back(pb->second);
            }
            if (pa != made.end())
            {
                between.push_back(pa->second);
            }
            const Id t = Mesh::twin(h);
            if (!between.empty() && mesh.halves()[t].face != none)
            {
                longer[mesh.halves()[t].face].push_back({t, between});
            }
            continue;
        }
        ring.push_back({a, b});
        if (pb != made.end())
        {
            ring.back().push_back(pb->second);
        }
        if (pa != made.end())
        {
            ring.back().push_back(pa->second);
        }
        materials.push_back(mesh.faces()[mesh.halves()[h].face].material);
    }
    std::vector<Id> old = edges_of(mesh, step.faces);
    std::vector<std::pair<Id, std::vector<Id>>> neighbors;
    for (const auto& [face, insertions] : longer)
    {
        std::vector<Id> loop;
        for (const Id h : mesh.loop(face))
        {
            loop.push_back(mesh.halves()[h].point);
            for (const auto& [after, points] : insertions)
            {
                if (after == h)
                {
                    loop.insert(loop.end(), points.begin(), points.end());
                }
            }
        }
        const auto more = edges_of(mesh, std::array{face});
        old.insert(old.end(), more.begin(), more.end());
        neighbors.emplace_back(face, std::move(loop));
    }
    std::sort(old.begin(), old.end());
    old.erase(std::unique(old.begin(), old.end()), old.end());
    for (const auto& n : neighbors)
    {
        mesh.detach(n.first);
    }
    relink(mesh, step.faces, region, made);
    for (std::size_t i = 0; i < ring.size(); ++i)
    {
        mesh.add_face(ring[i], materials[i]);
    }
    for (const auto& n : neighbors)
    {
        mesh.attach(n.first, n.second);
    }
    mesh.tidy(old);
    return {};
}
} // namespace malloy::model::detail
