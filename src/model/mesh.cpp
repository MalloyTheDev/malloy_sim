#include <malloy/model/mesh.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <span>
#include <string>
#include <vector>

#include <malloy/math/math.hpp>

namespace malloy::model
{
Id Mesh::add_point(const Vec3& at)
{
    points_.push_back({at, none, true});
    ++point_count_;
    return static_cast<Id>(points_.size() - 1);
}

void Mesh::link(Id half)
{
    Point& p = points_[halves_[half].point];
    halves_[half].beside = p.first;
    halves_[half].beside_back = none;
    if (p.first != none)
    {
        halves_[p.first].beside_back = half;
    }
    p.first = half;
}

void Mesh::unlink(Id half)
{
    const Half h = halves_[half];
    if (h.beside_back != none)
    {
        halves_[h.beside_back].beside = h.beside;
    }
    else
    {
        points_[h.point].first = h.beside;
    }
    if (h.beside != none)
    {
        halves_[h.beside].beside_back = h.beside_back;
    }
}

Id Mesh::make_edge(Id from, Id to)
{
    const auto half = static_cast<Id>(halves_.size());
    halves_.push_back({from});
    halves_.push_back({to});
    marks_.emplace_back();
    link(half);
    link(half + 1);
    ++edge_count_;
    return half;
}

void Mesh::drop_edge(Id edge)
{
    for (const Id h : {2 * edge, 2 * edge + 1})
    {
        const Id p = halves_[h].point;
        unlink(h);
        halves_[h] = {};
        if (points_[p].first == none)
        {
            points_[p].alive = false;
            --point_count_;
        }
    }
    marks_[edge] = {};
    --edge_count_;
}

void Mesh::set_partner(Id a, Id b)
{
    faces_[a].partner = b;
    faces_[b].partner = a;
    hollow_ = true;
}

Id Mesh::find(Id from, Id to) const
{
    // Along the edges of both points at once, so that the one with fewer decides how long it
    // takes. A cone can have a million edges at its tip.
    Id h = points_[from].first;
    Id g = points_[to].first;
    while (h != none && g != none)
    {
        if (halves_[twin(h)].point == to)
        {
            return h;
        }
        if (halves_[twin(g)].point == from)
        {
            return twin(g);
        }
        h = halves_[h].beside;
        g = halves_[g].beside;
    }
    return none;
}

bool Mesh::can_add(std::span<const Id> ring) const
{
    if (ring.size() < 3)
    {
        return false;
    }
    for (std::size_t i = 0; i < ring.size(); ++i)
    {
        if (ring[i] >= points_.size() || !points_[ring[i]].alive)
        {
            return false;
        }
    }
    if (ring.size() <= 16)
    {
        for (std::size_t i = 0; i < ring.size(); ++i)
        {
            for (std::size_t j = i + 1; j < ring.size(); ++j)
            {
                if (ring[i] == ring[j])
                {
                    return false;
                }
            }
        }
    }
    else
    {
        std::vector<Id> sorted(ring.begin(), ring.end());
        std::sort(sorted.begin(), sorted.end());
        if (std::adjacent_find(sorted.begin(), sorted.end()) != sorted.end())
        {
            return false;
        }
    }
    for (std::size_t i = 0; i < ring.size(); ++i)
    {
        const Id h = find(ring[i], ring[(i + 1) % ring.size()]);
        if (h != none && halves_[h].face != none)
        {
            return false;
        }
    }
    return true;
}

bool Mesh::attach(Id face, std::span<const Id> ring)
{
    if (!can_add(ring))
    {
        return false;
    }
    Id first = none;
    Id last = none;
    for (std::size_t i = 0; i < ring.size(); ++i)
    {
        const Id a = ring[i];
        const Id b = ring[(i + 1) % ring.size()];
        Id h = find(a, b);
        h = h == none ? make_edge(a, b) : h;
        halves_[h].face = face;
        halves_[h].prev = last;
        if (last != none)
        {
            halves_[last].next = h;
        }
        first = first == none ? h : first;
        last = h;
    }
    halves_[last].next = first;
    halves_[first].prev = last;
    faces_[face].half = first;
    faces_[face].corners = static_cast<std::uint32_t>(ring.size());
    const Id other = faces_[face].partner;
    if (other != none && faces_[other].corners != 0 && faces_[other].corners != ring.size())
    {
        part(face); // a block of wall has a corner under every corner
    }
    return true;
}

Id Mesh::add_face(std::span<const Id> ring, std::uint8_t material)
{
    if (!can_add(ring))
    {
        return none;
    }
    const auto face = static_cast<Id>(faces_.size());
    faces_.push_back({none, none, 0, material, false, true});
    ++face_count_;
    attach(face, ring);
    return face;
}

void Mesh::detach(Id face)
{
    Id h = faces_[face].half;
    for (std::uint32_t i = 0; i < faces_[face].corners; ++i)
    {
        const Id next = halves_[h].next;
        halves_[h].face = none;
        halves_[h].next = none;
        halves_[h].prev = none;
        h = next;
    }
    faces_[face].half = none;
    faces_[face].corners = 0;
}

void Mesh::tidy(std::span<const Id> edges)
{
    for (const Id e : edges)
    {
        if (edge_alive(e) && halves_[2 * e].face == none && halves_[2 * e + 1].face == none)
        {
            drop_edge(e);
        }
    }
}

void Mesh::part(Id face)
{
    const Id other = faces_[face].partner;
    if (other != none)
    {
        faces_[other].partner = none;
        faces_[face].partner = none;
    }
}

void Mesh::remove_face(Id face)
{
    std::vector<Id> edges;
    for (const Id h : loop(face))
    {
        edges.push_back(edge_of(h));
    }
    detach(face);
    part(face);
    faces_[face] = {};
    --face_count_;
    tidy(edges);
}

Id Mesh::split_edge(Id edge, Real along)
{
    const Id h = 2 * edge;
    const Id t = h + 1;
    const Id b = halves_[t].point;
    const Vec3 from = at(halves_[h].point);
    const Id m = add_point(from + (at(b) - from) * along);
    // h keeps a to m. The new edge runs m to b.
    unlink(t);
    halves_[t].point = m;
    link(t);
    const Id n = make_edge(m, b);
    const Id u = twin(n);
    marks_[edge_of(n)] = marks_[edge];
    if (halves_[h].face != none)
    {
        part(halves_[h].face);
        const Id after = halves_[h].next;
        halves_[n].face = halves_[h].face;
        halves_[n].prev = h;
        halves_[n].next = after;
        halves_[h].next = n;
        halves_[after].prev = n;
        ++faces_[halves_[h].face].corners;
    }
    if (halves_[t].face != none)
    {
        part(halves_[t].face);
        const Id before = halves_[t].prev;
        halves_[u].face = halves_[t].face;
        halves_[u].next = t;
        halves_[u].prev = before;
        halves_[t].prev = u;
        halves_[before].next = u;
        ++faces_[halves_[t].face].corners;
    }
    return m;
}

Id Mesh::split_face(Id face, Id from, Id to)
{
    Id out = none; // the half-edges of this face that start at the two points
    Id in = none;
    for (const Id h : loop(face))
    {
        out = halves_[h].point == from ? h : out;
        in = halves_[h].point == to ? h : in;
    }
    if (out == none || in == none || out == in || halves_[out].next == in ||
        halves_[in].next == out || find(from, to) != none)
    {
        return none;
    }
    part(face);
    const Id before_out = halves_[out].prev;
    const Id before_in = halves_[in].prev;
    const Id back = make_edge(to, from); // closes the part from..to, which keeps the number
    const Id forth = twin(back);
    halves_[before_in].next = back;
    halves_[back].prev = before_in;
    halves_[back].next = out;
    halves_[out].prev = back;
    halves_[back].face = face;
    halves_[before_out].next = forth;
    halves_[forth].prev = before_out;
    halves_[forth].next = in;
    halves_[in].prev = forth;
    Face made = faces_[face];
    made.half = forth;
    made.partner = none;
    made.corners = 0;
    // Half a rim is no side of the wall behind it any more: what is between the halves can
    // be moved on its own.
    made.rim = false;
    faces_[face].rim = false;
    const auto number = static_cast<Id>(faces_.size());
    Id h = forth;
    do
    {
        halves_[h].face = number;
        ++made.corners;
        h = halves_[h].next;
    } while (h != forth);
    faces_.push_back(made);
    ++face_count_;
    faces_[face].half = back;
    faces_[face].corners = faces_[face].corners + 2 - made.corners;
    return edge_of(back);
}

std::vector<Id> Mesh::loop(Id face) const
{
    std::vector<Id> out;
    out.reserve(faces_[face].corners);
    Id h = faces_[face].half;
    for (std::uint32_t i = 0; i < faces_[face].corners; ++i)
    {
        out.push_back(h);
        h = halves_[h].next;
    }
    return out;
}

std::vector<Id> Mesh::corners(Id face) const
{
    std::vector<Id> out = loop(face);
    for (Id& h : out)
    {
        h = halves_[h].point;
    }
    return out;
}

std::vector<Id> Mesh::edges_at(Id point) const
{
    std::vector<Id> out;
    for (Id h = points_[point].first; h != none; h = halves_[h].beside)
    {
        out.push_back(edge_of(h));
    }
    std::sort(out.begin(), out.end());
    return out;
}

std::vector<Id> Mesh::around(Id point) const
{
    std::size_t degree = 0;
    Id start = none;
    for (Id h = points_[point].first; h != none; h = halves_[h].beside)
    {
        ++degree;
        const bool open_end = halves_[twin(h)].face == none;
        const bool start_open = start != none && halves_[twin(start)].face == none;
        if (start == none || (open_end && !start_open) || (open_end == start_open && h < start))
        {
            start = h;
        }
    }
    std::vector<Id> out;
    Id h = start;
    while (h != none && out.size() <= degree)
    {
        out.push_back(h);
        if (halves_[h].face == none)
        {
            break;
        }
        h = twin(halves_[h].prev);
        if (h == start)
        {
            break;
        }
    }
    return out.size() == degree ? out : std::vector<Id>{};
}

// Newell, in Sutherland, Sproull and Schumacker 1974: the cross products of all corners, so
// one that is out of line or out of plane does no harm.
Vec3 Mesh::area_normal(Id face) const
{
    Id h = faces_[face].half;
    const Vec3 origin = at(halves_[h].point);
    Vec3 sum{};
    for (std::uint32_t i = 0; i < faces_[face].corners; ++i)
    {
        const Id n = halves_[h].next;
        sum += math::cross(at(halves_[h].point) - origin, at(halves_[n].point) - origin);
        h = n;
    }
    return sum * 0.5;
}

Vec3 Mesh::normal(Id face) const
{
    const Vec3 n = area_normal(face);
    const Real size = math::length(n);
    return size > 0.0 ? n / size : Vec3{};
}

Vec3 Mesh::middle(Id face) const
{
    Vec3 sum{};
    for (const Id p : corners(face))
    {
        sum += at(p);
    }
    return sum / static_cast<Real>(faces_[face].corners);
}

std::string Mesh::broken_rule() const
{
    const auto bad = [](const char* what, std::size_t number) {
        return std::string{what} + " " + std::to_string(number);
    };
    if (halves_.size() != 2 * marks_.size())
    {
        return "An edge without two halves";
    }
    std::size_t alive = 0;
    std::vector<std::uint8_t> on_face(halves_.size(), 0);
    for (std::size_t f = 0; f < faces_.size(); ++f)
    {
        if (!faces_[f].alive)
        {
            if (faces_[f].half != none || faces_[f].corners != 0)
            {
                return bad("Something left of face", f);
            }
            continue;
        }
        ++alive;
        if (faces_[f].corners < 3 || faces_[f].half >= halves_.size())
        {
            return bad("Too few corners on face", f);
        }
        std::vector<Id> seen;
        Id h = faces_[f].half;
        for (std::uint32_t i = 0; i < faces_[f].corners; ++i)
        {
            if (h >= halves_.size() || halves_[h].face != f || on_face[h] != 0)
            {
                return bad("Broken loop on face", f);
            }
            on_face[h] = 1;
            const Id n = halves_[h].next;
            if (n >= halves_.size() || halves_[n].prev != h ||
                halves_[n].point != halves_[twin(h)].point)
            {
                return bad("Corners don't follow on face", f);
            }
            seen.push_back(halves_[h].point);
            h = n;
        }
        if (h != faces_[f].half)
        {
            return bad("Loop doesn't close on face", f);
        }
        std::sort(seen.begin(), seen.end());
        if (std::adjacent_find(seen.begin(), seen.end()) != seen.end())
        {
            return bad("A point twice on face", f);
        }
        if (faces_[f].partner != none && !hollow_)
        {
            return bad("A wall in a mesh that says it has none, at face", f);
        }
        if (faces_[f].partner != none &&
            (faces_[f].partner >= faces_.size() || faces_[faces_[f].partner].partner != f))
        {
            return bad("No way back from the partner of face", f);
        }
        if (faces_[f].partner != none && faces_[faces_[f].partner].corners != faces_[f].corners)
        {
            return bad("Not as many corners as on the other side of the wall: face", f);
        }
    }
    if (alive != face_count_)
    {
        return "Wrong number of faces";
    }
    std::vector<std::uint32_t> degree(points_.size(), 0);
    alive = 0;
    for (std::size_t e = 0; e < marks_.size(); ++e)
    {
        const Half& a = halves_[2 * e];
        const Half& b = halves_[2 * e + 1];
        if (a.point == none && b.point == none)
        {
            if (a.face != none || b.face != none)
            {
                return bad("Something left of edge", e);
            }
            continue;
        }
        ++alive;
        if (a.point >= points_.size() || b.point >= points_.size() || a.point == b.point ||
            !points_[a.point].alive || !points_[b.point].alive)
        {
            return bad("No two points on edge", e);
        }
        if (a.face == none && b.face == none)
        {
            return bad("No face on edge", e);
        }
        if ((a.face == none) != (on_face[2 * e] == 0) ||
            (b.face == none) != (on_face[2 * e + 1] == 0))
        {
            return bad("Not in the loop of its face: edge", e);
        }
        ++degree[a.point];
        ++degree[b.point];
    }
    if (alive != edge_count_)
    {
        return "Wrong number of edges";
    }
    alive = 0;
    for (std::size_t p = 0; p < points_.size(); ++p)
    {
        if (!points_[p].alive)
        {
            if (points_[p].first != none || degree[p] != 0)
            {
                return bad("Something left of point", p);
            }
            continue;
        }
        ++alive;
        if (!math::is_finite(points_[p].at))
        {
            return bad("Not a place: point", p);
        }
        std::vector<Id> ends;
        Id before = none;
        for (Id h = points_[p].first; h != none; h = halves_[h].beside)
        {
            if (halves_[h].point != p || halves_[h].beside_back != before ||
                ends.size() > degree[p])
            {
                return bad("Wrong list of edges at point", p);
            }
            ends.push_back(halves_[twin(h)].point);
            before = h;
        }
        if (ends.size() != degree[p] || ends.empty())
        {
            return bad("An edge missing at point", p);
        }
        std::sort(ends.begin(), ends.end());
        if (std::adjacent_find(ends.begin(), ends.end()) != ends.end())
        {
            return bad("Two edges to the same place from point", p);
        }
    }
    return alive == point_count_ ? std::string{} : "Wrong number of points";
}

void Mesh::reserve(std::size_t points, std::size_t edges, std::size_t faces)
{
    points_.reserve(points);
    halves_.reserve(2 * edges);
    marks_.reserve(edges);
    faces_.reserve(faces);
}

Real Box::size() const
{
    return std::max({high.x - low.x, high.y - low.y, high.z - low.z});
}

Box bounds(const Mesh& mesh)
{
    constexpr Real endless = std::numeric_limits<Real>::infinity();
    Box box{{endless, endless, endless}, {-endless, -endless, -endless}};
    for (const Point& p : mesh.points())
    {
        if (p.alive)
        {
            box.low = {std::min(box.low.x, p.at.x), std::min(box.low.y, p.at.y),
                       std::min(box.low.z, p.at.z)};
            box.high = {std::max(box.high.x, p.at.x), std::max(box.high.y, p.at.y),
                        std::max(box.high.z, p.at.z)};
        }
    }
    return mesh.point_count() == 0 ? Box{} : box;
}
} // namespace malloy::model
