#include <malloy/model/detail/editing.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <utility>
#include <vector>

#include <malloy/math/math.hpp>

// Ring cut and plane cut.
namespace malloy::model::detail
{
std::vector<Id> hole_from(const Mesh& mesh, Id half)
{
    std::vector<Id> out;
    if (mesh.halves()[half].face != none)
    {
        return out;
    }
    Id h = half;
    do
    {
        out.push_back(mesh.halves()[h].point);
        if (out.size() > mesh.halves().size())
        {
            return {};
        }
        // Turn about the end point, through its faces, to the next open side.
        Id t = Mesh::twin(h);
        while (mesh.halves()[t].face != none)
        {
            t = Mesh::twin(mesh.halves()[t].prev);
        }
        h = t;
    } while (h != half);
    return out;
}

namespace
{
// Whether an outline goes round a point, both in one plane with this normal.
bool goes_round(const Mesh& mesh, const std::vector<Id>& outline, const Vec3& point,
                const Vec3& normal)
{
    const Vec3 size{std::abs(normal.x), std::abs(normal.y), std::abs(normal.z)};
    const auto flat = [&](const Vec3& p) {
        return size.x >= size.y && size.x >= size.z ? std::pair{p.y, p.z}
             : size.y >= size.z                     ? std::pair{p.z, p.x}
                                                    : std::pair{p.x, p.y};
    };
    const auto [x, y] = flat(point);
    bool inside = false;
    for (std::size_t i = 0; i < outline.size(); ++i)
    {
        const auto [ax, ay] = flat(mesh.at(outline[i]));
        const auto [bx, by] = flat(mesh.at(outline[(i + 1) % outline.size()]));
        if ((ay > y) != (by > y) && x < ax + (bx - ax) * (y - ay) / (by - ay))
        {
            inside = !inside;
        }
    }
    return inside;
}
} // namespace

std::string cut_by_plane(Mesh& mesh, const Vec3& point, const Vec3& normal, Real slack,
                         std::span<const Id> only)
{
    const auto height = [&](Id p) { return math::dot(mesh.at(p) - point, normal); };
    const bool all = only.empty();
    std::vector<std::uint8_t> wanted(mesh.faces().size(),
                                     all ? std::uint8_t{1} : std::uint8_t{0});
    for (const Id f : only)
    {
        wanted[f] = 1;
    }
    const std::size_t points_before = mesh.points().size();
    const std::size_t edges_before = mesh.marks().size();
    const std::size_t faces_before = mesh.faces().size();
    std::vector<std::uint8_t> on(points_before, 0);
    for (Id p = 0; p < points_before; ++p)
    {
        if (mesh.points()[p].alive && std::abs(height(p)) <= slack)
        {
            on[p] = 1;
            if (all)
            {
                mesh.move(p, mesh.at(p) - normal * height(p));
            }
        }
    }
    for (Id e = 0; e < edges_before; ++e)
    {
        if (!mesh.edge_alive(e))
        {
            continue;
        }
        const Id fa = mesh.halves()[2 * e].face;
        const Id fb = mesh.halves()[2 * e + 1].face;
        if ((fa == none || wanted[fa] == 0) && (fb == none || wanted[fb] == 0))
        {
            continue;
        }
        const Id a = mesh.halves()[2 * e].point;
        const Id b = mesh.halves()[2 * e + 1].point;
        if (on[a] != 0 || on[b] != 0)
        {
            continue;
        }
        const Real ha = height(a);
        const Real hb = height(b);
        if ((ha > 0.0) == (hb > 0.0))
        {
            continue;
        }
        if (!has_room(mesh, 1, 0))
        {
            return no_room;
        }
        const Id p = mesh.split_edge(e, ha / (ha - hb));
        mesh.move(p, mesh.at(p) - normal * height(p));
        on.push_back(1);
    }
    for (Id first = 0; first < faces_before; ++first)
    {
        if (!mesh.faces()[first].alive || wanted[first] == 0)
        {
            continue;
        }
        const Vec3 line = math::cross(mesh.normal(first), normal);
        if (!(math::length_squared(line) > 1e-20))
        {
            continue; // lies along the plane
        }
        // Points on the plane, in order along the cut. Between two that follow each other
        // the face is cut when that stretch runs through its inside.
        struct Stop
        {
            Real along{0.0};
            Id point{none};
        };
        std::vector<Stop> stops;
        const std::vector<Id> corners = mesh.corners(first);
        for (const Id p : corners)
        {
            if (on[p] != 0)
            {
                stops.push_back({math::dot(mesh.at(p), line), p});
            }
        }
        if (stops.size() < 2)
        {
            continue;
        }
        std::sort(stops.begin(), stops.end(), [](const Stop& a, const Stop& b) {
            return a.along != b.along ? a.along < b.along : a.point < b.point;
        });
        const Vec3 up = mesh.normal(first);
        const Vec3 u = math::normalize(line);
        const Vec3 v = math::cross(up, u);
        const auto inside = [&](const Vec3& q) {
            bool in = false;
            for (std::size_t i = 0; i < corners.size(); ++i)
            {
                const Vec3 a = mesh.at(corners[i]) - q;
                const Vec3 b = mesh.at(corners[(i + 1) % corners.size()]) - q;
                const Real ay = math::dot(a, v);
                const Real by = math::dot(b, v);
                if ((ay > 0.0) != (by > 0.0))
                {
                    const Real x =
                        math::dot(a, u) + (math::dot(b, u) - math::dot(a, u)) * ay / (ay - by);
                    in = x > 0.0 ? !in : in;
                }
            }
            return in;
        };
        for (std::size_t i = 0; i + 1 < stops.size(); ++i)
        {
            const Id p = stops[i].point;
            const Id q = stops[i + 1].point;
            if (mesh.find(p, q) != none ||
                !inside((mesh.at(p) + mesh.at(q)) * 0.5 + v * (slack * 1e-3)))
            {
                continue;
            }
            for (Id h = mesh.points()[p].first; h != none; h = mesh.halves()[h].beside)
            {
                const Id f = mesh.halves()[h].face;
                if (f == none || (f != first && f < faces_before))
                {
                    continue;
                }
                const auto c = mesh.corners(f);
                if (std::find(c.begin(), c.end(), q) != c.end())
                {
                    if (!has_room(mesh, 1, 1))
                    {
                        return no_room;
                    }
                    mesh.split_face(f, p, q);
                    break;
                }
            }
        }
    }
    return {};
}

std::string ring_cut(Mesh& mesh, const Step& step)
{
    if (step.edges.size() != 1)
    {
        return "Point at one edge.";
    }
    const auto cuts = static_cast<std::size_t>(step.numbers[0]);
    std::vector<Real> where(step.numbers.begin() + 1,
                            step.numbers.begin() + 1 + static_cast<std::ptrdiff_t>(cuts));
    for (std::size_t i = 0; i < where.size(); ++i)
    {
        if (!(where[i] > 0.0 && where[i] < 1.0) || (i > 0 && !(where[i] > where[i - 1])))
        {
            return "The cuts have to be in order, between the two ends of the edge.";
        }
    }
    // From a half-edge to the one across the face beside it, turned to run the same way. The
    // rail is all of those in a row, with the chosen edge among them.
    const auto across = [&](Id h) -> Id {
        const Id f = mesh.halves()[h].face;
        return f == none || mesh.faces()[f].corners != 4
                 ? none
                 : Mesh::twin(mesh.halves()[mesh.halves()[h].next].next);
    };
    const Id first = 2 * step.edges[0];
    std::vector<Id> rail{first};
    std::vector<std::uint8_t> used(mesh.faces().size(), 0);
    bool closed = false;
    for (Id h = across(first); h != none; h = across(h))
    {
        // The face just crossed.
        const Id f = mesh.halves()[Mesh::twin(h)].face;
        if (used[f] != 0)
        {
            return "The ring crosses itself.";
        }
        used[f] = 1;
        if (h == first)
        {
            closed = true;
            break;
        }
        rail.push_back(h);
    }
    if (!closed)
    {
        std::vector<Id> back;
        for (Id t = across(Mesh::twin(first)); t != none; t = across(t))
        {
            const Id f = mesh.halves()[Mesh::twin(t)].face;
            if (used[f] != 0)
            {
                return "The ring crosses itself.";
            }
            used[f] = 1;
            back.push_back(Mesh::twin(t));
        }
        std::reverse(back.begin(), back.end());
        rail.insert(rail.begin(), back.begin(), back.end());
    }
    if (rail.size() < 2)
    {
        return "No face with four corners next to this edge, so a ring can't start here.";
    }
    std::vector<Id> seen;
    for (const Id h : rail)
    {
        seen.push_back(Mesh::edge_of(h));
    }
    std::sort(seen.begin(), seen.end());
    if (std::adjacent_find(seen.begin(), seen.end()) != seen.end())
    {
        return "The ring crosses itself.";
    }
    const std::size_t between = closed ? rail.size() : rail.size() - 1; // faces to be cut
    if (!has_room(mesh, cuts * (rail.size() + between), cuts * between))
    {
        return no_room;
    }
    std::vector<std::vector<Id>> made(rail.size()); // points along each rail, from its start
    for (std::size_t i = 0; i < rail.size(); ++i)
    {
        const Id a = mesh.halves()[rail[i]].point;
        const Id b = mesh.halves()[Mesh::twin(rail[i])].point;
        const Vec3 from = mesh.at(a);
        const Vec3 along = mesh.at(b) - from;
        const bool forward = (rail[i] & 1U) == 0;
        Id edge = Mesh::edge_of(rail[i]);
        std::vector<Id> points;
        for (std::size_t c = 0; c < cuts; ++c)
        {
            const Real t = where[forward ? c : cuts - 1 - c];
            const Id p = mesh.split_edge(edge, 0.5);
            mesh.move(p, from + along * t);
            points.push_back(p);
            edge = Mesh::edge_of(mesh.find(p, forward ? b : a));
        }
        if (!forward)
        {
            std::reverse(points.begin(), points.end());
        }
        made[i] = std::move(points);
    }
    for (std::size_t i = 0; i < between; ++i)
    {
        const auto& p = made[i];
        const auto& q = made[(i + 1) % rail.size()];
        for (std::size_t c = 0; c < cuts; ++c)
        {
            // What is left of the face holds both points. One of its halves is done after each
            // cut.
            Id face = none;
            for (Id h = mesh.points()[p[c]].first; h != none; h = mesh.halves()[h].beside)
            {
                const Id f = mesh.halves()[h].face;
                if (f != none)
                {
                    const auto corners = mesh.corners(f);
                    if (std::find(corners.begin(), corners.end(), q[c]) != corners.end())
                    {
                        face = face == none || f < face ? f : face;
                    }
                }
            }
            if (face != none)
            {
                mesh.split_face(face, p[c], q[c]);
            }
        }
    }
    return {};
}

std::string plane_cut(Mesh& mesh, const Step& step)
{
    const Vec3 normal = math::normalize(three(step, 3));
    // The same plane, by its place nearest to the model. Distances from one far away would be
    // rounded by more than the slack.
    const Box box = bounds(mesh);
    const Vec3 middle = (box.low + box.high) * 0.5;
    const Vec3 point = middle - normal * math::dot(middle - three(step, 0), normal);
    const Real slack = flat_slack(mesh);
    Mesh work = mesh;
    const std::string problem = cut_by_plane(work, point, normal, slack, step.faces);
    if (!problem.empty())
    {
        return problem;
    }
    if (step.numbers[6] != 0.0)
    {
        if (!step.faces.empty())
        {
            return "Choose no faces to cut a piece off.";
        }
        std::vector<std::uint8_t> was_open(work.marks().size(), 0);
        for (std::size_t e = 0; e < was_open.size(); ++e)
        {
            was_open[e] =
                work.edge_alive(static_cast<Id>(e)) &&
                (work.halves()[2 * e].face == none || work.halves()[2 * e + 1].face == none);
        }
        for (Id f = 0; f < work.faces().size(); ++f)
        {
            if (!work.faces()[f].alive)
            {
                continue;
            }
            bool front = false;
            bool flat = true;
            for (const Id p : work.corners(f))
            {
                const Real d = math::dot(work.at(p) - point, normal);
                front = front || d > slack;
                flat = flat && std::abs(d) <= slack;
            }
            if (front || (flat && math::dot(work.normal(f), normal) < 0.0))
            {
                work.remove_face(f);
            }
        }
        if (work.face_count() == 0)
        {
            return "The cut would take everything away.";
        }
        std::vector<std::vector<Id>> closed;
        for (Id e = 0; e < work.marks().size() && step.numbers[6] != 2.0; ++e)
        {
            if (!work.edge_alive(e) || was_open[e] != 0)
            {
                continue;
            }
            for (const Id h : {2 * e, 2 * e + 1})
            {
                if (work.halves()[h].face == none)
                {
                    if (work.hollow())
                    {
                        return "This model is hollow, so one face would not close the cut. Cut it "
                               "before Hollow.";
                    }
                    const auto hole = hole_from(work, h);
                    if (hole.size() > max_corners)
                    {
                        return too_many_corners;
                    }
                    const Id beside = work.halves()[Mesh::twin(h)].face;
                    if (hole.empty() ||
                        work.add_face(hole, work.faces()[beside].material) == none)
                    {
                        return "The cut leaves a hole that can't be closed with one face.";
                    }
                    closed.push_back(hole);
                }
            }
        }
        for (const auto& outline : closed)
        {
            for (const auto& other : closed)
            {
                if (&outline != &other && goes_round(work, outline, work.at(other[0]), normal))
                {
                    return "The cut goes through a tunnel, so what it opens is a ring, and a face "
                           "can't have a hole. Cut it before the tunnel is made.";
                }
            }
        }
    }
    mesh = std::move(work);
    return {};
}
} // namespace malloy::model::detail
