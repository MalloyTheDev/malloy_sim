#include <malloy/model/steps.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <utility>
#include <vector>

#include <malloy/math/math.hpp>
#include <malloy/model/detail/editing.hpp>

namespace malloy::model
{
namespace detail
{
std::vector<Id> chosen_points(const Mesh& mesh, const Step& step)
{
    std::vector<Id> out = step.points;
    for (const Id e : step.edges)
    {
        out.push_back(mesh.halves()[2 * e].point);
        out.push_back(mesh.halves()[2 * e + 1].point);
    }
    for (const Id f : step.faces)
    {
        const std::vector<Id> corners = mesh.corners(f);
        out.insert(out.end(), corners.begin(), corners.end());
    }
    std::sort(out.begin(), out.end());
    out.erase(std::unique(out.begin(), out.end()), out.end());
    return out;
}

std::vector<Id> edges_of(const Mesh& mesh, std::span<const Id> faces)
{
    std::vector<Id> out;
    for (const Id f : faces)
    {
        for (const Id h : mesh.loop(f))
        {
            out.push_back(Mesh::edge_of(h));
        }
    }
    std::sort(out.begin(), out.end());
    out.erase(std::unique(out.begin(), out.end()), out.end());
    return out;
}
} // namespace detail

namespace
{
using namespace detail;

// What a tool is called, and what has to be in its step.
struct Kind
{
    const char* name;
    std::size_t numbers; // for RingCut, without the places
    bool faces;          // which lists it reads
    bool edges;
    bool points;
};

constexpr std::array<Kind, tool_count> kinds{{
    {"Box", 6, false, false, false},
    {"Cylinder", 6, false, false, false},
    {"Ball", 6, false, false, false},
    {"Move", 3, true, true, true},
    {"Turn", 7, true, true, true},
    {"Size", 6, true, true, true},
    {"Pull", 5, true, false, false},
    {"Inset", 2, true, false, false},
    {"Ring cut", 1, false, true, false},
    {"Plane cut", 7, true, false, false},
    {"Round edges", 2, false, true, false},
    {"Join points", 4, true, true, true},
    {"Bridge", 0, true, false, false},
    {"Delete", 0, true, false, false},
    {"Fill", 0, false, true, false},
    {"Paint", 1, true, false, false},
    {"Mark", 2, false, true, false},
    {"Set distance", 1, true, false, false},
}};

bool is_known(Tool tool)
{
    return static_cast<std::size_t>(tool) < kinds.size();
}

bool has_twice(std::vector<Id> numbers)
{
    std::sort(numbers.begin(), numbers.end());
    return std::adjacent_find(numbers.begin(), numbers.end()) != numbers.end();
}

bool is_direction(const Vec3& v)
{
    return math::length(v) >= min_direction;
}

// What is wrong with a step before its tool is asked, empty when nothing is. Whole numbers
// are checked here, so that a tool can cast them.
std::string judge(const Mesh& mesh, const Step& step)
{
    if (!is_known(step.tool))
    {
        return "An unknown tool.";
    }
    const Kind& kind = kinds[static_cast<std::size_t>(step.tool)];
    const std::vector<Real>& n = step.numbers;
    if (step.tool == Tool::RingCut)
    {
        if (n.empty() || !is_whole(n[0], 1, max_cuts) ||
            n.size() != 1 + static_cast<std::size_t>(n[0]))
        {
            return "From 1 to 6 cuts, each with its place.";
        }
    }
    else if (n.size() != kind.numbers)
    {
        return std::string{kind.name} + " takes " + std::to_string(kind.numbers) +
               " numbers, and this step has " + std::to_string(n.size()) + ".";
    }
    if (!std::all_of(n.begin(), n.end(), is_number))
    {
        return "Every number has to be finite and at most a billion.";
    }
    if ((!kind.faces && !step.faces.empty()) || (!kind.edges && !step.edges.empty()) ||
        (!kind.points && !step.points.empty()))
    {
        return std::string{kind.name} + " has no use for some of what is chosen.";
    }
    if (!std::all_of(step.faces.begin(), step.faces.end(),
                     [&](Id f) { return mesh.face_alive(f); }) ||
        !std::all_of(step.edges.begin(), step.edges.end(),
                     [&](Id e) { return mesh.edge_alive(e); }) ||
        !std::all_of(step.points.begin(), step.points.end(),
                     [&](Id p) { return mesh.point_alive(p); }))
    {
        return "This step names something that isn't there.";
    }
    if (has_twice(step.faces) || has_twice(step.edges) || has_twice(step.points))
    {
        return "This step names the same thing twice.";
    }
    constexpr const char* no_plane =
        "The middle plane is 0 for none, 1 for x, 2 for y or 3 for z.";
    switch (step.tool)
    {
    case Tool::Turn:
        return is_direction(three(step, 3)) ? std::string{} : "A turn needs an axis.";
    case Tool::Pull:
    {
        const Vec3 along = three(step, 1);
        const bool straight_out = along.x == 0.0 && along.y == 0.0 && along.z == 0.0;
        if (!straight_out && !is_direction(along))
        {
            return "That direction is too short to tell where it points.";
        }
        return is_whole(n[4], 0, 3) ? std::string{} : no_plane;
    }
    case Tool::Inset: return is_whole(n[1], 0, 3) ? std::string{} : no_plane;
    case Tool::PlaneCut:
        if (!is_direction(three(step, 3)))
        {
            return "A cut needs a direction.";
        }
        return is_whole(n[6], 0, 2)
                 ? std::string{}
                 : "What is in front stays with 0, goes with 1, and goes and "
                   "leaves the hole open with 2.";
    case Tool::Round:
        return is_whole(n[1], 1, max_round_steps) ? std::string{} : "From 1 to 32 steps.";
    case Tool::Join:
        return is_whole(n[3], 0, 1) ? std::string{}
                                    : "The last number is 1 to join at the place given, or 0.";
    case Tool::Paint:
        return is_whole(n[0], 0, 255) ? std::string{} : "Materials have the numbers 0 to 255.";
    case Tool::SetMark:
        return is_whole(n[0], 0, 2) && is_whole(n[1], 0, 1)
                 ? std::string{}
                 : "A mark is 0, 1 or 2 for rounding, and 0 or 1 for sharp.";
    default: return {};
    }
}

std::string move_points(Mesh& mesh, const Step& step)
{
    const std::vector<Id> points = chosen_points(mesh, step);
    if (points.empty())
    {
        return "Choose something to move first.";
    }
    std::vector<Vec3> places;
    for (const Id p : points)
    {
        places.push_back(mesh.at(p));
    }
    if (step.tool == Tool::Move)
    {
        for (Vec3& v : places)
        {
            v += three(step, 0);
        }
    }
    else if (step.tool == Tool::Size)
    {
        const Vec3 c = three(step, 0);
        const Vec3 f = three(step, 3);
        if (!(f.x > 0.0 && f.y > 0.0 && f.z > 0.0))
        {
            return "A size change has to be above 0. Use Mirror to turn something over.";
        }
        for (Vec3& v : places)
        {
            v = Vec3{c.x + (v.x - c.x) * f.x, c.y + (v.y - c.y) * f.y, c.z + (v.z - c.z) * f.z};
        }
    }
    else
    {
        // Rodrigues 1840: about a unit axis k, d goes to
        // d cos a + (k x d) sin a + k (k . d) (1 - cos a).
        const Vec3 c = three(step, 0);
        const Vec3 k = math::normalize(three(step, 3));
        const Real a = step.numbers[6] * pi / 180.0;
        for (Vec3& v : places)
        {
            const Vec3 d = v - c;
            v = c + d * std::cos(a) + math::cross(k, d) * std::sin(a) +
                k * (math::dot(k, d) * (1.0 - std::cos(a)));
        }
    }
    if (!std::all_of(places.begin(), places.end(), in_reach))
    {
        return out_of_reach;
    }
    for (std::size_t i = 0; i < points.size(); ++i)
    {
        mesh.move(points[i], places[i]);
    }
    return {};
}

std::string round_chosen(Mesh& mesh, const Step& step)
{
    Mesh work = mesh;
    std::string problem =
        round_edges(work, step.edges, step.numbers[0], static_cast<int>(step.numbers[1]));
    if (problem.empty())
    {
        mesh = std::move(work);
    }
    return problem;
}

std::string remove_faces(Mesh& mesh, const Step& step)
{
    if (step.faces.empty())
    {
        return "Choose the faces to delete.";
    }
    if (step.faces.size() >= mesh.face_count())
    {
        return "That is the whole model. Delete the object instead.";
    }
    for (const Id f : step.faces)
    {
        mesh.remove_face(f);
    }
    return {};
}

// With one face, as flat or as bent as the hole is.
std::string fill(Mesh& mesh, const Step& step)
{
    if (step.edges.size() != 1)
    {
        return "Point at one edge of the hole.";
    }
    const Id first = 2 * step.edges[0];
    const Id h = mesh.halves()[first].face == none ? first : Mesh::twin(first);
    if (mesh.halves()[h].face != none)
    {
        return "This edge has a face on both sides, so there is no hole.";
    }
    const std::vector<Id> hole = hole_from(mesh, h);
    if (hole.size() > max_corners)
    {
        return too_many_corners;
    }
    if (!has_room(mesh, 0, 1))
    {
        return no_room;
    }
    const std::uint8_t material = mesh.faces()[mesh.halves()[Mesh::twin(h)].face].material;
    return hole.empty() || mesh.add_face(hole, material) == none
             ? "This hole touches itself. Join or delete something first."
             : std::string{};
}

std::string between(Mesh& mesh, const Step& step)
{
    if (step.faces.size() != 2)
    {
        return "Choose the two faces to measure between.";
    }
    const Vec3 n = mesh.normal(step.faces[0]);
    if (std::abs(math::dot(n, mesh.normal(step.faces[1]))) < 1.0 - 1e-9)
    {
        return "These two faces are not parallel, so the distance between them changes from "
               "place to place.";
    }
    const Real now = math::dot(mesh.middle(step.faces[1]) - mesh.middle(step.faces[0]), n);
    if (!(step.numbers[0] > 0.0))
    {
        return "The distance has to be above 0.";
    }
    if (now == 0.0)
    {
        return "These two faces lie in one plane, so there is no telling which way to go.";
    }
    const Real want = now > 0.0 ? step.numbers[0] : -step.numbers[0];
    const std::vector<Id> corners = mesh.corners(step.faces[1]);
    if (!std::all_of(corners.begin(), corners.end(),
                     [&](Id p) { return in_reach(mesh.at(p) + n * (want - now)); }))
    {
        return out_of_reach;
    }
    for (const Id p : corners)
    {
        mesh.move(p, mesh.at(p) + n * (want - now));
    }
    return {};
}

// What hangs on what, without where it is.
bool same_ties(const Mesh& a, const Mesh& b)
{
    return std::equal(a.points().begin(), a.points().end(), b.points().begin(),
                      b.points().end(),
                      [](const Point& p, const Point& q) { return p.alive == q.alive; }) &&
           std::equal(a.halves().begin(), a.halves().end(), b.halves().begin(),
                      b.halves().end(), [](const Half& p, const Half& q) {
                          return p.point == q.point && p.next == q.next && p.face == q.face;
                      });
}
} // namespace

const char* tool_name(Tool tool)
{
    return is_known(tool) ? kinds[static_cast<std::size_t>(tool)].name : "Unknown";
}

std::string apply(Mesh& mesh, const Step& step)
{
    std::string problem = judge(mesh, step);
    if (!problem.empty())
    {
        return problem;
    }
    switch (step.tool)
    {
    case Tool::Box:
    case Tool::Cylinder:
    case Tool::Ball: return add_shape(mesh, step);
    case Tool::Move:
    case Tool::Turn:
    case Tool::Size: return move_points(mesh, step);
    case Tool::Pull: return pull(mesh, step);
    case Tool::Inset: return inset(mesh, step);
    case Tool::RingCut: return ring_cut(mesh, step);
    case Tool::PlaneCut: return plane_cut(mesh, step);
    case Tool::Round: return round_chosen(mesh, step);
    case Tool::Join: return join_points(mesh, step);
    case Tool::Bridge: return bridge(mesh, step);
    case Tool::Delete: return remove_faces(mesh, step);
    case Tool::Fill: return fill(mesh, step);
    case Tool::Paint:
        for (const Id f : step.faces)
        {
            mesh.set_material(f, static_cast<std::uint8_t>(step.numbers[0]));
        }
        return {};
    case Tool::SetMark:
        for (const Id e : step.edges)
        {
            mesh.set_mark(e, {static_cast<RoundMark>(static_cast<int>(step.numbers[0])),
                              step.numbers[1] != 0.0});
        }
        return {};
    case Tool::Between: return between(mesh, step);
    }
    return "An unknown tool.";
}

Replayed replay(const Mesh& start, std::span<const Step> steps)
{
    Replayed out{start, 0, {}};
    for (const Step& step : steps)
    {
        out.problem = apply(out.mesh, step);
        if (!out.ok())
        {
            break;
        }
        ++out.done;
    }
    return out;
}

std::string check_new_size(const Mesh& start, std::span<const Step> steps, std::size_t which,
                           std::span<const Real> numbers)
{
    if (which >= steps.size() || numbers.size() != steps[which].numbers.size())
    {
        return "There is no such step to change.";
    }
    Replayed was = replay(start, steps.first(which));
    Mesh now = was.mesh;
    Step changed = steps[which];
    changed.numbers.assign(numbers.begin(), numbers.end());
    for (std::size_t i = which; i < steps.size() && was.ok(); ++i)
    {
        was.problem = apply(was.mesh, steps[i]);
        if (!was.ok())
        {
            break;
        }
        const std::string problem = apply(now, i == which ? changed : steps[i]);
        if (!problem.empty())
        {
            return (i == which ? "This step can't have that size: "
                               : "With that size, a later step can't be done: ") +
                   problem;
        }
        if (!same_ties(was.mesh, now))
        {
            return "With that size, the steps would make other faces than before, and later "
                   "steps could hit the wrong ones.";
        }
    }
    return was.ok() ? std::string{} : "The steps can't be done as they are: " + was.problem;
}
} // namespace malloy::model
