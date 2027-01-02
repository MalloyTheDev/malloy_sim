#include <malloy/model/detail/editing.hpp>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <map>
#include <string>
#include <utility>
#include <vector>

#include <malloy/math/math.hpp>

// Points and faces that become one.
namespace malloy::model::detail
{
std::string join_points(Mesh& mesh, const Step& step)
{
    const std::vector<Id> points = chosen_points(mesh, step);
    if (points.size() < 2)
    {
        return "Choose two or more points to join.";
    }
    Vec3 to{};
    for (const Id p : points)
    {
        to += mesh.at(p) / static_cast<Real>(points.size());
    }
    to = step.numbers[3] != 0.0 ? three(step, 0) : to;
    Mesh work = mesh;
    std::vector<Id> faces;
    for (const Id p : points)
    {
        for (Id h = work.points()[p].first; h != none; h = work.halves()[h].beside)
        {
            if (work.halves()[h].face != none)
            {
                faces.push_back(work.halves()[h].face);
            }
        }
    }
    std::sort(faces.begin(), faces.end());
    faces.erase(std::unique(faces.begin(), faces.end()), faces.end());
    const Id keep = points.front();
    work.move(keep, to);
    std::vector<std::vector<Id>> loops;
    for (const Id f : faces)
    {
        std::vector<Id> loop;
        for (const Id p : work.corners(f))
        {
            const Id q = std::binary_search(points.begin(), points.end(), p) ? keep : p;
            if (loop.empty() || loop.back() != q)
            {
                loop.push_back(q);
            }
        }
        while (loop.size() > 1 && loop.front() == loop.back())
        {
            loop.pop_back();
        }
        loops.push_back(std::move(loop));
    }
    const std::vector<Id> old = edges_of(work, faces);
    if (!has_room(work, old.size(), 0))
    {
        return no_room;
    }
    std::map<std::pair<Id, Id>, Mark> marks;
    for (const Id e : old)
    {
        const auto end = [&](Id h) {
            const Id p = work.halves()[h].point;
            return std::binary_search(points.begin(), points.end(), p) ? keep : p;
        };
        const Id a = end(2 * e);
        const Id b = end(2 * e + 1);
        if (a != b)
        {
            marks.try_emplace({std::min(a, b), std::max(a, b)}, work.marks()[e]);
        }
    }
    for (const Id f : faces)
    {
        work.detach(f);
    }
    std::vector<Id> gone;
    for (std::size_t i = 0; i < faces.size(); ++i)
    {
        if (loops[i].size() < 3)
        {
            gone.push_back(faces[i]);
        }
        else if (!work.attach(faces[i], loops[i]))
        {
            return "Joining these would put three faces on one edge.";
        }
    }
    for (const auto& [ends, mark] : marks)
    {
        const Id h = work.find(ends.first, ends.second);
        if (h != none)
        {
            work.set_mark(Mesh::edge_of(h), mark);
        }
    }
    // A face that shrank to nothing has no edges left to clear up after it.
    for (const Id f : gone)
    {
        work.remove_face(f);
    }
    work.tidy(old);
    if (work.face_count() == 0)
    {
        return "Joining these would leave nothing.";
    }
    if (!work.is_sound())
    {
        return "Joining these would leave a loose point.";
    }
    mesh = std::move(work);
    return {};
}

std::string bridge(Mesh& mesh, const Step& step)
{
    if (step.faces.size() != 2 || step.faces[0] == step.faces[1])
    {
        return "Choose the two faces to join.";
    }
    const std::vector<Id> a = mesh.corners(step.faces[0]);
    std::vector<Id> b = mesh.corners(step.faces[1]);
    if (a.size() != b.size())
    {
        return "Both faces need the same number of corners.";
    }
    std::reverse(b.begin(), b.end()); // now both run the same way round the tunnel
    for (const Id p : a)
    {
        if (std::find(b.begin(), b.end(), p) != b.end())
        {
            return "The two faces touch each other.";
        }
    }
    std::size_t best = 0;
    Real shortest = -1.0;
    // The pairing that needs the shortest edges.
    for (std::size_t turn = 0; turn < b.size(); ++turn)
    {
        Real sum = 0.0;
        for (std::size_t i = 0; i < a.size(); ++i)
        {
            sum += math::distance(mesh.at(a[i]), mesh.at(b[(i + turn) % b.size()]));
        }
        if (shortest < 0.0 || sum < shortest * (1.0 - 1e-12))
        {
            shortest = sum;
            best = turn;
        }
    }
    if (!has_room(mesh, 2 * a.size(), a.size()))
    {
        return no_room;
    }
    Mesh work = mesh;
    const std::uint8_t material = work.faces()[step.faces[0]].material;
    const std::vector<Id> old = edges_of(work, step.faces);
    work.detach(step.faces[0]);
    work.detach(step.faces[1]);
    for (std::size_t i = 0; i < a.size(); ++i)
    {
        const std::size_t j = (i + 1) % a.size();
        if (work.add_face(
                std::array{a[i], a[j], b[(j + best) % b.size()], b[(i + best) % b.size()]},
                material) == none)
        {
            return "There is an edge between these two faces already.";
        }
    }
    work.remove_face(step.faces[0]);
    work.remove_face(step.faces[1]);
    work.tidy(old);
    mesh = std::move(work);
    return {};
}
} // namespace malloy::model::detail
