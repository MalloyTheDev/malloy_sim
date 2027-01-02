#include "shuttle.hpp"

#include "helpers.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <string>
#include <utility>
#include <vector>

#include <malloy/math/math.hpp>

namespace model_tests
{
namespace math = malloy::math;

Shuttle make_shuttle()
{
    Shuttle out;
    Mesh mesh;
    const auto pick = [&](const std::function<bool(const Vec3&, const Vec3&)>& want) {
        std::vector<Id> faces;
        for (Id f = 0; f < mesh.faces().size(); ++f)
        {
            if (mesh.faces()[f].alive && want(mesh.middle(f), mesh.normal(f)))
            {
                faces.push_back(f);
            }
        }
        return faces;
    };
    const auto pick_points = [&](const std::function<bool(const Vec3&)>& want) {
        std::vector<Id> points;
        for (Id p = 0; p < mesh.points().size(); ++p)
        {
            if (mesh.points()[p].alive && want(mesh.at(p)))
            {
                points.push_back(p);
            }
        }
        return points;
    };
    // The edge whose ends are nearest to these places.
    const auto pick_edge = [&](const Vec3& a, const Vec3& b) {
        Id best = none;
        Real nearest = std::numeric_limits<Real>::infinity();
        for (Id e = 0; e < mesh.marks().size(); ++e)
        {
            if (mesh.edge_alive(e))
            {
                const Vec3 p = mesh.at(mesh.halves()[2 * e].point);
                const Vec3 q = mesh.at(mesh.halves()[2 * e + 1].point);
                const Real d = std::min(math::distance(p, a) + math::distance(q, b),
                                        math::distance(p, b) + math::distance(q, a));
                if (d < nearest)
                {
                    nearest = d;
                    best = e;
                }
            }
        }
        return best;
    };
    const auto take = [&](Step s) {
        const std::string problem = apply(mesh, s);
        if (!problem.empty() && out.problem.empty())
        {
            out.problem = "Step " + std::to_string(out.steps.size() + 1) + ", " +
                          tool_name(s.tool) + ": " + problem;
        }
        out.steps.push_back(std::move(s));
    };
    // With the places measured from a.
    const auto cut_ring = [&](const Vec3& a, const Vec3& b, std::vector<Real> at) {
        const Id e = pick_edge(a, b);
        if (math::distance(mesh.at(mesh.halves()[2 * e].point), a) >
            math::distance(mesh.at(mesh.halves()[2 * e + 1].point), a))
        {
            std::vector<Real> back;
            for (auto it = at.rbegin(); it != at.rend(); ++it)
            {
                back.push_back(1.0 - *it);
            }
            at = back;
        }
        std::vector<Real> numbers{static_cast<Real>(at.size())};
        numbers.insert(numbers.end(), at.begin(), at.end());
        take({Tool::RingCut, {}, {e}, {}, numbers});
    };
    using V = const Vec3&;
    const auto is = [](Real a, Real b) { return std::abs(a - b) < 1e-6; };

    // 1. A box, and its right half handed to Mirror.
    take({Tool::Box, {}, {}, {}, {5.0, 2.0, 1.2, 0.0, 0.0, 0.0}});
    take({Tool::PlaneCut, {}, {}, {}, {0, 0, 0, 0, -1, 0, 2}});

    // 2. Rings across and along.
    cut_ring({-2.5, 1, 0.6}, {2.5, 1, 0.6}, {0.16, 0.34, 0.62, 0.78});
    cut_ring({2.5, 1, -0.6}, {2.5, 1, 0.6}, {0.42});
    cut_ring({2.5, 0, 0.6}, {2.5, 1, 0.6}, {0.55});

    // 3. The body gets its section: narrower on top and below, widest at the side line.
    take({Tool::Move,
          {},
          {},
          pick_points([&](V p) { return is(p.z, 0.6) && is(p.y, 1.0); }),
          {0.0, -0.20, -0.16}});
    take({Tool::Move,
          {},
          {},
          pick_points([&](V p) { return is(p.z, 0.6) && is(p.y, 0.55); }),
          {0.0, -0.05, 0.0}});
    take({Tool::Move,
          {},
          {},
          pick_points([&](V p) { return is(p.z, -0.6) && p.y > 0.9; }),
          {0.0, -0.22, 0.06}});
    take({Tool::Move,
          {},
          {},
          pick_points([&](V p) { return p.x > 2.4 && p.z > 0.2; }),
          {0.0, 0.0, -0.26}});
    take({Tool::Move,
          {},
          {},
          pick_points([&](V p) { return p.x > 2.4 && p.z < -0.5; }),
          {0.0, 0.0, 0.06}});
    const auto front = pick([&](V c, V n) { return c.x > 2.4 && n.x > 0.9; });

    // 4. The nose.
    take({Tool::Pull, front, {}, {}, {1.0, 1, 0, 0, 2}});
    take({Tool::Size, front, {}, {}, {3.5, 0.0, -0.22, 1.0, 0.66, 0.60}});
    take({Tool::Move, front, {}, {}, {0.0, 0.0, -0.05}});
    take({Tool::Pull, front, {}, {}, {0.55, 1, 0, 0, 2}});
    take({Tool::Size, front, {}, {}, {4.05, 0.0, -0.28, 1.0, 0.50, 0.50}});

    // 5. The wing: out of the lower side, tapered and swept back, with an upright tip.
    const auto wing = pick([&](V c, V n) {
        return c.x > -1.8 && c.x < 0.7 && c.z < -0.1 && c.y > 0.8 && n.y > 0.5;
    });
    take({Tool::Inset, wing, {}, {}, {0.07, 0}});
    take({Tool::Pull, wing, {}, {}, {0.30, 0, 1, 0, 2}});
    take({Tool::Size, wing, {}, {}, {-0.9, 1.2, -0.30, 0.86, 0.02, 0.58}});
    take({Tool::Pull, wing, {}, {}, {1.65, 0, 1, 0, 2}});
    take({Tool::Size, wing, {}, {}, {-1.5, 2.8, -0.28, 0.46, 1.0, 0.68}});
    take({Tool::Move, wing, {}, {}, {-0.25, 0.0, 0.08}});
    take({Tool::Pull, wing, {}, {}, {0.24, 0, 1, 0.5, 2}});
    take({Tool::Size, wing, {}, {}, {-1.75, 3.05, -0.1, 0.92, 1.0, 1.0}});
    const auto fin = pick([&](V c, V n) { return c.y > 2.85 && n.z > 0.5; });
    take({Tool::Pull, fin, {}, {}, {0.70, -0.38, 0.12, 1.0, 2}});
    take({Tool::Size, fin, {}, {}, {-2.1, 3.1, 0.6, 0.55, 0.50, 1.0}});

    // 6. Engine and windows.
    const auto back = pick([&](V c, V n) { return c.x < -2.4 && n.x < -0.9; });
    take({Tool::Inset, back, {}, {}, {0.13, 2}});
    take({Tool::Pull, back, {}, {}, {0.16, -1, 0, 0, 2}});
    take({Tool::Inset, back, {}, {}, {0.10, 2}});
    take({Tool::Pull, back, {}, {}, {-0.34, -1, 0, 0, 2}});
    take({Tool::Paint, back, {}, {}, {2}});

    // The ring of a recess is left sharp: it is shallower than the rounding is wide.
    const auto recess = [&](const std::vector<Id>& faces, Real rim, Real depth, int material) {
        take({Tool::Inset, faces, {}, {}, {rim, 2}});
        take({Tool::Pull, faces, {}, {}, {-depth, 0, 0, 0, 2}});
        take({Tool::Paint, faces, {}, {}, {static_cast<Real>(material)}});
        std::vector<Id> edges;
        const auto add_around = [&](Id point) { // every edge of every face at a point
            for (const Id e : mesh.edges_at(point))
            {
                for (const Id h : {2 * e, 2 * e + 1})
                {
                    if (mesh.halves()[h].face != none)
                    {
                        for (const Id g : mesh.loop(mesh.halves()[h].face))
                        {
                            edges.push_back(Mesh::edge_of(g));
                        }
                    }
                }
            }
        };
        for (const Id f : faces)
        {
            for (const Id p : mesh.corners(f))
            {
                add_around(p);
            }
        }
        std::sort(edges.begin(), edges.end());
        edges.erase(std::unique(edges.begin(), edges.end()), edges.end());
        take({Tool::SetMark, {}, edges, {}, {2, 0}});
    };
    const auto top = pick([&](V c, V n) {
        return c.x > 1.4 && c.x < 2.5 && c.z > 0.3 && c.y < 0.5 && n.z > 0.75;
    });
    recess(top, 0.07, 0.03, 1);
    const auto side = pick([&](V c, V n) {
        return c.x > 0.6 && c.x < 2.5 && c.z > 0.0 && n.y > 0.5 && n.z > 0.1;
    });
    recess(side, 0.08, 0.03, 1);

    // 7. Cargo doors on top, and skids to stand on.
    const auto doors = pick([&](V c, V n) {
        return c.x > -1.8 && c.x < 0.6 && c.y < 0.5 && n.z > 0.9 && c.z > 0.5;
    });
    recess(doors, 0.06, 0.025, 0);
    const auto belly = pick([&](V c, V n) {
        return c.x > -1.8 && c.x < 1.4 && n.z < -0.9 && c.z < -0.5 && c.y < 0.5 && c.y > 0.1;
    });
    take({Tool::Inset, belly, {}, {}, {0.13, 0}});
    take({Tool::Pull, belly, {}, {}, {0.18, 0, 0, -1, 2}});
    take({Tool::Size, belly, {}, {}, {-0.2, 0.28, -0.78, 0.94, 0.80, 1.0}});

    out.stack = {{Rule::Mirror, {2, 1}, true},
                 {Rule::Round, {0.03, 3, 20.0}, true},
                 {Rule::Hollow, {0.004}, true}};
    return out;
}

Mesh half_shuttle()
{
    const Shuttle shuttle = make_shuttle();
    Replayed half = replay({}, shuttle.steps);
    if (!shuttle.problem.empty() || !half.ok())
    {
        fail("the shuttle", shuttle.problem + half.problem);
    }
    return std::move(half.mesh);
}

Mesh whole_shuttle()
{
    Made whole = evaluate(half_shuttle(), make_shuttle().stack);
    if (!whole.ok())
    {
        fail("the shuttle", whole.problem);
    }
    return std::move(whole.mesh);
}
} // namespace model_tests
