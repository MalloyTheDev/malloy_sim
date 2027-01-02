#include "helpers.hpp"

#include <test_check.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <iostream>
#include <random>
#include <string>
#include <utility>
#include <vector>

#include <malloy/math/math.hpp>

// A mass that is called known has to count every place once, also where edges meet edges
// exactly, and where sides lie in one plane.
namespace
{
using namespace model_tests;
using Whole = std::array<int, 3>;

Whole less(const Whole& a, const Whole& b)
{
    return {a[0] - b[0], a[1] - b[1], a[2] - b[2]};
}

Whole across(const Whole& a, const Whole& b)
{
    return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
}

int along(const Whole& a, const Whole& b)
{
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

// A tetrahedron, a slanted box or a wedge with its corners on whole numbers.
struct Solid
{
    std::vector<Whole> points;
    std::vector<std::vector<std::size_t>> faces;
};

Solid any_solid(std::mt19937& dice, unsigned grid)
{
    const auto any = [&] {
        const int x = static_cast<int>(dice() % grid);
        const int y = static_cast<int>(dice() % grid);
        const int z = static_cast<int>(dice() % grid);
        return Whole{x, y, z};
    };
    for (;;)
    {
        const unsigned kind = static_cast<unsigned>(dice() % 3U);
        const Whole o = any();
        Whole a = less(any(), o);
        Whole b = less(any(), o);
        const Whole c = less(any(), o);
        const int turn = along(across(a, b), c);
        if (turn == 0)
        {
            continue;
        }
        if (turn < 0)
        {
            std::swap(a, b);
        }
        const auto at = [&](int i, int j, int k) {
            return Whole{o[0] + i * a[0] + j * b[0] + k * c[0],
                         o[1] + i * a[1] + j * b[1] + k * c[1],
                         o[2] + i * a[2] + j * b[2] + k * c[2]};
        };
        if (kind == 0)
        {
            return {{at(0, 0, 0), at(1, 0, 0), at(0, 1, 0), at(0, 0, 1)},
                    {{0, 2, 1}, {0, 1, 3}, {1, 2, 3}, {2, 0, 3}}};
        }
        if (kind == 1)
        {
            return {{at(0, 0, 0), at(1, 0, 0), at(0, 1, 0), at(1, 1, 0), at(0, 0, 1),
                     at(1, 0, 1), at(0, 1, 1), at(1, 1, 1)},
                    {{0, 4, 6, 2}, {1, 3, 7, 5}, {0, 1, 5, 4}, {2, 6, 7, 3}, {0, 2, 3, 1},
                     {4, 5, 7, 6}}};
        }
        return {{at(0, 0, 0), at(1, 0, 0), at(0, 1, 0), at(0, 0, 1), at(1, 0, 1), at(0, 1, 1)},
                {{0, 2, 1}, {3, 4, 5}, {0, 1, 4, 3}, {1, 2, 5, 4}, {2, 0, 3, 5}}};
    }
}

// Two convex solids are apart when one of the directions below separates them: the normals of
// their faces and the products of their edges. In whole numbers, so without rounding.
bool are_apart(const Solid& a, const Solid& b)
{
    std::vector<Whole> ways;
    std::array<std::vector<Whole>, 2> edges;
    for (std::size_t s = 0; s < 2; ++s)
    {
        const Solid& solid = s == 0 ? a : b;
        for (const auto& face : solid.faces)
        {
            ways.push_back(across(less(solid.points[face[1]], solid.points[face[0]]),
                                  less(solid.points[face[2]], solid.points[face[0]])));
            for (std::size_t i = 0; i < face.size(); ++i)
            {
                edges[s].push_back(less(solid.points[face[(i + 1) % face.size()]],
                                        solid.points[face[i]]));
            }
        }
    }
    for (const Whole& u : edges[0])
    {
        for (const Whole& v : edges[1])
        {
            ways.push_back(across(u, v));
        }
    }
    return std::any_of(ways.begin(), ways.end(), [&](const Whole& way) {
        const auto compare = [&](const Whole& p, const Whole& q) {
            return along(way, p) < along(way, q);
        };
        const auto [a_low, a_high] = std::minmax_element(a.points.begin(), a.points.end(), compare);
        const auto [b_low, b_high] = std::minmax_element(b.points.begin(), b.points.end(), compare);
        return along(way, way) != 0 && (along(way, *a_high) <= along(way, *b_low) ||
                                        along(way, *b_high) <= along(way, *a_low));
    });
}

void put(Mesh& mesh, const Solid& solid)
{
    std::vector<Id> ids;
    for (const Whole& p : solid.points)
    {
        ids.push_back(mesh.add_point({static_cast<Real>(p[0]), static_cast<Real>(p[1]),
                                      static_cast<Real>(p[2])}));
    }
    for (const auto& face : solid.faces)
    {
        std::vector<Id> ring;
        for (const std::size_t corner : face)
        {
            ring.push_back(ids[corner]);
        }
        mesh.add_face(ring);
    }
}

// About one pair in two thousand on the coarsest grid meets only at edges and overlaps.
int solids_on_a_grid()
{
    std::mt19937 dice(3);
    int called_known = 0;
    for (const unsigned grid : {3U, 4U, 6U})
    {
        for (int i = 0; i < (grid == 3U ? 5000 : 2000); ++i)
        {
            const Solid a = any_solid(dice, grid);
            const Solid b = any_solid(dice, grid);
            Mesh mesh;
            put(mesh, a);
            put(mesh, b);
            const bool known = look_for_trouble(mesh).mass_known();
            called_known += known ? 1 : 0;
            MALLOY_CHECK_TRUE(known == are_apart(a, b));
        }
    }
    MALLOY_CHECK_TRUE(called_known > 1000);
    return 0;
}

// What two triangles do doesn't depend on which comes first, where each begins or which way
// it runs.
int triangles_in_every_order()
{
    std::mt19937 dice(11);
    const auto any = [&] { return static_cast<Real>(dice() % 4U); };
    int crossing = 0;
    for (int i = 0; i < 600; ++i)
    {
        Triangles two;
        for (int p = 0; p < 6; ++p)
        {
            const Real x = any();
            const Real y = any();
            two.points.push_back({x, y, any()});
        }
        two.face = {0, 1};
        constexpr std::array<std::array<std::size_t, 3>, 6> orders{
            {{0, 1, 2}, {1, 2, 0}, {2, 0, 1}, {0, 2, 1}, {2, 1, 0}, {1, 0, 2}}};
        int found = 0;
        for (const auto& a : orders)
        {
            for (const auto& b : orders)
            {
                two.triangles = {{a[0], a[1], a[2]}, {3 + b[0], 3 + b[1], 3 + b[2]}};
                found += Tree{two}.meetings(1).crossing.empty() ? 0 : 1;
            }
        }
        MALLOY_CHECK_TRUE(found == 0 || found == 36);
        crossing += found / 36;
    }
    MALLOY_CHECK_TRUE(crossing > 30 && crossing < 300);
    // By hand: through the middle, along an edge, and with a corner on the plane.
    Triangles pair;
    pair.points = {{0, 0, 0}, {4, 0, 0}, {0, 4, 0}, {1, 1, -1}, {1, 1, 1}, {3, 3, 0}};
    pair.triangles = {{0, 1, 2}, {3, 4, 5}};
    pair.face = {0, 1};
    MALLOY_CHECK_TRUE(Tree{pair}.meetings(1).crossing.size() == 1);
    pair.points[3] = {1, 0, -1};
    pair.points[4] = {1, 0, 1};
    pair.points[5] = {1, -1, 0};
    MALLOY_CHECK_TRUE(Tree{pair}.meetings(1).crossing.empty());
    pair.points[3] = {1, 1, 0};
    pair.points[4] = {1, 1, 1};
    pair.points[5] = {2, 1, 1};
    MALLOY_CHECK_TRUE(Tree{pair}.meetings(1).crossing.empty());
    return 0;
}

// Two boxes that overlap with their sides in the same planes cross nowhere. In a large model
// only a sample of the triangles is asked about, and theirs have to be among them.
int sides_in_one_plane()
{
    Mesh mesh;
    act(mesh, {Tool::Ball, {}, {}, {}, {1, 213, 255, 5, 0, 0}});
    act(mesh, {Tool::Box, {}, {}, {}, {1, 1, 1, 0, 0, 0}});
    act(mesh, {Tool::Box, {}, {}, {}, {1, 1, 1, 0, 0, 0.8}});
    const Trouble trouble = look_for_trouble(mesh);
    MALLOY_CHECK_TRUE(trouble.crossing.empty() && !trouble.doubled.empty());
    return 0;
}

// What is changed after Hollow: walls of one material keep it, and those of several either
// keep their pieces or have no known mass. Never that of something else.
int walls_that_are_changed()
{
    const Real t = 0.05;
    for (const bool all_steel : {true, false})
    {
        Mesh painted = box(1, 2, 3);
        const std::vector<Id> faces = all_steel ? all_faces(painted) : facing(painted, {0, 0, 1});
        act(painted, {Tool::Paint, faces, {}, {}, {2}});
        const Mesh hull = made_with(painted, {Rule::Hollow, {t}, true});
        const Weight before = weight_of(hull);
        MALLOY_CHECK_TRUE(before.known);

        std::vector<Mesh> changed;
        for (const Modifier& m : {Modifier{Rule::Mirror, {1, 1}, true},
                                  Modifier{Rule::Round, {0.01, 2, 30}, true},
                                  Modifier{Rule::Repeat, {2, 4, 0, 0}, true},
                                  Modifier{Rule::Smooth, {1}, true}})
        {
            changed.push_back(made_with(hull, m));
        }
        Mesh step = hull;
        act(step, {Tool::Round, {}, {edge_near(step, {0.5, 1, 0})}, {}, {0.01, 1}});
        changed.push_back(step);
        step = hull;
        act(step, {Tool::PlaneCut, {}, {}, {}, {0, 0, 0, 1, 0, 0, 0}});
        changed.push_back(step);
        act(step, {Tool::PlaneCut, {}, {}, {}, {0, 0, 0, 0, 1, 0, 0}}); // no wall is left whole
        changed.push_back(step);
        act(step, {Tool::PlaneCut, {}, {}, {}, {0, 0, 0, 0, 0, 1, 0}});
        changed.push_back(step);
        step = hull;
        act(step, {Tool::RingCut, {}, {edge_near(step, {0.5, 1, 0})}, {}, {1, 0.5}});
        changed.push_back(step);
        for (const Mesh& mesh : changed)
        {
            MALLOY_CHECK_TRUE(mesh.hollow());
            const Weight w = weight_of(mesh);
            if (all_steel)
            {
                MALLOY_CHECK_TRUE(w.known && w.by_material.size() == 1);
                MALLOY_CHECK_NEAR(w.total.mass, densities[2] * w.volume, 1e-9);
                MALLOY_CHECK_NEAR(w.volume, volume_of(triangulate(mesh)), 1e-12);
            }
            else
            {
                const bool twice = mesh.face_count() == 2 * hull.face_count() &&
                                   look_for_trouble(mesh).pieces > 2;
                MALLOY_CHECK_TRUE(w.known == twice);
                MALLOY_CHECK_TRUE(!w.known ||
                                  std::abs(w.total.mass - 2 * before.total.mass) < 1e-9);
            }
        }
    }
    // Copies keep the rim of an open tub with its walls.
    Mesh tub = box(1, 2, 3);
    act(tub, {Tool::Delete, facing(tub, {0, 0, 1}), {}, {}, {}});
    act(tub, {Tool::Paint, facing(tub, {0, 0, -1}), {}, {}, {1}});
    const Mesh one = made_with(tub, {Rule::Hollow, {t}, true});
    const Weight two = weight_of(made_with(one, {Rule::Repeat, {2, 4, 0, 0}, true}));
    MALLOY_CHECK_TRUE(two.known && two.by_material.size() == 2);
    MALLOY_CHECK_NEAR(two.total.mass, 2 * weight_of(one).total.mass, 1e-9);
    return 0;
}

// The same plane, named by a place on it that is far away.
int planes_from_far_away()
{
    Mesh near_by = box();
    act(near_by, {Tool::PlaneCut, {}, {}, {}, {0.1, 0.02, 0.03, 1, 1, 1, 1}});
    for (const Real far_off : {1e6, 1e8, 9e8})
    {
        Mesh cut = box();
        act(cut, {Tool::PlaneCut, {}, {}, {}, {far_off + 0.1, 0.02 - far_off, 0.03, 1, 1, 1, 1}});
        MALLOY_CHECK_TRUE(cut.face_count() == near_by.face_count());
        MALLOY_CHECK_NEAR(volume_of(cut), volume_of(near_by), 1e-6);
    }
    return 0;
}
} // namespace

int overlap_tests(); // called by main() in model_tests.cpp

int overlap_tests()
{
    return solids_on_a_grid() != 0 || triangles_in_every_order() != 0 ||
                   sides_in_one_plane() != 0 || walls_that_are_changed() != 0 ||
                   planes_from_far_away() != 0
             ? 1
             : 0;
}
