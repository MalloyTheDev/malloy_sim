#include "helpers.hpp"

#include <test_check.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <iostream>
#include <random>
#include <string>
#include <vector>

#include <malloy/math/math.hpp>

// What only rounding can tell apart: pieces that are tiny beside the whole model, shapes that
// touch, and models that are turned.
namespace
{
using namespace model_tests;
namespace math = malloy::math;

Mesh turned(Mesh mesh, Real angle)
{
    act(mesh, {Tool::Turn, all_faces(mesh), {}, {}, {0.3, 0.2, 0.1, 1, 2, 3, angle}});
    return mesh;
}

// Pieces are judged by their own size. Otherwise one that is far away keeps the overlap of
// two others from being seen.
int small_beside_the_whole()
{
    for (const Real far : {10.0, 1e5, 2e7, 1e8})
    {
        Mesh twice;
        for (const Real x : {0.0, 0.0, far})
        {
            act(twice, {Tool::Box, {}, {}, {}, {1, 1, 1, x, 0, 0}});
        }
        MALLOY_CHECK_TRUE(look_for_trouble(twice).doubled.size() == 12);
        MALLOY_CHECK_TRUE(!weight_of(twice).known);

        Mesh inside = box();
        act(inside, {Tool::Box, {}, {}, {}, {0.5, 0.5, 0.5, 0, 0, 0}});
        MALLOY_CHECK_TRUE(
            look_for_trouble(made_with(inside, {Rule::Repeat, {2, far, 0, 0}, true}))
                .doubled.size() == 12);

        // Three right ones are known, and not when one of them is inside out.
        Mesh three;
        Mesh wrong;
        for (const Real x : {0.0, 5.0, far})
        {
            act(three, {Tool::Box, {}, {}, {}, {1, 1, 1, x, 0, 0}});
        }
        MALLOY_CHECK_NEAR(volume_of(three), 3.0, 1e-6);
        const Loose loose = to_loose(three);
        for (const Vec3& p : loose.points)
        {
            wrong.add_point(p);
        }
        for (std::size_t f = 0; f < loose.faces.size(); ++f)
        {
            std::vector<Id> corners(loose.faces[f].begin(), loose.faces[f].end());
            if (f >= 12)
            {
                std::reverse(corners.begin(), corners.end());
            }
            MALLOY_CHECK_TRUE(wrong.add_face(corners) != none);
        }
        MALLOY_CHECK_TRUE(look_for_trouble(wrong).inside_out.size() == 6);
        MALLOY_CHECK_TRUE(!weight_of(wrong).known);
    }
    // A small piece where doubles are coarse: a step too short to leave its side says nothing.
    Mesh small;
    act(small, {Tool::Box, {}, {}, {}, {0.01, 0.01, 0.01, 1e8, 1e8, 0}});
    act(small, {Tool::Box, {}, {}, {}, {0.01, 0.01, 0.01, 1e8, 1e8 + 0.02, 0}});
    MALLOY_CHECK_TRUE(weight_of(small).known);
    // A piece with sides that can't be asked about.
    Mesh needle;
    act(needle, {Tool::Box, {}, {}, {}, {1, 1e-8, 1e-8, 0, 0, 0}});
    MALLOY_CHECK_TRUE(look_for_trouble(needle).too_fine.empty());
    std::vector<Id> p;
    for (const Real x : {0.0, 1.0})
    {
        for (const Real y : {0.0, 1e-15})
        {
            p.push_back(needle.add_point({x, 1 + y, 0}));
            p.push_back(needle.add_point({x, 1 + y, 1e-15}));
        }
    }
    for (const std::vector<Id>& f :
         {std::vector<Id>{p[0], p[1], p[3], p[2]}, std::vector<Id>{p[4], p[6], p[7], p[5]},
          std::vector<Id>{p[0], p[4], p[5], p[1]}, std::vector<Id>{p[2], p[3], p[7], p[6]},
          std::vector<Id>{p[0], p[2], p[6], p[4]}, std::vector<Id>{p[1], p[5], p[7], p[3]}})
    {
        MALLOY_CHECK_TRUE(needle.add_face(f) != none);
    }
    const Trouble fine = look_for_trouble(needle);
    MALLOY_CHECK_TRUE(fine.open_edges.empty() && fine.too_fine.size() == 6);
    MALLOY_CHECK_TRUE(fine.sentence().find("too small to be checked") != std::string::npos);
    MALLOY_CHECK_TRUE(!weight_of(needle).known);
    return 0;
}

// Turned cubes far apart, solid and hollow ones. Summed up together they would lose their
// volume, and hollow ones have a piece inside that goes with the right cube.
int small_pieces_far_apart()
{
    for (const Real far : {1e2, 1e4, 1e6})
    {
        Mesh pair;
        act(pair, {Tool::Box, {}, {}, {}, {0.01, 0.01, 0.01, 0, 0, 0}});
        const std::vector<Id> first = all_faces(pair);
        act(pair, {Tool::Turn, first, {}, {}, {0, 0, 0, 1, 2, 3, 33}});
        act(pair, {Tool::Paint, {first[2]}, {}, {}, {2}});
        const Mesh hull = made_with(pair, {Rule::Hollow, {0.001}, true});
        for (const Mesh& one : {pair, hull})
        {
            const Weight alone = weight_of(one);
            const Mesh two = made_with(one, {Rule::Repeat, {3, far, 0.3 * far, 0}, true});
            const Weight all = weight_of(two);
            MALLOY_CHECK_TRUE(alone.known && all.known);
            MALLOY_CHECK_TRUE(all.by_material.size() == alone.by_material.size());
            // Each corner is off by what a double holds out there, over the size of a cube.
            const Real close = 1e-9 + 1e-14 * far;
            MALLOY_CHECK_NEAR(all.total.mass / (3 * alone.total.mass), 1.0, close);
            MALLOY_CHECK_NEAR(all.volume / (3 * alone.volume), 1.0, close);
            MALLOY_CHECK_NEAR(
                (all.total.center_of_mass.x - alone.total.center_of_mass.x) / far, 1.0, close);
            // Three points in a row, a distance d apart, have 2 m d^2 about the middle one.
            const Real d2 = 1.09 * far * far;
            MALLOY_CHECK_NEAR(all.total.inertia.z / (2 * alone.total.mass * d2), 1.0, 1e-6);
        }
    }
    return 0;
}

// Two solids that share one point are two pieces.
int pieces_that_share_a_point()
{
    Mesh mesh;
    std::vector<Id> p;
    for (const Vec3& at : {Vec3{0, 0, 0}, Vec3{1, 0, 0}, Vec3{0, 1, 0}, Vec3{0, 0, 1},
                           Vec3{-2, 0, 0}, Vec3{0, -2, 0}, Vec3{0, 0, -2}})
    {
        p.push_back(mesh.add_point(at));
    }
    for (const std::array<std::size_t, 3>& f :
         {std::array<std::size_t, 3>{0, 2, 1}, {0, 1, 3}, {0, 3, 2}, {1, 2, 3}, {0, 4, 5},
          {0, 6, 4}, {0, 5, 6}, {4, 6, 5}})
    {
        MALLOY_CHECK_TRUE(mesh.add_face(std::vector<Id>{p[f[0]], p[f[1]], p[f[2]]}) != none);
    }
    MALLOY_CHECK_TRUE(look_for_trouble(mesh).pieces == 2);
    MALLOY_CHECK_NEAR(volume_of(mesh), 1.0 / 6 + 8.0 / 6, 1e-12);
    return 0;
}

// A tub in two materials whose rim is cut, and then raised between the halves. The blocks of
// wall know nothing of what is added there.
int a_rim_that_is_changed()
{
    Mesh tub = box();
    act(tub, {Tool::Delete, facing(tub, {0, 0, 1}), {}, {}, {}});
    act(tub, {Tool::Paint, facing(tub, {1, 0, 0}), {}, {}, {2}});
    tub = made_with(tub, {Rule::Hollow, {0.1}, true});
    MALLOY_CHECK_NEAR(volume_of(tub), 1 - 0.64 * 0.9, 1e-12);
    // All of its rim as it is, moved up with the points of its walls: still whole.
    Mesh higher = tub;
    act(higher, {Tool::Move, facing(higher, {0, 0, 1}, [](const Vec3& p) { return p.z > 0; }),
                 {}, {}, {0, 0, 0.2}});
    MALLOY_CHECK_NEAR(volume_of(higher), 1.2 - 0.64 * 1.1, 1e-12);
    Mesh cut = tub;
    act(cut, {Tool::RingCut, {}, {edge_near(cut, {0.45, 0.45, 0.5})}, {}, {1, 0.5}});
    MALLOY_CHECK_TRUE(look_for_trouble(cut).mass_known() && !weight_of(cut).known);
    return 0;
}

// One face of many corners, bent so far that its own triangles cross.
int a_face_through_itself()
{
    std::mt19937 dice(5);
    const auto any = [&] { return static_cast<Real>(dice() % 2001U) / 1000.0 - 1.0; };
    int found = 0;
    for (int i = 0; i < 400; ++i)
    {
        Mesh mesh;
        act(mesh, {Tool::Cylinder, {}, {}, {}, {0.6, 1, static_cast<Real>(5 + i % 5), 0, 0, 0}});
        for (const Id p : mesh.corners(facing(mesh, {0, 0, 1})[0]))
        {
            const Real x = any();
            const Real y = any();
            mesh.move(p, mesh.at(p) + Vec3{x, y, any()});
        }
        const Trouble trouble = look_for_trouble(mesh);
        found += trouble.through_itself.empty() ? 0 : 1;
        MALLOY_CHECK_TRUE(trouble.through_itself.empty() || !weight_of(mesh).known);
        MALLOY_CHECK_TRUE(trouble.through_itself.empty() ||
                          trouble.sentence().find("through itself") != std::string::npos);
    }
    MALLOY_CHECK_TRUE(found > 20);
    return 0;
}

// Boxes that stand on each other, sized and placed in whole centimeters, which doubles don't
// hold exactly. They cross by about 1e-17 m, and that is no trouble.
int boxes_that_stand_on_each_other()
{
    for (int a = 1; a <= 20; ++a)
    {
        for (int z = 0; z <= 20; z += 2)
        {
            const Real low = 0.01 * a;
            const Real high = 0.01 * (1 + (a + z) % 5);
            const Real at = 0.01 * z;
            Mesh pile;
            act(pile, {Tool::Box, {}, {}, {}, {1, 1, low, 0, 0, at}});
            act(pile, {Tool::Box, {}, {}, {}, {0.5, 0.5, high, 0, 0, at + low / 2 + high / 2}});
            MALLOY_CHECK_NEAR(volume_of(pile), low + 0.25 * high, 1e-12);
            MALLOY_CHECK_NEAR(volume_of(turned(pile, 4.5 * a + z)), low + 0.25 * high, 1e-12);
        }
    }
    // Pushed into each other by a little more, it is an overlap.
    for (const Real deep : {1e-3, 1e-6, 1e-9})
    {
        Mesh pile = box();
        act(pile, {Tool::Box, {}, {}, {}, {0.5, 0.5, 1, 0.1, 0.2, 1 - deep}});
        MALLOY_CHECK_TRUE(!weight_of(pile).known && !weight_of(turned(pile, 33)).known);
    }
    return 0;
}

// Two triangles whose planes cross and that meet in one point of that line, end to end.
int triangles_end_to_end()
{
    for (int angle = 0; angle < 360; ++angle)
    {
        const math::Quat way =
            math::from_axis_angle(math::normalize(Vec3{1, 2, 3}), angle * 0.0174532925199433);
        for (const Real gap : {0.0, 1e-9})
        {
            Triangles two;
            for (const Vec3& p : {Vec3{1 + gap, 1, 0}, Vec3{1 + gap, -2, 0}, Vec3{0, 0, 0},
                                  Vec3{1, 0, 0}, Vec3{2, 0, 1}, Vec3{2, 0, -1}})
            {
                two.points.push_back(math::rotate(way, p) + Vec3{0.3, 0.7, 0.1});
            }
            two.triangles = {{0, 1, 2}, {3, 4, 5}};
            two.face = {0, 1};
            MALLOY_CHECK_TRUE(Tree{two}.meetings(1).crossing.empty() == (gap == 0.0));
        }
    }
    return 0;
}

// An outline is cut into the same triangles however it is turned, also when all its ears are
// the same, and when a corner lies on the side of the best ear.
int outlines_that_are_turned()
{
    std::vector<Vec3> even;
    for (int i = 0; i < 7; ++i)
    {
        const Real angle = i * 2.0 * 3.14159265358979323846 / 7;
        even.push_back({std::cos(angle), std::sin(angle), 0});
    }
    const std::vector<Vec3> notch{{0, 0, 0}, {2, 0, 0}, {2, 2, 0}, {1, 1, 0}, {0, 2, 0}};
    for (const std::vector<Vec3>& outline : {even, notch})
    {
        const auto first = triangulate(outline, {0, 0, 1});
        for (const auto& t : first)
        {
            MALLOY_CHECK_TRUE(outline.size() == 7 || t[0] + t[1] + t[2] != 0 + 1 + 4);
        }
        for (int angle = 1; angle < 360; ++angle)
        {
            const math::Quat way =
                math::from_axis_angle(math::normalize(Vec3{1, 2, 3}), angle * 0.0174532925199433);
            std::vector<Vec3> other;
            for (const Vec3& p : outline)
            {
                other.push_back(math::rotate(way, p) + Vec3{0.3, 0.7, 0.1});
            }
            MALLOY_CHECK_TRUE(triangulate(other, math::rotate(way, {0, 0, 1})) == first);
        }
    }
    return 0;
}

// A model keeps its mass when it is turned, whichever corners then lie just beside a side.
int models_that_are_turned()
{
    for (const int sides : {4, 5, 8, 12})
    {
        Mesh made;
        act(made, {Tool::Cylinder, {}, {}, {}, {0.6, 1, static_cast<Real>(sides), 0, 0, 0}});
        act(made, {Tool::PlaneCut, facing(made, {0, 0, 1}), {}, {}, {0.1, 0, 0, 1, 1, 0, 0}});
        act(made, {Tool::Pull, {facing(made, {0, 0, 1})[0]}, {}, {}, {0.2, 0, 0, 0, 0}});
        act(made, {Tool::PlaneCut, {}, {}, {}, {0.1, 0.1, 0.2, 1, 0.3, 0.5, 1}});
        act(made, {Tool::Round, {}, {edge_near(made, {-0.3, -0.3, -0.5})}, {}, {0.02, 2}});
        const Real volume = volume_of(made);
        for (int angle = 7; angle < 360; angle += 15)
        {
            const Mesh other = turned(made, angle);
            MALLOY_CHECK_TRUE(weight_of(other).known);
            MALLOY_CHECK_NEAR(volume_of(other), volume, 1e-12);
        }
        // Inside a wall the faces are bent, and where they fold changes the mass.
        Mesh round;
        act(round, {Tool::Cylinder, {}, {}, {}, {0.6, 1, static_cast<Real>(sides), 0, 0, 0}});
        act(round, {Tool::Round, {}, {edge_near(round, {0, 0.6, 0.5})}, {}, {0.02, 2}});
        act(round, {Tool::Pull, {facing(round, {0, 0, 1})[0]}, {}, {}, {0.1, 0, 0, 0, 0}});
        const Mesh hull = made_with(round, {Rule::Hollow, {0.01}, true});
        const Real wall = volume_of(hull);
        for (int angle = 7; angle < 360; angle += 15)
        {
            MALLOY_CHECK_NEAR(volume_of(turned(hull, angle)), wall, 1e-12);
        }
    }
    return 0;
}

// The inside of a hollow model turned or moved by itself. The wall is still one closed body,
// but its blocks reach through each other, and no one can say which material is where.
int the_inside_alone()
{
    Mesh cube = box();
    act(cube, {Tool::Paint, facing(cube, {1, 0, 0}), {}, {}, {2}});
    act(cube, {Tool::Paint, facing(cube, {-1, 0, 0}), {}, {}, {1}});
    for (const bool mixed : {true, false})
    {
        if (!mixed)
        {
            act(cube, {Tool::Paint, all_faces(cube), {}, {}, {1}});
        }
        const Mesh hull = made_with(cube, {Rule::Hollow, {0.1}, true});
        std::vector<Id> inside;
        for (const Id f : all_faces(hull))
        {
            if (hull.faces()[f].partner < f)
            {
                inside.push_back(f);
            }
        }
        MALLOY_CHECK_TRUE(inside.size() == 6);
        for (const Real angle : {0.0, 90.0, 180.0, 270.0})
        {
            Mesh other = hull;
            act(other, {Tool::Turn, inside, {}, {}, {0, 0, 0, 0, 0, 1, angle}});
            const Weight w = weight_of(other);
            MALLOY_CHECK_TRUE(look_for_trouble(other).mass_known());
            MALLOY_CHECK_TRUE(w.known == (!mixed || angle == 0.0));
            MALLOY_CHECK_TRUE(w.known || w.reason.find("wall overlap") != std::string::npos);
        }
        // Moved aside, each block is still a wall of its own. In two parts by hand: the wall
        // at x+ is a frustum between squares of 1 and 0.8 m, 0.05 m apart.
        Mesh other = hull;
        act(other, {Tool::Move, inside, {}, {}, {0.05, 0, 0}});
        const Weight w = weight_of(other);
        MALLOY_CHECK_TRUE(w.known);
        if (mixed)
        {
            MALLOY_CHECK_TRUE(w.by_material.size() == 3);
            MALLOY_CHECK_NEAR(w.by_material[2].second,
                              densities[2] * 0.05 * (1 + 0.8 + 0.64) / 3.0, 1e-9);
        }
    }
    return 0;
}

// A cut through a tunnel opens a ring, which no one face closes.
int a_cut_through_a_tunnel()
{
    Mesh pipe = box();
    act(pipe, {Tool::Inset, facing(pipe, {0, 0, 1}), {}, {}, {0.2, 0}});
    act(pipe, {Tool::Inset, facing(pipe, {0, 0, -1}), {}, {}, {0.2, 0}});
    const auto small = [](const Vec3& p) { return std::abs(p.x) < 0.1 && std::abs(p.y) < 0.1; };
    std::vector<Id> ends = facing(pipe, {0, 0, 1}, small);
    ends.push_back(facing(pipe, {0, 0, -1}, small)[0]);
    act(pipe, {Tool::Bridge, ends, {}, {}, {}});
    MALLOY_CHECK_NEAR(volume_of(pipe), 1 - 0.36, 1e-12);
    for (const Vec3& way : {Vec3{0, 0, 1}, Vec3{0.1, 0.2, 1}, Vec3{0, 0, -1}})
    {
        Mesh work = pipe;
        const std::string why =
            apply(work, {Tool::PlaneCut, {}, {}, {}, {0, 0, 0.1, way.x, way.y, way.z, 1}});
        MALLOY_CHECK_TRUE(why.find("through a tunnel") != std::string::npos);
        MALLOY_CHECK_TRUE(same_bits(work, pipe));
    }
    // Outlines beside each other, the lower one within the height of the other.
    for (const Real y : {-2.0, 2.0})
    {
        Mesh beside = box();
        act(beside, {Tool::Box, {}, {}, {}, {1, 0.5, 0.5, 0, y, 0}});
        act(beside, {Tool::PlaneCut, {}, {}, {}, {0, 0, 0, 1, 0, 0, 1}});
        MALLOY_CHECK_NEAR(volume_of(beside), 0.5 + 0.125, 1e-12);
    }
    // Along the tunnel it opens two outlines side by side, or one.
    for (const Real x : {0.0, 0.4})
    {
        Mesh work = pipe;
        act(work, {Tool::PlaneCut, {}, {}, {}, {x, 0, 0, 1, 0, 0, 1}});
        MALLOY_CHECK_NEAR(volume_of(work), x == 0.0 ? 0.32 : 0.9 - 0.36, 1e-12);
    }
    return 0;
}
} // namespace

int nearly_tests(); // called by main() in model_tests.cpp

int nearly_tests()
{
    return small_beside_the_whole() != 0 || small_pieces_far_apart() != 0 ||
                   pieces_that_share_a_point() != 0 || a_rim_that_is_changed() != 0 ||
                   a_face_through_itself() != 0 || boxes_that_stand_on_each_other() != 0 ||
                   triangles_end_to_end() != 0 || outlines_that_are_turned() != 0 ||
                   models_that_are_turned() != 0 || the_inside_alone() != 0 ||
                   a_cut_through_a_tunnel() != 0
             ? 1
             : 0;
}
