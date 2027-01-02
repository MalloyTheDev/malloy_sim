#include "helpers.hpp"
#include "shuttle.hpp"

#include <test_check.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iostream>
#include <limits>
#include <numbers>
#include <optional>
#include <random>
#include <string>
#include <vector>

#include <malloy/math/math.hpp>

// What is wrong with a model, and what it weighs.
namespace
{
using namespace model_tests;
namespace math = malloy::math;
constexpr Real pi = std::numbers::pi_v<Real>;

int troubles()
{
    // Crossing faces, in the open and where every edge lies in a face of the other.
    for (const Vec3 by : {Vec3{0.5, 0.3, 0.2}, Vec3{0.5, 0, 0}, Vec3{0, 0, 0.25}})
    {
        Mesh m = box();
        act(m, {Tool::Box, {}, {}, {}, {1, 1, 1, by.x, by.y, by.z}});
        const Weight w = weight_of(m);
        MALLOY_CHECK_TRUE(!w.known && !w.reason.empty());
    }
    Mesh cross = box();
    act(cross, {Tool::Box, {}, {}, {}, {1, 1, 1, 0.5, 0.3, 0.2}});
    // Three faces of one reach into three of the other, along six lines.
    MALLOY_CHECK_TRUE(look_for_trouble(cross).crossing.size() == 6);
    // One inside the other.
    Mesh in = box();
    act(in, {Tool::Box, {}, {}, {}, {0.2, 0.2, 0.2, 0.1, 0, 0}});
    MALLOY_CHECK_TRUE(!weight_of(in).known && look_for_trouble(in).doubled.size() == 6);
    // Two apart are fine.
    Mesh two = box();
    act(two, {Tool::Box, {}, {}, {}, {0.2, 0.2, 0.2, 2, 0, 0}});
    MALLOY_CHECK_NEAR(volume_of(two), 1.008, 1e-14);
    // A spike that folds through its own piece.
    Mesh fold = box();
    act(fold, {Tool::Pull, facing(fold, {0, 0, 1}), {}, {}, {-1.5, 0, 0, 0, 0}});
    MALLOY_CHECK_TRUE(!weight_of(fold).known);
    return 0;
}

int flat_outlines()
{
    // A star: every second corner turns in.
    Mesh m;
    std::vector<Id> low, high;
    Real area = 0.0;
    for (int i = 0; i < 24; ++i)
    {
        const Real r = i % 2 == 0 ? 1.0 : 0.3;
        low.push_back(
            m.add_point({r * std::cos(2 * pi * i / 24), r * std::sin(2 * pi * i / 24), 0}));
        area += 0.5 * 0.3 * std::sin(2 * pi / 24);
    }
    for (const Id p : low)
    {
        high.push_back(m.add_point(m.at(p) + Vec3{0, 0, 2}));
    }
    for (std::size_t i = 0; i < 24; ++i)
    {
        m.add_face(std::array{low[i], low[(i + 1) % 24], high[(i + 1) % 24], high[i]});
    }
    m.add_face(high);
    std::reverse(low.begin(), low.end());
    m.add_face(low);
    MALLOY_CHECK_NEAR(volume_of(m), 2 * area, 1e-13);
    std::vector<Vec3> c;
    for (const Id p : high)
    {
        c.push_back(m.at(p));
    }
    Real sum = 0.0;
    for (const auto& t : triangulate(c, Vec3{0, 0, 1}))
    {
        const Real one = 0.5 * math::cross(c[t[1]] - c[t[0]], c[t[2]] - c[t[0]]).z;
        MALLOY_CHECK_TRUE(one > 0.0); // none turned over, so none reaches outside
        sum += one;
    }
    MALLOY_CHECK_NEAR(sum, area, 1e-14);
    return 0;
}

// A block of wall has two sides with a corner under every corner. What changes one side only
// has to take the block apart, or the weight would read corners that are not there.
int walls_that_are_taken_apart()
{
    // Deleting one side of a wall: the other side is no longer half of a block.
    Mesh h = made_with(box(1, 2, 3), {Rule::Hollow, {0.05}, true});
    const Id outer = facing(h, {0, 0, 1}, [](Vec3 m) { return m.z > 0; })[0];
    const Id inner = h.faces()[outer].partner;
    act(h, {Tool::Delete, {outer}, {}, {}, {}});
    MALLOY_CHECK_TRUE(h.faces()[inner].partner == none);

    // On two materials, so that the weight would go by the blocks.
    Mesh painted = box(1, 2, 3);
    act(painted, {Tool::Paint, facing(painted, {0, 0, 1}), {}, {}, {1}});
    const Mesh wall = made_with(painted, {Rule::Hollow, {0.05}, true});
    MALLOY_CHECK_TRUE(weight_of(wall).known);
    const auto blocks = [](const Mesh& mesh) {
        std::size_t count = 0;
        for (const Face& f : mesh.faces())
        {
            count += f.partner != none ? std::size_t{1} : std::size_t{0};
        }
        return count;
    };
    MALLOY_CHECK_EQ(blocks(wall), std::size_t{12});
    Mesh joined = wall; // two corners of the outside become one, so two faces lose a corner
    act(joined, {Tool::Join, {}, {edge_near(joined, {0.5, 0, 1.5})}, {}, {0, 0, 0, 0}});
    MALLOY_CHECK_TRUE(blocks(joined) == 8 && !weight_of(joined).known);
    Mesh cut = wall; // one face of the outside is cut, and the faces beside it get a corner
    act(cut, {Tool::PlaneCut, {outer}, {}, {}, {0.1, 0, 0, 1, 0, 0, 0}});
    MALLOY_CHECK_TRUE(blocks(cut) == 6 && !weight_of(cut).known);
    MALLOY_CHECK_TRUE(weight_of(cut).reason.find("Hollow last") != std::string::npos);
    // Whichever face is cut, those beside it get a corner. act() asks whether both sides of
    // every block still have the same number.
    for (const Id f : all_faces(wall))
    {
        for (const Vec3& n : {Vec3{1, 0, 0}, Vec3{0, 1, 0}, Vec3{0, 0, 1}})
        {
            Mesh one = wall;
            act(one, {Tool::PlaneCut, {f}, {}, {}, {0.1, 0.1, 0.1, n.x, n.y, n.z, 0}});
        }
    }
    // In one material the walls are weighed as a whole, in pieces or not.
    Mesh plain = made_with(box(1, 2, 3), {Rule::Hollow, {0.05}, true});
    act(plain, {Tool::PlaneCut, {outer}, {}, {}, {0.1, 0, 0, 1, 0, 0, 0}});
    MALLOY_CHECK_NEAR(volume_of(plain), 6.0 - 0.9 * 1.9 * 2.9, 1e-13);
    return 0;
}

int boxes_on_a_grid()
{
    constexpr int grid_cases = 1500;
    // Boxes on a grid, where edges hit exactly on folds and corners: known means right.
    std::mt19937 dice(1);
    int wrong = 0;
    int unknown = 0;
    for (int i = 0; i < grid_cases; ++i)
    {
        std::array<std::array<int, 3>, 2> low{};
        std::array<std::array<int, 3>, 2> high{};
        Mesh m;
        Real sum = 0.0;
        for (std::size_t b = 0; b < 2; ++b)
        {
            std::array<Real, 3> size{};
            std::array<Real, 3> center{};
            for (std::size_t k = 0; k < 3; ++k)
            {
                low[b][k] = static_cast<int>(dice() % 5U);
                const int d = 1 + static_cast<int>(dice() % 4U);
                high[b][k] = low[b][k] + d;
                size[k] = d;
                center[k] = low[b][k] + 0.5 * d;
            }
            sum += size[0] * size[1] * size[2];
            apply(m, {Tool::Box,
                      {},
                      {},
                      {},
                      {size[0], size[1], size[2], center[0], center[1], center[2]}});
        }
        int shared = 1;
        for (std::size_t k = 0; k < 3; ++k)
        {
            shared *=
                std::max(0, std::min(high[0][k], high[1][k]) - std::max(low[0][k], low[1][k]));
        }
        const Weight w = weight_of(m);
        wrong += w.known && (shared > 0 || std::abs(w.volume - sum) > 1e-9) ? 1 : 0;
        unknown += !w.known && shared == 0 ? 1 : 0;
    }
    MALLOY_CHECK_TRUE(wrong == 0);
    MALLOY_CHECK_TRUE(unknown == 0);
    for (const auto& b : {std::array<Real, 12>{4, 2, 4, 0, 0, 0, 4, 2, 4, 2, 1, 2},
                          std::array<Real, 12>{3, 3, 3, 3.5, 3.5, 5.5, 2, 2, 2, 2, 2, 4},
                          std::array<Real, 12>{2, 4, 4, 3, 3, 6, 2, 4, 4, 3, 6, 3}})
    {
        Mesh m = box(b[0], b[1], b[2], {b[3], b[4], b[5]});
        act(m, {Tool::Box, {}, {}, {}, {b[6], b[7], b[8], b[9], b[10], b[11]}});
        MALLOY_CHECK_TRUE(!weight_of(m).known);
        MALLOY_CHECK_TRUE(look_for_trouble(m).pieces == 2);
    }
    return 0;
}

int pieces_in_a_fine_ball()
{
    // A box with its corners through the ball.
    Mesh ball;
    act(ball, {Tool::Ball, {}, {}, {}, {1, 60, 120, 0, 0, 0}});
    act(ball, {Tool::Box, {}, {}, {}, {1.1, 1.1, 1.1, 0, 0, 0}});
    MALLOY_CHECK_TRUE(!weight_of(ball).known);
    // So many triangles that only one in five is asked about, and five pieces inside with four
    // each. One of them would be passed over if not every piece were asked.
    Mesh finer;
    act(finer, {Tool::Ball, {}, {}, {}, {1, 101, 400, 0, 0, 0}});
    const auto first = static_cast<Id>(finer.faces().size());
    for (int i = 0; i < 5; ++i)
    {
        const Vec3 at{0.3 * i - 0.6, 0, 0};
        const Id o = finer.add_point(at);
        const Id x = finer.add_point(at + Vec3{0.1, 0, 0});
        const Id y = finer.add_point(at + Vec3{0, 0.1, 0});
        const Id z = finer.add_point(at + Vec3{0, 0, 0.1});
        finer.add_face(std::array{o, y, x});
        finer.add_face(std::array{o, z, y});
        finer.add_face(std::array{o, x, z});
        finer.add_face(std::array{x, y, z});
    }
    const Trouble found = look_for_trouble(finer);
    MALLOY_CHECK_TRUE(found.pieces == 6 && found.inside_out.empty());
    for (Id piece = 0; piece < 5; ++piece)
    {
        MALLOY_CHECK_TRUE(std::any_of(found.doubled.begin(), found.doubled.end(),
                                      [&](Id f) { return (f - first) / 4 == piece; }));
    }
    return 0;
}

int materials()
{
    // Paint on a solid is only its look. The main material is what counts.
    Mesh m = box();
    act(m, {Tool::Paint, facing(m, {1, 0, 0}), {}, {}, {2}});
    act(m, {Tool::Paint, facing(m, {-1, 0, 0}), {}, {}, {2}});
    act(m, {Tool::Paint, facing(m, {0, 1, 0}), {}, {}, {2}});
    act(m, {Tool::Paint, facing(m, {0, -1, 0}), {}, {}, {2}});
    MALLOY_CHECK_NEAR(weight_of(m).total.mass, 2700.0, 1e-9);
    MALLOY_CHECK_NEAR(weight_of(m, 4).total.mass, 4430.0, 1e-9);

    // Without a density for a material that is needed there is no mass, and the reason says so.
    const Trouble trouble = look_for_trouble(m);
    constexpr Real endless = std::numeric_limits<Real>::infinity();
    const auto reason = [&](const std::vector<Real>& all, std::uint8_t main) {
        const Weight w = weigh(m, trouble, all, main);
        return w.known || w.total.mass != 0.0 || !w.by_material.empty() ? std::string{}
                                                                        : w.reason;
    };
    MALLOY_CHECK_TRUE(reason({}, 0).find("no density for material 0") != std::string::npos);
    MALLOY_CHECK_TRUE(reason({1, 1}, 2).find("material 2") != std::string::npos);
    for (const Real bad : {0.0, -1.0, endless, std::numeric_limits<Real>::quiet_NaN()})
    {
        MALLOY_CHECK_TRUE(reason({1, bad}, 1).find("material 1") != std::string::npos);
        MALLOY_CHECK_TRUE(weigh(m, trouble, std::vector<Real>{5, bad}).known); // not needed
    }
    MALLOY_CHECK_TRUE(!reason({1e308 * 1.7}, 0).empty() ||
                      weigh(m, trouble, std::vector<Real>{1e308 * 1.7}).known);

    // With walls it is each material that a wall is of. Material 255 is one like any other.
    Mesh two = box(1, 2, 3);
    act(two, {Tool::Paint, facing(two, {0, 0, -1}), {}, {}, {255}});
    const Mesh wall = made_with(two, {Rule::Hollow, {0.05}, true});
    const Trouble nothing = look_for_trouble(wall);
    std::vector<Real> all(256, 1000.0);
    all[255] = 3000.0;
    const Weight w = weigh(wall, nothing, all);
    const Real lid = 0.05 / 6.0 * (2.0 + 4 * 0.95 * 1.95 + 0.9 * 1.9);
    MALLOY_CHECK_TRUE(w.known && w.by_material.size() == 2);
    MALLOY_CHECK_NEAR(w.by_material[1].second, lid * 3000.0, 1e-10);
    MALLOY_CHECK_NEAR(w.by_material[0].second, (6.0 - 0.9 * 1.9 * 2.9 - lid) * 1000.0, 1e-10);
    all.pop_back();
    MALLOY_CHECK_TRUE(!weigh(wall, nothing, all).known);
    // All of one material, the wall is of that and not of the main one.
    Mesh steel = box(1, 2, 3);
    act(steel, {Tool::Paint, all_faces(steel), {}, {}, {2}});
    const Weight painted = weight_of(made_with(steel, {Rule::Hollow, {0.05}, true}));
    MALLOY_CHECK_TRUE(painted.known && painted.by_material.size() == 1);
    MALLOY_CHECK_NEAR(painted.total.mass, (6.0 - 0.9 * 1.9 * 2.9) * 7850.0, 1e-9);
    // A face of material 0 is of the main one.
    all.push_back(3000.0);
    const Weight main = weigh(wall, nothing, all, 255);
    MALLOY_CHECK_TRUE(main.known && main.by_material.size() == 1);
    MALLOY_CHECK_NEAR(main.total.mass, (6.0 - 0.9 * 1.9 * 2.9) * 3000.0, 1e-9);

    // So small that no length is left between the corners: no volume, and no crash.
    Mesh speck;
    act(speck, {Tool::Cylinder, {}, {}, {}, {1e-200, 1e-200, 32, 0, 0, 0}});
    MALLOY_CHECK_TRUE(!weight_of(speck).known && !weight_of(speck).reason.empty());
    MALLOY_CHECK_TRUE(!weight_of(Mesh{}).known);
    return 0;
}

int walls_measured()
{
    const Mesh wall = made_with(box(1, 2, 3), {Rule::Hollow, {0.05}, true});
    const Wall even = wall_of(wall, 0.05);
    MALLOY_CHECK_NEAR(even.thinnest, 0.05, 1e-14);
    MALLOY_CHECK_NEAR(even.thickest, 0.05, 1e-14);
    MALLOY_CHECK_NEAR(even.even, 1.0, 1e-15);
    MALLOY_CHECK_TRUE(wall_of(wall, 0.06).even == 0.0); // a sixth off, and a tenth is allowed
    const Wall nothing = wall_of(box(), 0.05);
    MALLOY_CHECK_TRUE(nothing.thinnest == 0.0 && nothing.thickest == 0.0 &&
                      nothing.even == 0.0);
    return 0;
}

// Found by running it, and kept so that a change of the numbers is seen. The formulas above
// are what says that they are right.
int the_shuttle()
{
    const Mesh half = half_shuttle();
    MALLOY_CHECK_EQ(half.face_count(), std::size_t{146});
    const Mesh whole = whole_shuttle();
    MALLOY_CHECK_EQ(whole.face_count(), std::size_t{4268});
    const Trouble trouble = look_for_trouble(whole);
    MALLOY_CHECK_TRUE(trouble.mass_known() && trouble.sentence().empty());
    const Weight w = weigh(whole, trouble, densities);
    MALLOY_CHECK_TRUE(w.known && w.by_material.size() == 3);
    MALLOY_CHECK_NEAR(w.total.mass, 577.553, 1e-3);
    MALLOY_CHECK_NEAR(w.by_material[0].second, 524.3, 0.05);
    MALLOY_CHECK_NEAR(w.by_material[1].second, 20.5, 0.05);
    MALLOY_CHECK_NEAR(w.by_material[2].second, 32.8, 0.05);
    // The blocks of wall fill what the triangles enclose.
    MALLOY_CHECK_NEAR(w.volume, volume_of(triangulate(whole)), 1e-12);
    // Mirrored, so balanced, but for how bent corner faces are folded.
    MALLOY_CHECK_NEAR(w.total.center_of_mass.y, 0.0, 1e-4);
    const Wall wall = wall_of(whole, 0.004);
    MALLOY_CHECK_TRUE(wall.even > 0.9 && wall.thinnest > 0.002 && wall.thickest < 0.0075);

    // A change at the bottom goes up through the list by itself.
    Mesh longer = half;
    std::vector<Id> nose;
    for (const Id p : all_points(half))
    {
        if (half.at(p).x > 3.0)
        {
            nose.push_back(p);
        }
    }
    act(longer, {Tool::Move, {}, {}, nose, {0.4, 0, 0}});
    const Made after = evaluate(longer, make_shuttle().stack);
    MALLOY_CHECK_TRUE(after.ok() && look_for_trouble(after.mesh).mass_known());
    MALLOY_CHECK_TRUE(volume_of(triangulate(after.mesh)) > w.volume + 1e-3);
    return 0;
}

// The tree against a look at every triangle.
int many_triangles_at_once()
{
    Mesh mesh;
    act(mesh, {Tool::Ball, {}, {}, {}, {1, 12, 24, 0, 0, 0}});
    act(mesh, {Tool::Box, {}, {}, {}, {0.5, 0.5, 0.5, 2, 0, 0}});
    const Triangles all = triangulate(mesh);
    const Tree tree{all};
    // Known without a tree: the box's faces are at 1.75 and 2.25.
    MALLOY_CHECK_NEAR(tree.distance({1.5, 0.1, 0.1}), 0.25, 1e-15);
    MALLOY_CHECK_NEAR(tree.distance({2, 0, 0.1}), 0.15, 1e-15);
    MALLOY_CHECK_NEAR(tree.distance({2.5, 0.5, 0.25}), std::sqrt(0.125), 1e-15);
    std::mt19937 dice(7);
    const auto any = [&] { return -2.5 + 5.0 * static_cast<Real>(dice()) / 4294967296.0; };
    for (int i = 0; i < 500; ++i)
    {
        const Vec3 p{any(), any(), any()};
        MALLOY_CHECK_NEAR(static_cast<Real>(tree.winding(p).value_or(-99)), solid_angle(all, p),
                          1e-9);
    }
    const Tree nothing{Triangles{}};
    MALLOY_CHECK_TRUE(nothing.winding({}) == 0 && nothing.meetings(9).crossing.empty());
    return 0;
}

// A check that gives up has no answer. One that has an answer has the whole of it.
int not_too_long()
{
    Mesh mesh;
    act(mesh, {Tool::Ball, {}, {}, {}, {1, 12, 24, 0, 0, 0}});
    act(mesh, {Tool::Box, {}, {}, {}, {0.5, 0.5, 0.5, 1, 0, 0}});
    const Trouble whole = look_for_trouble(mesh);
    MALLOY_CHECK_TRUE(!whole.crossing.empty() && !whole.doubled.empty() && whole.pieces == 2);
    std::uint64_t enough = 1;
    std::optional<Trouble> found = look_for_trouble(mesh, enough);
    MALLOY_CHECK_TRUE(!found);
    while (!found && enough < 1'000'000'000)
    {
        enough += 1 + enough / 2;
        found = look_for_trouble(mesh, enough);
    }
    MALLOY_CHECK_TRUE(found.has_value());
    MALLOY_CHECK_TRUE(found->crossing == whole.crossing && found->doubled == whole.doubled &&
                      found->hidden == whole.hidden && found->inside_out == whole.inside_out &&
                      found->pieces == whole.pieces);

    // Many thin pieces across each other: 200 of them meet in 20,000 pairs, and each such pair
    // is looked at.
    Mesh crowd;
    for (int i = 0; i < 200; ++i)
    {
        act(crowd, {Tool::Box, {}, {}, {}, {1, 1, 1e-3, 0, 0, 1e-5 * i}});
    }
    MALLOY_CHECK_TRUE(!look_for_trouble(crowd, 20'000));
    // A line counts what it passes.
    const Tree tree{triangulate(crowd)};
    Steps steps;
    MALLOY_CHECK_TRUE(tree.winding({0.1, 0.1, 1.0033e-3}, steps) && steps.done >= 200);
    Steps few{.most = 5};
    MALLOY_CHECK_TRUE(!tree.winding({0.1, 0.1, 1.0033e-3}, few));
    return 0;
}
} // namespace

int check_tests(); // called by main() in model_tests.cpp

int check_tests()
{
    return troubles() != 0 || flat_outlines() != 0 || walls_that_are_taken_apart() != 0 ||
                   boxes_on_a_grid() != 0 || pieces_in_a_fine_ball() != 0 || materials() != 0 ||
                   walls_measured() != 0 || the_shuttle() != 0 || many_triangles_at_once() != 0 ||
                   not_too_long() != 0
             ? 1
             : 0;
}
