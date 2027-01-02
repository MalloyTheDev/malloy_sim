#include "helpers.hpp"

#include <test_check.hpp>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <numbers>
#include <vector>

#include <malloy/math/math.hpp>

// Every tool against an answer worked out on paper.
namespace
{
using namespace model_tests;
namespace math = malloy::math;
constexpr Real pi = std::numbers::pi_v<Real>;

int shapes()
{
    const Mesh b = box(2, 3, 4, {5, -1, 2});
    const Weight w = weight_of(b);
    MALLOY_CHECK_NEAR(w.volume, 24.0, 1e-12);
    MALLOY_CHECK_NEAR(w.total.mass, 24.0 * 2700.0, 1e-8);
    MALLOY_CHECK_NEAR(w.total.center_of_mass.x, 5.0, 1e-12);
    MALLOY_CHECK_NEAR(w.total.inertia.x, 24.0 * 2700.0 / 12.0 * (4 + 9), 1e-6);
    MALLOY_CHECK_NEAR(w.total.inertia.z, 24.0 * 2700.0 / 12.0 * (9 + 16), 1e-6);
    MALLOY_CHECK_TRUE(euler(b) == 2);
    for (const int n : {3, 7, 32, 200})
    {
        Mesh c;
        act(c, {Tool::Cylinder, {}, {}, {}, {0.3, 1.5, static_cast<Real>(n), 0, 0, 0}});
        MALLOY_CHECK_NEAR(volume_of(c), 0.5 * n * 0.09 * std::sin(2 * pi / n) * 1.5, 1e-12);
    }
    Mesh ball;
    act(ball, {Tool::Ball, {}, {}, {}, {1, 32, 64, 0, 0, 0}});
    MALLOY_CHECK_NEAR(volume_of(ball), 4.0 / 3.0 * pi, 0.024);
    // The same ball with half the detail is off by four times as much.
    Mesh rough;
    act(rough, {Tool::Ball, {}, {}, {}, {1, 16, 32, 0, 0, 0}});
    MALLOY_CHECK_NEAR((4.0 / 3.0 * pi - volume_of(rough)) / (4.0 / 3.0 * pi - volume_of(ball)),
                      4.0, 0.02);
    Mesh bad;
    MALLOY_CHECK_TRUE(!apply(bad, {Tool::Box, {}, {}, {}, {1, 0, 1, 0, 0, 0}}).empty());
    MALLOY_CHECK_TRUE(!apply(bad, {Tool::Cylinder, {}, {}, {}, {1, 1, 2, 0, 0, 0}}).empty());
    MALLOY_CHECK_TRUE(bad.points().empty());
    return 0;
}

int hands()
{
    Mesh m = box();
    act(m, {Tool::Pull, facing(m, {0, 0, 1}), {}, {}, {0.5, 0, 0, 0, 0}});
    MALLOY_CHECK_NEAR(volume_of(m), 1.5, 1e-14);
    MALLOY_CHECK_TRUE(m.face_count() == 10);
    // A prismatoid on a cube, and a shear keeps its volume.
    act(m, {Tool::Size, facing(m, {0, 0, 1}), {}, {}, {0, 0, 1, 0.5, 0.4, 1}});
    MALLOY_CHECK_NEAR(volume_of(m), 1.0 + 0.5 / 6.0 * (1.0 + 4.0 * 0.75 * 0.7 + 0.5 * 0.4),
                      1e-14);
    act(m, {Tool::Move, facing(m, {0, 0, 1}), {}, {}, {0.3, 0.1, 0}});
    MALLOY_CHECK_NEAR(volume_of(m), 1.0 + 0.5 / 6.0 * (1.0 + 4.0 * 0.75 * 0.7 + 0.5 * 0.4),
                      1e-14);
    const Real before = volume_of(m);
    std::vector<Id> all;
    for (Id p = 0; p < m.points().size(); ++p)
    {
        if (m.points()[p].alive)
        {
            all.push_back(p);
        }
    }
    act(m, {Tool::Turn, {}, {}, all, {1, 2, 3, 1, 1, 0.3, 37}});
    MALLOY_CHECK_NEAR(volume_of(m), before, 1e-13);
    act(m, {Tool::Size, {}, {}, all, {1, 2, 3, 2, 3, 0.5}});
    MALLOY_CHECK_NEAR(volume_of(m), 3 * before, 1e-12);

    // A quarter turn about z takes x to y.
    Mesh q = box(1, 2, 3, {4, 0, 0});
    act(q, {Tool::Turn, {}, {}, {0, 1, 2, 3, 4, 5, 6, 7}, {0, 0, 0, 0, 0, 2, 90}});
    MALLOY_CHECK_NEAR(weight_of(q).total.center_of_mass.y, 4.0, 1e-12);

    // Two faces that share an edge are pulled as one.
    Mesh r = box(2, 1, 1);
    act(r, {Tool::RingCut, {}, {edge_near(r, {0, 0.5, 0.5})}, {}, {1, 0.25}});
    MALLOY_CHECK_TRUE(r.face_count() == 10);
    MALLOY_CHECK_NEAR(volume_of(r), 2.0, 1e-14);
    auto top = facing(r, {0, 0, 1});
    MALLOY_CHECK_TRUE(top.size() == 2);
    act(r, {Tool::Pull, top, {}, {}, {0.5, 0, 0, 0, 0}});
    MALLOY_CHECK_NEAR(volume_of(r), 3.0, 1e-13);
    MALLOY_CHECK_TRUE(r.face_count() == 16);
    MALLOY_CHECK_TRUE(euler(r) == 2);
    // And with two faces round a corner, straight out is the mean direction. What is added is
    // each face times the way it moved out.
    Mesh c = box();
    auto two = facing(c, {0, 0, 1});
    const auto sideways = facing(c, {1, 0, 0});
    two.insert(two.end(), sideways.begin(), sideways.end());
    std::sort(two.begin(), two.end());
    act(c, {Tool::Pull, two, {}, {}, {std::sqrt(2.0) * 0.1, 0, 0, 0, 0}});
    MALLOY_CHECK_NEAR(volume_of(c), 1.0 + 0.1 + 0.1, 1e-13);
    // Faces that only meet at a point stay apart.
    Mesh d = box(2, 2, 1);
    act(d, {Tool::RingCut, {}, {edge_near(d, {0, 1, 0.5})}, {}, {1, 0.5}});
    act(d, {Tool::RingCut, {}, {edge_near(d, {1, 0, 0.5})}, {}, {1, 0.5}});
    const auto corners = facing(d, {0, 0, 1}, [](Vec3 v) { return v.x * v.y > 0; });
    MALLOY_CHECK_TRUE(corners.size() == 2);
    act(d, {Tool::Pull, corners, {}, {}, {0.5, 0, 0, 0, 0}});
    MALLOY_CHECK_TRUE(d.face_count() == 16 + 8);
    MALLOY_CHECK_NEAR(volume_of(d), 5.0, 1e-13);
    // Pushed in where the sides lie flush, they get shorter and no second wall appears.
    Mesh down = box();
    act(down, {Tool::Pull, facing(down, {0, 0, 1}), {}, {}, {-0.3, 0, 0, 0, 0}});
    MALLOY_CHECK_TRUE(down.face_count() == 6);
    MALLOY_CHECK_NEAR(volume_of(down), 0.7, 1e-14);
    Mesh stairs = box(1, 1, 1);
    act(stairs, {Tool::RingCut, {}, {edge_near(stairs, {0, 0.5, 0.5})}, {}, {1, 0.5}});
    act(stairs, {Tool::Pull,
                 facing(stairs, {0, 0, 1}, [](Vec3 v) { return v.x > 0; }),
                 {},
                 {},
                 {-0.4, 0, 0, 0, 0}});
    MALLOY_CHECK_TRUE(stairs.face_count() == 11 && euler(stairs) == 2);
    MALLOY_CHECK_NEAR(volume_of(stairs), 0.8, 1e-14);
    // The whole piece can't be pulled, and a refusal changes nothing.
    std::vector<Id> every;
    for (Id f = 0; f < c.faces().size(); ++f)
    {
        if (c.faces()[f].alive)
        {
            every.push_back(f);
        }
    }
    const Mesh was = c;
    MALLOY_CHECK_TRUE(!apply(c, {Tool::Pull, every, {}, {}, {1, 0, 0, 0, 0}}).empty());
    MALLOY_CHECK_TRUE(!apply(c, {Tool::Pull, {9999}, {}, {}, {1, 0, 0, 0, 0}}).empty());
    MALLOY_CHECK_TRUE(same_bits(c, was));
    return 0;
}

int insets()
{
    Mesh m = box();
    auto top = facing(m, {0, 0, 1});
    act(m, {Tool::Inset, top, {}, {}, {0.2, 0}});
    MALLOY_CHECK_TRUE(m.face_count() == 10);
    MALLOY_CHECK_NEAR(volume_of(m), 1.0, 1e-14);
    act(m, {Tool::Pull, top, {}, {}, {-0.5, 0, 0, 0, 0}});
    MALLOY_CHECK_NEAR(volume_of(m), 1.0 - 0.6 * 0.6 * 0.5, 1e-14);
    MALLOY_CHECK_TRUE(!apply(m, {Tool::Inset, top, {}, {}, {0.31, 0}}).empty());
    // A hexagon: an inset of w leaves a hexagon whose apothem is w less.
    Mesh h;
    act(h, {Tool::Cylinder, {}, {}, {}, {1, 1, 6, 0, 0, 0}});
    const auto lid = facing(h, {0, 0, 1});
    act(h, {Tool::Inset, lid, {}, {}, {0.3, 0}});
    act(h, {Tool::Pull, lid, {}, {}, {1, 0, 0, 0, 0}});
    const Real small = std::cos(pi / 6) - 0.3;
    MALLOY_CHECK_NEAR(volume_of(h), 1.5 * std::sqrt(3.0) + 6 * small * small * std::tan(pi / 6),
                      1e-13);
    // Two faces as a group, and one rim sliding along the middle plane.
    Mesh g = box(2, 1, 1, {0, 0.5, 0});
    act(g, {Tool::RingCut, {}, {edge_near(g, {0, 1, 0.5})}, {}, {1, 0.5}});
    act(g, {Tool::PlaneCut, {}, {}, {}, {0, 0.1, 0, 0, -1, 0, 0}});
    Mesh half = box(2, 2, 1);
    act(half, {Tool::PlaneCut, {}, {}, {}, {0, 0, 0, 0, -1, 0, 2}});
    MALLOY_CHECK_TRUE(half.face_count() == 5);
    const auto lid2 = facing(half, {0, 0, 1});
    act(half, {Tool::Inset, lid2, {}, {}, {0.25, 2}});
    act(half, {Tool::Pull, lid2, {}, {}, {-0.4, 0, 0, 0, 2}});
    const Mesh whole = made_with(half, {Rule::Mirror, {2, 1}, true});
    MALLOY_CHECK_NEAR(volume_of(whole), 4.0 - 1.5 * 1.5 * 0.4, 1e-13);
    MALLOY_CHECK_TRUE(euler(whole) == 2);
    for (Id f = 0; f < whole.faces().size(); ++f) // no wall is left in the middle
    {
        MALLOY_CHECK_TRUE(!whole.faces()[f].alive || std::abs(whole.middle(f).y) > 1e-9 ||
                          std::abs(whole.normal(f).y) < 1e-9);
    }
    // The same with a closed half: the neighbor on the middle plane gets the new corners.
    Mesh closed = box(2, 2, 1);
    act(closed, {Tool::PlaneCut, {}, {}, {}, {0, 0, 0, 0, -1, 0, 1}});
    MALLOY_CHECK_NEAR(volume_of(closed), 2.0, 1e-14);
    const auto lid3 = facing(closed, {0, 0, 1});
    act(closed, {Tool::Inset, lid3, {}, {}, {0.25, 2}});
    MALLOY_CHECK_NEAR(volume_of(closed), 2.0, 1e-14);
    act(closed, {Tool::Pull, lid3, {}, {}, {0.5, 0, 0, 0, 2}});
    MALLOY_CHECK_NEAR(volume_of(closed), 2.0 + 1.5 * 0.75 * 0.5, 1e-13);
    MALLOY_CHECK_NEAR(volume_of(made_with(closed, {Rule::Mirror, {2, 1}, true})),
                      4.0 + 1.5 * 1.5 * 0.5, 1e-13);
    return 0;
}

int cuts()
{
    Mesh m = box(2, 1, 1);
    act(m, {Tool::PlaneCut, {}, {}, {}, {0.3, 0, 0, 1, 0.2, 0.1, 1}});
    // The plane crosses all four long edges, so what is left is a box cut off aslant.
    MALLOY_CHECK_NEAR(volume_of(m), 1.3, 1e-14);
    MALLOY_CHECK_TRUE(look_for_trouble(m).open_edges.empty());
    Mesh s = box(2, 1, 1);
    act(s, {Tool::PlaneCut, {}, {}, {}, {0.3, 0, 0, 1, 0.2, 0.1, 0}});
    MALLOY_CHECK_NEAR(volume_of(s), 2.0, 1e-14);
    MALLOY_CHECK_TRUE(s.face_count() == 10);
    // Through a face that is not convex: a U. The cut makes two pieces of its lid.
    Mesh u = box(3, 1, 1);
    act(u, {Tool::RingCut, {}, {edge_near(u, {0, 0.5, 0.5})}, {}, {2, 1.0 / 3, 2.0 / 3}});
    auto mid = facing(u, {0, 1, 0}, [](Vec3 v) { return std::abs(v.x) < 0.4; });
    act(u, {Tool::Pull, mid, {}, {}, {-0.5, 0, 0, 0, 0}});
    merge_flat(u, 0.1);
    MALLOY_CHECK_TRUE(u.is_sound());
    MALLOY_CHECK_NEAR(volume_of(u), 2.5, 1e-13);
    const auto lids = facing(u, {0, 0, 1});
    MALLOY_CHECK_TRUE(lids.size() == 1 &&
                      u.faces()[lids[0]].corners ==
                          10); // eight, and two that the ring cut left on a straight side
    act(u, {Tool::PlaneCut, {}, {}, {}, {0, 0.25, 0, 0, 1, 0, 0}});
    MALLOY_CHECK_TRUE(facing(u, {0, 0, 1}).size() == 3);
    MALLOY_CHECK_NEAR(volume_of(u), 2.5, 1e-13);
    act(u, {Tool::PlaneCut, {}, {}, {}, {0, 0.3, 0, 0, 1, 0, 1}});
    MALLOY_CHECK_NEAR(volume_of(u), 2.5 - 2 * 0.2, 1e-13);
    // Rings: three cuts, a closed ring, and one that stops at a face with five corners.
    Mesh r = box();
    act(r, {Tool::RingCut, {}, {edge_near(r, {0.5, 0.5, 0})}, {}, {3, 0.1, 0.5, 0.6}});
    MALLOY_CHECK_TRUE(r.face_count() == 18 && r.point_count() == 20);
    MALLOY_CHECK_NEAR(volume_of(r), 1.0, 1e-14);
    std::vector<Real> heights;
    for (const Point& p : r.points())
    {
        if (p.alive && p.at.x > 0.4 && p.at.y > 0.4)
        {
            heights.push_back(p.at.z);
        }
    }
    std::sort(heights.begin(), heights.end());
    MALLOY_CHECK_TRUE(heights.size() == 5);
    const bool up = std::abs(heights[1] + 0.4) < 1e-12;
    MALLOY_CHECK_NEAR(heights[1], up ? -0.4 : -0.1, 1e-14);
    MALLOY_CHECK_NEAR(heights[2], 0.0, 1e-14);
    MALLOY_CHECK_NEAR(heights[3], up ? 0.1 : 0.4, 1e-14);
    Mesh c;
    act(c, {Tool::Cylinder, {}, {}, {}, {1, 2, 12, 0, 0, 0}});
    act(c, {Tool::RingCut, {}, {edge_near(c, {1, 0, 0})}, {}, {1, 0.5}});
    MALLOY_CHECK_TRUE(c.face_count() == 26);
    const Mesh was = c;
    MALLOY_CHECK_TRUE(
        !apply(c, {Tool::RingCut, {}, {edge_near(c, {1, 0, 0.5})}, {}, {2, 0.5, 0.4}}).empty());
    MALLOY_CHECK_TRUE(same_bits(c, was));
    // Marks go along when an edge is split.
    Mesh k = box();
    const Id e = edge_near(k, {0.5, 0.5, 0});
    act(k, {Tool::SetMark, {}, {e}, {}, {1, 1}});
    act(k, {Tool::RingCut, {}, {e}, {}, {2, 0.3, 0.6}});
    int marked = 0;
    for (Id i = 0; i < k.marks().size(); ++i)
    {
        marked +=
            k.edge_alive(i) && k.marks()[i].round == RoundMark::Always && k.marks()[i].sharp
                ? 1
                : 0;
    }
    MALLOY_CHECK_TRUE(marked == 3);
    // And when the faces beside it are pulled, they move with the faces.
    Mesh v = box();
    const Id rim = edge_near(v, {0.5, 0, 0.5});
    act(v, {Tool::SetMark, {}, {rim}, {}, {2, 0}});
    act(v, {Tool::Pull, facing(v, {0, 0, 1}), {}, {}, {1, 0, 0, 0, 0}});
    MALLOY_CHECK_TRUE(v.marks()[edge_near(v, {0.5, 0, 1.5})].round == RoundMark::Never);
    MALLOY_CHECK_TRUE(v.marks()[edge_near(v, {0.5, 0, 0.5})].round == RoundMark::Never);
    return 0;
}

int joins()
{
    Mesh m = box();
    const auto top = facing(m, {0, 0, 1});
    act(m, {Tool::Join, top, {}, {}, {0, 0, 0, 0}});
    MALLOY_CHECK_TRUE(m.face_count() == 5 && m.point_count() == 5);
    MALLOY_CHECK_NEAR(volume_of(m), 1.0 / 3.0, 1e-14);
    Mesh tip = box();
    act(tip, {Tool::Join, facing(tip, {0, 0, 1}), {}, {}, {0.2, 0.1, 1.5, 1}});
    MALLOY_CHECK_NEAR(volume_of(tip), 2.0 / 3.0, 1e-14);
    // To a place.
    Mesh w = box();
    const Id e = edge_near(w, {0.5, 0, 0.5});
    act(w, {Tool::Join, {}, {e}, {}, {0.5, 0, 0.5, 1}});
    // Two faces are no longer flat. Folded outward each loses a tetrahedron of 1/12.
    MALLOY_CHECK_TRUE(look_for_trouble(w).bent.size() == 2);
    MALLOY_CHECK_NEAR(volume_of(w), 5.0 / 6.0, 1e-13);
    // A tunnel through a box is a ring.
    Mesh t = box();
    auto a = facing(t, {0, 0, 1});
    auto b = facing(t, {0, 0, -1});
    act(t, {Tool::Inset, a, {}, {}, {0.3, 0}});
    act(t, {Tool::Inset, b, {}, {}, {0.3, 0}});
    act(t, {Tool::Bridge, {a[0], b[0]}, {}, {}, {}});
    MALLOY_CHECK_TRUE(euler(t) == 0);
    MALLOY_CHECK_NEAR(volume_of(t), 1.0 - 0.16, 1e-14);
    // A hole and its lid.
    Mesh h = box();
    act(h, {Tool::Delete, facing(h, {1, 0, 0}), {}, {}, {}});
    MALLOY_CHECK_TRUE(!weight_of(h).known && weight_of(h).total.mass == 0.0 &&
                      !weight_of(h).reason.empty());
    MALLOY_CHECK_TRUE(look_for_trouble(h).open_edges.size() == 4);
    act(h, {Tool::Fill, {}, {edge_near(h, {0.5, 0.5, 0})}, {}, {}});
    MALLOY_CHECK_NEAR(volume_of(h), 1.0, 1e-14);
    MALLOY_CHECK_TRUE(
        !apply(h, {Tool::Fill, {}, {edge_near(h, {0.5, 0.5, 0})}, {}, {}}).empty());
    // A typed distance between two faces.
    Mesh d = box(1, 1, 1);
    act(d,
        {Tool::Between, {facing(d, {-1, 0, 0})[0], facing(d, {1, 0, 0})[0]}, {}, {}, {0.35}});
    MALLOY_CHECK_NEAR(volume_of(d), 0.35, 1e-14);
    MALLOY_CHECK_TRUE(!apply(d, {Tool::Between,
                                 {facing(d, {-1, 0, 0})[0], facing(d, {0, 1, 0})[0]},
                                 {},
                                 {},
                                 {0.35}})
                           .empty());
    return 0;
}
} // namespace

int tools_tests(); // called by main() in model_tests.cpp

int tools_tests()
{
    return shapes() != 0 || hands() != 0 || insets() != 0 || cuts() != 0 || joins() != 0 ? 1
                                                                                         : 0;
}
