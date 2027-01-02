#include "helpers.hpp"

#include <test_check.hpp>

#include <array>
#include <cmath>
#include <cstddef>
#include <iostream>
#include <numbers>
#include <string>
#include <vector>

#include <malloy/math/math.hpp>

// Every modifier against an answer worked out on paper.
namespace
{
using namespace model_tests;
namespace math = malloy::math;
constexpr Real pi = std::numbers::pi_v<Real>;

int mirrors()
{
    // Mirror cuts what reaches over and keeps the chosen side.
    const Mesh m = box(1, 1, 1, {0.2, 0.3, 0});
    MALLOY_CHECK_NEAR(volume_of(made_with(m, {Rule::Mirror, {1, 1}, true})), 1.4, 1e-14);
    MALLOY_CHECK_NEAR(volume_of(made_with(m, {Rule::Mirror, {1, -1}, true})), 0.6, 1e-14);
    MALLOY_CHECK_NEAR(volume_of(made_with(m, {Rule::Mirror, {2, 1}, true})), 1.6, 1e-14);
    const Weight even = weight_of(made_with(m, {Rule::Mirror, {2, 1}, true}));
    MALLOY_CHECK_NEAR(even.total.center_of_mass.y, 0.0, 1e-14);
    const Mesh apart = made_with(box(1, 1, 1, {0, 2, 0}), {Rule::Mirror, {2, 1}, true});
    MALLOY_CHECK_TRUE(apart.face_count() == 12 && euler(apart) == 4);
    MALLOY_CHECK_TRUE(
        !apply(box(1, 1, 1, {0, 2, 0}), {Rule::Mirror, {2, -1}, true}).problem.empty());
    MALLOY_CHECK_TRUE(
        made_with(box(1, 1, 1, {0, 0.5, 0}), {Rule::Mirror, {2, 1}, true}).face_count() == 10);
    return 0;
}

int repeats()
{
    const Mesh five = made_with(box(0.2, 1, 1), {Rule::Repeat, {5, 0.5, 0, 0}, true});
    const Weight w = weight_of(five);
    MALLOY_CHECK_NEAR(w.volume, 1.0, 1e-14);
    MALLOY_CHECK_NEAR(w.total.center_of_mass.x, 1.0, 1e-14);
    MALLOY_CHECK_NEAR(w.total.inertia.z, 2700.0 * ((1.0 + 0.04) / 12.0 + 0.25 * 2.0), 1e-9);
    const Weight over =
        weight_of(made_with(box(1, 1, 1), {Rule::Repeat, {3, 0.5, 0.1, 0.1}, true}));
    MALLOY_CHECK_TRUE(!over.known && over.total.mass == 0.0);
    const Mesh touching = made_with(box(1, 1, 1), {Rule::Repeat, {2, 1, 0, 0}, true});
    MALLOY_CHECK_TRUE(weight_of(touching).known &&
                      look_for_trouble(touching).hidden.size() == 2);
    MALLOY_CHECK_NEAR(weight_of(touching).volume, 2.0, 1e-14);
    return 0;
}

int walls()
{
    const Real t = 0.05;
    const Mesh h = made_with(box(1, 2, 3), {Rule::Hollow, {t}, true});
    MALLOY_CHECK_NEAR(volume_of(h), 6.0 - 0.9 * 1.9 * 2.9, 1e-13);
    MALLOY_CHECK_TRUE(h.face_count() == 12);
    MALLOY_CHECK_TRUE(!apply(h, {Rule::Hollow, {t / 4}, true}).problem.empty());
    Mesh open = box(1, 2, 3);
    act(open, {Tool::Delete, facing(open, {0, 0, 1}), {}, {}, {}});
    const Mesh tub = made_with(open, {Rule::Hollow, {t}, true});
    MALLOY_CHECK_TRUE(look_for_trouble(tub).open_edges.empty());
    MALLOY_CHECK_NEAR(volume_of(tub), 6.0 - 0.9 * 1.9 * 2.95, 1e-13);
    Mesh cyl;
    act(cyl, {Tool::Cylinder, {}, {}, {}, {1, 2, 24, 0, 0, 0}});
    const auto area = [](Real r) { return 12.0 * r * r * std::sin(pi / 12); };
    MALLOY_CHECK_NEAR(volume_of(made_with(cyl, {Rule::Hollow, {t}, true})),
                      2 * area(1) - 1.9 * area(1 - t / std::cos(pi / 24)), 1e-11);
    for (const Real thick : {0.5, 0.6, 0.9}) // the walls from both sides have met
    {
        MALLOY_CHECK_TRUE(!apply(box(1, 1, 1), {Rule::Hollow, {thick}, true}).problem.empty());
        MALLOY_CHECK_TRUE(!apply(box(1, 1, 10), {Rule::Hollow, {thick}, true}).problem.empty());
    }
    return 0;
}

int walls_of_two_materials()
{
    const Real t = 0.05;
    // An open tub: its rim belongs to the walls under it.
    Mesh pot = box(1, 2, 3);
    act(pot, {Tool::Delete, facing(pot, {0, 0, 1}), {}, {}, {}});
    act(pot, {Tool::Paint, facing(pot, {0, 0, -1}), {}, {}, {1}});
    const Weight pw = weight_of(made_with(pot, {Rule::Hollow, {t}, true}));
    MALLOY_CHECK_TRUE(pw.known && pw.by_material.size() == 2);
    MALLOY_CHECK_NEAR(pw.volume, 6.0 - 0.9 * 1.9 * 2.95, 1e-13);
    MALLOY_CHECK_NEAR(pw.by_material[1].second,
                      2500.0 * t / 6.0 * (2.0 + 4 * 0.95 * 1.95 + 0.9 * 1.9), 1e-10);
    // The same with one corner of the tub pulled up, so that its rim is bent.
    Mesh bent = pot;
    Id corner = 0;
    for (Id p = 0; p < bent.points().size(); ++p)
    {
        corner = math::distance(bent.at(p), {0.5, 1, 1.5}) < 1e-9 ? p : corner;
    }
    act(bent, {Tool::Move, {}, {}, {corner}, {0.1, 0.05, 0.3}});
    const Mesh bent_tub = made_with(bent, {Rule::Hollow, {t}, true});
    const Weight bw = weight_of(bent_tub);
    MALLOY_CHECK_TRUE(bw.known && bw.by_material.size() == 2);
    MALLOY_CHECK_NEAR(bw.volume, volume_of(triangulate(bent_tub)), 1e-13);
    // Cut after Hollow, the walls are in pieces, and the model says so and doesn't guess.
    Mesh painted = box(1, 2, 3, {0.1, 0, 0});
    act(painted, {Tool::Paint, facing(painted, {0, 0, 1}), {}, {}, {1}});
    const Mesh late =
        made_with(made_with(painted, {Rule::Hollow, {t}, true}), {Rule::Mirror, {1, 1}, true});
    MALLOY_CHECK_TRUE(!weight_of(late).known &&
                      weight_of(late).reason.find("Hollow last") != std::string::npos);

    // A wall of two materials, from the faces.
    Mesh two = box(1, 2, 3);
    act(two, {Tool::Paint, facing(two, {0, 0, 1}), {}, {}, {1}});
    const Mesh wall = made_with(two, {Rule::Hollow, {t}, true});
    const Weight ww = weight_of(wall);
    MALLOY_CHECK_TRUE(ww.known && ww.by_material.size() == 2);
    const Real lid = t / 6.0 * (2.0 + 4 * 0.95 * 1.95 + 0.9 * 1.9);
    const Real rest = 6.0 - 0.9 * 1.9 * 2.9 - lid;
    MALLOY_CHECK_NEAR(ww.by_material[1].second, lid * 2500.0, 1e-10);
    MALLOY_CHECK_NEAR(ww.by_material[0].second, rest * 2700.0, 1e-10);
    MALLOY_CHECK_NEAR(ww.volume, 6.0 - 0.9 * 1.9 * 2.9, 1e-13);
    // The glass lid is lighter than the aluminum across from it.
    MALLOY_CHECK_TRUE(ww.total.center_of_mass.z < 0.0 && ww.total.center_of_mass.z > -0.01);
    // Without a wall the color of a face is only its look.
    MALLOY_CHECK_TRUE(weight_of(two).by_material.size() == 1);
    MALLOY_CHECK_NEAR(weight_of(two).total.mass, 6.0 * 2700.0, 1e-9);
    return 0;
}

int bent_rims()
{
    // Bent rims of two materials: the parts are the whole, whichever way the rim bends.
    for (int i = 0; i < 16; ++i)
    {
        Mesh pot = box(1, 2, 3);
        act(pot, {Tool::Delete, facing(pot, {0, 0, 1}), {}, {}, {}});
        act(pot, {Tool::Paint, facing(pot, {1, 0, 0}), {}, {}, {2}});
        int corner = 0;
        for (Id p = 0; p < pot.points().size(); ++p)
        {
            if (pot.at(p).z > 1.0)
            {
                const Real up = ((i >> corner++) & 1) != 0 ? 0.4 : -0.3;
                act(pot, {Tool::Move, {}, {}, {p}, {0.03 * up, 0.1 * up, up}});
            }
        }
        const Mesh made = made_with(pot, {Rule::Hollow, {0.08}, true});
        const Weight w = weight_of(made);
        MALLOY_CHECK_TRUE(w.known);
        const Real parts =
            w.by_material[0].second / 2700.0 + w.by_material.back().second / 7850.0;
        MALLOY_CHECK_NEAR(parts, volume_of(triangulate(made)), 1e-12);
    }
    return 0;
}

int sharp_and_open_edges()
{
    // Smooth keeps a sharp rim where it is marked.
    Mesh s = box();
    for (Id e = 0; e < s.marks().size(); ++e)
    {
        s.set_mark(e, {RoundMark::ByAngle, true});
    }
    MALLOY_CHECK_NEAR(volume_of(made_with(s, {Rule::Smooth, {3}, true})), 1.0, 1e-13);
    MALLOY_CHECK_TRUE(made_with(box(), {Rule::Smooth, {2}, true}).face_count() == 96);
    // A cube shrinks toward 0.32755 of its volume, which a sum over the surface gives for the
    // limit (Hakenberg and Reif 2014).
    std::array<Real, 7> left{1.0};
    for (std::size_t rounds = 1; rounds < left.size(); ++rounds)
    {
        left[rounds] = volume_of(
            triangulate(made_with(box(), {Rule::Smooth, {static_cast<Real>(rounds)}, true})));
        MALLOY_CHECK_TRUE(left[rounds] < left[rounds - 1] && left[rounds] > 0.32755);
    }
    // After one round its points are at 1/2, at 3/8 twice and at 5/18 three times, and with
    // every face folded outward that is 7/16.
    MALLOY_CHECK_NEAR(left[1], 0.4375, 1e-14);
    MALLOY_CHECK_NEAR(left[2], 0.351, 5e-4);
    MALLOY_CHECK_NEAR(left[6], 0.32764, 5e-6);
    MALLOY_CHECK_NEAR((left[5] - 0.32755) / (left[6] - 0.32755), 4.0, 0.2);
    // The rim of an open sheet follows its own curve: a corner goes to (6 v + a + b) / 8.
    Mesh sheet;
    std::vector<Id> q;
    for (const Vec3 v :
         {Vec3{0.5, 0.5, 0}, Vec3{-0.5, 0.5, 0}, Vec3{-0.5, -0.5, 0}, Vec3{0.5, -0.5, 0}})
    {
        q.push_back(sheet.add_point(v));
    }
    sheet.add_face(q);
    MALLOY_CHECK_NEAR(math::length(sheet.area_normal(0)), 1.0, 1e-15);
    const Mesh once = made_with(sheet, {Rule::Smooth, {1}, true});
    MALLOY_CHECK_NEAR(bounds(once).high.x, 0.5, 1e-15);
    MALLOY_CHECK_NEAR(once.at(0).x, 0.375, 1e-15);
    return 0;
}

// The limit of smoothing a mesh whose every point has four edges is the uniform cubic
// B-spline surface of the same points, and its volume is an integral of a polynomial.
Real spline_volume(const std::vector<std::vector<Vec3>>& net)
{
    const std::array<Real, 5> x{-0.9061798459386640, -0.5384693101056831, 0.0,
                                0.5384693101056831, 0.9061798459386640};
    const std::array<Real, 5> w{0.2369268850561891, 0.4786286704993665, 0.5688888888888889,
                                0.4786286704993665, 0.2369268850561891};
    const auto basis = [](Real t) {
        return std::array<Real, 4>{(1 - t) * (1 - t) * (1 - t) / 6,
                                   (3 * t * t * t - 6 * t * t + 4) / 6,
                                   (-3 * t * t * t + 3 * t * t + 3 * t + 1) / 6, t * t * t / 6};
    };
    const auto slope = [](Real t) {
        return std::array<Real, 4>{-(1 - t) * (1 - t) / 2, (3 * t * t - 4 * t) / 2,
                                   (-3 * t * t + 2 * t + 1) / 2, t * t / 2};
    };
    const std::size_t m = net.size();
    const std::size_t n = net[0].size();
    Real sum = 0.0;
    for (std::size_t i = 0; i < m; ++i)
    {
        for (std::size_t j = 0; j < n; ++j)
        {
            for (std::size_t a = 0; a < 5; ++a)
            {
                for (std::size_t b = 0; b < 5; ++b)
                {
                    const auto bu = basis(0.5 * (x[a] + 1)), du = slope(0.5 * (x[a] + 1)),
                               bv = basis(0.5 * (x[b] + 1)), dv = slope(0.5 * (x[b] + 1));
                    Vec3 p{}, pu{}, pv{};
                    for (std::size_t k = 0; k < 4; ++k)
                    {
                        for (std::size_t l = 0; l < 4; ++l)
                        {
                            const Vec3 c = net[(i + k) % m][(j + l) % n];
                            p += c * (bu[k] * bv[l]);
                            pu += c * (du[k] * bv[l]);
                            pv += c * (bu[k] * dv[l]);
                        }
                    }
                    sum += 0.25 * w[a] * w[b] * math::dot(p, math::cross(pu, pv)) / 3.0;
                }
            }
        }
    }
    return sum;
}

int smoothing()
{
    const std::size_t m = 7, n = 5;
    std::vector<std::vector<Vec3>> net(m, std::vector<Vec3>(n));
    Mesh mesh;
    std::vector<std::vector<Id>> id(m, std::vector<Id>(n));
    for (std::size_t i = 0; i < m; ++i)
    {
        for (std::size_t j = 0; j < n; ++j)
        {
            const Real a = 2 * pi * static_cast<Real>(i) / m,
                       b = 2 * pi * static_cast<Real>(j) / n;
            const Real r = 2.0 + (0.7 + 0.1 * static_cast<Real>(i % 3)) * std::cos(b);
            net[i][j] = {r * std::cos(a), r * std::sin(a),
                         (0.7 + 0.1 * static_cast<Real>(i % 3)) * std::sin(b)};
            id[i][j] = mesh.add_point(net[i][j]);
        }
    }
    for (std::size_t i = 0; i < m; ++i)
    {
        for (std::size_t j = 0; j < n; ++j)
        {
            mesh.add_face(std::array{id[i][j], id[(i + 1) % m][j], id[(i + 1) % m][(j + 1) % n],
                                     id[i][(j + 1) % n]});
        }
    }
    MALLOY_CHECK_TRUE(mesh.is_sound() && euler(mesh) == 0);
    const Real exact = spline_volume(net);
    Real last = 0.0;
    for (int level = 1; level <= 5; ++level)
    {
        const Mesh s = made_with(mesh, {Rule::Smooth, {static_cast<Real>(level)}, true});
        const Real off = volume_of(triangulate(s)) - exact;
        if (level > 2)
        {
            MALLOY_CHECK_NEAR(last / off, 4.0, 0.15);
        }
        last = off;
    }
    MALLOY_CHECK_NEAR(last / exact, 0.0, 1e-3);
    return 0;
}

// The list of modifiers, top first.
int lists()
{
    const Mesh base = box(1, 1, 1, {0, 0.2, 0});
    const Modifier mirror{Rule::Mirror, {2, 1}, true};
    const Modifier round{Rule::Round, {0.05, 2, 30}, true};
    const Modifier too_wide{Rule::Round, {0.9, 2, 30}, true};
    const Modifier repeat{Rule::Repeat, {2, 3, 0, 0}, true};
    const Made none_at_all = evaluate(base, {});
    MALLOY_CHECK_TRUE(none_at_all.ok() && same_bits(none_at_all.mesh, base));
    const std::vector<Modifier> good{mirror, round, repeat};
    const Made made = evaluate(base, good);
    MALLOY_CHECK_TRUE(made.ok());
    MALLOY_CHECK_TRUE(
        same_bits(made.mesh, made_with(made_with(made_with(base, mirror), round), repeat)));
    // Off means as if it were not there.
    std::vector<Modifier> off = good;
    off[1].on = false;
    const std::vector<Modifier> without{mirror, repeat};
    MALLOY_CHECK_TRUE(same_bits(evaluate(base, off).mesh, evaluate(base, without).mesh));
    // The first that fails ends it: what is handed back is what it was given, the problem
    // names it, and the one after it has not been done.
    const std::vector<Modifier> bad{mirror, too_wide, repeat};
    const Made stopped = evaluate(base, bad);
    MALLOY_CHECK_FALSE(stopped.ok());
    MALLOY_CHECK_TRUE(stopped.problem.rfind("Round edges: ", 0) == 0);
    MALLOY_CHECK_TRUE(same_bits(stopped.mesh, made_with(base, mirror)));
    const std::vector<Modifier> passed_over{mirror, {Rule::Round, {0.9, 2, 30}, false}, repeat};
    MALLOY_CHECK_TRUE(evaluate(base, passed_over).ok());

    // Repeat after Hollow copies the walls too, and each copy weighs the same.
    Mesh two = box(1, 2, 3);
    act(two, {Tool::Paint, facing(two, {0, 0, 1}), {}, {}, {1}});
    const Modifier hollow{Rule::Hollow, {0.05}, true};
    const Weight one = weight_of(made_with(two, hollow));
    const Weight three =
        weight_of(made_with(made_with(two, hollow), {Rule::Repeat, {3, 2, 0, 0}, true}));
    MALLOY_CHECK_TRUE(one.known && three.known && three.by_material.size() == 2);
    MALLOY_CHECK_NEAR(three.total.mass, 3.0 * one.total.mass, 1e-9);
    MALLOY_CHECK_NEAR(three.by_material[1].second, 3.0 * one.by_material[1].second, 1e-10);
    return 0;
}
} // namespace

int modifiers_tests(); // called by main() in model_tests.cpp

int modifiers_tests()
{
    return mirrors() != 0 || repeats() != 0 || walls() != 0 || walls_of_two_materials() != 0 ||
                   bent_rims() != 0 || sharp_and_open_edges() != 0 || smoothing() != 0 ||
                   lists() != 0
             ? 1
             : 0;
}
