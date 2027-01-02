#include "helpers.hpp"

#include <test_check.hpp>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <numbers>
#include <vector>

#include <malloy/math/math.hpp>

// Rounded and flattened edges against formulas.
namespace
{
using namespace model_tests;
namespace math = malloy::math;
constexpr Real pi = std::numbers::pi_v<Real>;

Real arc_part(int n)
{
    return 0.5 * n * std::sin(0.5 * pi / n);
} // of a quarter circle drawn with n lines

int edges()
{
    const Real a = 1.0, b = 0.8, c = 0.6, w = 0.1;
    const Mesh m = box(a, b, c);
    const Real lines = 4 * ((a - 2 * w) + (b - 2 * w) + (c - 2 * w));
    const Mesh flat = made_with(m, {Rule::Round, {w, 1, 30}, true});
    MALLOY_CHECK_TRUE(flat.face_count() == 6 + 12 + 8 && euler(flat) == 2);
    MALLOY_CHECK_NEAR(volume_of(flat),
                      a * b * c - 0.5 * w * w * lines - 8.0 * (5.0 / 6.0) * w * w * w, 1e-13);
    const Real round = (a - 2 * w) * (b - 2 * w) * (c - 2 * w) +
                       2 * w *
                           ((a - 2 * w) * (b - 2 * w) + (b - 2 * w) * (c - 2 * w) +
                            (a - 2 * w) * (c - 2 * w)) +
                       0.25 * pi * w * w * lines + 4.0 / 3.0 * pi * w * w * w;
    Real last = 0.0;
    for (const int n : {2, 4, 8, 16, 32})
    {
        const Real off =
            round - volume_of(made_with(m, {Rule::Round, {w, static_cast<Real>(n), 30}, true}));
        MALLOY_CHECK_TRUE(off > 0.0);
        if (n > 4)
        {
            MALLOY_CHECK_NEAR(last / off, 4.0, 0.1);
        }
        last = off;
    }
    // One edge: the end faces take the curve.
    for (const int n : {1, 2, 5, 12})
    {
        Mesh one = m;
        act(one,
            {Tool::Round, {}, {edge_near(one, {0.5, 0, 0.3})}, {}, {w, static_cast<Real>(n)}});
        MALLOY_CHECK_NEAR(volume_of(one), a * b * c - (1.0 - arc_part(n)) * w * w * b, 1e-13);
        MALLOY_CHECK_TRUE(one.face_count() == 6U + static_cast<unsigned>(n));
        // A corner that turns in gets filled.
        Mesh l = box(1, 1, 1);
        act(l, {Tool::RingCut, {}, {edge_near(l, {0, 0.5, 0.5})}, {}, {1, 0.5}});
        act(l, {Tool::Pull,
                facing(l, {0, 0, 1}, [](Vec3 v) { return v.x > 0; }),
                {},
                {},
                {0.7, 0, 0, 0, 0}});
        act(l, {Tool::Round, {}, {edge_near(l, {0, 0, 0.5})}, {}, {w, static_cast<Real>(n)}});
        MALLOY_CHECK_NEAR(volume_of(l), 1.35 + (1.0 - arc_part(n)) * w * w, 1e-13);
    }
    // An edge that is not square: a six-sided column turns by 60 degrees.
    for (const int n : {1, 3, 9})
    {
        Mesh six;
        act(six, {Tool::Cylinder, {}, {}, {}, {1, 2, 6, 0, 0, 0}});
        const Real was = volume_of(six);
        act(six, {Tool::Round, {}, {edge_near(six, {1, 0, 0})}, {}, {w, static_cast<Real>(n)}});
        const Real r = w / std::tan(pi / 6);
        MALLOY_CHECK_NEAR(was - volume_of(six),
                          2.0 * (w * r - 0.5 * n * r * r * std::sin(pi / 3 / n)), 1e-13);
    }
    // One edge of its lid, where the edges beside it run off aslant.
    Mesh lid6;
    act(lid6, {Tool::Cylinder, {}, {}, {}, {1, 2, 6, 0, 0, 0}});
    const Real full = volume_of(lid6);
    act(lid6, {Tool::Round, {}, {edge_near(lid6, {0.75, std::sqrt(3.0) / 4, 1})}, {}, {w, 1}});
    MALLOY_CHECK_NEAR(full - volume_of(lid6), 0.5 * w * w + std::tan(pi / 6) * w * w * w / 3.0,
                      1e-13);
    // Two edges that run on into each other, with a ring cut across them.
    Mesh ring = m;
    act(ring, {Tool::RingCut, {}, {edge_near(ring, {0.5, 0, 0.3})}, {}, {1, 0.37}});
    const Mesh rounded = made_with(ring, {Rule::Round, {w, 4, 30}, true});
    MALLOY_CHECK_NEAR(volume_of(rounded),
                      volume_of(made_with(m, {Rule::Round, {w, 4, 30}, true})), 1e-13);
    // Four edges round a lid: the corners bend.
    Mesh lid = m;
    std::vector<Id> four;
    for (const Id h : lid.loop(facing(lid, {0, 0, 1})[0]))
    {
        four.push_back(Mesh::edge_of(h));
    }
    std::sort(four.begin(), four.end());
    act(lid, {Tool::Round, {}, four, {}, {w, 1}});
    MALLOY_CHECK_NEAR(volume_of(lid),
                      a * b * (c - w) +
                          w / 6.0 * (a * b + 4 * (a - w) * (b - w) + (a - 2 * w) * (b - 2 * w)),
                      1e-13);
    // No room, by a little: refused with the numbers, and nothing has changed.
    const Made wide = apply(m, {Rule::Round, {0.31, 1, 30}, true});
    MALLOY_CHECK_TRUE(!wide.problem.empty() && same_bits(wide.mesh, m));
    MALLOY_CHECK_TRUE(apply(m, {Rule::Round, {0.29, 1, 30}, true}).problem.empty());
    // Marks win over the angle.
    Mesh k = m;
    const Id e = edge_near(k, {0.5, 0, 0.3});
    act(k, {Tool::SetMark, {}, {e}, {}, {2, 0}});
    MALLOY_CHECK_TRUE(made_with(k, {Rule::Round, {0.05, 1, 30}, true}).face_count() <
                      flat.face_count());
    act(k, {Tool::SetMark, {}, {e}, {}, {1, 0}});
    MALLOY_CHECK_TRUE(made_with(k, {Rule::Round, {0.05, 1, 120}, true}).face_count() == 7);
    // A cylinder's rims, many corners with two rounded edges and one not.
    Mesh cyl;
    act(cyl, {Tool::Cylinder, {}, {}, {}, {1, 1, 16, 0, 0, 0}});
    const Mesh rims = made_with(cyl, {Rule::Round, {0.1, 1, 60}, true});
    const auto area = [](Real r) { return 8.0 * r * r * std::sin(pi / 8); };
    const Real in = 1.0 - 0.1 / std::cos(pi / 16);
    MALLOY_CHECK_NEAR(volume_of(rims),
                      0.8 * area(1) +
                          2 * 0.1 / 3.0 * (area(1) + area(in) + std::sqrt(area(1) * area(in))),
                      1e-12);
    return 0;
}

int at_the_open_middle()
{
    // Rounding an edge that ends at the open middle, straight and aslant.
    for (const Real lean : {0.0, 0.4})
    {
        Mesh whole = box(2, 2, 1);
        act(whole, {Tool::RingCut, {}, {edge_near(whole, {1, 0, 0.5})}, {}, {1, 0.5}});
        std::vector<Id> middle;
        for (Id p = 0; p < whole.points().size(); ++p)
        {
            if (whole.points()[p].alive && std::abs(whole.at(p).y) < 1e-9 &&
                whole.at(p).x > 0.5)
            {
                middle.push_back(p);
            }
        }
        act(whole, {Tool::Move, {}, {}, middle, {lean, 0, 0}});
        Mesh half = whole;
        act(half, {Tool::PlaneCut, {}, {}, {}, {0, 0, 0, 0, -1, 0, 2}});
        act(half,
            {Tool::Round, {}, {edge_near(half, {1 + 0.5 * lean, 0.5, 0.5})}, {}, {0.05, 4}});
        const Mesh joined = made_with(half, {Rule::Mirror, {2, 1}, true});
        MALLOY_CHECK_TRUE(look_for_trouble(joined).mass_known());
        MALLOY_CHECK_TRUE(look_for_trouble(joined).pieces == 1);
        act(whole, {Tool::Round,
                    {},
                    {edge_near(whole, {1 + 0.5 * lean, 0.5, 0.5}),
                     edge_near(whole, {1 + 0.5 * lean, -0.5, 0.5})},
                    {},
                    {0.05, 4}});
        // Aslant, the whole model sets the curve at the bend by a mean of both sides, and the
        // half by the middle plane. Both are flat there.
        MALLOY_CHECK_NEAR(volume_of(joined), volume_of(whole), lean > 0.0 ? 1e-4 : 1e-13);
    }
    return 0;
}

} // namespace

int rounding_tests(); // called by main() in model_tests.cpp

int rounding_tests()
{
    return edges() != 0 || at_the_open_middle() != 0 ? 1 : 0;
}
