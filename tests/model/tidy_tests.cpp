#include "helpers.hpp"

#include <test_check.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iostream>
#include <limits>
#include <vector>

#include <malloy/math/math.hpp>

// From loose faces to a mesh, and from flat triangles to one face.
namespace
{
using namespace model_tests;
namespace math = malloy::math;

int turned_over()
{
    // Inside out.
    Loose l = to_loose(box());
    for (auto& f : l.faces)
    {
        std::reverse(f.begin(), f.end());
    }
    const Tidied as_is = tidy(l, 0.0, false);
    MALLOY_CHECK_TRUE(look_for_trouble(as_is.mesh).inside_out.size() == 6 &&
                      !weight_of(as_is.mesh).known);
    const Tidied turned = tidy(l, 0.0);
    MALLOY_CHECK_TRUE(turned.turned_pieces == 1);
    MALLOY_CHECK_NEAR(volume_of(turned.mesh), 1.0, 1e-14);
    return 0;
}

int loose_triangles()
{
    // Triangles one by one, with two turned over, one twice and points a hair apart.
    Loose soup;
    const Triangles t = triangulate(box(1, 2, 3));
    for (std::size_t i = 0; i < t.triangles.size(); ++i)
    {
        const auto base = static_cast<std::uint32_t>(soup.points.size());
        for (const std::size_t v : {t.triangles[i].v0, t.triangles[i].v1, t.triangles[i].v2})
        {
            soup.points.push_back(t.points[v] + Vec3{1e-9 * static_cast<Real>(i), 0, 0});
        }
        soup.faces.push_back(i == 3 || i == 8
                                 ? std::vector<std::uint32_t>{base + 1, base, base + 2}
                                 : std::vector<std::uint32_t>{base, base + 1, base + 2});
    }
    soup.faces.push_back(soup.faces[5]);
    const Tidied fixed = tidy(soup, 1e-6);
    MALLOY_CHECK_TRUE(fixed.joined_points == 28 && fixed.turned_faces == 2 &&
                      fixed.dropped_faces == 1 && fixed.loose_faces == 0);
    MALLOY_CHECK_NEAR(volume_of(fixed.mesh), 6.0, 1e-7);
    Mesh flat = fixed.mesh;
    MALLOY_CHECK_TRUE(merge_flat(flat, 0.1) == 6 && flat.face_count() == 6 && flat.is_sound());
    MALLOY_CHECK_NEAR(volume_of(flat), 6.0, 1e-7);
    return 0;
}

int crowded_edges()
{
    // A fin on an edge is one face too many there.
    Loose fin = to_loose(box());
    fin.points.push_back({3, 3, 3});
    fin.faces.push_back({fin.faces[0][0], fin.faces[0][1], 8});
    fin.material.push_back(0);
    const Tidied crowded = tidy(fin, 0.0);
    MALLOY_CHECK_TRUE(crowded.crowded_edges == 1 && crowded.loose_faces == 1 &&
                      crowded.mesh.is_sound());
    MALLOY_CHECK_TRUE(!weight_of(crowded.mesh).known);
    return 0;
}

int flat_outlines_that_touch()
{
    // A flat part whose outline touches itself at a point can't be one face, and stays as it
    // is.
    Mesh grid = box(3, 3, 1);
    act(grid, {Tool::RingCut, {}, {edge_near(grid, {0, 1.5, 0.5})}, {}, {2, 1.0 / 3, 2.0 / 3}});
    act(grid, {Tool::RingCut, {}, {edge_near(grid, {1.5, 0, 0.5})}, {}, {2, 1.0 / 3, 2.0 / 3}});
    for (const Vec3 at : {Vec3{0, 0, 0}, Vec3{-1, -1, 0}})
    {
        act(grid,
            {Tool::Pull,
             facing(grid, {0, 0, 1},
                    [&](Vec3 v) { return std::abs(v.x - at.x) + std::abs(v.y - at.y) < 0.1; }),
             {},
             {},
             {0.5, 0, 0, 0, 0}});
    }
    merge_flat(grid, 0.1);
    MALLOY_CHECK_TRUE(grid.broken_rule() == "" && facing(grid, {0, 0, 1}).size() == 9);
    MALLOY_CHECK_NEAR(volume_of(grid), 10.0, 1e-12);
    // A flat plate with two openings that meet in a point: the outline is not simple, so it
    // stays in pieces.
    Loose plate;
    for (int y = 0; y < 5; ++y)
    {
        for (int x = 0; x < 5; ++x)
        {
            plate.points.push_back({static_cast<Real>(x), static_cast<Real>(y), 0});
        }
    }
    for (std::uint32_t y = 0; y < 4; ++y)
    {
        for (std::uint32_t x = 0; x < 4; ++x)
        {
            if ((x == 1 && y == 1) || (x == 2 && y == 2))
            {
                continue;
            }
            const std::uint32_t a = y * 5 + x;
            plate.faces.push_back({a, a + 1, a + 6, a + 5});
        }
    }
    Mesh flat = tidy(plate, 1e-9, false).mesh;
    const auto area = [](const Mesh& m) {
        Real sum = 0.0;
        for (Id f = 0; f < m.faces().size(); ++f)
        {
            sum += m.faces()[f].alive ? math::length(m.area_normal(f)) : 0.0;
        }
        return sum;
    };
    const Real before = area(flat);
    merge_flat(flat, 0.1);
    MALLOY_CHECK_TRUE(flat.broken_rule() == "");
    MALLOY_CHECK_NEAR(area(flat), before, 1e-12);
    return 0;
}

// Which points are joined, against a look at every pair.
int joining()
{
    // On a grid of eighths every distance is exact, and many are equal to the reach.
    for (const Real reach : {0.125, 0.25, 0.2, 1e-12})
    {
        Loose loose;
        std::uint32_t dice = 1;
        for (std::size_t i = 0; i < 300; ++i)
        {
            std::array<Real, 3> at{};
            for (Real& x : at)
            {
                dice = dice * 1664525U + 1013904223U;
                x = (static_cast<Real>(dice >> 28U) - 8.0) / 8.0;
            }
            loose.points.push_back({at[0], at[1], at[2]});
        }
        std::vector<std::size_t> kept;
        for (std::size_t i = 0; i < loose.points.size(); ++i)
        {
            const bool is_new = std::none_of(kept.begin(), kept.end(), [&](std::size_t k) {
                return math::distance_squared(loose.points[k], loose.points[i]) <=
                       reach * reach;
            });
            if (is_new)
            {
                kept.push_back(i);
            }
        }
        MALLOY_CHECK_EQ(tidy(loose, reach).joined_points, loose.points.size() - kept.size());
        MALLOY_CHECK_EQ(tidy(loose, 0.0).joined_points, std::size_t{0});
    }
    // Of two that were kept the first one counts, also when the other is nearer or lies in an
    // earlier cell.
    for (const Real side : {1.0, -1.0})
    {
        Loose three;
        three.points = {
            {0, 0, 0}, {1.5 * side, 0, 0}, {0.8 * side, 0, 0}, {9, 9, 0}, {0, 9, 9}};
        three.faces = {{2, 3, 4}};
        const Tidied first = tidy(three, 1.0);
        MALLOY_CHECK_TRUE(first.joined_points == 1 && first.mesh.at(0).x == 0.0);
    }
    // A reach far smaller than a coordinate can show still joins equal places, however far out.
    Loose far_out = to_loose(box(1, 1, 1, {1e8, 0, 0}));
    const std::size_t count = far_out.points.size();
    for (auto& f : far_out.faces)
    {
        for (std::uint32_t& p : f)
        {
            far_out.points.push_back(far_out.points[p]);
            p = static_cast<std::uint32_t>(far_out.points.size() - 1);
        }
    }
    for (const Real reach : {1e-40, 1e-15, 1e-6})
    {
        const Tidied joined = tidy(far_out, reach);
        MALLOY_CHECK_TRUE(joined.ok() && joined.dropped_faces == 0);
        MALLOY_CHECK_EQ(joined.joined_points, far_out.points.size() - count);
        MALLOY_CHECK_NEAR(volume_of(joined.mesh), 1.0, 1e-6);
    }
    return 0;
}

// Anything may be in a file.
int malformed()
{
    constexpr Real endless = std::numeric_limits<Real>::infinity();
    const Loose good = to_loose(box());
    const auto refused = [&](const Loose& loose, Real reach) {
        const Tidied out = tidy(loose, reach);
        return !out.ok() && out.mesh.face_count() == 0;
    };
    MALLOY_CHECK_TRUE(tidy(good, 0.0).ok());
    for (const Real reach : {-1.0, 2e9, endless, std::numeric_limits<Real>::quiet_NaN()})
    {
        MALLOY_CHECK_TRUE(refused(good, reach));
    }
    Loose short_of_materials = good;
    short_of_materials.material.pop_back();
    MALLOY_CHECK_TRUE(refused(short_of_materials, 0.0));
    Loose plain = good;
    plain.material.clear();
    MALLOY_CHECK_TRUE(tidy(plain, 0.0).mesh.face_count() == 6);
    Loose endless_face = good;
    endless_face.faces[0].assign(max_corners + 1, 0);
    MALLOY_CHECK_TRUE(refused(endless_face, 0.0));
    endless_face.faces[0].pop_back(); // now only a face without an area
    MALLOY_CHECK_TRUE(tidy(endless_face, 0.0).dropped_faces == 1);

    // Single bad faces are dropped and counted, and the rest is kept.
    Loose bad = good;
    bad.points[0].x = endless;                  // three faces have this corner
    bad.faces.push_back({});                    // no corner
    bad.faces.push_back({1, 2});                // two
    bad.faces.push_back({1, 2, 4'000'000'000}); // one that is not there
    bad.faces.push_back({1, 2, 1, 3});          // one twice
    bad.faces.push_back({5, 5, 5, 5});          // all the same
    bad.material.clear();
    const Tidied rest = tidy(bad, 1e-6);
    MALLOY_CHECK_TRUE(rest.ok() && rest.dropped_faces == 8 && rest.mesh.face_count() == 3);
    MALLOY_CHECK_TRUE(rest.mesh.is_sound());
    for (Vec3& v : bad.points)
    {
        v.y = 1e300;
    }
    MALLOY_CHECK_TRUE(tidy(bad, 1e-6).mesh.face_count() == 0);
    MALLOY_CHECK_TRUE(tidy({}, 0.0).ok());

    Mesh mesh = box();
    for (const Real degrees : {-1.0, 181.0, endless, std::numeric_limits<Real>::quiet_NaN()})
    {
        MALLOY_CHECK_EQ(merge_flat(mesh, degrees), std::size_t{0});
    }
    MALLOY_CHECK_TRUE(same_bits(mesh, box()));
    return 0;
}

// Many edges at one point. Looked for one by one, each new edge among all the others there,
// this would take the square of their number.
int cone()
{
    constexpr std::uint32_t sides = 50'000;
    Loose loose;
    loose.points.push_back({0, 0, 1});
    for (std::uint32_t i = 0; i < sides; ++i)
    {
        const Real a = 2.0 * 3.14159265358979323846 * i / sides;
        loose.points.push_back({std::cos(a), std::sin(a), 0});
        loose.faces.push_back({0, 1 + i, 1 + (i + 1) % sides});
    }
    const Tidied out = tidy(loose, 0.0);
    MALLOY_CHECK_TRUE(out.mesh.face_count() == sides && out.loose_faces == 0);
    return 0;
}
} // namespace

int tidy_tests(); // called by main() in model_tests.cpp

int tidy_tests()
{
    return turned_over() != 0 || loose_triangles() != 0 || crowded_edges() != 0 ||
                   flat_outlines_that_touch() != 0 || joining() != 0 || malformed() != 0 ||
                   cone() != 0
             ? 1
             : 0;
}
