#include "helpers.hpp"
#include "known_answers.hpp"

#include <test_check.hpp>

#include <cmath>
#include <cstddef>
#include <iostream>
#include <iterator>
#include <string>
#include <vector>

#include <malloy/math/math.hpp>

// Thirteen shapes and a smoothed cube against numbers that were worked out without the
// library (known_answers.hpp), and the same shapes from a billionth of a meter to a hundred
// million, where nothing but the size may change.
namespace
{
using namespace model_tests;
using malloy::math::element;
using malloy::math::Mat3;

// One shape of each of the thirteen, `s` times as large.
std::vector<Mesh> shapes(Real s, const std::vector<Real>& round_steps = {1, 2, 3, 4, 8, 32})
{
    std::vector<Mesh> out;
    const Modifier wall{Rule::Hollow, {0.05 * s}, true};
    out.push_back(made_with(box(s, 2 * s, 3 * s), wall));
    Mesh two = box(s, 2 * s, 3 * s);
    act(two, {Tool::Paint, facing(two, {0, 0, 1}), {}, {}, {1}});
    out.push_back(made_with(two, wall));
    for (const Real sides : {6.0, 32.0})
    {
        Mesh cylinder;
        act(cylinder, {Tool::Cylinder, {}, {}, {}, {0.5 * s, 1.2 * s, sides, 0, 0, 0}});
        out.push_back(made_with(cylinder, {Rule::Hollow, {0.02 * s}, true}));
    }
    Mesh tapered = box(2 * s, 1.5 * s, s);
    act(tapered, {Tool::Pull, facing(tapered, {0, 0, 1}), {}, {}, {0.8 * s, 0, 0, 0, 0}});
    act(tapered,
        {Tool::Size, facing(tapered, {0, 0, 1}), {}, {}, {0.1 * s, 0, 1.3 * s, 0.5, 0.6, 1}});
    out.push_back(tapered);
    for (const Real steps : round_steps)
    {
        out.push_back(
            made_with(box(s, 0.8 * s, 0.5 * s), {Rule::Round, {0.06 * s, steps, 30}, true}));
    }
    for (const Vec3& by : {Vec3{0.7, 0.5, 1}, Vec3{0.5, 0.5, 1}})
    {
        Mesh half = box(1.2 * s, 0.8 * s, 0.5 * s, {0.4 * s, 0.1 * s, 0});
        act(half, {Tool::Size,
                   facing(half, {0, 0, 1}),
                   {},
                   {},
                   {0.4 * s, 0.1 * s, 0.25 * s, by.x, by.y, by.z}});
        out.push_back(made_with(half, {Rule::Mirror, {1, 1}, true}));
    }
    return out;
}

// The whole tensor along x, y and z, from the sorted moments and the turn of the library.
Mat3 along_the_axes(const malloy::rigid::MassProperties3D& m)
{
    const Mat3 turn = malloy::math::to_mat3(m.orientation);
    return turn * malloy::math::diagonal3(m.inertia) * malloy::math::transpose(turn);
}

int bodies()
{
    const std::vector<Mesh> made = shapes(1.0);
    MALLOY_CHECK_TRUE(made.size() == std::size(known_bodies));
    for (std::size_t i = 0; i < made.size(); ++i)
    {
        const KnownBody& known = known_bodies[i];
        const Weight w = weight_of(made[i]);
        if (!w.known)
        {
            std::cerr << known.name << ": " << w.reason << '\n';
        }
        MALLOY_CHECK_TRUE(w.known);
        MALLOY_CHECK_NEAR(w.volume, known.volume, 1e-12 * known.volume);
        MALLOY_CHECK_NEAR(w.total.mass, known.mass, 1e-12 * known.mass);
        MALLOY_CHECK_NEAR(w.total.center_of_mass.x, known.center[0], 1e-13);
        MALLOY_CHECK_NEAR(w.total.center_of_mass.y, known.center[1], 1e-13);
        MALLOY_CHECK_NEAR(w.total.center_of_mass.z, known.center[2], 1e-13);
        const Mat3 t = along_the_axes(w.total);
        const Real off = 1e-12 * (known.ixx + known.iyy + known.izz);
        MALLOY_CHECK_NEAR(element(t, 0, 0), known.ixx, off);
        MALLOY_CHECK_NEAR(element(t, 1, 1), known.iyy, off);
        MALLOY_CHECK_NEAR(element(t, 2, 2), known.izz, off);
        MALLOY_CHECK_NEAR(element(t, 0, 1), known.ixy, off);
        MALLOY_CHECK_NEAR(element(t, 0, 2), known.ixz, off);
        MALLOY_CHECK_NEAR(element(t, 1, 2), known.iyz, off);
    }
    const Weight two = weight_of(made[1]);
    MALLOY_CHECK_TRUE(two.by_material.size() == 2);
    MALLOY_CHECK_NEAR(two.by_material[0].second, two_materials_rest, 1e-9);
    MALLOY_CHECK_NEAR(two.by_material[1].second, two_materials_lid, 1e-9);
    return 0;
}

int smoothed()
{
    for (const Smoothed& known : smoothed_cube)
    {
        const Mesh mesh =
            made_with(box(), {Rule::Smooth, {static_cast<Real>(known.rounds)}, true});
        MALLOY_CHECK_TRUE(mesh.face_count() == static_cast<std::size_t>(known.faces));
        const Weight w = weight_of(mesh);
        MALLOY_CHECK_NEAR(w.volume, known.volume, 1e-13);
        MALLOY_CHECK_NEAR(w.total.inertia.x, 2700.0 * known.inertia, 1e-9);
        MALLOY_CHECK_NEAR(w.total.inertia.z, 2700.0 * known.inertia, 1e-9);
        MALLOY_CHECK_NEAR(bounds(mesh).high.x, known.corner, 1e-15);
    }
    return 0;
}

// Places that count as on a plane are so many parts of the model, never a fixed length.
int every_size()
{
    for (const Real s : {1e-9, 1e-6, 1e-3, 1e3, 1e6, 1e8})
    {
        // Two fewer, as the finest take the longest and show nothing more.
        const std::vector<Mesh> made = shapes(s, {1, 2, 3, 4});
        for (std::size_t i = 0; i < made.size(); ++i)
        {
            const std::size_t known = i < 9 ? i : i + 2;
            const Weight w = weight_of(made[i]);
            MALLOY_CHECK_TRUE(w.known);
            MALLOY_CHECK_NEAR(w.volume / (s * s * s), known_bodies[known].volume, 1e-12);
        }
    }
    // A slanted cut, and one far from the middle of the model's own space.
    for (const Real s : {1e-9, 1.0, 1e8})
    {
        Mesh cut = box(s, s, s);
        act(cut, {Tool::PlaneCut, {}, {}, {}, {0, 0, 0, 1, 1, 1, 1}});
        MALLOY_CHECK_NEAR(volume_of(cut) / (s * s * s), 0.5, 1e-12);
    }
    Mesh away = box(1, 1, 1, {1e8, 0, 0});
    act(away, {Tool::PlaneCut, {}, {}, {}, {1e8, 0, 0, 1, 1, 1, 1}});
    MALLOY_CHECK_NEAR(volume_of(away), 0.5, 1e-6);

    MALLOY_CHECK_FALSE(weight_of(box(1e-13, 1e-13, 1e-13)).known);
    MALLOY_CHECK_TRUE(weight_of(box(1e-11, 1e-11, 1e-11)).known);
    MALLOY_CHECK_TRUE(apply(box(), {Rule::Hollow, {0.9e-6}, true}).problem.find("thin") !=
                      std::string::npos);
    MALLOY_CHECK_NEAR(volume_of(made_with(box(), {Rule::Hollow, {1.1e-6}, true})) / 6.6e-6, 1.0,
                      1e-5);
    MALLOY_CHECK_FALSE(apply(box(), {Rule::Repeat, {3, 0, 0, 0}, true}).ok());
    return 0;
}
} // namespace

int known_answers_tests(); // called by main() in model_tests.cpp

int known_answers_tests()
{
    return bodies() != 0 || smoothed() != 0 || every_size() != 0 ? 1 : 0;
}
