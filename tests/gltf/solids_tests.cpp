#include <algorithm>
#include <array>
#include <cmath>
#include <string>
#include <utility>
#include <vector>

#include <malloy/gltf/gltf.hpp>
#include <malloy/math/math.hpp>
#include <malloy/model/steps.hpp>

#include "gltf/files.hpp"
#include "gltf/tests.hpp"
#include "test_check.hpp"

// What a model weighs by its shape, and what is said when it has no such weight.
namespace gltf_test
{
namespace
{
using namespace malloy;
using math::Real;
using math::Vec3;

const std::vector<std::size_t> first_part{0};
const std::vector<Real> water{1000.0};

Real mass(const gltf::Solid& solid)
{
    const model::Weight weight = model::weigh(solid.mesh, solid.trouble, water);
    return weight.known ? weight.total.mass : -1.0;
}

gltf::Model box_with(const std::vector<std::uint16_t>& corners)
{
    File file;
    file.floats(box_points(1, 2, 3), "VEC3", 3);
    file.corners(corners);
    file.text = "\"meshes\":[" + mesh(0, 1) + "],\"nodes\":[{\"mesh\":0}]";
    return gltf::read(file.glb()).model;
}

int faces()
{
    const gltf::Solid good = gltf::solid(box_with(box_corners()), first_part);
    MALLOY_CHECK_TRUE(good.ok() && good.notes.empty() && !good.turned);
    MALLOY_CHECK_EQ(good.mesh.point_count(), std::size_t{8}); // 36 were drawn
    MALLOY_CHECK_NEAR(mass(good), 6000.0, 1e-9);

    std::vector<std::uint16_t> one = box_corners();
    std::swap(one[1], one[2]);
    const gltf::Solid turned = gltf::solid(box_with(one), first_part);
    MALLOY_CHECK_TRUE(turned.ok() && turned.turned);
    MALLOY_CHECK_NEAR(mass(turned), 6000.0, 1e-9);
    MALLOY_CHECK_EQ(turned.notes.size(), std::size_t{1});
    MALLOY_CHECK_EQ(turned.notes[0], std::string{"1 face pointed inward and was turned."});

    std::vector<std::uint16_t> all = box_corners();
    std::reverse(all.begin(), all.end());
    const gltf::Solid inside_out = gltf::solid(box_with(all), first_part);
    MALLOY_CHECK_TRUE(inside_out.ok() && inside_out.turned);
    MALLOY_CHECK_NEAR(mass(inside_out), 6000.0, 1e-9);
    MALLOY_CHECK_EQ(inside_out.notes.size(), std::size_t{1});
    MALLOY_CHECK_EQ(inside_out.notes[0], std::string{"One piece was inside out and was turned."});

    const std::vector<std::uint16_t> open(box_corners().begin(), box_corners().end() - 3);
    const gltf::Solid hole = gltf::solid(box_with(open), first_part);
    MALLOY_CHECK_EQ(hole.problem,
                    std::string{"The model is open: 3 edges have a face on one side only. So its "
                                "mass can't be worked out from its shape."});
    MALLOY_CHECK_EQ(hole.trouble.open_edges.size(), std::size_t{3});
    MALLOY_CHECK_EQ(hole.mesh.face_count(), std::size_t{11}); // still there to look at

    // Open, and one face turned over: the number of the edges is that of the hole.
    std::vector<std::uint16_t> both = open;
    std::swap(both[1], both[2]);
    const gltf::Solid worse = gltf::solid(box_with(both), first_part);
    MALLOY_CHECK_TRUE(!worse.ok() && worse.turned);
    MALLOY_CHECK_EQ(worse.trouble.open_edges.size(), std::size_t{3});

    std::vector<std::uint16_t> twice = box_corners();
    twice.insert(twice.end(), {0, 2, 1, 5, 5, 6});
    const gltf::Solid double_face = gltf::solid(box_with(twice), first_part);
    MALLOY_CHECK_TRUE(double_face.ok());
    MALLOY_CHECK_EQ(double_face.notes[0],
                    std::string{"2 faces without an area, or there twice, were left out."});

    // A wall inside, where three faces meet at each of its edges.
    std::vector<std::uint16_t> wall = box_corners();
    wall.insert(wall.end(), {0, 3, 7, 0, 7, 4});
    const gltf::Solid walled = gltf::solid(box_with(wall), first_part);
    MALLOY_CHECK_FALSE(walled.ok());
    MALLOY_CHECK_TRUE(walled.problem.find("2 edges belong to more than two faces") !=
                      std::string::npos);
    gltf::Model two = box_with(wall);
    two.parts.push_back(two.parts[0]);
    for (Vec3& p : two.parts[1].points)
    {
        p.x += 9.0;
    }
    MALLOY_CHECK_TRUE(gltf::solid(two, std::vector<std::size_t>{0, 1})
                          .problem.find("4 edges belong to more than two faces") !=
                      std::string::npos);

    // Closed, and pressed flat: it has no inside.
    File flat;
    flat.floats({0, 0, 0, 1, 0, 0, 0, 1, 0, 1, 1, 0}, "VEC3", 3);
    flat.corners({0, 2, 1, 0, 1, 3, 1, 2, 3, 0, 3, 2});
    flat.text = "\"meshes\":[" + mesh(0, 1) + "],\"nodes\":[{\"mesh\":0}]";
    const gltf::Solid pressed = gltf::solid(gltf::read(flat.glb()).model, first_part);
    MALLOY_CHECK_FALSE(pressed.ok());
    MALLOY_CHECK_TRUE(mass(pressed) < 0.0);
    return 0;
}

// A box inside a box, its faces toward the middle: a hollow one, and it stays that.
int hollow()
{
    std::vector<float> points = box_points(1, 2, 3);
    for (const float v : box_points(0.5F, 1.0F, 1.5F))
    {
        points.push_back(v + 0.25F);
    }
    std::vector<std::uint16_t> corners = box_corners();
    for (std::size_t i = 0; i < box_corners().size(); i += 3)
    {
        for (const std::size_t k : {0U, 2U, 1U})
        {
            corners.push_back(static_cast<std::uint16_t>(box_corners()[i + k] + 8));
        }
    }
    File file;
    file.floats(points, "VEC3", 3);
    file.corners(corners);
    file.text = "\"meshes\":[" + mesh(0, 1) + "],\"nodes\":[{\"mesh\":0}]";
    const gltf::Model model = gltf::read(file.glb()).model;
    const gltf::Solid solid = gltf::solid(model, first_part);
    MALLOY_CHECK_TRUE(solid.ok() && !solid.turned);
    MALLOY_CHECK_NEAR(mass(solid), 6000.0 - 750.0, 1e-9);
    gltf::Model painted = model;
    painted.parts[0].look.assign(painted.parts[0].look.size(), 7);
    MALLOY_CHECK_TRUE(gltf::solid(painted, first_part).ok()); // whatever its walls are made of

    // The same with the inner one facing outward is two solids in one place.
    for (std::size_t i = 36; i < 72; i += 3)
    {
        std::swap(corners[i + 1], corners[i + 2]);
    }
    File doubled;
    doubled.floats(points, "VEC3", 3);
    doubled.corners(corners);
    doubled.text = file.text;
    const gltf::Solid twice = gltf::solid(gltf::read(doubled.glb()).model, first_part);
    MALLOY_CHECK_EQ(twice.problem, std::string{"12 faces lie inside another piece. So its mass "
                                               "can't be worked out from its shape."});
    return 0;
}

// Some parts as one body.
int together()
{
    const auto two = [](const std::string& move)
    {
        File file = box_file(1, 2, 3);
        file.text = "\"meshes\":[" + mesh(0, 1) +
                    "],\"nodes\":[{\"mesh\":0},{\"mesh\":0,\"translation\":" + move +
                    "},{\"mesh\":0,\"translation\":[50,0,0]}]";
        return gltf::read(file.glb()).model;
    };
    const std::vector<std::size_t> both{0, 1};
    const gltf::Solid apart = gltf::solid(two("[4,0,0]"), both);
    MALLOY_CHECK_TRUE(apart.ok());
    MALLOY_CHECK_EQ(apart.trouble.pieces, std::size_t{2});
    MALLOY_CHECK_NEAR(mass(apart), 12000.0, 1e-8);
    // Side by side with a whole side in common, where each edge would have four faces.
    const gltf::Solid touching = gltf::solid(two("[1,0,0]"), both);
    MALLOY_CHECK_EQ(touching.problem, std::string{});
    MALLOY_CHECK_NEAR(mass(touching), 12000.0, 1e-8);
    const gltf::Solid crossing = gltf::solid(two("[0.5,0.5,0.5]"), both);
    MALLOY_CHECK_TRUE(crossing.problem.find("through each other") != std::string::npos);
    // Each alone is fine. A number that is no part is no part.
    MALLOY_CHECK_NEAR(mass(gltf::solid(two("[0.5,0.5,0.5]"), std::vector<std::size_t>{1, 9})),
                      6000.0, 1e-8);
    MALLOY_CHECK_FALSE(gltf::solid(two("[4,0,0]"), {}).ok());
    return 0;
}

// Each part keeps its own corners and its own looks when some are put together.
int looks_of_parts()
{
    File file = box_file(1, 2, 3);
    file.text = "\"materials\":[{},{},{},{}],\"meshes\":[" + mesh(0, 1, ",\"material\":3") + "," +
                mesh(0, 1, ",\"material\":2") +
                "],\"nodes\":[{\"mesh\":0},{\"mesh\":1,\"translation\":[4,0,0]}]";
    const gltf::Read read = gltf::read(file.glb());
    MALLOY_CHECK_EQ(read.problem, std::string{});
    const std::vector<std::size_t> both{0, 1};
    const model::Loose loose = gltf::loose(read.model, both);
    MALLOY_CHECK_EQ(loose.faces.size(), std::size_t{24});
    for (std::size_t f = 0; f < 24; ++f)
    {
        const bool second = f >= 12;
        MALLOY_CHECK_EQ(int{loose.material[f]}, second ? 2 : 3);
        for (const std::uint32_t p : loose.faces[f])
        {
            MALLOY_CHECK_EQ(loose.points[p].x >= 4.0, second);
        }
    }

    // The whole weighs as the one material that is picked for it, and each face keeps its own.
    const gltf::Solid solid = gltf::solid(read.model, both);
    MALLOY_CHECK_EQ(solid.problem, std::string{});
    MALLOY_CHECK_NEAR(mass(solid), 12000.0, 1e-8);
    std::array<int, 4> faces_of{};
    for (const model::Face& face : solid.mesh.faces())
    {
        ++faces_of.at(face.material);
    }
    MALLOY_CHECK_TRUE(faces_of == (std::array<int, 4>{0, 0, 12, 12}));

    // What was left out of each of them is counted together.
    File doubled = box_file(1, 2, 3);
    std::vector<std::uint16_t> corners = box_corners();
    corners.insert(corners.end(), {0, 2, 1, 5, 5, 6});
    const int twice = doubled.corners(corners);
    doubled.text = "\"meshes\":[" + mesh(0, twice) +
                   "],\"nodes\":[{\"mesh\":0},{\"mesh\":0,\"translation\":[4,0,0]}]";
    const gltf::Solid counted = gltf::solid(gltf::read(doubled.glb()).model, both);
    MALLOY_CHECK_EQ(counted.notes.size(), std::size_t{1});
    MALLOY_CHECK_EQ(counted.notes[0],
                    std::string{"4 faces without an area, or there twice, were left out."});

    // A model that a program put together itself may be short of looks, or name corners that are
    // not there. A wrong corner never becomes one of the next part.
    gltf::Model odd = read.model;
    odd.parts[0].look.clear();
    MALLOY_CHECK_NEAR(mass(gltf::solid(odd, both)), 12000.0, 1e-8);
    MALLOY_CHECK_EQ(int{gltf::loose(odd, both).material[0]}, 0);
    odd.parts[0].triangles[0][1] = static_cast<std::uint32_t>(odd.parts[0].points.size());
    MALLOY_CHECK_EQ(gltf::loose(odd, both).faces[0][1], gltf::none);
    MALLOY_CHECK_FALSE(gltf::solid(odd, both).ok());
    return 0;
}

// Corners that are written a little apart are one, and those of a fine edge are not.
int seams()
{
    const auto with_gap = [](float gap)
    {
        std::vector<float> apart;
        const std::vector<float> points = box_points(1, 1, 1);
        for (std::size_t c = 0; c < box_corners().size(); ++c)
        {
            const std::size_t p = box_corners()[c];
            apart.insert(apart.end(), {points[3 * p] * (c % 2 == 0 ? 1.0F : 1.0F - gap),
                                       points[3 * p + 1], points[3 * p + 2]});
        }
        File file;
        file.floats(apart, "VEC3", 3);
        file.text = "\"meshes\":[{\"primitives\":[{\"attributes\":{\"POSITION\":0}}]}],"
                    "\"nodes\":[{\"mesh\":0}]";
        return gltf::solid(gltf::read(file.glb()).model, first_part);
    };
    MALLOY_CHECK_TRUE(with_gap(0.0F).ok());
    MALLOY_CHECK_TRUE(with_gap(3e-7F).ok());
    MALLOY_CHECK_EQ(with_gap(3e-7F).mesh.point_count(), std::size_t{8});
    MALLOY_CHECK_FALSE(with_gap(1e-4F).ok());
    return 0;
}

// A pointed roof with many sides has all of its faces at one point. It is checked, and so
// many solids in one place are not, since that would take hours.
int crowd()
{
    const int sides = 1000;
    std::vector<float> points{0, 1, 0, 0, 0, 0};
    std::vector<std::uint16_t> corners;
    for (int i = 0; i < sides; ++i)
    {
        const double turn = 2.0 * 3.14159265358979 * i / sides;
        points.insert(points.end(), {static_cast<float>(std::cos(turn)), 0.0F,
                                     static_cast<float>(-std::sin(turn))});
        const auto here = static_cast<std::uint16_t>(2 + i);
        const auto next = static_cast<std::uint16_t>(2 + (i + 1) % sides);
        corners.insert(corners.end(), {0, here, next, 1, next, here});
    }
    File file;
    file.floats(points, "VEC3", 3);
    file.corners(corners);
    file.text = "\"meshes\":[" + mesh(0, 1) + "],\"nodes\":[{\"mesh\":0}]";
    const gltf::Solid roof = gltf::solid(gltf::read(file.glb()).model, first_part);
    MALLOY_CHECK_EQ(roof.problem, std::string{});
    // A third of its height times the floor of a thousand sides.
    MALLOY_CHECK_NEAR(mass(roof), 1000.0 / 3.0 * 500.0 * std::sin(3.14159265358979 / 500.0),
                      1e-3);

    // 4,000 boxes that lean into each other: 48,000 faces, each with most of the others.
    File often = box_file(1, 2, 3);
    std::string nodes;
    std::vector<std::size_t> all;
    for (int i = 0; i < 4'000; ++i)
    {
        nodes += (i == 0 ? "{\"mesh\":0,\"translation\":[" : ",{\"mesh\":0,\"translation\":[") +
                 std::to_string(i * 1e-5) + ",0,0],\"rotation\":[0.5,0.5,0.5,0.5]}";
        all.push_back(static_cast<std::size_t>(i));
    }
    often.text = "\"meshes\":[" + mesh(0, 1) + "],\"nodes\":[" + nodes + "]";
    MALLOY_CHECK_EQ(
        gltf::solid(gltf::read(often.glb()).model, all).problem,
        std::string{"Too many faces of this model are in the same place to check them. "
                    "So its mass can't be worked out from its shape."});
    return 0;
}

model::Loose loose_box(const Vec3& size, const Vec3& center)
{
    model::Mesh mesh;
    model::apply(
        mesh,
        {model::Tool::Box, {}, {}, {}, {size.x, size.y, size.z, center.x, center.y, center.z}});
    return model::to_loose(mesh);
}

int skins()
{
    // A plate of side a: m a^2 / 12 about its own sides and twice that about the upright.
    model::Loose plate;
    plate.points = {Vec3{10, 20, 5}, Vec3{13, 20, 5}, Vec3{13, 23, 5}, Vec3{10, 23, 5}};
    plate.faces = {{0, 1, 2, 3}};
    const rigid::MassProperties3D flat = gltf::spread_over_surface(plate, 8.0);
    MALLOY_CHECK_NEAR(flat.mass, 8.0, 0.0);
    MALLOY_CHECK_NEAR(math::length(flat.center_of_mass - Vec3{11.5, 21.5, 5.0}), 0.0, 1e-12);
    MALLOY_CHECK_NEAR(flat.inertia.x, 6.0, 1e-12);
    MALLOY_CHECK_NEAR(flat.inertia.y, 6.0, 1e-12);
    MALLOY_CHECK_NEAR(flat.inertia.z, 12.0, 1e-12);

    // The six sides of a box of 2 by 3 by 4, each a plate with its share of the mass, moved out
    // from the middle. About x, for the sides of area A with half the way h between them:
    //   the two across x (A 12): (3^2 + 4^2) / 12
    //   the two across y (A 8):  4^2 / 12 + 1.5^2
    //   the two across z (A 6):  3^2 / 12 + 2^2
    const Real area = 2.0 * (12.0 + 8.0 + 6.0);
    const Real about_x =
        2.0 * (12.0 * 25.0 / 12.0 + 8.0 * (16.0 / 12.0 + 2.25) + 6.0 * (9.0 / 12.0 + 4.0)) / area;
    const Real about_y =
        2.0 * (12.0 * (16.0 / 12.0 + 1.0) + 8.0 * 20.0 / 12.0 + 6.0 * (4.0 / 12.0 + 4.0)) / area;
    const Real about_z =
        2.0 * (12.0 * (9.0 / 12.0 + 1.0) + 8.0 * (4.0 / 12.0 + 2.25) + 6.0 * 13.0 / 12.0) / area;
    for (const Vec3& center : {Vec3{}, Vec3{5.0, -7.0, 1e5}})
    {
        const rigid::MassProperties3D box =
            gltf::spread_over_surface(loose_box(Vec3{2, 3, 4}, center), 3.0);
        MALLOY_CHECK_NEAR(math::length(box.center_of_mass - center), 0.0, 1e-9);
        MALLOY_CHECK_NEAR(box.inertia.x, 3.0 * about_z, 1e-8);
        MALLOY_CHECK_NEAR(box.inertia.y, 3.0 * about_y, 1e-8);
        MALLOY_CHECK_NEAR(box.inertia.z, 3.0 * about_x, 1e-8);
    }

    // A hole moves the balance point away from it.
    model::Loose tub = loose_box(Vec3{2, 2, 2}, Vec3{});
    tub.faces.erase(std::find_if(tub.faces.begin(), tub.faces.end(),
                                 [&](const auto& face)
                                 {
                                     return std::all_of(face.begin(), face.end(),
                                                        [&](std::uint32_t p)
                                                        { return tub.points[p].z > 0.0; });
                                 }));
    // Five sides: the floor at -1 and four around 0.
    MALLOY_CHECK_NEAR(gltf::spread_over_surface(tub, 1.0).center_of_mass.z, -0.2, 1e-12);

    // A bent piece with six corners, drawn as one face: a square of 2 without a square of 1.
    model::Loose bent;
    bent.points = {Vec3{0, 0, 0}, Vec3{2, 0, 0}, Vec3{2, 1, 0},
                   Vec3{1, 1, 0}, Vec3{1, 2, 0}, Vec3{0, 2, 0}};
    for (std::uint32_t start = 0; start < 6; ++start)
    {
        bent.faces.assign(1, {});
        for (std::uint32_t i = 0; i < 6; ++i)
        {
            bent.faces[0].push_back((start + i) % 6);
        }
        const rigid::MassProperties3D own = gltf::spread_over_surface(bent, 3.0);
        // (4 x 1 - 1 x 1.5) / 3 along both.
        MALLOY_CHECK_NEAR(math::length(own.center_of_mass - Vec3{2.5 / 3, 2.5 / 3, 0}), 0.0,
                          1e-12);
        // About the upright: the whole square's, less that of the one cut out, both moved.
        const Real whole = 4.0 * 8.0 / 12.0 + 4.0 * 2.0;
        const Real cut = 2.0 / 12.0 + 2.0 * 1.5 * 1.5;
        MALLOY_CHECK_NEAR(own.inertia.z, whole - cut - 3.0 * 2.0 * 6.25 / 9.0, 1e-12);
    }

    // A plate of 1 by 3 that leans: its numbers together with its turn give back what the sum
    // over the plate says for the axes of the world.
    const Vec3 along = Vec3{2, 1, 2} / 3.0;
    const Vec3 across = Vec3{-2, 2, 1} / 3.0;
    model::Loose leaning;
    leaning.points = {along * -1.5 - across * 0.5, along * 1.5 - across * 0.5,
                      along * 1.5 + across * 0.5, across * 0.5 - along * 1.5};
    leaning.faces = {{0, 1, 2, 3}};
    const rigid::MassProperties3D leans = gltf::spread_over_surface(leaning, 12.0);
    for (const Vec3& axis : {Vec3{1, 0, 0}, Vec3{0, 1, 0}, Vec3{0, 0, 1}, along, across})
    {
        const Real a = math::dot(axis, along);
        const Real c = math::dot(axis, across);
        const Real expected = 9.0 * (1.0 - a * a) + 1.0 * (1.0 - c * c);
        const Vec3 own = math::rotate(math::conjugate(leans.orientation), axis);
        MALLOY_CHECK_NEAR(own.x * own.x * leans.inertia.x + own.y * own.y * leans.inertia.y +
                              own.z * own.z * leans.inertia.z,
                          expected, 1e-10);
    }

    for (const Real bad : {0.0, -1.0, std::nan(""), HUGE_VAL})
    {
        MALLOY_CHECK_EQ(gltf::spread_over_surface(plate, bad).mass, 0.0);
    }
    MALLOY_CHECK_EQ(gltf::spread_over_surface({}, 1.0).mass, 0.0);
    // So large and heavy that what it takes to turn it is past the largest number.
    model::Loose wide = plate;
    for (Vec3& p : wide.points)
    {
        p = p * 100.0;
    }
    MALLOY_CHECK_EQ(gltf::spread_over_surface(wide, 1e305).mass, 0.0);
    model::Loose speck = plate;
    for (Vec3& p : speck.points)
    {
        p = (p - plate.points[0]) * 1e-13;
    }
    MALLOY_CHECK_EQ(gltf::spread_over_surface(speck, 1.0).mass, 0.0);
    plate.faces = {{0, 1, 7}};
    MALLOY_CHECK_EQ(gltf::spread_over_surface(plate, 1.0).mass, 0.0);
    plate.faces = {{0, 1, 1}};
    MALLOY_CHECK_EQ(gltf::spread_over_surface(plate, 1.0).mass, 0.0);
    return 0;
}
} // namespace

int solids()
{
    return faces() | hollow() | together() | looks_of_parts() | seams() | crowd() | skins();
}
} // namespace gltf_test
