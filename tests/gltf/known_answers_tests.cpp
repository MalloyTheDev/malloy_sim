#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

#include <malloy/gltf/gltf.hpp>
#include <malloy/math/math.hpp>

#include "gltf/files.hpp"
#include "gltf/tests.hpp"
#include "test_check.hpp"

namespace gltf_test
{
namespace
{
using namespace malloy;
using math::Real;
using math::Vec3;

const std::vector<std::size_t> first_part{0};

bool near(const Vec3& a, const Vec3& b, Real reach) { return math::length(a - b) <= reach; }

bool has_point(const gltf::Part& part, const Vec3& at, Real reach = 1e-6)
{
    return std::any_of(part.points.begin(), part.points.end(),
                       [&](const Vec3& p) { return near(p, at, reach); });
}

// Every normal stands on its triangle, on the outer side.
bool normals_fit(const gltf::Part& part)
{
    if (part.normals.size() != part.points.size())
    {
        return false;
    }
    for (const auto& [a, b, c] : part.triangles)
    {
        const Vec3 out = math::normalize(
            math::cross(part.points[b] - part.points[a], part.points[c] - part.points[a]));
        for (const std::uint32_t p : {a, b, c})
        {
            const auto& n = part.normals[p];
            if (math::dot(out, Vec3{n[0], n[1], n[2]}) < 0.5)
            {
                return false;
            }
        }
    }
    return true;
}

Real volume(const gltf::Model& model, std::size_t part = 0)
{
    const gltf::Solid solid = gltf::solid(model, std::vector<std::size_t>{part});
    if (!solid.ok() || solid.turned)
    {
        return -1.0;
    }
    const std::vector<Real> water{1000.0};
    const model::Weight weight = model::weigh(solid.mesh, solid.trouble, water);
    return weight.known ? weight.volume : -1.0;
}

// In the file y is up. A box 1 wide, 2 tall and 3 deep is 2 m tall here.
int upright()
{
    const gltf::Read read = gltf::read(box_file(1.0F, 2.0F, 3.0F).glb());
    MALLOY_CHECK_EQ(read.problem, std::string{});
    MALLOY_CHECK_TRUE(read.notes.empty());
    MALLOY_CHECK_EQ(read.model.parts.size(), std::size_t{1});
    MALLOY_CHECK_EQ(read.model.made_by, std::string{"By hand"});
    const gltf::Part& part = read.model.parts[0];
    MALLOY_CHECK_EQ(part.name, std::string{"Mesh"});
    MALLOY_CHECK_EQ(part.triangles.size(), std::size_t{12});
    MALLOY_CHECK_TRUE(has_point(part, Vec3{1.0, -3.0, 2.0}, 0.0));
    MALLOY_CHECK_TRUE(has_point(part, Vec3{0.0, 0.0, 2.0}, 0.0));
    MALLOY_CHECK_TRUE(near(read.model.box.low, Vec3{0.0, -3.0, 0.0}, 0.0));
    MALLOY_CHECK_TRUE(near(read.model.box.high, Vec3{1.0, 0.0, 2.0}, 0.0));
    MALLOY_CHECK_TRUE(normals_fit(part));
    MALLOY_CHECK_NEAR(volume(read.model), 6.0, 1e-12);

    const gltf::Solid solid = gltf::solid(read.model, first_part);
    const std::vector<Real> densities{2.0};
    const model::Weight weight = model::weigh(solid.mesh, solid.trouble, densities);
    MALLOY_CHECK_TRUE(near(weight.total.center_of_mass, Vec3{0.5, -1.5, 1.0}, 1e-12));
    MALLOY_CHECK_NEAR(weight.total.mass, 12.0, 1e-12);
    // m (b^2 + c^2) / 12, the smallest first.
    MALLOY_CHECK_NEAR(weight.total.inertia.x, 5.0, 1e-11);
    MALLOY_CHECK_NEAR(weight.total.inertia.y, 10.0, 1e-11);
    MALLOY_CHECK_NEAR(weight.total.inertia.z, 13.0, 1e-11);
    return 0;
}

// Sizes first, then the turn, then the move, and the parent's after that. A quarter turn about
// the file's y takes its x to -z and its z to x.
int placed()
{
    const std::string quarter = "\"rotation\":[0,0.70710678118654752,0,0.70710678118654752]";
    File file = box_file(1.0F, 2.0F, 3.0F);
    file.text = "\"meshes\":[" + mesh(0, 1) +
                "],\"nodes\":[{\"children\":[1],\"translation\":[10,20,30]},"
                "{\"mesh\":0,\"name\":\"Turned\",\"translation\":[1,0,0]," +
                quarter + ",\"scale\":[2,1,1]}],\"scenes\":[{\"nodes\":[0]}]";
    const gltf::Read read = gltf::read(file.glb());
    MALLOY_CHECK_EQ(read.problem, std::string{});
    MALLOY_CHECK_EQ(read.model.parts[0].name, std::string{"Turned"});
    // The corner (1, 2, 3): sized (2, 2, 3), turned (3, 2, -2), moved (14, 22, 28), upright.
    MALLOY_CHECK_TRUE(has_point(read.model.parts[0], Vec3{14.0, -28.0, 22.0}, 1e-12));
    MALLOY_CHECK_TRUE(normals_fit(read.model.parts[0]));
    MALLOY_CHECK_NEAR(volume(read.model), 12.0, 1e-10);

    // The same place as a matrix, column by column.
    File matrix = file;
    matrix.text =
        "\"meshes\":[" + mesh(0, 1) +
        "],\"nodes\":[{\"mesh\":0,\"matrix\":[0,0,-2,0, 0,1,0,0, 1,0,0,0, 11,20,30,1]}]";
    const gltf::Read other = gltf::read(matrix.glb());
    MALLOY_CHECK_EQ(other.problem, std::string{});
    for (const Vec3& p : read.model.parts[0].points)
    {
        MALLOY_CHECK_TRUE(has_point(other.model.parts[0], p, 1e-12));
    }
    return 0;
}

// A copy that is turned over, as the left wing of a plane is, still has its outside outside.
int mirrored()
{
    File file = box_file(1.0F, 2.0F, 3.0F);
    const int normals = file.floats(
        []
        {
            std::vector<float> out; // from the middle of the box outward
            for (int i = 0; i < 8; ++i)
            {
                out.insert(out.end(), {(i & 1) != 0 ? 0.577350F : -0.577350F,
                                       (i & 2) != 0 ? 0.577350F : -0.577350F,
                                       (i & 4) != 0 ? 0.577350F : -0.577350F});
            }
            return out;
        }(),
        "VEC3", 3);
    file.text = "\"meshes\":[{\"primitives\":[{\"attributes\":{\"POSITION\":0,\"NORMAL\":" +
                std::to_string(normals) +
                "},\"indices\":1}]}],\"nodes\":[{\"mesh\":0},"
                "{\"mesh\":0,\"scale\":[-1,1,1],\"translation\":[-5,0,0]}]";
    const gltf::Read read = gltf::read(file.glb());
    MALLOY_CHECK_EQ(read.problem, std::string{});
    MALLOY_CHECK_EQ(read.model.parts.size(), std::size_t{2});
    MALLOY_CHECK_EQ(read.model.parts[0].name, std::string{"Part 1"});
    MALLOY_CHECK_EQ(read.model.parts[1].name, std::string{"Part 2"});
    for (std::size_t p = 0; p < 2; ++p)
    {
        MALLOY_CHECK_EQ(read.model.parts[p].points.size(), std::size_t{8}); // kept, not made flat
        MALLOY_CHECK_NEAR(volume(read.model, p), 6.0, 1e-12);
        const Vec3 middle = p == 0 ? Vec3{0.5, -1.5, 1.0} : Vec3{-5.5, -1.5, 1.0};
        for (std::size_t i = 0; i < 8; ++i)
        {
            const auto& n = read.model.parts[p].normals[i];
            const Vec3 out = read.model.parts[p].points[i] - middle;
            MALLOY_CHECK_TRUE(n[0] * out.x > 0 && n[1] * out.y > 0 && n[2] * out.z > 0);
        }
    }

    // A normal stays upright on its face when the box is stretched. The face x = 1 of a prism
    // that leans: its normal (1, 1, 0) / sqrt 2 becomes (1/3, 1, 0) after x is three times as long.
    File lean;
    lean.floats({1, 0, 0, 0, 1, 0, 0, 1, 1}, "VEC3", 3);
    lean.floats(
        {0.70710678F, 0.70710678F, 0, 0.70710678F, 0.70710678F, 0, 0.70710678F, 0.70710678F, 0},
        "VEC3", 3);
    lean.text = "\"meshes\":[{\"primitives\":[{\"attributes\":{\"POSITION\":0,\"NORMAL\":1}}]}],"
                "\"nodes\":[{\"mesh\":0,\"scale\":[3,1,1]}]";
    const gltf::Read leaning = gltf::read(lean.glb());
    MALLOY_CHECK_EQ(leaning.problem, std::string{});
    const auto& n = leaning.model.parts[0].normals[0];
    const Real length = std::sqrt(1.0 / 9.0 + 1.0);
    MALLOY_CHECK_NEAR(n[0], 1.0 / 3.0 / length, 1e-6);
    MALLOY_CHECK_NEAR(n[1], 0.0, 1e-6);
    MALLOY_CHECK_NEAR(n[2], 1.0 / length, 1e-6);
    return 0;
}

// Two bones hold a box: its lower half by the first, its upper half by the second, which is
// half a meter higher in the file than when they were joined. The object's own place counts
// for nothing then (section 3.7.3.3).
int held_by_bones()
{
    File file = box_file(1.0F, 2.0F, 3.0F);
    std::vector<std::uint8_t> joints;
    std::vector<float> weights;
    for (int i = 0; i < 8; ++i)
    {
        joints.insert(joints.end(), {0, 1, 0, 0});
        const bool upper = (i & 2) != 0;
        // The two at x = 1 are held half by each.
        const float up = (i & 1) != 0 ? 0.5F : upper ? 1.0F : 0.0F;
        weights.insert(weights.end(), {1.0F - up, up, 0.0F, 0.0F});
    }
    const int which = file.list_of(joints, 5121, "VEC4", 4);
    const int how = file.floats(weights, "VEC4", 4);
    const int back = file.floats({1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0,  0, 1,
                                  1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, -2, 0, 1},
                                 "MAT4", 16);
    file.text = "\"meshes\":[{\"primitives\":[{\"attributes\":{\"POSITION\":0,\"JOINTS_0\":" +
                std::to_string(which) + ",\"WEIGHTS_0\":" + std::to_string(how) +
                "},\"indices\":1}]}],\"skins\":[{\"joints\":[1,2],\"inverseBindMatrices\":" +
                std::to_string(back) +
                "}],\"nodes\":[{\"mesh\":0,\"skin\":0,\"translation\":[100,0,0]},"
                "{\"translation\":[7,0,0],\"children\":[2]},{\"translation\":[0,2.5,0]}]";
    const gltf::Read read = gltf::read(file.glb());
    MALLOY_CHECK_EQ(read.problem, std::string{});
    const gltf::Part& part = read.model.parts[0];
    MALLOY_CHECK_TRUE(has_point(part, Vec3{7.0, 0.0, 0.0}, 1e-12));   // (0, 0, 0), first bone
    MALLOY_CHECK_TRUE(has_point(part, Vec3{7.0, 0.0, 2.5}, 1e-12));   // (0, 2, 0), second bone
    MALLOY_CHECK_TRUE(has_point(part, Vec3{8.0, 0.0, 2.25}, 1e-12));  // (1, 2, 0), both
    MALLOY_CHECK_TRUE(has_point(part, Vec3{8.0, -3.0, 0.25}, 1e-12)); // (1, 0, 3), both
    return 0;
}

// Bones in a place that is turned over turn the figure over with it, and its outside stays
// outside. The object's own place still counts for nothing, also when that is turned over.
int mirrored_bones()
{
    File file = box_file(1.0F, 2.0F, 3.0F);
    const int which = file.list_of(std::vector<std::uint8_t>(32, 0), 5121, "VEC4", 4);
    std::vector<float> weights;
    for (int i = 0; i < 8; ++i)
    {
        weights.insert(weights.end(), {1.0F, 0.0F, 0.0F, 0.0F});
    }
    const int how = file.floats(weights, "VEC4", 4);
    const auto with = [&](const std::string& root, const std::string& own)
    {
        file.text =
            "\"meshes\":[{\"primitives\":[{\"attributes\":{\"POSITION\":0,\"JOINTS_0\":" +
            std::to_string(which) + ",\"WEIGHTS_0\":" + std::to_string(how) +
            "},\"indices\":1}]}],\"skins\":[{\"joints\":[2]}],\"nodes\":[{\"mesh\":0,\"skin\":0" +
            own + "},{\"children\":[2]" + root + "},{}]";
        return gltf::read(file.glb());
    };
    const std::string over = ",\"scale\":[-1,1,1]";
    const gltf::Read turned = with(over, "");
    MALLOY_CHECK_EQ(turned.problem, std::string{});
    MALLOY_CHECK_EQ(turned.model.box.low.x, -1.0);
    MALLOY_CHECK_NEAR(volume(turned.model), 6.0, 1e-12);
    MALLOY_CHECK_TRUE(normals_fit(turned.model.parts[0]));
    const gltf::Read plain = with("", over);
    MALLOY_CHECK_EQ(plain.model.box.high.x, 1.0);
    MALLOY_CHECK_NEAR(volume(plain.model), 6.0, 1e-12);
    return 0;
}

// A shape that is mixed in as the file stands: its points and normals count, each times how much
// of it there is. The object's word goes before that of the mesh.
int mixed_shapes()
{
    File file;
    file.floats({0, 0, 0, 1, 0, 0, 0, 1, 0}, "VEC3", 3);
    file.floats({0, 0, 1, 0, 0, 1, 0, 0, 1}, "VEC3", 3);
    file.floats({0, 0, 4, 0, 0, 4, 0, 0, 8}, "VEC3", 3);
    file.floats({0, -2, 0, 0, -2, 0, 0, -2, 0}, "VEC3", 3);
    const auto with = [&](const std::string& node)
    {
        file.text = "\"meshes\":[{\"weights\":[0.0,0.25],\"primitives\":[{\"attributes\":{"
                    "\"POSITION\":0,\"NORMAL\":1},\"targets\":[{\"POSITION\":1},{\"POSITION\":2,"
                    "\"NORMAL\":3}]}]}],\"nodes\":[{\"mesh\":0" +
                    node + "}]";
        return gltf::read(file.glb());
    };
    const gltf::Read by_mesh = with("");
    MALLOY_CHECK_EQ(by_mesh.problem, std::string{});
    // (0, 1, 0) + 0.25 (0, 0, 8) = (0, 1, 2), which is (0, -2, 1) upright.
    MALLOY_CHECK_TRUE(has_point(by_mesh.model.parts[0], Vec3{0.0, -2.0, 1.0}, 1e-12));
    // (0, 0, 1) + 0.25 (0, -2, 0), upright (0, -1, -0.5), of length 1.
    const auto& n = by_mesh.model.parts[0].normals[0];
    MALLOY_CHECK_NEAR(n[1], -1.0 / std::sqrt(1.25), 1e-6);
    MALLOY_CHECK_NEAR(n[2], -0.5 / std::sqrt(1.25), 1e-6);
    const gltf::Read by_node = with(",\"weights\":[3,0]");
    MALLOY_CHECK_TRUE(has_point(by_node.model.parts[0], Vec3{0.0, -3.0, 1.0}, 1e-12));
    return 0;
}

// An object that is there three times, and some that the file hides.
int copies_and_hidden()
{
    File file = box_file(1.0F, 2.0F, 3.0F);
    file.floats({0, 0, 0, 10, 0, 0, 0, 0, 20}, "VEC3", 3);
    file.floats({1, 1, 1, 2, 1, 1, 1, 1, 1}, "VEC3", 3);
    const float h = 0.70710678F;
    file.floats({0, 0, 0, 1, 0, 0, 0, 1, 0, h, 0, h}, "VEC4", 4);
    file.text = "\"meshes\":[" + mesh(0, 1) +
                "],\"nodes\":[{\"mesh\":0,\"name\":\"Tree\",\"translation\":[100,0,0],"
                "\"extensions\":{\"EXT_mesh_gpu_instancing\":{\"attributes\":{\"TRANSLATION\":2,"
                "\"SCALE\":3,\"ROTATION\":4}}}},"
                "{\"mesh\":0,\"extensions\":{\"KHR_node_visibility\":{\"visible\":false}},"
                "\"children\":[2]},{\"mesh\":0},"
                "{\"mesh\":0,\"name\":\"Seen\",\"extensions\":{\"KHR_node_visibility\":{"
                "\"visible\":true}}}]";
    const gltf::Read read = gltf::read(file.glb());
    MALLOY_CHECK_EQ(read.problem, std::string{});
    MALLOY_CHECK_EQ(read.model.parts.size(), std::size_t{4});
    MALLOY_CHECK_EQ(read.model.parts[2].name, std::string{"Tree"});
    MALLOY_CHECK_EQ(read.model.parts[3].name, std::string{"Seen"});
    MALLOY_CHECK_TRUE(has_point(read.model.parts[0], Vec3{101.0, -3.0, 2.0}, 1e-9));
    MALLOY_CHECK_TRUE(has_point(read.model.parts[1], Vec3{112.0, -3.0, 2.0}, 1e-9));
    // (1, 2, 3) turned a quarter about y is (3, 2, -1), then moved (103, 2, 19).
    MALLOY_CHECK_TRUE(has_point(read.model.parts[2], Vec3{103.0, -19.0, 2.0}, 1e-5));
    MALLOY_CHECK_NEAR(volume(read.model, 1), 12.0, 1e-9);
    return 0;
}

// One normal that is none gets that of its triangle, and the others stay.
int missing_normals()
{
    File file;
    file.floats({0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, -1}, "VEC3", 3);
    const float s = 0.6F;
    const float c = 0.8F;
    file.floats({s, 0, c, 0, 0, 0, std::nanf(""), 0, 1, s, 0, c}, "VEC3", 3);
    file.corners({0, 1, 2, 0, 2, 3});
    file.text = "\"meshes\":[{\"primitives\":[{\"attributes\":{\"POSITION\":0,\"NORMAL\":1},"
                "\"indices\":2}]}],\"nodes\":[{\"mesh\":0}]";
    const gltf::Read read = gltf::read(file.glb());
    MALLOY_CHECK_EQ(read.problem, std::string{});
    const auto& normals = read.model.parts[0].normals;
    MALLOY_CHECK_EQ(normals.size(), std::size_t{4});
    MALLOY_CHECK_NEAR(normals[0][0], 0.6, 1e-6);
    MALLOY_CHECK_NEAR(normals[0][1], -0.8, 1e-6);
    MALLOY_CHECK_NEAR(normals[1][1], -1.0, 1e-6); // the file's z
    MALLOY_CHECK_NEAR(normals[2][1], -1.0, 1e-6);
    // A triangle so small that the square of its area is no longer a number above 0.
    const float tiny = 1e-30F; // and a scale of 1e-60 for it below
    File small;
    small.floats({0, 0, 0, tiny, 0, 0, 0, tiny, 0}, "VEC3", 3);
    small.text = "\"meshes\":[{\"primitives\":[{\"attributes\":{\"POSITION\":0}}]}],"
                 "\"nodes\":[{\"mesh\":0,\"scale\":[1e-60,1e-60,1e-60]}]";
    MALLOY_CHECK_NEAR(gltf::read(small.glb()).model.parts[0].normals[0][1], -1.0, 1e-6);
    // No direction of its own and no surface to take one from: it is up.
    File point;
    point.floats(std::vector<float>(9, 1.0F), "VEC3", 3);
    point.floats(std::vector<float>(9, 0.0F), "VEC3", 3);
    point.text = "\"meshes\":[{\"primitives\":[{\"attributes\":{\"POSITION\":0,\"NORMAL\":1}}]}],"
                 "\"nodes\":[{\"mesh\":0}]";
    MALLOY_CHECK_TRUE(gltf::read(point.glb()).model.parts[0].normals[0] ==
                      (std::array<float, 3>{0.0F, 0.0F, 1.0F}));
    return 0;
}

// The scene that the file names, and nothing that it does not show.
int shown()
{
    File file = box_file(1.0F, 1.0F, 1.0F);
    const std::string meshes = "\"meshes\":[" + mesh(0, 1) + "]";
    file.text = meshes + ",\"nodes\":[{\"mesh\":0,\"name\":\"A\"},{\"mesh\":0,\"name\":\"B\"},"
                         "{\"name\":\"C\",\"children\":[3,4]},{\"mesh\":0,\"name\":\"D\"},"
                         "{\"mesh\":0,\"name\":\"E\"}],"
                         "\"scenes\":[{\"nodes\":[0]},{\"nodes\":[2,1]}],\"scene\":1";
    const gltf::Read read = gltf::read(file.glb());
    MALLOY_CHECK_EQ(read.problem, std::string{});
    MALLOY_CHECK_EQ(read.model.parts.size(), std::size_t{3});
    MALLOY_CHECK_EQ(read.model.parts[0].name + read.model.parts[1].name +
                        read.model.parts[2].name,
                    std::string{"DEB"});
    MALLOY_CHECK_EQ(read.notes.size(), std::size_t{1});
    MALLOY_CHECK_EQ(read.notes[0],
                    std::string{"This file has 2 scenes, and this is the one it opens with."});
    MALLOY_CHECK_EQ(read.model.triangles(), std::size_t{36});
    MALLOY_CHECK_EQ(read.model.points(), std::size_t{108});
    return 0;
}

int sizes()
{
    const auto ask = [](Real size)
    { return gltf::ask_about_size(model::Box{Vec3{}, Vec3{1.0, size, 0.5}}); };
    MALLOY_CHECK_TRUE(ask(4.5).text.empty());
    MALLOY_CHECK_TRUE(ask(100.0).text.empty());
    MALLOY_CHECK_EQ(ask(4500.0).text,
                    std::string{"This model is 4,500 m long. Files of this kind are in meters. "
                                "Was it drawn in millimeters?"});
    MALLOY_CHECK_EQ(ask(4500.0).factor, 0.001);
    MALLOY_CHECK_EQ(ask(1234567.4).text.substr(0, 27),
                    std::string{"This model is 1,234,567 m l"});
    MALLOY_CHECK_EQ(ask(450.0).text,
                    std::string{"This model is 450 m long. Files of this kind are in meters. "
                                "Was it drawn in centimeters?"});
    MALLOY_CHECK_EQ(ask(450.0).factor, 0.01);
    const gltf::SizeQuestion tiny =
        gltf::ask_about_size(model::Box{Vec3{}, Vec3{0.00045, 0.0, 0.0}});
    MALLOY_CHECK_EQ(tiny.text,
                    std::string{"This model is 0.45 mm long. Files of this kind are in "
                                "meters. Should it be 1,000 times as large?"});
    MALLOY_CHECK_EQ(tiny.factor, 1000.0);

    gltf::Model model = gltf::read(box_file(1000.0F, 2000.0F, 3000.0F).glb()).model;
    MALLOY_CHECK_TRUE(gltf::resize(model, 0.001).empty());
    MALLOY_CHECK_TRUE(near(model.box.high - model.box.low, Vec3{1.0, 3.0, 2.0}, 1e-12));
    MALLOY_CHECK_NEAR(volume(model), 6.0, 1e-12);
    for (const Real bad : {0.0, -1.0, std::nan(""), HUGE_VAL})
    {
        MALLOY_CHECK_EQ(gltf::resize(model, bad),
                        std::string{"A size is multiplied with a number above 0."});
    }
    MALLOY_CHECK_EQ(gltf::resize(model, 1e9), std::string{"The model would be too large."});
    MALLOY_CHECK_NEAR(volume(model), 6.0, 1e-12); // as it was
    return 0;
}
} // namespace

int known_answers()
{
    return upright() | placed() | mirrored() | held_by_bones() | mirrored_bones() |
           mixed_shapes() | copies_and_hidden() | missing_normals() | shown() | sizes();
}
} // namespace gltf_test
