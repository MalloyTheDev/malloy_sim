#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

#include <malloy/gltf/gltf.hpp>
#include <malloy/math/math.hpp>

#include "gltf/files.hpp"
#include "gltf/tests.hpp"
#include "test_check.hpp"

// The same box in every way the specification has to store it.
namespace gltf_test
{
namespace
{
using namespace malloy;
using math::Real;
using math::Vec3;

const std::string one_node = ",\"nodes\":[{\"mesh\":0}]";

// The corners of each triangle in turn.
std::vector<Vec3> drawn(const gltf::Model& model)
{
    std::vector<Vec3> out;
    for (const gltf::Part& part : model.parts)
    {
        for (const auto& triangle : part.triangles)
        {
            for (const std::uint32_t p : triangle)
            {
                out.push_back(part.points[p]);
            }
        }
    }
    return out;
}

int same(const gltf::Read& read, const std::vector<Vec3>& expected, Real reach)
{
    MALLOY_CHECK_EQ(read.problem, std::string{});
    const std::vector<Vec3> own = drawn(read.model);
    MALLOY_CHECK_EQ(own.size(), expected.size());
    for (std::size_t i = 0; i < own.size(); ++i)
    {
        MALLOY_CHECK_TRUE(math::length(own[i] - expected[i]) <= reach);
    }
    return 0;
}

template <typename T>
std::vector<T> corners_as()
{
    std::vector<T> out;
    for (const std::uint16_t corner : box_corners())
    {
        out.push_back(static_cast<T>(corner));
    }
    return out;
}

int corners_and_points()
{
    const std::vector<Vec3> box = drawn(gltf::read(box_file(1.0F, 2.0F, 3.0F).glb()).model);
    MALLOY_CHECK_EQ(box.size(), std::size_t{36});

    File bytes;
    bytes.floats(box_points(1, 2, 3), "VEC3", 3);
    bytes.list_of(corners_as<std::uint8_t>(), 5121, "SCALAR", 1);
    bytes.text = "\"meshes\":[" + mesh(0, 1) + "]" + one_node;
    MALLOY_CHECK_EQ(same(gltf::read(bytes.glb()), box, 0.0), 0);

    File large;
    large.floats(box_points(1, 2, 3), "VEC3", 3);
    large.list_of(corners_as<std::uint32_t>(), 5125, "SCALAR", 1);
    large.text = "\"meshes\":[" + mesh(0, 1) + "]" + one_node;
    MALLOY_CHECK_EQ(same(gltf::read(large.glb()), box, 0.0), 0);

    // No list of corners: three points for each triangle.
    const std::vector<float> points = box_points(1, 2, 3);
    std::vector<float> apart;
    for (const std::uint16_t c : box_corners())
    {
        apart.insert(apart.end(), points.begin() + 3 * c, points.begin() + 3 * c + 3);
    }
    File loose;
    loose.floats(apart, "VEC3", 3);
    loose.text = "\"meshes\":[{\"primitives\":[{\"attributes\":{\"POSITION\":0}}]}]" + one_node;
    MALLOY_CHECK_EQ(same(gltf::read(loose.glb()), box, 0.0), 0);

    // Points and normals take turns, 24 bytes each.
    std::vector<float> turns;
    for (std::size_t p = 0; p < 8; ++p)
    {
        turns.insert(turns.end(), points.begin() + static_cast<std::ptrdiff_t>(3 * p),
                     points.begin() + static_cast<std::ptrdiff_t>(3 * p + 3));
        turns.insert(turns.end(), {0.0F, 1.0F, 0.0F});
    }
    File woven;
    const int view = woven.view(turns.data(), turns.size() * 4, 24);
    woven.list(view, 5126, 8, "VEC3");
    woven.corners(box_corners());
    woven.list(view, 5126, 8, "VEC3", ",\"byteOffset\":12");
    woven.text = "\"meshes\":[{\"primitives\":[{\"attributes\":{\"POSITION\":0,\"NORMAL\":2},"
                 "\"indices\":1}]}]" +
                 one_node;
    const gltf::Read read = gltf::read(woven.glb());
    MALLOY_CHECK_EQ(same(read, box, 0.0), 0);
    for (const auto& n : read.model.parts[0].normals)
    {
        MALLOY_CHECK_NEAR(n[2], 1.0, 1e-6); // the file's y
    }
    return 0;
}

// Whole numbers that stand for parts of 1, and plain whole numbers, both with their size in
// the object.
int small_numbers()
{
    const std::vector<Vec3> box = drawn(gltf::read(box_file(1.0F, 2.0F, 3.0F).glb()).model);
    std::vector<std::int16_t> parts;
    std::vector<std::uint8_t> whole;
    std::vector<std::uint16_t> wide;
    for (int i = 0; i < 8; ++i)
    {
        for (int axis = 0; axis < 3; ++axis)
        {
            const bool on = (i >> axis & 1) != 0;
            parts.push_back(on ? std::int16_t{32767} : std::int16_t{0});
            whole.push_back(on ? std::uint8_t{10} : std::uint8_t{0});
            wide.push_back(on ? std::uint16_t{65535} : std::uint16_t{0});
        }
        parts.push_back(0); // each place begins at 4 bytes
        whole.push_back(0);
        wide.push_back(0);
    }
    const auto with = [&](const void* data, std::size_t size, int stride, int component,
                          const std::string& more, const std::string& scale)
    {
        File file;
        file.list(file.view(data, size, stride), component, 8, "VEC3", more);
        file.corners(box_corners());
        file.text = "\"extensionsUsed\":[\"KHR_mesh_quantization\"],\"extensionsRequired\":["
                    "\"KHR_mesh_quantization\"],\"meshes\":[" +
                    mesh(0, 1) + "],\"nodes\":[{\"mesh\":0,\"scale\":" + scale + "}]";
        return gltf::read(file.glb());
    };
    const std::string normalized = ",\"normalized\":true";
    MALLOY_CHECK_EQ(
        same(with(parts.data(), parts.size() * 2, 8, 5122, normalized, "[1,2,3]"), box, 1e-12),
        0);
    MALLOY_CHECK_EQ(
        same(with(wide.data(), wide.size() * 2, 8, 5123, normalized, "[1,2,3]"), box, 1e-12), 0);
    MALLOY_CHECK_EQ(
        same(with(whole.data(), whole.size(), 4, 5121, "", "[0.1,0.2,0.3]"), box, 1e-12), 0);

    // The lowest whole number is no more than -1.
    std::vector<std::int8_t> low{-128, 0, 0, 0, 127, 0, 0, 0, 0, 127, 0, 0};
    File file;
    file.list(file.view(low.data(), low.size(), 4), 5120, 3, "VEC3", normalized);
    file.text = "\"meshes\":[{\"primitives\":[{\"attributes\":{\"POSITION\":0}}]}]" + one_node;
    const gltf::Read read = gltf::read(file.glb());
    MALLOY_CHECK_EQ(read.problem, std::string{});
    MALLOY_CHECK_NEAR(read.model.box.low.x, -1.0, 0.0);
    MALLOY_CHECK_NEAR(read.model.box.high.x, 1.0, 0.0);
    return 0;
}

// A list that changes some places of another one, or of nothing but zeros.
int changed_places()
{
    const std::vector<Vec3> box = drawn(gltf::read(box_file(1.0F, 2.0F, 3.0F).glb()).model);
    const std::vector<float> points = box_points(1, 2, 3);
    std::vector<float> wrong = points;
    const std::vector<std::uint16_t> places{1, 4, 7};
    std::vector<float> right;
    for (const std::uint16_t p : places)
    {
        right.insert(right.end(), points.begin() + 3 * p, points.begin() + 3 * p + 3);
        wrong[std::size_t{3} * p] = 50.0F;
    }
    const auto sparse = [](std::size_t count, int where, int instead, int component)
    {
        return ",\"sparse\":{\"count\":" + std::to_string(count) +
               ",\"indices\":{\"bufferView\":" + std::to_string(where) +
               ",\"componentType\":" + std::to_string(component) +
               "},\"values\":{\"bufferView\":" + std::to_string(instead) + "}}";
    };
    {
        File file;
        const int base = file.view(wrong.data(), wrong.size() * 4);
        const int where = file.view(places.data(), places.size() * 2);
        const int instead = file.view(right.data(), right.size() * 4);
        file.list(base, 5126, 8, "VEC3", sparse(3, where, instead, 5123));
        file.corners(box_corners());
        file.text = "\"meshes\":[" + mesh(0, 1) + "]" + one_node;
        MALLOY_CHECK_EQ(same(gltf::read(file.glb()), box, 0.0), 0);
    }
    {
        const std::vector<std::uint8_t> all{1, 2, 3, 4, 5, 6, 7};
        File file;
        const int where = file.view(all.data(), all.size());
        const int instead = file.view(points.data() + 3, (points.size() - 3) * 4);
        file.list(-1, 5126, 8, "VEC3", sparse(7, where, instead, 5121));
        file.corners(box_corners());
        file.text = "\"meshes\":[" + mesh(0, 1) + "]" + one_node;
        MALLOY_CHECK_EQ(same(gltf::read(file.glb()), box, 0.0), 0);
    }
    return 0;
}

// Triangles that share their corners in a row, and around one corner (section 3.7.2.1).
int orders()
{
    const std::vector<float> points{0, 0, 0, 1, 0, 0, 0, 1, 0, 1, 1, 0, 0, 2, 0, 1, 2, 0};
    const auto with = [&](int mode, const std::vector<std::uint16_t>& corners)
    {
        File file;
        file.floats(points, "VEC3", 3);
        file.corners(corners);
        file.text =
            "\"meshes\":[" + mesh(0, 1, ",\"mode\":" + std::to_string(mode)) + "]" + one_node;
        return file.glb();
    };
    const auto listed = [&](const std::vector<std::uint16_t>& corners)
    { return drawn(gltf::read(with(4, corners)).model); };
    MALLOY_CHECK_EQ(same(gltf::read(with(5, {0, 1, 2, 3, 4, 5})),
                         listed({0, 1, 2, 1, 3, 2, 2, 3, 4, 3, 5, 4}), 0.0),
                    0);
    MALLOY_CHECK_EQ(
        same(gltf::read(with(6, {0, 1, 3, 5, 4})), listed({1, 3, 0, 3, 5, 0, 5, 4, 0}), 0.0), 0);
    // All of them face the same way.
    for (const int mode : {5, 6})
    {
        const gltf::Read read =
            gltf::read(with(mode, mode == 5 ? std::vector<std::uint16_t>{0, 1, 2, 3, 4, 5}
                                            : std::vector<std::uint16_t>{0, 1, 3, 5, 4}));
        for (const auto& n : read.model.parts[0].normals)
        {
            MALLOY_CHECK_NEAR(n[1], -1.0, 1e-6); // the file's z
        }
    }
    // Two corners are no triangle, and what is left over after the last one is not read.
    MALLOY_CHECK_FALSE(gltf::read(with(5, {0, 1})).ok());
    MALLOY_CHECK_FALSE(gltf::read(with(6, {0, 1})).ok());
    MALLOY_CHECK_EQ(gltf::read(with(4, {0, 1, 2, 1})).model.triangles(), std::size_t{1});
    return 0;
}

// Ten pieces that all use one long list of points take only the points they draw.
int shared_list()
{
    std::vector<float> many;
    std::vector<std::uint16_t> corners;
    for (int i = 0; i < 3000; ++i)
    {
        many.insert(many.end(), {static_cast<float>(i), static_cast<float>(i % 7), 0.0F});
    }
    File file;
    file.floats(many, "VEC3", 3);
    std::string pieces;
    for (std::uint16_t i = 0; i < 10; ++i)
    {
        const auto first = static_cast<std::uint16_t>(300 * i);
        const int list = file.corners({first, static_cast<std::uint16_t>(first + 1),
                                       static_cast<std::uint16_t>(first + 2)});
        pieces += (pieces.empty() ? "" : ",") +
                  std::string{"{\"attributes\":{\"POSITION\":0},\"indices\":"} +
                  std::to_string(list) + "}";
    }
    file.text = "\"meshes\":[{\"primitives\":[" + pieces + "]}]" + one_node;
    const gltf::Read read = gltf::read(file.glb());
    MALLOY_CHECK_EQ(read.problem, std::string{});
    MALLOY_CHECK_EQ(read.model.triangles(), std::size_t{10});
    MALLOY_CHECK_EQ(read.model.points(), std::size_t{30});
    MALLOY_CHECK_EQ(read.model.box.high.x, 2702.0);
    return 0;
}
} // namespace

int ways_to_store()
{
    return corners_and_points() | small_numbers() | changed_places() | orders() | shared_list();
}
} // namespace gltf_test
