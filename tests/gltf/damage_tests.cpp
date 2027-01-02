#include <cmath>
#include <numeric>
#include <random>
#include <string>
#include <vector>

#include <malloy/gltf/gltf.hpp>

#include "gltf/files.hpp"
#include "gltf/tests.hpp"
#include "test_check.hpp"

// Files with a few wrong bytes. Each is refused with a sentence, or gives a model that keeps
// every promise of the header.
namespace gltf_test
{
namespace
{
using namespace malloy;

int keeps_its_promises(const gltf::Read& read)
{
    if (!read.ok())
    {
        MALLOY_CHECK_TRUE(read.model.parts.empty());
        return 0;
    }
    const gltf::Model& model = read.model;
    MALLOY_CHECK_TRUE(!model.parts.empty());
    for (const gltf::Part& part : model.parts)
    {
        MALLOY_CHECK_TRUE(!part.name.empty() && part.name.size() <= 200);
        MALLOY_CHECK_TRUE(!part.triangles.empty());
        MALLOY_CHECK_EQ(part.normals.size(), part.points.size());
        MALLOY_CHECK_EQ(part.look.size(), part.triangles.size());
        MALLOY_CHECK_TRUE(part.spots.empty() || part.spots.size() == part.points.size());
        MALLOY_CHECK_TRUE(part.colors.empty() || part.colors.size() == part.points.size());
        for (const math::Vec3& p : part.points)
        {
            MALLOY_CHECK_TRUE(std::abs(p.x) <= 1e9 && std::abs(p.y) <= 1e9 &&
                              std::abs(p.z) <= 1e9);
            MALLOY_CHECK_TRUE(p.x >= model.box.low.x && p.x <= model.box.high.x);
        }
        for (const auto& n : part.normals)
        {
            MALLOY_CHECK_NEAR(n[0] * n[0] + n[1] * n[1] + n[2] * n[2], 1.0F, 1e-4F);
        }
        for (const auto& triangle : part.triangles)
        {
            for (const std::uint32_t corner : triangle)
            {
                MALLOY_CHECK_TRUE(corner < part.points.size());
            }
        }
        for (const std::uint32_t look : part.look)
        {
            MALLOY_CHECK_TRUE(look == gltf::none || look < model.looks.size());
        }
    }
    for (const gltf::Look& look : model.looks)
    {
        MALLOY_CHECK_TRUE(look.picture == gltf::none || look.picture < model.pictures.size());
    }
    std::vector<std::size_t> all(model.parts.size());
    std::iota(all.begin(), all.end(), std::size_t{0});
    const gltf::Solid solid = gltf::solid(model, all);
    MALLOY_CHECK_TRUE(solid.mesh.is_sound());
    MALLOY_CHECK_EQ(solid.ok(), solid.ok() && solid.trouble.mass_known());
    gltf::spread_over_surface(gltf::loose(model, all), 1.0);
    return 0;
}

// A file with something of everything.
Bytes rich()
{
    File file;
    const int points = file.floats(box_points(1, 2, 3), "VEC3", 3);
    const int corners = file.corners(box_corners());
    std::vector<float> spots(16, 0.5F);
    const int on_picture = file.floats(spots, "VEC2", 2);
    std::vector<std::uint8_t> joints(32, 0);
    std::vector<float> weights(32, 0.25F);
    const int which = file.list_of(joints, 5121, "VEC4", 4);
    const int how = file.floats(weights, "VEC4", 4);
    const Bytes red = png(1, 1, 2, {{255, 0, 0}});
    const int picture = file.view(red.data(), red.size());
    const auto number = [](int n) { return std::to_string(n); };
    file.text =
        "\"images\":[{\"bufferView\":" + number(picture) +
        ",\"mimeType\":\"image/png\"}],\"textures\":[{\"source\":0}],\"materials\":[{"
        "\"pbrMetallicRoughness\":{\"baseColorTexture\":{\"index\":0}}}],\"meshes\":[{"
        "\"primitives\":[{\"attributes\":{\"POSITION\":" +
        number(points) + ",\"TEXCOORD_0\":" + number(on_picture) +
        "},\"indices\":" + number(corners) +
        ",\"material\":0}]},{\"primitives\":[{\"attributes\":{\"POSITION\":" + number(points) +
        ",\"JOINTS_0\":" + number(which) + ",\"WEIGHTS_0\":" + number(how) +
        "},\"indices\":" + number(corners) +
        "}]}],\"skins\":[{\"joints\":[2,2]}],\"nodes\":[{\"mesh\":0,\"name\":\"Box\","
        "\"children\":[1]},{\"mesh\":1,\"skin\":0},{\"translation\":[9,0,0],"
        "\"rotation\":[0,0,0.6,0.8]}],\"scenes\":[{\"nodes\":[0,2]}],\"scene\":0";
    return file.glb();
}

int wrong_bytes()
{
    const Bytes whole = rich();
    MALLOY_CHECK_EQ(gltf::read(whole).problem, std::string{});
    MALLOY_CHECK_EQ(gltf::read(whole).model.parts.size(), std::size_t{2});
    MALLOY_CHECK_EQ(keeps_its_promises(gltf::read(whole)), 0);

    int opened = 0;
    std::mt19937 random{20270102}; // the same numbers on every platform
    const auto any = [&](std::size_t below) { return random() % below; };
    for (int round = 0; round < 20'000; ++round)
    {
        Bytes file = whole;
        for (std::size_t i = 0; i <= any(3); ++i)
        {
            const std::size_t at = any(file.size());
            // In the text another digit is worth more than any byte.
            const bool digit = file[at] >= '0' && file[at] <= '9';
            file[at] = static_cast<std::uint8_t>(digit ? '0' + any(10) : any(256));
        }
        const gltf::Read read = gltf::read(file);
        opened += read.ok() ? 1 : 0;
        MALLOY_CHECK_EQ(keeps_its_promises(read), 0);
    }
    MALLOY_CHECK_TRUE(opened > 2'000 && opened < 18'000); // both ways were walked
    return 0;
}
} // namespace

int damage() { return wrong_bytes(); }
} // namespace gltf_test
