#include <cmath>
#include <string>
#include <vector>

#include <malloy/gltf/gltf.hpp>

#include "gltf/files.hpp"
#include "gltf/tests.hpp"
#include "test_check.hpp"

// Colors, pictures and names, and what a file has that is left out.
namespace gltf_test
{
namespace
{
using namespace malloy;

const std::string one_node = ",\"nodes\":[{\"mesh\":0}]";

int colors()
{
    File file;
    file.floats(box_points(1, 1, 1), "VEC3", 3);
    file.corners(box_corners());
    const std::vector<std::uint8_t> shade{255, 0,   51,  255, 255, 0,   51,  255, 255, 0,   51,
                                          255, 255, 0,   51,  255, 255, 0,   51,  255, 255, 0,
                                          51,  255, 255, 0,   51,  255, 255, 0,   51,  255};
    const int shades =
        file.list(file.view(shade.data(), shade.size()), 5121, 8, "VEC4", ",\"normalized\":true");
    file.text = "\"materials\":[{\"name\":\"Plain\"},"
                "{\"name\":\"Red \\u0007 paint\",\"doubleSided\":true,\"alphaMode\":\"BLEND\","
                "\"emissiveFactor\":[0.1,0.2,0.3],\"pbrMetallicRoughness\":{\"baseColorFactor\":"
                "[0.8,0.1,2.0,0.5],\"metallicFactor\":0.25,\"roughnessFactor\":0.75}}],"
                "\"meshes\":[{\"primitives\":["
                "{\"attributes\":{\"POSITION\":0},\"indices\":1,\"material\":1},"
                "{\"attributes\":{\"POSITION\":0,\"COLOR_0\":" +
                std::to_string(shades) +
                "},\"indices\":1},"
                "{\"attributes\":{\"POSITION\":0},\"indices\":1,\"material\":0}]}]" +
                one_node;
    const gltf::Read read = gltf::read(file.glb());
    MALLOY_CHECK_EQ(read.problem, std::string{});
    MALLOY_CHECK_EQ(read.model.looks.size(), std::size_t{2});
    const gltf::Look& red = read.model.looks[1];
    MALLOY_CHECK_EQ(red.name, std::string{"Red   paint"});
    MALLOY_CHECK_TRUE(red.both_sides && red.see_through);
    MALLOY_CHECK_TRUE(red.color == (std::array<float, 4>{0.8F, 0.1F, 1.0F, 0.5F}));
    MALLOY_CHECK_TRUE(red.glow == (std::array<float, 3>{0.1F, 0.2F, 0.3F}));
    MALLOY_CHECK_TRUE(red.metal == 0.25F && red.rough == 0.75F);
    const gltf::Look& plain = read.model.looks[0];
    MALLOY_CHECK_TRUE(plain.color == (std::array<float, 4>{1.0F, 1.0F, 1.0F, 1.0F}));
    MALLOY_CHECK_TRUE(!plain.both_sides && !plain.see_through && plain.picture == gltf::none);
    MALLOY_CHECK_TRUE(plain.metal == 1.0F && plain.rough == 1.0F);

    const gltf::Part& part = read.model.parts[0];
    MALLOY_CHECK_EQ(part.look.size(), std::size_t{36});
    MALLOY_CHECK_TRUE(part.look[0] == 1 && part.look[12] == gltf::none && part.look[24] == 0);
    // Colors only for the middle one, and white for the others.
    MALLOY_CHECK_TRUE(part.spots.empty());
    MALLOY_CHECK_EQ(part.colors.size(), part.points.size());
    const auto color = [&](std::size_t triangle)
    { return part.colors[part.triangles[triangle][0]]; };
    MALLOY_CHECK_TRUE(color(0) == (std::array<float, 4>{1.0F, 1.0F, 1.0F, 1.0F}));
    MALLOY_CHECK_TRUE(color(12) == (std::array<float, 4>{1.0F, 0.0F, 0.2F, 1.0F}));
    MALLOY_CHECK_TRUE(color(24) == (std::array<float, 4>{1.0F, 1.0F, 1.0F, 1.0F}));

    // As materials they keep their numbers, and no look is the main one.
    const std::vector<std::size_t> all{0};
    const model::Loose loose = gltf::loose(read.model, all);
    MALLOY_CHECK_TRUE(loose.material[0] == 1 && loose.material[12] == 0);
    return 0;
}

int spots()
{
    File file;
    file.floats({0, 0, 0, 1, 0, 0, 0, 1, 0}, "VEC3", 3);
    const int first = file.floats({0, 0, 1, 0, 0, 1}, "VEC2", 2);
    const int second = file.floats({0.5F, 0.25F, 0.75F, 0.25F, 0.5F, 1}, "VEC2", 2);
    const Bytes red = png(1, 1, 2, {{255, 0, 0}});
    const Bytes jpeg{0xFF, 0xD8, 0xFF, 0xE0, 1, 2, 3, 4};
    const int views[] = {file.view(red.data(), red.size()), file.view(jpeg.data(), jpeg.size())};
    const std::string attributes =
        "{\"attributes\":{\"POSITION\":0,\"TEXCOORD_0\":" + std::to_string(first) +
        ",\"TEXCOORD_1\":" + std::to_string(second) + "},\"material\":";
    const auto look = [](int texture, int set)
    {
        return "{\"pbrMetallicRoughness\":{\"baseColorTexture\":{\"index\":" +
               std::to_string(texture) + ",\"texCoord\":" + std::to_string(set) + "}}}";
    };
    file.text = "\"images\":[{\"uri\":\"elsewhere.png\"},{\"name\":\"Photo\",\"bufferView\":" +
                std::to_string(views[1]) +
                ",\"mimeType\":\"image/jpeg\"},{\"name\":\"Never used\",\"bufferView\":" +
                std::to_string(views[0]) +
                ",\"mimeType\":\"image/png\"},{\"name\":\"Red\",\"bufferView\":" +
                std::to_string(views[0]) +
                ",\"mimeType\":\"image/png\"}],"
                "\"textures\":[{\"source\":0},{\"source\":1},{\"source\":2},{\"source\":3}],"
                "\"materials\":[" +
                look(3, 1) + "," + look(0, 0) + "," + look(1, 0) + "," + look(2, 0) + "," +
                look(3, 0) + "],\"meshes\":[{\"primitives\":[" + attributes + "0}," + attributes +
                "1}," + attributes + "2}," + attributes + "4}]}]" + one_node;
    const gltf::Read read = gltf::read(file.glb());
    MALLOY_CHECK_EQ(read.problem, std::string{});
    const std::vector<gltf::Look>& looks = read.model.looks;
    MALLOY_CHECK_EQ(read.model.pictures.size(), std::size_t{3}); // the unused one is not kept
    MALLOY_CHECK_EQ(looks[3].picture, gltf::none);
    MALLOY_CHECK_EQ(looks[0].picture, looks[4].picture); // and one is kept once
    MALLOY_CHECK_EQ(read.model.pictures[looks[0].picture].name, std::string{"Red"});
    MALLOY_CHECK_TRUE(read.model.pictures[looks[0].picture].bytes == red);
    MALLOY_CHECK_TRUE(read.model.pictures[looks[1].picture].bytes.empty());
    const gltf::Part& part = read.model.parts[0];
    MALLOY_CHECK_TRUE(part.spots[1] == (std::array<float, 2>{0.75F, 0.25F})); // the second list
    MALLOY_CHECK_TRUE(part.spots[4] == (std::array<float, 2>{1.0F, 0.0F}));
    MALLOY_CHECK_EQ(read.notes.size(), std::size_t{2});
    MALLOY_CHECK_EQ(read.notes[0], std::string{"1 picture is not in this file, so those surfaces "
                                               "show their plain color."});
    MALLOY_CHECK_EQ(read.notes[1],
                    std::string{"1 picture is not PNG, the one kind that can be read, so those "
                                "surfaces show their plain color."});
    return 0;
}

// Places on a picture that are sized, turned and moved. The numbers are those of the example in
// the text of KHR_texture_transform, which says that they give the lower left quarter of the
// picture, turned clockwise.
int moved_spots()
{
    File file;
    file.floats({0, 0, 0, 1, 0, 0, 0, 1, 0}, "VEC3", 3);
    file.floats({9, 9, 9, 9, 9, 9}, "VEC2", 2);
    file.floats({0, 0, 1, 0, 0, 1}, "VEC2", 2);
    const Bytes red = png(1, 1, 2, {{255, 0, 0}});
    const int picture = file.view(red.data(), red.size());
    file.text = "\"images\":[{\"bufferView\":" + std::to_string(picture) +
                "}],\"textures\":[{\"source\":0}],\"materials\":[{\"pbrMetallicRoughness\":{"
                "\"baseColorTexture\":{\"index\":0,\"extensions\":{\"KHR_texture_transform\":{"
                "\"offset\":[0,1],\"rotation\":1.57079632679,\"scale\":[0.5,0.5],\"texCoord\":1}"
                "}}}}],\"meshes\":[{\"primitives\":[{\"attributes\":{\"POSITION\":0,"
                "\"TEXCOORD_0\":1,\"TEXCOORD_1\":2},\"material\":0}]}]" +
                one_node;
    const gltf::Read read = gltf::read(file.glb());
    MALLOY_CHECK_EQ(read.problem, std::string{});
    const auto& spots = read.model.parts[0].spots;
    const std::array<std::array<float, 2>, 3> expected{
        {{0.0F, 1.0F}, {0.0F, 0.5F}, {0.5F, 1.0F}}};
    for (std::size_t i = 0; i < 3; ++i)
    {
        MALLOY_CHECK_NEAR(spots[i][0], expected[i][0], 1e-6F);
        MALLOY_CHECK_NEAR(spots[i][1], expected[i][1], 1e-6F);
    }
    return 0;
}

// Looks that say it in another way, or with pictures that are not read.
int other_looks()
{
    File file;
    file.floats({0, 0, 0, 1, 0, 0, 0, 1, 0}, "VEC3", 3);
    file.floats({2, -1, 0.5F, 2, -1, 0.5F, 2, -1, 0.5F}, "VEC3", 3);
    file.text =
        "\"images\":[{\"uri\":\"data:image/png;base64,iVBORw0KGgo=\",\"name\":\"Inside\"},"
        "{\"uri\":\"data:image/webp;base64,UklGRgAAAABXRUJQ\"}],"
        "\"textures\":[{\"source\":0},{\"extensions\":{\"EXT_texture_webp\":{\"source\":1}}}],"
        "\"materials\":["
        "{\"emissiveFactor\":[1,1,1],\"emissiveTexture\":{\"index\":0},\"alphaMode\":\"MASK\","
        "\"alphaCutoff\":0.3,\"pbrMetallicRoughness\":{\"metallicRoughnessTexture\":{\"index\":0"
        "},\"roughnessFactor\":0.7}},"
        "{\"extensions\":{\"KHR_materials_pbrSpecularGlossiness\":{\"diffuseFactor\":"
        "[0.1,0.2,0.3,1],\"glossinessFactor\":0.25,\"diffuseTexture\":{\"index\":0}}}},"
        "{\"alphaMode\":\"MASK\",\"pbrMetallicRoughness\":{\"baseColorTexture\":{\"index\":1}}}],"
        "\"meshes\":[{\"primitives\":[{\"attributes\":{\"POSITION\":0},\"material\":0},"
        "{\"attributes\":{\"POSITION\":0},\"material\":1},"
        "{\"attributes\":{\"POSITION\":0,\"COLOR_0\":1},\"material\":2}]}]" +
        one_node;
    const gltf::Read read = gltf::read(file.glb());
    MALLOY_CHECK_EQ(read.problem, std::string{});
    const std::vector<gltf::Look>& looks = read.model.looks;
    MALLOY_CHECK_TRUE(looks[0].glow == (std::array<float, 3>{0.0F, 0.0F, 0.0F}));
    MALLOY_CHECK_TRUE(looks[0].metal == 0.0F && looks[0].rough == 0.7F);
    MALLOY_CHECK_TRUE(!looks[0].see_through && looks[0].cut == 0.3F && looks[2].cut == 0.5F);
    MALLOY_CHECK_TRUE(looks[1].color == (std::array<float, 4>{0.1F, 0.2F, 0.3F, 1.0F}));
    MALLOY_CHECK_TRUE(looks[1].metal == 0.0F && looks[1].rough == 0.75F && looks[1].cut == 0.0F);
    MALLOY_CHECK_TRUE(read.model.pictures[looks[1].picture].bytes ==
                      (Bytes{0x89, 'P', 'N', 'G', '\r', '\n', 0x1A, '\n'}));
    MALLOY_CHECK_EQ(read.model.pictures[looks[2].picture].bytes.size(), std::size_t{12});
    MALLOY_CHECK_TRUE(read.model.parts[0].colors[6] ==
                      (std::array<float, 4>{1.0F, 0.0F, 0.5F, 1.0F}));
    MALLOY_CHECK_EQ(read.notes.size(), std::size_t{2});
    MALLOY_CHECK_EQ(read.notes[0].substr(0, 20), std::string{"1 picture is not PNG"});
    MALLOY_CHECK_EQ(read.notes[1], std::string{"Pictures of where a surface glows, shines or has "
                                               "bumps are left out."});
    return 0;
}

int names()
{
    const auto named = [](const std::string& text)
    {
        File file = box_file(1, 1, 1);
        file.text =
            "\"meshes\":[" + mesh(0, 1) + "],\"nodes\":[{\"mesh\":0,\"name\":\"" + text + "\"}]";
        const gltf::Read read = gltf::read(file.glb());
        return read.ok() ? read.model.parts[0].name : read.problem;
    };
    MALLOY_CHECK_EQ(named("R\xC3\xA4"
                          "der \xF0\x9F\x9A\x97"),
                    std::string{"R\xC3\xA4"
                                "der \xF0\x9F\x9A\x97"});
    MALLOY_CHECK_EQ(named("  Left\\nwing\\u2028\\u0085 "), std::string{"Left wing"});
    MALLOY_CHECK_EQ(named("\\u0001\\u0002"), std::string{"Mesh"}); // nothing is left of it
    // No character is cut in two at the limit of 200 bytes.
    std::string long_name(199, 'a');
    MALLOY_CHECK_EQ(named(long_name + "b"), long_name + "b");
    MALLOY_CHECK_EQ(named(long_name + "\xC3\xA4"), long_name);
    // Bytes that are no character end up as spaces, or the file is refused. Either is fine, and
    // no such byte comes out.
    for (const std::string bad : {"\xFF", "\xC0\x80", "\xED\xA0\x80", "\xE0\x80\x80", "\xF5\x80"})
    {
        MALLOY_CHECK_TRUE(named("a" + bad + "b").find(bad) == std::string::npos);
    }
    return 0;
}

int left_out()
{
    File file = box_file(1, 1, 1);
    file.floats({0, 1}, "SCALAR", 1);
    file.floats({0, 0, 0, 1, 1, 1}, "VEC3", 3);
    file.text =
        "\"meshes\":[{\"primitives\":[{\"attributes\":{\"POSITION\":0},\"indices\":1,"
        "\"targets\":[{\"POSITION\":0}]},{\"attributes\":{\"POSITION\":0},\"mode\":1}]}],"
        "\"nodes\":[{\"mesh\":0}],\"animations\":[{\"channels\":[{\"sampler\":0,\"target\":"
        "{\"node\":0,\"path\":\"translation\"}}],\"samplers\":[{\"input\":2,\"output\":3}]}]";
    const gltf::Read read = gltf::read(file.glb());
    MALLOY_CHECK_EQ(read.problem, std::string{});
    MALLOY_CHECK_EQ(read.model.triangles(), std::size_t{12});
    MALLOY_CHECK_EQ(read.notes.size(), std::size_t{3});
    MALLOY_CHECK_EQ(read.notes[0],
                    std::string{"Pieces without a surface, such as lines, are left out."});
    MALLOY_CHECK_EQ(read.notes[1],
                    std::string{"The model stands still: its movements are left out."});
    MALLOY_CHECK_EQ(
        read.notes[2],
        std::string{"The model keeps the shape it has here. Others that it can change "
                    "into are left out."});
    return 0;
}
} // namespace

int looks() { return colors() | spots() | moved_spots() | other_looks() | names() | left_out(); }
} // namespace gltf_test
