#include <cmath>
#include <cstdint>
#include <limits>
#include <string>
#include <vector>

#include <malloy/gltf/gltf.hpp>
#include <malloy/math/math.hpp>

#include "gltf/files.hpp"
#include "gltf/tests.hpp"
#include "test_check.hpp"

// The odd corners of a file: lists that are too short, shares that don't add up to 1, numbers
// that are none, limits at their last allowed value and one past it.
namespace gltf_test
{
namespace
{
using namespace malloy;
using math::Real;
using math::Vec3;

const std::string cut_short = "This file is cut short or damaged. Export or download it again.";
const std::string too_much = "This file needs too much memory to be opened.";

std::string problem(const File& file) { return gltf::read(file.glb()).problem; }

// The box with one more thing in its piece, its object and its file.
File box_with(const std::string& attributes, const std::string& piece = {},
              const std::string& node = {}, const std::string& more = {})
{
    File out = box_file(1, 2, 3);
    out.text = "\"meshes\":[{\"primitives\":[{\"attributes\":{" + attributes + "},\"indices\":1" +
               piece + "}]}],\"nodes\":[{\"mesh\":0" + node + "}" + more;
    return out;
}

std::string json_with(const File& file, const std::string& from, const std::string& to)
{
    std::string json = file.json();
    const std::size_t at = json.find(from);
    return at == std::string::npos ? std::string{} : json.replace(at, from.size(), to);
}

int lists()
{
    // A list that reaches past its view, one that begins past it, and a view past the block.
    const File box = box_file(1, 2, 3);
    for (const auto& [from, to] : std::vector<std::pair<std::string, std::string>>{
             {"\"count\":8", "\"count\":8,\"byteOffset\":4"},
             {"\"count\":8", "\"count\":8,\"byteOffset\":5000"},
             {"\"byteOffset\":0", "\"byteOffset\":5000"},
             {"\"byteLength\":96", "\"byteLength\":92"},
             {"\"byteLength\":96", "\"byteLength\":96,\"byteStride\":16"},
             {"\"SCALAR\"", "\"SCALAR\",\"normalized\":true"}})
    {
        MALLOY_CHECK_EQ(gltf::read(box.glb(json_with(box, from, to))).problem, cut_short);
    }

    // Corners are whole numbers, and never parts of one.
    File broken = box_file(1, 2, 3);
    const int corners = broken.floats({0, 1, 2}, "SCALAR", 1);
    broken.text = "\"meshes\":[" + mesh(0, corners) + "],\"nodes\":[{\"mesh\":0}]";
    MALLOY_CHECK_EQ(problem(broken), cut_short);

    // Entries that are put in afterward, by numbers that are no whole ones, or fewer than none.
    const auto later = [](int component, int count)
    {
        File file = box_file(1, 2, 3);
        const std::vector<float> which{1, 2};
        const std::vector<float> what(6, 0.0F);
        const int a = file.view(which.data(), 8);
        const int b = file.view(what.data(), 24);
        file.lists[0].insert(file.lists[0].size() - 1,
                             ",\"sparse\":{\"count\":" + std::to_string(count) +
                                 ",\"indices\":{\"bufferView\":" + std::to_string(a) +
                                 ",\"componentType\":" + std::to_string(component) +
                                 "},\"values\":{\"bufferView\":" + std::to_string(b) + "}}");
        return file;
    };
    MALLOY_CHECK_EQ(problem(later(5126, 2)), cut_short);
    MALLOY_CHECK_FALSE(gltf::read(later(5123, -1).glb()).ok());

    // The lowest whole number of two bytes stands for -1, and not for a little less.
    File low;
    std::vector<std::int16_t> points;
    for (const float v : box_points(1, 1, 1))
    {
        points.push_back(v > 0.0F ? std::int16_t{-32768} : std::int16_t{0});
        if (points.size() % 4 == 3)
        {
            points.push_back(0);
        }
    }
    low.list(low.view(points.data(), points.size() * 2, 8), 5122, 8, "VEC3",
             ",\"normalized\":true");
    low.corners(box_corners());
    low.text = "\"extensionsUsed\":[\"KHR_mesh_quantization\"],\"meshes\":[" + mesh(0, 1) +
               "],\"nodes\":[{\"mesh\":0}]";
    MALLOY_CHECK_EQ(gltf::read(low.glb()).model.box.low.x, -1.0);

    // Places on a picture have two numbers. A list of normals for some points only is none.
    File spots = box_with("\"POSITION\":0,\"TEXCOORD_0\":0", ",\"material\":0", "",
                          "],\"materials\":[{\"pbrMetallicRoughness\":{\"baseColorTexture\":"
                          "{\"index\":0}}}],\"textures\":[{\"source\":0}],\"images\":[{\"uri\":"
                          "\"a.png\"}");
    spots.text += "]";
    MALLOY_CHECK_EQ(problem(spots), cut_short);
    File few = box_with("\"POSITION\":0,\"NORMAL\":2", "", "", "]");
    few.floats({0, 0, 1, 0, 0, 1}, "VEC3", 3);
    const gltf::Read flat = gltf::read(few.glb());
    MALLOY_CHECK_TRUE(flat.ok() && flat.model.parts[0].points.size() == 36);
    return 0;
}

struct Skin
{
    std::vector<std::uint8_t> joints = {0, 1, 0, 0};
    std::vector<float> shares = {0.5F, 0.5F, 0, 0};
    std::size_t points = 8; // how many of them have bones
    int sets = 1;
    std::size_t back = 2;  // how many matrices
    std::string more = {}; // in the object
    std::string bones = "{\"translation\":[10,0,0]},{\"translation\":[20,0,0]}";
};

File posed(const Skin& skin)
{
    std::vector<std::uint8_t> joints;
    std::vector<float> shares;
    for (std::size_t p = 0; p < skin.points; ++p)
    {
        const std::size_t own = skin.joints.size() == 4 ? 0 : 4 * p;
        for (std::size_t i = 0; i < 4; ++i)
        {
            joints.push_back(skin.joints[own + i]);
            shares.push_back(skin.shares[i]);
        }
    }
    std::vector<float> back;
    for (std::size_t i = 0; i < 16 * skin.back; ++i)
    {
        back.push_back(i % 16 % 5 == 0 ? 1.0F : 0.0F);
    }
    std::string attributes = "\"POSITION\":0";
    for (int s = 0; s < skin.sets; ++s)
    {
        attributes +=
            ",\"JOINTS_" + std::to_string(s) + "\":2,\"WEIGHTS_" + std::to_string(s) + "\":3";
    }
    File out =
        box_with(attributes, "", ",\"skin\":0" + skin.more,
                 "," + skin.bones + "],\"skins\":[{\"joints\":[1,2],\"inverseBindMatrices\":4}]");
    out.list_of(joints, 5121, "VEC4", 4);
    out.floats(shares, "VEC4", 4);
    out.floats(back, "MAT4", 16);
    return out;
}

int bones()
{
    const auto low = [](const Skin& skin)
    { return gltf::read(posed(skin).glb()).model.box.low.x; };
    MALLOY_CHECK_NEAR(low({}), 15.0, 1e-12);
    // Shares count for what they are of their sum. Less than nothing is nothing, and a point
    // that no bone holds stays with its object.
    MALLOY_CHECK_NEAR(low({.shares = {0.5F, 1.5F, 0, 0}}), 17.5, 1e-12);
    MALLOY_CHECK_NEAR(low({.shares = {1, -0.5F, 0, 0}}), 10.0, 1e-12);
    MALLOY_CHECK_NEAR(low({.shares = {0, 0, 0, 0}, .more = ",\"translation\":[3,0,0]"}), 3.0,
                      1e-12);
    MALLOY_CHECK_NEAR(low({.sets = 4}), 15.0, 1e-12);
    MALLOY_CHECK_EQ(problem(posed({.sets = 5})),
                    std::string{"Some points of this model are held by more than 16 bones, and "
                                "that many can't be opened."});

    MALLOY_CHECK_EQ(problem(posed({.back = 1})), cut_short);
    MALLOY_CHECK_EQ(problem(posed({.points = 4})), cut_short);
    MALLOY_CHECK_EQ(problem(posed({.joints = {2, 0, 0, 0}})), cut_short);
    MALLOY_CHECK_TRUE(gltf::read(posed({.joints = {0, 1, 9, 9}}).glb()).ok()); // with no share

    // Bones hold a model where they are, so copies of it would be in one place. There is one.
    Skin copied;
    copied.more = ",\"extensions\":{\"EXT_mesh_gpu_instancing\":{\"attributes\":{"
                  "\"TRANSLATION\":5}}}";
    File copies = posed(copied);
    copies.floats({9, 0, 0, 3, 3, 3}, "VEC3", 3);
    MALLOY_CHECK_EQ(gltf::read(copies.glb()).model.parts.size(), std::size_t{1});

    // One bone is a mirror. A triangle turns over with two of its corners on it, and with one it
    // does not. The box has its left half on the plain one, which keeps six triangles the way
    // they are: those with two corners on the left.
    Skin halves;
    halves.shares = {1, 0, 0, 0};
    halves.joints.clear();
    for (std::uint8_t p = 0; p < 8; ++p)
    {
        halves.joints.insert(halves.joints.end(), {static_cast<std::uint8_t>(p % 2), 0, 0, 0});
    }
    halves.bones = "{},{\"scale\":[-1,1,1]}";
    const gltf::Model mirrored = gltf::read(posed(halves).glb()).model;
    const gltf::Model plain = gltf::read(box_file(1, 2, 3).glb()).model;
    for (std::size_t t = 0; t < 12; ++t)
    {
        int right = 0;
        for (std::size_t k = 0; k < 3; ++k)
        {
            right += box_corners()[3 * t + k] % 2;
        }
        const auto corner = [t](const gltf::Model& model, std::size_t k)
        { return model.parts[0].points[model.parts[0].triangles[t][k]]; };
        const std::size_t second = right >= 2 ? 2 : 1;
        MALLOY_CHECK_EQ(corner(mirrored, 1).y, corner(plain, second).y);
        MALLOY_CHECK_EQ(corner(mirrored, 1).z, corner(plain, second).z);
    }
    return 0;
}

int shapes()
{
    // A shape with fewer points than the piece. One with no share is not looked at, however many
    // of them there are, and a share for a shape that is not there is for nothing.
    const auto mixed = [](const std::string& weights, int count)
    {
        std::string targets;
        for (int i = 0; i < count; ++i)
        {
            targets += i == 0 ? "{\"POSITION\":2}" : ",{\"POSITION\":2}";
        }
        File out = box_with("\"POSITION\":0", ",\"targets\":[" + targets + "]",
                            ",\"weights\":[" + weights + "]", "]");
        out.floats({1, 1, 1, 1, 1, 1}, "VEC3", 3);
        return out;
    };
    MALLOY_CHECK_EQ(problem(mixed("1", 1)), cut_short);
    MALLOY_CHECK_TRUE(gltf::read(mixed("0", 1).glb()).ok());
    std::string none = "0";
    for (int i = 0; i < 99; ++i)
    {
        none += ",0";
    }
    MALLOY_CHECK_TRUE(gltf::read(mixed(none, 100).glb()).ok());
    MALLOY_CHECK_TRUE(gltf::read(mixed("0,1,1", 1).glb()).ok());
    return 0;
}

int objects()
{
    // A turn is a direction, whatever the length of its four numbers.
    const gltf::Model turned =
        gltf::read(box_file(1, 2, 3, ",\"rotation\":[0,2,0,2]").glb()).model;
    MALLOY_CHECK_NEAR(math::length(turned.box.high - turned.box.low - Vec3{3, 1, 2}), 0.0, 1e-12);

    // Something other than yes or no hides nothing.
    const auto seen = [](const std::string& word)
    {
        return gltf::read(box_file(1, 1, 1,
                                   ",\"extensions\":{\"KHR_node_visibility\":{\"visible\":" +
                                       word + "}}")
                              .glb())
            .ok();
    };
    MALLOY_CHECK_TRUE(seen("true") && seen("\"no\"") && seen("0") && !seen("false"));

    // An object that is named twice is there once.
    File twice = box_file(1, 1, 1);
    const std::string json = json_with(twice, "{\"nodes\":[0]}", "{\"nodes\":[0,0]}");
    MALLOY_CHECK_EQ(gltf::read(twice.glb(json)).model.parts.size(), std::size_t{1});

    // Two lists for the same copies, of different lengths.
    File copies = box_file(1, 1, 1,
                           ",\"extensions\":{\"EXT_mesh_gpu_instancing\":{\"attributes\":{"
                           "\"TRANSLATION\":2,\"SCALE\":3}}}");
    copies.floats(std::vector<float>(9, 1.0F), "VEC3", 3);
    copies.floats(std::vector<float>(6, 1.0F), "VEC3", 3);
    MALLOY_CHECK_EQ(problem(copies), cut_short);
    return 0;
}

// Colors and places that are no numbers, and where a look finds its picture.
int numbers_of_looks()
{
    const float no_number = std::numeric_limits<float>::quiet_NaN();
    const Bytes red = png(1, 1, 2, {{255, 0, 0}});
    const auto with_look = [&](const std::string& look)
    {
        File out = box_with("\"POSITION\":0,\"COLOR_0\":2,\"TEXCOORD_0\":3,\"TEXCOORD_1\":4",
                            ",\"material\":0", "",
                            "],\"materials\":[" + look +
                                "],\"textures\":[{\"source\":0},{\"extensions\":{"
                                "\"KHR_texture_basisu\":{\"source\":0}}}],\"images\":[{"
                                "\"bufferView\":5}]");
        std::vector<float> colors;
        std::vector<float> first;
        std::vector<float> second;
        for (int p = 0; p < 8; ++p)
        {
            colors.insert(colors.end(), {no_number, 0.5F, 0.25F});
            first.insert(first.end(), {no_number, 0.5F});
            second.insert(second.end(), {1.0F, 1.0F});
        }
        out.floats(colors, "VEC3", 3);
        out.floats(first, "VEC2", 2);
        out.floats(second, "VEC2", 2);
        out.view(red.data(), red.size());
        return gltf::read(out.glb());
    };
    const std::string moved = "\"extensions\":{\"KHR_texture_transform\":{\"scale\":[2,3],"
                              "\"offset\":[0.25,0.5]}}";
    const auto base = [](const std::string& texture)
    { return "\"pbrMetallicRoughness\":{\"baseColorTexture\":{" + texture + "}}"; };
    const auto older = [](const std::string& more)
    { return "\"extensions\":{\"KHR_materials_pbrSpecularGlossiness\":{" + more + "}}"; };
    using Spot = std::array<float, 2>;

    const gltf::Read plain = with_look("{" + base("\"index\":0") + "}");
    MALLOY_CHECK_EQ(plain.problem, std::string{});
    MALLOY_CHECK_TRUE(plain.notes.empty());
    MALLOY_CHECK_TRUE(plain.model.parts[0].spots[0] == (Spot{0.0F, 0.5F}));
    MALLOY_CHECK_TRUE(plain.model.parts[0].colors[0] ==
                      (std::array<float, 4>{1.0F, 0.5F, 0.25F, 1.0F}));
    const gltf::Read sized = with_look("{" + base("\"index\":0,\"texCoord\":1," + moved) + "}");
    MALLOY_CHECK_TRUE(sized.model.parts[0].spots[0] == (Spot{2.25F, 3.5F}));
    // Only a link that begins with data: is a picture in itself.
    File named = box_with("\"POSITION\":0", ",\"material\":0", "",
                          "],\"materials\":[{" + base("\"index\":0") +
                              "}],\"textures\":[{\"source\":0}],\"images\":[{\"uri\":"
                              "\"a;base64,AAAA\"}]");
    MALLOY_CHECK_TRUE(gltf::read(named.glb()).model.pictures[0].bytes.empty());
    // One that is there only as KTX2 is counted.
    MALLOY_CHECK_EQ(with_look("{" + base("\"index\":1") + "}").model.pictures.size(),
                    std::size_t{1});

    // The older look has its own picture and its own places, and none of the newer one's.
    const gltf::Read own =
        with_look("{" + base("\"index\":0") + "," +
                  older("\"diffuseTexture\":{\"index\":0,\"texCoord\":1," + moved + "}") + "}");
    MALLOY_CHECK_TRUE(own.model.parts[0].spots[0] == (Spot{2.25F, 3.5F}));
    const gltf::Read other =
        with_look("{" + base("\"index\":0,\"texCoord\":1," + moved) + "," +
                  older("\"diffuseTexture\":{\"index\":0},\"specularGlossinessTexture\":{"
                        "\"index\":0}") +
                  "}");
    MALLOY_CHECK_TRUE(other.model.parts[0].spots[0] == (Spot{0.0F, 0.5F}));
    // Its picture of what shines is not read, and the whole of it is no mirror for that.
    MALLOY_CHECK_EQ(other.model.looks[0].rough, 1.0F);
    MALLOY_CHECK_EQ(other.notes.size(), std::size_t{1});

    // What is left out is said for the looks that are used, and only for them.
    const std::string bumps = "Pictures of where a surface glows, shines or has bumps are left "
                              "out.";
    for (const std::string kind : {"normalTexture", "occlusionTexture", "emissiveTexture"})
    {
        const gltf::Read read =
            with_look("{\"emissiveFactor\":[1,1,1],\"" + kind + "\":{\"index\":0}}");
        MALLOY_CHECK_EQ(read.notes.size(), std::size_t{1});
        MALLOY_CHECK_EQ(read.notes[0], bumps);
        MALLOY_CHECK_TRUE(with_look("{},{\"" + kind + "\":{\"index\":0}}").notes.empty());
    }
    // A glow of 0 glows nowhere, whatever its picture says, and glass that lets nothing
    // through is none. So nothing is left out.
    MALLOY_CHECK_TRUE(with_look("{}").notes.empty());
    MALLOY_CHECK_TRUE(with_look("{\"emissiveTexture\":{\"index\":0}}").notes.empty());
    MALLOY_CHECK_TRUE(
        with_look("{\"extensions\":{\"KHR_materials_transmission\":{}}}").notes.empty());
    // Nor is the newer look's picture of what is metal, where the older look counts.
    MALLOY_CHECK_TRUE(with_look("{\"pbrMetallicRoughness\":{\"metallicRoughnessTexture\":{"
                                "\"index\":0}}," +
                                older("\"glossinessFactor\":0.5") + "}")
                          .notes.empty());
    const gltf::Read glass =
        with_look("{\"extensions\":{\"KHR_materials_transmission\":{\"transmissionFactor\":1}}}");
    MALLOY_CHECK_EQ(glass.notes.size(), std::size_t{1});
    MALLOY_CHECK_EQ(glass.notes[0], std::string{"Glass is drawn as a plain surface."});
    return 0;
}

// Places for the second of three pieces only.
int spots_of_one_piece()
{
    File file = box_file(1, 1, 1);
    const int list = file.floats(std::vector<float>(16, 0.5F), "VEC2", 2);
    const Bytes red = png(1, 1, 2, {{255, 0, 0}});
    const int picture = file.view(red.data(), red.size());
    const std::string plain = "{\"attributes\":{\"POSITION\":0},\"indices\":1}";
    file.text = "\"meshes\":[{\"primitives\":[" + plain +
                ",{\"attributes\":{\"POSITION\":0,\"TEXCOORD_0\":" + std::to_string(list) +
                "},\"indices\":1,\"material\":0}," + plain +
                "]}],\"nodes\":[{\"mesh\":0}],\"materials\":[{\"pbrMetallicRoughness\":{"
                "\"baseColorTexture\":{\"index\":0}}}],\"textures\":[{\"source\":0}],"
                "\"images\":[{\"bufferView\":" +
                std::to_string(picture) + "}]";
    const gltf::Read read = gltf::read(file.glb());
    MALLOY_CHECK_EQ(read.problem, std::string{});
    const gltf::Part& part = read.model.parts[0];
    MALLOY_CHECK_EQ(part.spots.size(), part.points.size());
    for (std::size_t t = 0; t < 36; ++t)
    {
        const float own = part.spots[part.triangles[t][0]][0];
        MALLOY_CHECK_EQ(own, t >= 12 && t < 24 ? 0.5F : 0.0F);
    }
    return 0;
}

// What a file says about itself, and what it asks for.
int words()
{
    File file = box_file(1, 1, 1);
    const std::string long_credit(1'990, 'c');
    const auto asset = [&](const std::string& more)
    { return gltf::read(file.glb(json_with(file, "\"version\":\"2.0\"", more))); };
    const gltf::Read own =
        asset("\"version\":\"2.0\",\"copyright\":\"" + long_credit + "\",\"minVersion\":\"2.0\"");
    MALLOY_CHECK_EQ(own.problem, std::string{});
    MALLOY_CHECK_EQ(own.model.copyright, long_credit);
    MALLOY_CHECK_EQ(own.model.made_by, std::string{"By hand"});
    MALLOY_CHECK_EQ(
        asset("\"version\":\"2.0\",\"minVersion\":\"2.5\"").problem,
        std::string{"This file needs version 2.5 of glTF, and only version 2.0 can be "
                    "opened."});

    for (const std::string need :
         {"KHR_texture_basisu", "KHR_lights_punctual", "KHR_node_visibility",
          "EXT_mesh_gpu_instancing", "EXT_texture_webp", "KHR_mesh_quantization",
          "KHR_materials_transmission"})
    {
        File asking = box_file(1, 1, 1);
        asking.text +=
            ",\"extensionsUsed\":[\"" + need + "\"],\"extensionsRequired\":[\"" + need + "\"]";
        MALLOY_CHECK_EQ(problem(asking), std::string{});
    }
    File packed = box_file(1, 1, 1);
    packed.text += ",\"extensionsUsed\":[\"KHR_meshopt_compression\"],\"extensionsRequired\":["
                   "\"KHR_meshopt_compression\"]";
    MALLOY_CHECK_TRUE(problem(packed).find("compressed") != std::string::npos);

    Bytes first = file.glb();
    first[16] = 'X'; // the text is no longer called JSON
    MALLOY_CHECK_EQ(gltf::read(first).problem, cut_short);
    // A text file is known by what stands at its start, not somewhere in it.
    const std::string late = std::string(100, ' ') + "{\"asset\":{}}";
    MALLOY_CHECK_EQ(gltf::read(Bytes{late.begin(), late.end()}).problem,
                    std::string{"This is not a glTF model (.glb)."});
    return 0;
}

// The last number that is allowed, and the first that is not.
int limits()
{
    const std::string triangles = "This model has more than 2000000 triangles, and that many "
                                  "can't be opened. Make it simpler in the program it came from.";
    const auto empty_looks = [](std::size_t count)
    {
        File file = box_file(1, 1, 1);
        std::string all = "{}";
        for (std::size_t i = 1; i < count; ++i)
        {
            all += ",{}";
        }
        file.text += ",\"materials\":[" + all + "]";
        return file;
    };
    MALLOY_CHECK_TRUE(gltf::read(empty_looks(10'000).glb()).ok());
    MALLOY_CHECK_EQ(
        problem(empty_looks(10'001)),
        std::string{"This file has 10001 materials, and at most 10000 can be opened."});

    // A strip draws one triangle for each corner after the second.
    const auto strip = [](std::size_t corners)
    {
        File file = box_file(1, 1, 1);
        const int list = file.list_of(std::vector<std::uint8_t>(corners, 0), 5121, "SCALAR", 1);
        file.text = "\"meshes\":[" + mesh(0, list, ",\"mode\":5") + "],\"nodes\":[{\"mesh\":0}]";
        return file;
    };
    MALLOY_CHECK_EQ(problem(strip(2'000'003)), triangles);
    MALLOY_CHECK_EQ(gltf::read(strip(20'002).glb()).model.triangles(), std::size_t{20'000});

    // Copies count as often as they are there.
    const auto copied = [](std::size_t copies, std::size_t corners)
    {
        File file = box_file(1, 1, 1,
                             ",\"extensions\":{\"EXT_mesh_gpu_instancing\":{\"attributes\":{"
                             "\"TRANSLATION\":2}}}");
        file.lists.push_back("{\"componentType\":5126,\"type\":\"VEC3\",\"count\":" +
                             std::to_string(copies) + "}");
        const int list = file.list_of(std::vector<std::uint8_t>(corners, 0), 5121, "SCALAR", 1);
        file.text.replace(file.text.find("\"indices\":1"), 11,
                          "\"indices\":" + std::to_string(list));
        return file;
    };
    MALLOY_CHECK_EQ(problem(copied(100, 90'000)), triangles);
    MALLOY_CHECK_EQ(gltf::read(copied(100, 90).glb()).model.parts.size(), std::size_t{100});
    const std::string parts = "This file has more than 10000 parts, and that many can't be "
                              "opened.";
    MALLOY_CHECK_EQ(problem(copied(10'001, 3)), parts);
    MALLOY_CHECK_EQ(problem(copied(std::size_t{1} << 62U, 3)), parts);
    // Four times that many go around to 0 in a sum of 64 bits.
    File around = copied(std::size_t{1} << 62U, 3);
    const std::size_t at = around.text.find("\"nodes\":[") + 9;
    const std::string own = around.text.substr(at, around.text.find("],\"scenes\"") - at);
    around.text = around.text.substr(0, at) + own + "," + own + "," + own + "," + own + "]";
    MALLOY_CHECK_EQ(problem(around), parts);

    // Pictures that are different ones each.
    const auto with_pictures = [](std::size_t count)
    {
        File file = box_file(1, 1, 1);
        std::string pieces;
        std::string looks;
        std::string textures;
        std::string images;
        for (std::size_t i = 0; i < count; ++i)
        {
            const std::string comma = i == 0 ? "" : ",";
            const std::string number = std::to_string(i);
            pieces += comma +
                      "{\"attributes\":{\"POSITION\":0},\"indices\":1,\"material\":" + number +
                      "}";
            looks += comma +
                     "{\"pbrMetallicRoughness\":{\"baseColorTexture\":{\"index\":" + number +
                     "}}}";
            textures += comma + "{\"source\":" + number + "}";
            images += comma + "{\"uri\":\"" + number + ".png\"}";
        }
        file.text = "\"meshes\":[{\"primitives\":[" + pieces +
                    "]}],\"nodes\":[{\"mesh\":0}],\"materials\":[" + looks + "],\"textures\":[" +
                    textures + "],\"images\":[" + images + "]";
        return file;
    };
    const gltf::Read most = gltf::read(with_pictures(gltf::max_pictures).glb());
    MALLOY_CHECK_EQ(most.notes.size(), std::size_t{1});
    MALLOY_CHECK_EQ(most.notes[0], std::string{"1000 pictures are not in this file, so those "
                                               "surfaces show their plain color."});
    MALLOY_CHECK_EQ(problem(with_pictures(gltf::max_pictures + 1)),
                    std::string{"This file has too many pictures to be opened."});
    return 0;
}

// Lists that are walked for each part, and cost nothing to write down once.
int long_lists()
{
    const auto shared = [](const std::string& piece, int objects)
    {
        File file = box_file(1, 1, 1);
        std::string nodes = "{\"mesh\":0}";
        for (int i = 1; i < objects; ++i)
        {
            nodes += ",{\"mesh\":0}";
        }
        file.text =
            "\"meshes\":[{\"primitives\":[{\"attributes\":{\"POSITION\":0},\"indices\":1" +
            piece + "}]}],\"nodes\":[" + nodes + "]";
        return file;
    };
    std::string many = ",\"targets\":[{}";
    for (int i = 1; i < 2'000; ++i)
    {
        many += ",{}";
    }
    many += "]";
    MALLOY_CHECK_TRUE(gltf::read(shared(many, 2'000).glb()).ok());
    MALLOY_CHECK_EQ(problem(shared(many, 3'000)), too_much);
    std::string wide = ",\"targets\":[{\"A\":0";
    for (int i = 1; i < 2'000; ++i)
    {
        wide += ",\"A" + std::to_string(i) + "\":0";
    }
    wide += "}]";
    MALLOY_CHECK_EQ(problem(shared(wide, 3'000)), too_much);

    File copies = shared(many, 1);
    copies.lists.push_back("{\"componentType\":5126,\"type\":\"VEC3\",\"count\":3000}");
    copies.text.replace(copies.text.find("{\"mesh\":0}"), 10,
                        "{\"mesh\":0,\"extensions\":{\"EXT_mesh_gpu_instancing\":{"
                        "\"attributes\":{\"TRANSLATION\":2}}}}");
    MALLOY_CHECK_EQ(problem(copies), too_much);

    // Pieces without a surface count as well.
    std::string lines = "}";
    for (int i = 0; i < 2'000; ++i)
    {
        lines += ",{\"attributes\":{},\"mode\":1}";
    }
    lines.pop_back();
    MALLOY_CHECK_TRUE(gltf::read(shared(lines, 2'000).glb()).ok());
    MALLOY_CHECK_EQ(problem(shared(lines, 3'000)), too_much);

    // And the lists of a piece, which are looked through for the names in it.
    std::string listed = "}";
    for (int i = 0; i < 100; ++i)
    {
        listed += ",{\"mode\":1,\"attributes\":{\"A\":0";
        for (int a = 0; a < 59; ++a)
        {
            listed += ",\"A" + std::to_string(a) + "\":0";
        }
        listed += "}}";
    }
    listed.pop_back();
    MALLOY_CHECK_EQ(problem(shared(listed, 1'000)), too_much);

    // Shapes and bones that are worked out for each point of each part.
    const std::string held =
        "Too many bones or shapes hold the points of this model for it to be "
        "opened.";
    const auto held_by = [](const std::string& attributes, const std::string& more)
    {
        File file;
        // Lists in no block: all zeros, and as long as they say.
        for (const char* type : {"VEC3", "VEC4"})
        {
            file.lists.push_back(
                std::string{"{\"componentType\":5126,\"count\":3000000,\"type\":\""} + type +
                "\"}");
        }
        file.lists.push_back("{\"componentType\":5121,\"count\":3000000,\"type\":\"VEC4\"}");
        file.lists.push_back("{\"componentType\":5126,\"count\":1,\"type\":\"MAT4\"}");
        file.text = "\"meshes\":[{\"primitives\":[{\"attributes\":{\"POSITION\":0" + attributes +
                    "}" + more;
        return file;
    };
    std::string targets = "{\"POSITION\":0,\"NORMAL\":0}";
    std::string shares = "1";
    for (int i = 1; i < 64; ++i)
    {
        targets += ",{\"POSITION\":0,\"NORMAL\":0}";
        shares += ",1";
    }
    MALLOY_CHECK_EQ(
        problem(held_by("", ",\"targets\":[" + targets +
                                "]}]}],\"nodes\":[{\"mesh\":0,\"weights\":[" + shares + "]}]")),
        held);
    // Half as many, in a list with one place changed, which is searched for each number.
    File changed = held_by("", ",\"targets\":[" + targets.substr(0, targets.size() / 2) +
                                   "]}]}],\"nodes\":[{\"mesh\":0,\"weights\":[" +
                                   shares.substr(0, 63) + "]}]");
    const std::vector<std::uint32_t> place{0};
    const std::vector<float> there(3, 0.0F);
    const std::string first = std::to_string(changed.view(place.data(), 4));
    const std::string second = std::to_string(changed.view(there.data(), 12));
    changed.lists[0].insert(changed.lists[0].size() - 1,
                            ",\"sparse\":{\"count\":1,\"indices\":{\"bufferView\":" + first +
                                ",\"componentType\":5125},\"values\":{\"bufferView\":" + second +
                                "}}");
    MALLOY_CHECK_EQ(problem(changed), held);
    std::string sets;
    for (int s = 0; s < 4; ++s)
    {
        sets += ",\"JOINTS_" + std::to_string(s) + "\":2,\"WEIGHTS_" + std::to_string(s) + "\":1";
    }
    MALLOY_CHECK_EQ(problem(held_by(sets, "}]}],\"nodes\":[{\"mesh\":0,\"skin\":0}],\"skins\":[{"
                                          "\"joints\":[0],\"inverseBindMatrices\":3}]")),
                    held);

    // 5,000 looks that all have the one texture, which names its picture at the end of a long
    // list of other words: looked up once it takes no time.
    File file = box_file(1, 1, 1);
    std::string words = "\"A\":{}";
    for (int i = 0; i < 20'000; ++i)
    {
        words += ",\"A" + std::to_string(i) + "\":{}";
    }
    std::string looks;
    for (int i = 0; i < 5'000; ++i)
    {
        looks += (i == 0 ? "" : ",") +
                 std::string{"{\"pbrMetallicRoughness\":{\"baseColorTexture\":{\"index\":0}}}"};
    }
    file.text += ",\"materials\":[" + looks +
                 "],\"images\":[{\"uri\":\"a.png\"}],\"textures\":[{"
                 "\"extensions\":{" +
                 words + ",\"KHR_texture_basisu\":{\"source\":0}}}]";
    MALLOY_CHECK_TRUE(gltf::read(file.glb()).ok());

    // 100,000 lists with their views: a large file, and one that opens.
    File large = box_file(1, 1, 1);
    const std::string view = large.views[0];
    const std::string list = large.lists[0];
    large.views.insert(large.views.end(), 100'000, view);
    large.lists.insert(large.lists.end(), 100'000, list);
    MALLOY_CHECK_EQ(problem(large), std::string{});
    return 0;
}

int sizes()
{
    const auto asked = [](Real size) { return gltf::ask_about_size({Vec3{}, Vec3{size, 0, 0}}); };
    MALLOY_CHECK_TRUE(asked(100.0).text.empty() && asked(0.002).text.empty());
    MALLOY_CHECK_TRUE(asked(0.0).text.empty());
    MALLOY_CHECK_EQ(asked(100.2).factor, 0.01);
    MALLOY_CHECK_EQ(asked(2'000.0).factor, 0.01);
    MALLOY_CHECK_EQ(asked(2'001.0).factor, 0.001);
    MALLOY_CHECK_EQ(asked(0.0019).factor, 1000.0);
    const auto shown = [&](Real size)
    {
        const std::string all = asked(size).text;
        return all.substr(14, all.find(" long") - 14);
    };
    MALLOY_CHECK_EQ(shown(150.26), std::string{"150 m"});
    MALLOY_CHECK_EQ(shown(999.4), std::string{"999 m"});
    MALLOY_CHECK_EQ(shown(999.7), std::string{"1,000 m"});
    MALLOY_CHECK_EQ(shown(1'234'567.0), std::string{"1,234,567 m"});
    MALLOY_CHECK_EQ(shown(0.00125), std::string{"1.25 mm"});

    gltf::Model model = gltf::read(box_file(1, 1, 1, ",\"translation\":[-9,0,0]").glb()).model;
    MALLOY_CHECK_EQ(gltf::resize(model, 1.1e8 * 1.1),
                    std::string{"The model would be too large."});
    MALLOY_CHECK_EQ(gltf::resize(model, 1e-200), std::string{"The model would be too small."});
    MALLOY_CHECK_EQ(model.box.low.x, -9.0);
    MALLOY_CHECK_EQ(gltf::resize(model, 2.0), std::string{});
    MALLOY_CHECK_EQ(model.box.low.x, -18.0);
    return 0;
}
} // namespace

int edges()
{
    return lists() | bones() | shapes() | objects() | numbers_of_looks() | spots_of_one_piece() |
           words() | limits() | long_lists() | sizes();
}
} // namespace gltf_test
