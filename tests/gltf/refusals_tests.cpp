#include <limits>
#include <string>
#include <vector>

#include <malloy/gltf/gltf.hpp>

#include "gltf/files.hpp"
#include "gltf/tests.hpp"
#include "test_check.hpp"

// Files that can't be opened, each with the words that a person gets.
namespace gltf_test
{
namespace
{
using namespace malloy;

const std::string cut_short = "This file is cut short or damaged. Export or download it again.";

int says(const Bytes& file, const std::string& sentence)
{
    const gltf::Read read = gltf::read(file);
    MALLOY_CHECK_EQ(read.problem, sentence);
    MALLOY_CHECK_TRUE(read.model.parts.empty() && read.model.looks.empty() &&
                      read.model.pictures.empty() && read.notes.empty());
    return 0;
}

Bytes text(const std::string& all) { return {all.begin(), all.end()}; }

// The file with `json` in place of its text.
Bytes with(const File& file, const std::string& from, const std::string& to)
{
    std::string json = file.json();
    const std::size_t at = json.find(from);
    if (at == std::string::npos)
    {
        return {};
    }
    return file.glb(json.replace(at, from.size(), to));
}

int kinds()
{
    const std::string not_one = "This is not a glTF model (.glb).";
    MALLOY_CHECK_EQ(says({}, not_one), 0);
    MALLOY_CHECK_EQ(says(text("glT"), not_one), 0);
    MALLOY_CHECK_EQ(says(text("solid cube"), not_one), 0);
    const std::string apart = "This is a .gltf file, which keeps its model in other files beside "
                              "it. Export it as one file, .glb.";
    MALLOY_CHECK_EQ(says(text(" \r\n{\"asset\":{\"version\":\"2.0\"}}"), apart), 0);
    MALLOY_CHECK_EQ(says(text("\xEF\xBB\xBF{"), apart), 0);
    Bytes older = box_file(1, 1, 1).glb();
    older[4] = 1;
    MALLOY_CHECK_EQ(says(older, "This file is of version 1 of glTF, and only version 2 can be "
                                "opened."),
                    0);
    return 0;
}

int cut()
{
    const Bytes whole = box_file(1, 1, 1).glb();
    MALLOY_CHECK_TRUE(gltf::read(whole).ok());
    for (std::size_t size = 4; size < whole.size(); ++size)
    {
        MALLOY_CHECK_EQ(
            says({whole.begin(), whole.begin() + static_cast<std::ptrdiff_t>(size)}, cut_short),
            0);
    }
    return 0;
}

// Bytes behind the end are not the file's, and a block of a kind that nobody knows is passed
// over. A second text or a second block of numbers would be read in place of the first.
int blocks()
{
    const Bytes whole = box_file(1, 1, 1).glb();
    Bytes longer = whole;
    longer.insert(longer.end(), 7, 0xAA);
    MALLOY_CHECK_TRUE(gltf::read(longer).ok());
    const auto with_block = [&](const char* kind, const std::string& body)
    {
        Bytes out = whole;
        put32(out, static_cast<std::uint32_t>(body.size()));
        out.insert(out.end(), kind, kind + 4);
        out.insert(out.end(), body.begin(), body.end());
        const auto size = static_cast<std::uint32_t>(out.size());
        for (std::size_t i = 0; i < 4; ++i)
        {
            out[8 + i] = static_cast<std::uint8_t>(size >> (8 * i));
        }
        return out;
    };
    MALLOY_CHECK_TRUE(gltf::read(with_block("XTRA", "1234")).ok());
    MALLOY_CHECK_EQ(says(with_block("JSON", "{}  "), cut_short), 0);
    MALLOY_CHECK_EQ(says(with_block("BIN\0", "1234"), cut_short), 0);
    return 0;
}

// An entry that is not what the list is of. tinygltf 3.1.0 passes over it and then looks at the
// place it left empty, so the memory it gets begins as zeros. A few files are opened first,
// since memory that was never used is zero by itself.
int odd_entries()
{
    for (int i = 0; i < 3; ++i)
    {
        MALLOY_CHECK_TRUE(gltf::read(box_file(1, 1, 1).glb()).ok());
    }
    for (const std::string list :
         {"nodes", "meshes", "skins", "scenes", "animations", "materials", "textures", "images",
          "samplers", "cameras", "accessors"})
    {
        for (const std::string entry : {"5", "{},2", "null", "[]", "\"a\""})
        {
            File file;
            file.text = "\"" + list + "\":[" + entry + "]";
            MALLOY_CHECK_FALSE(gltf::read(file.glb()).ok());
            File box = box_file(1, 1, 1);
            box.text += ",\"" + list + "\":[" + entry + "," + entry + "]";
            (void)gltf::read(box.glb()); // which of two equal names counts is not settled
        }
    }
    return 0;
}

int pointing_outside()
{
    const File box = box_file(1, 1, 1);
    const auto refused = [&](const std::string& from, const std::string& to)
    { return says(with(box, from, to), cut_short); };
    MALLOY_CHECK_TRUE(gltf::read(with(box, "\"count\":8", "\"count\":8")).ok());
    MALLOY_CHECK_EQ(refused("\"count\":8", "\"count\":9"), 0);
    MALLOY_CHECK_EQ(refused("\"count\":8", "\"count\":7"), 0); // a corner names the eighth
    MALLOY_CHECK_EQ(refused("\"count\":8", "\"count\":4611686018427387905"), 0);
    MALLOY_CHECK_EQ(refused("\"count\":36", "\"count\":37"), 0);
    MALLOY_CHECK_EQ(refused("\"bufferView\":1", "\"bufferView\":2"), 0);
    MALLOY_CHECK_EQ(refused("\"byteLength\":96", "\"byteLength\":18446744073709551615"), 0);
    MALLOY_CHECK_EQ(refused("\"byteOffset\":96", "\"byteOffset\":18446744073709551000"), 0);
    MALLOY_CHECK_EQ(refused("\"mesh\":0", "\"mesh\":1"), 0);
    MALLOY_CHECK_EQ(refused("\"POSITION\":0", "\"POSITION\":2"), 0);
    MALLOY_CHECK_EQ(refused("\"POSITION\":0", "\"POSITION\":1"), 0); // one number, not three
    MALLOY_CHECK_EQ(refused("\"indices\":1", "\"indices\":0"), 0);
    MALLOY_CHECK_EQ(refused("\"componentType\":5126", "\"componentType\":5124"), 0);
    MALLOY_CHECK_EQ(refused("\"indices\":1", "\"indices\":1}"), 0); // no longer JSON
    return 0;
}

int places()
{
    const auto nodes = [](const std::string& all)
    {
        File file = box_file(1, 1, 1);
        file.text = "\"meshes\":[" + mesh(0, 1) + "],\"nodes\":[" + all + "]";
        return file.glb();
    };
    MALLOY_CHECK_EQ(says(nodes("{\"mesh\":0,\"children\":[1]},{\"children\":[0]}"),
                         "An object in this file is inside itself. Export it again."),
                    0);
    MALLOY_CHECK_EQ(says(nodes("{\"mesh\":0,\"children\":[0]}"),
                         "An object in this file is inside itself. Export it again."),
                    0);
    // One object under two others.
    MALLOY_CHECK_EQ(says(nodes("{\"children\":[2]},{\"children\":[2]},{\"mesh\":0}"), cut_short),
                    0);
    // A million objects, one inside the other, would be too deep for a program that calls itself.
    std::string chain;
    for (int i = 0; i < 99'999; ++i)
    {
        chain += "{\"children\":[" + std::to_string(i + 1) + "]},";
    }
    MALLOY_CHECK_TRUE(gltf::read(nodes(chain + "{\"mesh\":0}")).ok());
    std::string many;
    for (int i = 0; i < 100'000; ++i)
    {
        many += "{},";
    }
    MALLOY_CHECK_EQ(says(nodes(many + "{\"mesh\":0}"),
                         "This file has 100001 objects, and at most 100000 can be opened."),
                    0);

    // A point at no place, and one that is too far out.
    for (const float bad :
         {std::numeric_limits<float>::quiet_NaN(), std::numeric_limits<float>::infinity(), 2e9F})
    {
        File file;
        std::vector<float> points = box_points(1, 1, 1);
        points[7] = bad;
        file.floats(points, "VEC3", 3);
        file.corners(box_corners());
        file.text = "\"meshes\":[" + mesh(0, 1) + "],\"nodes\":[{\"mesh\":0}]";
        MALLOY_CHECK_EQ(says(file.glb(), "Point 3 of a part in this file is not at a real place. "
                                         "Export it again."),
                        0);
    }
    MALLOY_CHECK_FALSE(gltf::read(nodes("{\"mesh\":0,\"scale\":[1e300,1e300,1e300]}")).ok());
    return 0;
}

int needs()
{
    const auto with_need = [](const std::string& name)
    {
        File file = box_file(1, 1, 1);
        file.text +=
            ",\"extensionsUsed\":[\"" + name + "\"],\"extensionsRequired\":[\"" + name + "\"]";
        return file.glb();
    };
    const std::string packed = "The points of this model are compressed in a way that can't be "
                               "read here. Export it again without compression.";
    MALLOY_CHECK_EQ(says(with_need("KHR_draco_mesh_compression"), packed), 0);
    MALLOY_CHECK_EQ(says(with_need("EXT_meshopt_compression"), packed), 0);
    MALLOY_CHECK_EQ(says(with_need("ACME_shape"), "This file needs \"ACME_shape\" to be read, "
                                                  "which isn't known here."),
                    0);
    MALLOY_CHECK_TRUE(gltf::read(with_need("KHR_materials_unlit")).ok());
    MALLOY_CHECK_TRUE(gltf::read(with_need("KHR_texture_transform")).ok());

    File newer = box_file(1, 1, 1);
    std::string json = newer.json();
    json.insert(json.find("\"version\""), "\"minVersion\":\"2.1\",");
    MALLOY_CHECK_EQ(says(newer.glb(json), "This file needs version 2.1 of glTF, and only version "
                                          "2.0 can be opened."),
                    0);

    // Nothing to see: no object, one without a mesh, and a mesh of lines.
    const std::string empty = "There is nothing with a surface in this file.";
    File none;
    MALLOY_CHECK_EQ(says(none.glb(), empty), 0);
    none.text = "\"nodes\":[{\"name\":\"Lamp\"}]";
    MALLOY_CHECK_EQ(says(none.glb(), empty), 0);
    File lines = box_file(1, 1, 1);
    lines.text = "\"meshes\":[" + mesh(0, 1, ",\"mode\":1") + "],\"nodes\":[{\"mesh\":0}]";
    MALLOY_CHECK_EQ(says(lines.glb(), empty), 0);

    // The numbers are in a file of their own. Nobody goes looking for it.
    File apart = box_file(1, 1, 1);
    const Bytes outside = with(apart, "\"buffers\":[{", "\"buffers\":[{\"uri\":\"wheel.bin\",");
    MALLOY_CHECK_FALSE(gltf::read(outside).ok());
    MALLOY_CHECK_EQ(says(outside, "This file keeps its model in other files. Export it as one "
                                  "file, .glb."),
                    0);
    return 0;
}

// What is too much is refused before memory is taken for it.
int too_many()
{
    const std::string triangles =
        "This model has more than 2000000 triangles, and that many can't be opened. Make it "
        "simpler in the program it came from.";
    // A list that is in no block is all zeros, and can be as long as it says.
    const auto zeros = [](const std::string& count)
    {
        File file;
        file.list(-1, 5126, 3, "VEC3");
        file.text = "\"meshes\":[{\"primitives\":[{\"attributes\":{\"POSITION\":0}}]}],"
                    "\"nodes\":[{\"mesh\":0}]";
        std::string json = file.json();
        return file.glb(json.replace(json.find("\"count\":3"), 9, "\"count\":" + count));
    };
    MALLOY_CHECK_EQ(says(zeros("6000003"), triangles), 0);
    MALLOY_CHECK_EQ(says(zeros("9000000000000000"), triangles), 0);
    // Without an area, so it is a model, and one that weighs nothing.
    const gltf::Read flat = gltf::read(zeros("3"));
    MALLOY_CHECK_TRUE(flat.ok());
    const std::vector<std::size_t> first{0};
    MALLOY_CHECK_EQ(gltf::solid(flat.model, first).problem,
                    std::string{"There is no surface here with an area."});

    // One mesh of 600 triangles in 4,000 places.
    std::vector<std::uint16_t> corners;
    for (int i = 0; i < 50; ++i)
    {
        corners.insert(corners.end(), box_corners().begin(), box_corners().end());
    }
    File often;
    often.floats(box_points(1, 1, 1), "VEC3", 3);
    often.corners(corners);
    std::string nodes = "{\"mesh\":0}";
    for (int i = 1; i < 4'000; ++i)
    {
        nodes += ",{\"mesh\":0}";
    }
    often.text = "\"meshes\":[" + mesh(0, 1) + "],\"nodes\":[" + nodes + "]";
    MALLOY_CHECK_EQ(says(often.glb(), triangles), 0);

    std::string parts = "{\"mesh\":0}";
    for (int i = 0; i < 10'000; ++i)
    {
        parts += ",{\"mesh\":0}";
    }
    File apart = box_file(1, 1, 1);
    apart.text = "\"meshes\":[" + mesh(0, 1) + "],\"nodes\":[" + parts + "]";
    MALLOY_CHECK_EQ(
        says(apart.glb(), "This file has more than 10000 parts, and that many can't be opened."),
        0);

    Bytes large = box_file(1, 1, 1).glb();
    large.resize(gltf::max_bytes + 1);
    MALLOY_CHECK_EQ(says(large, "This file is larger than the 256 MB that can be opened."), 0);
    File wordy = box_file(1, 1, 1);
    wordy.text += ",\"extras\":\"" + std::string(std::size_t{17} << 20U, 'a') + "\"";
    MALLOY_CHECK_EQ(says(wordy.glb(),
                         "The list of parts in this file is larger than the 16 MB that "
                         "can be opened."),
                    0);
    return 0;
}
// Small files that would take minutes, or much memory.
int too_slow()
{
    const auto with_attributes = [](int count)
    {
        File file = box_file(1, 1, 1);
        std::string more;
        for (int i = 0; i < count; ++i)
        {
            more += ",\"_" + std::to_string(i) + "\":0";
        }
        file.text = "\"meshes\":[{\"primitives\":[{\"attributes\":{\"POSITION\":0" + more +
                    "},\"indices\":1}]}],\"nodes\":[{\"mesh\":0}]";
        return file.glb();
    };
    MALLOY_CHECK_TRUE(gltf::read(with_attributes(63)).ok());
    MALLOY_CHECK_EQ(says(with_attributes(64),
                         "A part of this file has more than 64 lists for its "
                         "points, and that many can't be opened."),
                    0);

    const auto mixed = [](int count)
    {
        File file = box_file(1, 1, 1);
        std::string targets;
        std::string weights;
        for (int i = 0; i < count; ++i)
        {
            targets += i == 0 ? "{\"POSITION\":0}" : ",{\"POSITION\":0}";
            weights += i == 0 ? "0.5" : ",0.5";
        }
        file.text = "\"meshes\":[{\"weights\":[" + weights +
                    "],\"primitives\":[{\"attributes\":{\"POSITION\":0},\"indices\":1,"
                    "\"targets\":[" +
                    targets + "]}]}],\"nodes\":[{\"mesh\":0}]";
        return file.glb();
    };
    MALLOY_CHECK_NEAR(gltf::read(mixed(64)).model.box.high.x, 33.0, 1e-12);
    MALLOY_CHECK_EQ(says(mixed(65), "A part of this file is mixed from more than 64 shapes, and "
                                    "that many can't be opened."),
                    0);

    // Five million empty meshes are 15 MB of text and would be far more in memory.
    std::string empty = "{}";
    empty.reserve(std::size_t{15} << 20U);
    while (empty.size() < std::size_t{15} << 20U)
    {
        empty += ",{}";
    }
    File file;
    file.text = "\"meshes\":[" + empty + "]";
    MALLOY_CHECK_EQ(says(file.glb(), "This file needs too much memory to be opened."), 0);
    return 0;
}
} // namespace

int refusals()
{
    return kinds() | cut() | blocks() | odd_entries() | pointing_outside() | places() | needs() |
           too_many() | too_slow();
}
} // namespace gltf_test
