#include <string>
#include <vector>

#include <malloy/gltf/gltf.hpp>

#include "gltf/files.hpp"
#include "gltf/tests.hpp"
#include "test_check.hpp"

namespace gltf_test
{
namespace
{
using namespace malloy;

// Packed by another program (the zlib of Python), 5 by 4, each row with another of the four
// filters. The color at x, y is (50 x, 60 y, 13 x y, 255 - 20 x - 5 y).
const Bytes packed{137, 80,  78,  71,  13,  10,  26,  10,  0,   0,   0,   13,  73,  72,  68,  82,
                   0,   0,   0,   5,   0,   0,   0,   4,   8,   6,   0,   0,   0,   70,  51,  245,
                   64,  0,   0,   0,   66,  73,  68,  65,  84,  120, 218, 99,  100, 96,  96,  248,
                   111, 196, 192, 240, 6,   25,  51,  49,  216, 48,  252, 102, 176, 225, 5,   98,
                   41,  32,  86,  7,   98,  147, 223, 204, 12,  81,  12,  21,  146, 114, 34,  95,
                   36,  229, 164, 128, 88,  17,  136, 213, 191, 176, 128, 85,  50,  0,   85,  50,
                   0,   85,  50,  168, 131, 49,  0,   194, 173, 23,  163, 218, 97,  17,  156, 0,
                   0,   0,   0,   73,  69,  78,  68,  174, 66,  96,  130};

int read_them()
{
    const gltf::Pixels pixels = gltf::unpack(packed);
    MALLOY_CHECK_EQ(pixels.problem, std::string{});
    MALLOY_CHECK_EQ(pixels.width, 5U);
    MALLOY_CHECK_EQ(pixels.height, 4U);
    MALLOY_CHECK_EQ(pixels.rgba.size(), std::size_t{80});
    for (std::size_t y = 0; y < 4; ++y)
    {
        for (std::size_t x = 0; x < 5; ++x)
        {
            const std::uint8_t* own = pixels.rgba.data() + 4 * (5 * y + x);
            MALLOY_CHECK_TRUE(own[0] == 50 * x && own[1] == 60 * y && own[2] == 13 * x * y &&
                              own[3] == 255 - 20 * x - 5 * y);
        }
    }
    // Three numbers and one number for each pixel. They are solid.
    MALLOY_CHECK_TRUE(gltf::unpack(png(2, 1, 2, {{1, 2, 3, 4, 5, 6}})).rgba ==
                      (Bytes{1, 2, 3, 255, 4, 5, 6, 255}));
    MALLOY_CHECK_TRUE(gltf::unpack(png(1, 2, 0, {{7}, {200}})).rgba ==
                      (Bytes{7, 7, 7, 255, 200, 200, 200, 255}));
    return 0;
}

int refuse_them()
{
    const std::string damaged = "This picture is damaged, so it can't be shown.";
    for (std::size_t size = 8; size + 12 < packed.size();
         ++size) // the last 12 bytes end the file
    {
        const gltf::Pixels cut = gltf::unpack({packed.data(), size});
        MALLOY_CHECK_EQ(cut.problem, damaged);
        MALLOY_CHECK_TRUE(cut.rgba.empty() && cut.width == 0);
    }
    Bytes other = packed;
    other[50] ^= 1U; // its sum no longer fits
    MALLOY_CHECK_EQ(gltf::unpack(other).problem, damaged);

    MALLOY_CHECK_EQ(
        gltf::unpack(png(5000, 1, 0, {Bytes(5000, 9)})).problem,
        std::string{"This picture is 5000 by 1 pixels, and at most 4096 a side can be "
                    "opened."});
    MALLOY_CHECK_EQ(
        gltf::unpack(png(1, 5000, 0, std::vector<Bytes>(5000, Bytes{9}))).problem,
        std::string{"This picture is 1 by 5000 pixels, and at most 4096 a side can be "
                    "opened."});
    MALLOY_CHECK_TRUE(gltf::unpack(png(4096, 1, 0, {Bytes(4096, 9)})).ok());
    MALLOY_CHECK_EQ(gltf::unpack(png(0, 1, 0, {{}})).problem, damaged);

    const auto says = [](const Bytes& picture) { return gltf::unpack(picture).problem; };
    MALLOY_CHECK_EQ(says({0xFF, 0xD8, 0xFF, 0xE0}),
                    std::string{"This picture is JPEG, which can't be read yet. Only PNG can."});
    MALLOY_CHECK_EQ(says({'R', 'I', 'F', 'F', 1, 2, 3, 4, 'W', 'E', 'B', 'P'}),
                    std::string{"This picture is WebP, which can't be read yet. Only PNG can."});
    // A sound begins the same way, and a PNG that lost the rest of its mark is none.
    MALLOY_CHECK_EQ(says({'R', 'I', 'F', 'F', 1, 2, 3, 4, 'W', 'A', 'V', 'E'}),
                    std::string{"This picture is of a kind that can't be read."});
    MALLOY_CHECK_EQ(says({0x89, 'P', 'N', 'G', '\n', 0x1A, '\n', 0}),
                    std::string{"This picture is of a kind that can't be read."});
    MALLOY_CHECK_EQ(says({0xAB, 'K', 'T', 'X', ' ', '2', '0', 0xBB}),
                    std::string{"This picture is KTX2, which can't be read yet. Only PNG can."});
    MALLOY_CHECK_EQ(says({}), std::string{"This picture is of a kind that can't be read."});
    MALLOY_CHECK_EQ(says({'B', 'M', 1, 2}),
                    std::string{"This picture is of a kind that can't be read."});
    return 0;
}
} // namespace

int pictures() { return read_them() | refuse_them(); }
} // namespace gltf_test
