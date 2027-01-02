#include <malloy/gltf/gltf.hpp>

#include <cstdlib>
#include <cstring>
#include <memory>
#include <new>
#include <string>
#include <string_view>
#include <utility>

#include "kinds.hpp"

// The declarations alone. The code is in wuffs_unit.cpp.
#include <wuffs-v0.3.c>

namespace malloy::gltf
{
PictureKind kind_of(std::span<const std::uint8_t> picture)
{
    const auto begins = [&](std::string_view with, std::size_t at = 0)
    {
        return picture.size() >= at + with.size() &&
               std::memcmp(picture.data() + at, with.data(), with.size()) == 0;
    };
    if (begins("\x89PNG\r\n\x1A\n"))
    {
        return PictureKind::Png;
    }
    if (begins("\xFF\xD8\xFF"))
    {
        return PictureKind::Jpeg;
    }
    if (begins("RIFF") && begins("WEBP", 8))
    {
        return PictureKind::WebP;
    }
    return begins("\xABKTX 20\xBB") ? PictureKind::Basis : PictureKind::Unknown;
}

const char* name_of(PictureKind kind)
{
    switch (kind)
    {
    case PictureKind::Png:
        return "PNG";
    case PictureKind::Jpeg:
        return "JPEG";
    case PictureKind::WebP:
        return "WebP";
    case PictureKind::Basis:
        return "KTX2";
    case PictureKind::Unknown:
        break;
    }
    return "unknown";
}

namespace
{
const char* const no_memory = "There is not enough memory for this picture.";
constexpr std::size_t pixel_bytes = 4;
// A row of pixels with its filter byte, twice over, is far below this for the largest side.
constexpr std::uint64_t max_work = std::uint64_t{512} << 20U;

struct Freed
{
    void operator()(wuffs_png__decoder* decoder) const { std::free(decoder); }
};

Pixels refused(std::string why)
{
    Pixels out;
    out.problem = std::move(why);
    return out;
}

Pixels unpacked(std::span<const std::uint8_t> picture)
{
    const PictureKind kind = kind_of(picture);
    if (kind != PictureKind::Png)
    {
        return refused(kind == PictureKind::Unknown
                           ? std::string{"This picture is of a kind that can't be read."}
                           : std::string{"This picture is "} + name_of(kind) +
                                 ", which can't be read yet. Only PNG can.");
    }
    const std::unique_ptr<wuffs_png__decoder, Freed> decoder{wuffs_png__decoder__alloc()};
    if (decoder == nullptr)
    {
        return refused(no_memory);
    }
    // It only reads from the source, which is not const in its interface.
    wuffs_base__io_buffer source = wuffs_base__ptr_u8__reader(
        const_cast<std::uint8_t*>(picture.data()), picture.size(), true);

    const std::string damaged = "This picture is damaged, so it can't be shown.";
    wuffs_base__image_config config{};
    if (!wuffs_png__decoder__decode_image_config(decoder.get(), &config, &source).is_ok())
    {
        return refused(damaged);
    }
    const std::uint32_t width = wuffs_base__pixel_config__width(&config.pixcfg);
    const std::uint32_t height = wuffs_base__pixel_config__height(&config.pixcfg);
    if (width == 0 || height == 0)
    {
        return refused(damaged);
    }
    if (width > max_picture_side || height > max_picture_side)
    {
        return refused("This picture is " + std::to_string(width) + " by " +
                       std::to_string(height) + " pixels, and at most " +
                       std::to_string(max_picture_side) + " a side can be opened.");
    }
    const std::uint64_t work = wuffs_png__decoder__workbuf_len(decoder.get()).max_incl;
    if (work > max_work)
    {
        return refused(damaged);
    }

    Pixels out;
    out.width = width;
    out.height = height;
    out.rgba.assign(std::size_t{width} * height * pixel_bytes, 0);
    std::vector<std::uint8_t> room(static_cast<std::size_t>(work), 0);

    wuffs_base__pixel_config__set(&config.pixcfg, WUFFS_BASE__PIXEL_FORMAT__RGBA_NONPREMUL,
                                  WUFFS_BASE__PIXEL_SUBSAMPLING__NONE, width, height);
    wuffs_base__pixel_buffer pixels{};
    if (!wuffs_base__pixel_buffer__set_from_slice(
             &pixels, &config.pixcfg, wuffs_base__make_slice_u8(out.rgba.data(), out.rgba.size()))
             .is_ok() ||
        !wuffs_png__decoder__decode_frame(
             decoder.get(), &pixels, &source, WUFFS_BASE__PIXEL_BLEND__SRC,
             wuffs_base__make_slice_u8(room.data(), room.size()), nullptr)
             .is_ok())
    {
        return refused(damaged);
    }
    return out;
}
} // namespace

Pixels unpack(std::span<const std::uint8_t> picture)
{
    try
    {
        return unpacked(picture);
    }
    catch (const std::bad_alloc&)
    {
        return refused(no_memory);
    }
}
} // namespace malloy::gltf
