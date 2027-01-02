#pragma once

#include <cstdint>
#include <span>

namespace malloy::gltf
{
// What a picture is by its first bytes, since a file can call it anything.
enum class PictureKind : std::uint8_t
{
    Unknown,
    Png,
    Jpeg,
    WebP,
    Basis // KTX2
};

PictureKind kind_of(std::span<const std::uint8_t> picture);
const char* name_of(PictureKind kind); // for a person
} // namespace malloy::gltf
