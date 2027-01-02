#pragma once

#include <cstdint>
#include <span>
#include <string>
#include <string_view>

#include <malloy/scene/model_files.hpp>

namespace malloy::nodes
{
// scene::sha256() of a text.
inline std::string sha256(std::string_view text)
{
    return scene::sha256(
        std::span{reinterpret_cast<const std::uint8_t*>(text.data()), text.size()});
}
} // namespace malloy::nodes
