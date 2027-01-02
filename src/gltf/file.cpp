#include "file.hpp"

namespace malloy::gltf::detail
{
namespace
{
constexpr std::size_t header_bytes = 12;
constexpr std::size_t chunk_bytes = 8;
constexpr std::uint32_t text_chunk = 0x4E4F534A;   // "JSON"
constexpr std::uint32_t number_chunk = 0x004E4942; // "BIN"
// Reading the text takes many times its size in memory. A model with 10,000 parts can have
// 12 MB of it, and takes 120 MB to read. The worst 16 MB that were tried took 1.1 GB.
constexpr std::size_t max_text = std::size_t{16} << 20U;

std::uint32_t number_at(std::span<const std::uint8_t> file, std::size_t at)
{
    return std::uint32_t{file[at]} | (std::uint32_t{file[at + 1]} << 8U) |
           (std::uint32_t{file[at + 2]} << 16U) | (std::uint32_t{file[at + 3]} << 24U);
}
// How many bytes the character at the front has, or 0 when it is none or must not be in a name.
std::size_t good_character(std::string_view text)
{
    const auto byte = [&](std::size_t i) { return static_cast<unsigned char>(text[i]); };
    const unsigned char first = byte(0);
    const std::size_t length = first < 0x80   ? 1
                               : first < 0xC2 ? 0
                               : first < 0xE0 ? 2
                               : first < 0xF0 ? 3
                               : first < 0xF5 ? 4
                                              : 0;
    if (length == 0 || length > text.size())
    {
        return 0;
    }
    std::uint32_t c = length == 1 ? first : first & (0x7FU >> length);
    for (std::size_t i = 1; i < length; ++i)
    {
        if ((byte(i) & 0xC0U) != 0x80U)
        {
            return 0;
        }
        c = (c << 6U) | (byte(i) & 0x3FU);
    }
    const bool longer_than_needed = (length == 3 && c < 0x800) || (length == 4 && c < 0x10000);
    const bool control = c < 0x20 || (c >= 0x7F && c < 0xA0) || c == 0x2028 || c == 0x2029;
    const bool half_a_pair = c >= 0xD800 && c <= 0xDFFF;
    return longer_than_needed || control || half_a_pair || c > 0x10FFFF ? 0 : length;
}
} // namespace

std::string_view view(const tg3_str& text)
{
    return text.data == nullptr ? std::string_view{} : std::string_view{text.data, text.len};
}
std::string plain(const tg3_str& text, std::size_t longest)
{
    std::string out;
    for (std::string_view rest = view(text); !rest.empty();)
    {
        const std::size_t length = good_character(rest);
        const std::string_view next =
            length == 0 ? std::string_view{" "} : rest.substr(0, length);
        if (out.size() + next.size() > longest)
        {
            break;
        }
        out += next;
        rest.remove_prefix(std::max<std::size_t>(length, 1));
    }
    const std::size_t first = out.find_first_not_of(' ');
    const std::size_t last = out.find_last_not_of(' ');
    return first == std::string::npos ? std::string{} : out.substr(first, last - first + 1);
}
const tg3_value* extension(const tg3_extras_ext& of, std::string_view name)
{
    for (std::uint32_t i = 0; i < of.extensions_count; ++i)
    {
        if (view(of.extensions[i].name) == name)
        {
            return &of.extensions[i].value;
        }
    }
    return nullptr;
}

const tg3_value* field(const tg3_value* of, std::string_view name)
{
    if (of == nullptr || of->type != TG3_VALUE_OBJECT)
    {
        return nullptr;
    }
    for (std::uint32_t i = 0; i < of->object_count; ++i)
    {
        if (view(of->object_data[i].key) == name)
        {
            return &of->object_data[i].value;
        }
    }
    return nullptr;
}

Real number_in(const tg3_value* value, Real otherwise)
{
    if (value == nullptr)
    {
        return otherwise;
    }
    return value->type == TG3_VALUE_REAL  ? value->real_val
           : value->type == TG3_VALUE_INT ? static_cast<Real>(value->int_val)
                                          : otherwise;
}

Real number_in(const tg3_value* list, std::uint32_t place, Real otherwise)
{
    return list != nullptr && list->type == TG3_VALUE_ARRAY && place < list->array_count
               ? number_in(&list->array_data[place], otherwise)
               : otherwise;
}

std::int32_t index_in(const tg3_value* value)
{
    const Real number = number_in(value, -1.0);
    return number >= 0.0 && number < 2147483648.0 ? static_cast<std::int32_t>(number) : -1;
}
std::span<const std::uint8_t> check_outside(std::span<const std::uint8_t> file)
{
    if (file.size() > max_bytes)
    {
        throw Refused{"This file is larger than the " + std::to_string(max_bytes >> 20U) +
                      " MB that can be opened."};
    }
    std::size_t start = 0;
    while (start < file.size() && start < 64 &&
           (file[start] == ' ' || file[start] == '\n' || file[start] == '\r' ||
            file[start] == '\t' || file[start] == 0xEF || file[start] == 0xBB ||
            file[start] == 0xBF))
    {
        ++start;
    }
    if (start < file.size() && file[start] == '{')
    {
        throw Refused{"This is a .gltf file, which keeps its model in other files beside it. "
                      "Export it as one file, .glb."};
    }
    if (file.size() < 4 || std::memcmp(file.data(), "glTF", 4) != 0)
    {
        throw Refused{"This is not a glTF model (.glb)."};
    }
    if (file.size() < header_bytes + chunk_bytes)
    {
        throw Refused{cut_short};
    }
    if (const std::uint32_t version = number_at(file, 4); version != 2)
    {
        throw Refused{"This file is of version " + std::to_string(version) +
                      " of glTF, and only version 2 can be opened."};
    }
    const std::uint32_t length = number_at(file, 8);
    if (length > file.size() || length < header_bytes + chunk_bytes ||
        number_at(file, header_bytes + 4) != text_chunk)
    {
        throw Refused{cut_short};
    }
    int texts = 0;
    int blocks = 0;
    for (std::size_t at = header_bytes; at < length;)
    {
        if (length - at < chunk_bytes || number_at(file, at) > length - at - chunk_bytes)
        {
            throw Refused{cut_short};
        }
        const std::uint32_t size = number_at(file, at);
        const std::uint32_t kind = number_at(file, at + 4);
        texts += kind == text_chunk ? 1 : 0;
        blocks += kind == number_chunk ? 1 : 0;
        if (texts > 1 || blocks > 1)
        {
            throw Refused{cut_short};
        }
        if (kind == text_chunk && size > max_text)
        {
            throw Refused{"The list of parts in this file is larger than the " +
                          std::to_string(max_text >> 20U) + " MB that can be opened."};
        }
        at += chunk_bytes + size;
    }
    return file.first(length);
}
void check_needs(const tg3_model& file)
{
    const std::string_view least = view(file.asset.min_version);
    if (!least.empty() && least != "2.0")
    {
        throw Refused{"This file needs version " + plain(file.asset.min_version) +
                      " of glTF, and only version 2.0 can be opened."};
    }
    for (std::uint32_t i = 0; i < file.extensions_required_count; ++i)
    {
        const std::string_view name = view(file.extensions_required[i]);
        if (name == "KHR_draco_mesh_compression" || name == "EXT_meshopt_compression" ||
            name == "KHR_meshopt_compression")
        {
            throw Refused{"The points of this model are compressed in a way that can't be read "
                          "here. Export it again without compression."};
        }
        // Those that only change how it looks are left out.
        const bool harmless =
            name == "KHR_mesh_quantization" || name == "KHR_texture_transform" ||
            name == "KHR_texture_basisu" || name == "EXT_texture_webp" ||
            name == "KHR_lights_punctual" || name == "KHR_node_visibility" ||
            name == "EXT_mesh_gpu_instancing" || name.substr(0, 14) == "KHR_materials_";
        if (!harmless)
        {
            throw Refused{"This file needs \"" + plain(file.extensions_required[i]) +
                          "\" to be read, which isn't known here."};
        }
    }
}
} // namespace malloy::gltf::detail
