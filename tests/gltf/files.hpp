#pragma once

#include <array>
#include <cstdint>
#include <cstring>
#include <span>
#include <string>
#include <vector>

#include <malloy/math/vec3.hpp>

// Files for the tests, put together by hand from the specification, and not with the code that
// reads them.
namespace gltf_test
{
using Bytes = std::vector<std::uint8_t>;

inline void put32(Bytes& to, std::uint32_t value)
{
    for (int i = 0; i < 4; ++i)
    {
        to.push_back(static_cast<std::uint8_t>(value >> (8 * i)));
    }
}

// The text and the block of numbers of a file. `text` holds the JSON without the buffers, the
// views and the lists, which the functions below write down.
struct File
{
    std::string text; // such as "\"meshes\":[...]", with a comma between the parts
    Bytes block;
    std::vector<std::string> views;
    std::vector<std::string> lists;

    // The number of the view.
    int view(const void* data, std::size_t bytes, int stride = 0)
    {
        while (block.size() % 4 != 0)
        {
            block.push_back(0);
        }
        const std::size_t at = block.size();
        const auto* from = static_cast<const std::uint8_t*>(data);
        block.insert(block.end(), from, from + bytes);
        views.push_back("{\"buffer\":0,\"byteOffset\":" + std::to_string(at) +
                        ",\"byteLength\":" + std::to_string(bytes) +
                        (stride == 0 ? "" : ",\"byteStride\":" + std::to_string(stride)) + "}");
        return static_cast<int>(views.size()) - 1;
    }

    // The number of the list. `more` is put in as it is, such as ",\"normalized\":true".
    int list(int view_number, int component, std::size_t count, const char* type,
             const std::string& more = {})
    {
        lists.push_back(
            "{" +
            (view_number < 0 ? std::string{}
                             : "\"bufferView\":" + std::to_string(view_number) + ",") +
            "\"componentType\":" + std::to_string(component) +
            ",\"count\":" + std::to_string(count) + ",\"type\":\"" + type + "\"" + more + "}");
        return static_cast<int>(lists.size()) - 1;
    }

    template <typename T>
    int list_of(const std::vector<T>& values, int component, const char* type, std::size_t width,
                const std::string& more = {})
    {
        return list(view(values.data(), values.size() * sizeof(T)), component,
                    values.size() / width, type, more);
    }
    int floats(const std::vector<float>& values, const char* type, std::size_t width)
    {
        return list_of(values, 5126, type, width);
    }
    int corners(const std::vector<std::uint16_t>& values)
    {
        return list_of(values, 5123, "SCALAR", 1);
    }

    std::string json() const
    {
        const auto joined = [](const std::vector<std::string>& all)
        {
            std::string out;
            for (const std::string& one : all)
            {
                out += (out.empty() ? "" : ",") + one;
            }
            return out;
        };
        return "{\"asset\":{\"version\":\"2.0\",\"generator\":\"By hand\"}" +
               (block.empty()
                    ? std::string{}
                    : ",\"buffers\":[{\"byteLength\":" + std::to_string(block.size()) + "}]") +
               (views.empty() ? "" : ",\"bufferViews\":[" + joined(views) + "]") +
               (lists.empty() ? "" : ",\"accessors\":[" + joined(lists) + "]") +
               (text.empty() ? "" : "," + text) + "}";
    }

    Bytes glb() const { return glb(json()); }
    Bytes glb(std::string json_text) const
    {
        while (json_text.size() % 4 != 0)
        {
            json_text += ' ';
        }
        Bytes numbers = block;
        numbers.resize((numbers.size() + 3) / 4 * 4);
        Bytes out{'g', 'l', 'T', 'F'};
        put32(out, 2);
        put32(out, static_cast<std::uint32_t>(12 + 8 + json_text.size() +
                                              (numbers.empty() ? 0 : 8 + numbers.size())));
        put32(out, static_cast<std::uint32_t>(json_text.size()));
        out.insert(out.end(), {'J', 'S', 'O', 'N'});
        out.insert(out.end(), json_text.begin(), json_text.end());
        if (!numbers.empty())
        {
            put32(out, static_cast<std::uint32_t>(numbers.size()));
            out.insert(out.end(), {'B', 'I', 'N', 0});
            out.insert(out.end(), numbers.begin(), numbers.end());
        }
        return out;
    }
};

// A box with one corner at 0 and the other at `to`, in the file's own axes, where y is up.
// Counter-clockwise from outside.
inline std::vector<float> box_points(float x, float y, float z)
{
    std::vector<float> out;
    for (int i = 0; i < 8; ++i)
    {
        out.insert(out.end(),
                   {(i & 1) != 0 ? x : 0.0F, (i & 2) != 0 ? y : 0.0F, (i & 4) != 0 ? z : 0.0F});
    }
    return out;
}
inline const std::vector<std::uint16_t>& box_corners()
{
    static const std::vector<std::uint16_t> all{0, 2, 1, 1, 2, 3, 4, 5, 6, 5, 7, 6,
                                                0, 1, 4, 1, 5, 4, 2, 6, 3, 3, 6, 7,
                                                0, 4, 2, 2, 4, 6, 1, 3, 5, 3, 7, 5};
    return all;
}

// One mesh of one piece, with the points and corners given, and what else the piece has.
inline std::string mesh(int points, int corners, const std::string& more = {})
{
    return "{\"name\":\"Mesh\",\"primitives\":[{\"attributes\":{\"POSITION\":" +
           std::to_string(points) + "},\"indices\":" + std::to_string(corners) + more + "}]}";
}

// A file with the box as its one object. `node` is put into that object, such as
// ",\"scale\":[2,2,2]".
inline File box_file(float x, float y, float z, const std::string& node = {})
{
    File out;
    const int points = out.floats(box_points(x, y, z), "VEC3", 3);
    const int corners = out.corners(box_corners());
    out.text = "\"meshes\":[" + mesh(points, corners) + "],\"nodes\":[{\"mesh\":0" + node +
               "}],\"scenes\":[{\"nodes\":[0]}],\"scene\":0";
    return out;
}

// --- Pictures ---

inline void put32_big(Bytes& to, std::uint32_t value)
{
    for (int i = 3; i >= 0; --i)
    {
        to.push_back(static_cast<std::uint8_t>(value >> (8 * i)));
    }
}

inline std::uint32_t crc(std::span<const std::uint8_t> bytes)
{
    std::uint32_t c = 0xffffffff;
    for (const std::uint8_t b : bytes)
    {
        c ^= b;
        for (int i = 0; i < 8; ++i)
        {
            c = (c & 1U) != 0 ? 0xEDB88320U ^ (c >> 1U) : c >> 1U;
        }
    }
    return ~c;
}

// A PNG whose rows are stored and not packed. `kind` is its color type: 0 gray, 2 red green
// blue, 6 with a fourth number. `rows` has the numbers of each row, one byte each.
inline Bytes png(std::uint32_t width, std::uint32_t height, std::uint8_t kind,
                 const std::vector<Bytes>& rows)
{
    Bytes out{0x89, 'P', 'N', 'G', '\r', '\n', 0x1A, '\n'};
    const auto chunk = [&](const char* name, const Bytes& body)
    {
        put32_big(out, static_cast<std::uint32_t>(body.size()));
        Bytes named;
        named.insert(named.end(), name, name + 4);
        named.insert(named.end(), body.begin(), body.end());
        out.insert(out.end(), named.begin(), named.end());
        put32_big(out, crc(named));
    };
    Bytes head;
    put32_big(head, width);
    put32_big(head, height);
    head.insert(head.end(), {8, kind, 0, 0, 0});
    chunk("IHDR", head);

    Bytes plain;
    for (const Bytes& row : rows)
    {
        plain.push_back(0); // no filter
        plain.insert(plain.end(), row.begin(), row.end());
    }
    Bytes packed{0x78, 0x01, 0x01};
    const auto size = static_cast<std::uint16_t>(plain.size());
    packed.insert(packed.end(),
                  {static_cast<std::uint8_t>(size & 0xffU), static_cast<std::uint8_t>(size >> 8U),
                   static_cast<std::uint8_t>(~size & 0xffU),
                   static_cast<std::uint8_t>((~size >> 8U) & 0xffU)});
    packed.insert(packed.end(), plain.begin(), plain.end());
    std::uint32_t a = 1;
    std::uint32_t b = 0;
    for (const std::uint8_t v : plain)
    {
        a = (a + v) % 65521U;
        b = (b + a) % 65521U;
    }
    put32_big(packed, (b << 16U) | a);
    chunk("IDAT", packed);
    chunk("IEND", {});
    return out;
}
} // namespace gltf_test
