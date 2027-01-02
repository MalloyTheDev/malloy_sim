#include "places.hpp"

#include <algorithm>
#include <cmath>

namespace malloy::gltf::detail
{
namespace
{
constexpr std::size_t max_nodes = 100'000;

// In the file y is up, and here z is.
const math::Mat3& upright()
{
    static const math::Mat3 turn{Vec3{1.0, 0.0, 0.0}, Vec3{0.0, 0.0, 1.0}, Vec3{0.0, -1.0, 0.0}};
    return turn;
}
Place place_of(const tg3_node& node)
{
    if (node.has_matrix != 0)
    {
        const double* m = node.matrix; // column by column
        return {
            math::Mat3{Vec3{m[0], m[1], m[2]}, Vec3{m[4], m[5], m[6]}, Vec3{m[8], m[9], m[10]}},
            Vec3{m[12], m[13], m[14]}};
    }
    const double* q = node.rotation; // the scalar part last
    return sized(math::Quat{q[3], Vec3{q[0], q[1], q[2]}},
                 Vec3{node.scale[0], node.scale[1], node.scale[2]},
                 Vec3{node.translation[0], node.translation[1], node.translation[2]});
}
// Whether the file shows an object (KHR_node_visibility).
bool visible(const tg3_node& node)
{
    const tg3_value* own = field(extension(node.ext, "KHR_node_visibility"), "visible");
    return own == nullptr || own->type != TG3_VALUE_BOOL || own->bool_val != 0;
}
} // namespace

Place sized(const math::Quat& turn, const Vec3& size, const Vec3& move)
{
    math::Mat3 out = math::to_mat3(math::normalize(turn));
    out.col0 = out.col0 * size.x;
    out.col1 = out.col1 * size.y;
    out.col2 = out.col2 * size.z;
    return {out, move};
}
std::vector<Place> places_of(const tg3_model& file)
{
    if (file.nodes_count > max_nodes)
    {
        throw Refused{"This file has " + std::to_string(file.nodes_count) +
                      " objects, and at most " + std::to_string(max_nodes) + " can be opened."};
    }
    std::vector<std::int32_t> parent(file.nodes_count, -1);
    for (std::uint32_t n = 0; n < file.nodes_count; ++n)
    {
        for (std::uint32_t c = 0; c < file.nodes[n].children_count; ++c)
        {
            const std::int32_t child = file.nodes[n].children[c];
            if (child < 0 || static_cast<std::uint32_t>(child) >= file.nodes_count ||
                parent[child] != -1)
            {
                throw Refused{cut_short}; // in two places at once
            }
            parent[child] = static_cast<std::int32_t>(n);
        }
    }
    std::vector<Place> out(file.nodes_count);
    std::vector<std::uint32_t> next;
    std::size_t reached = 0;
    for (std::uint32_t n = 0; n < file.nodes_count; ++n)
    {
        if (parent[n] == -1)
        {
            next.push_back(n);
        }
    }
    while (!next.empty())
    {
        const std::uint32_t n = next.back();
        next.pop_back();
        ++reached;
        const Place above = parent[n] == -1 ? Place{upright(), Vec3{}} : out[parent[n]];
        out[n] = above * place_of(file.nodes[n]);
        next.insert(next.end(), file.nodes[n].children,
                    file.nodes[n].children + file.nodes[n].children_count);
    }
    if (reached != file.nodes_count)
    {
        throw Refused{"An object in this file is inside itself. Export it again."};
    }
    return out;
}
std::vector<std::uint32_t> shown(const tg3_model& file)
{
    std::vector<std::uint32_t> out;
    std::vector<std::uint8_t> taken(file.nodes_count, 0);
    std::vector<std::int32_t> next;
    const auto push = [&](const std::int32_t* nodes, std::uint32_t count)
    {
        for (std::uint32_t i = count; i > 0; --i)
        {
            next.push_back(nodes[i - 1]);
        }
    };
    if (file.scenes_count > 0)
    {
        const bool named = file.default_scene >= 0 &&
                           static_cast<std::uint32_t>(file.default_scene) < file.scenes_count;
        const tg3_scene& scene = file.scenes[named ? file.default_scene : 0];
        push(scene.nodes, scene.nodes_count);
    }
    else
    {
        std::vector<std::uint8_t> hangs_on_one(file.nodes_count, 0);
        for (std::uint32_t n = 0; n < file.nodes_count; ++n)
        {
            for (std::uint32_t c = 0; c < file.nodes[n].children_count; ++c)
            {
                hangs_on_one[file.nodes[n].children[c]] = 1;
            }
        }
        for (std::uint32_t n = file.nodes_count; n > 0; --n)
        {
            if (hangs_on_one[n - 1] == 0)
            {
                next.push_back(static_cast<std::int32_t>(n - 1));
            }
        }
    }
    while (!next.empty())
    {
        const std::int32_t n = next.back();
        next.pop_back();
        if (n < 0 || static_cast<std::uint32_t>(n) >= file.nodes_count || taken[n] != 0)
        {
            continue;
        }
        taken[n] = 1;
        if (!visible(file.nodes[n]))
        {
            continue; // nor is anything that hangs on it
        }
        out.push_back(static_cast<std::uint32_t>(n));
        push(file.nodes[n].children, file.nodes[n].children_count);
    }
    return out;
}
Copies copies_of(const tg3_model& file, const tg3_node& node)
{
    Copies out;
    const tg3_value* lists = field(extension(node.ext, "EXT_mesh_gpu_instancing"), "attributes");
    if (lists == nullptr || node.skin >= 0)
    {
        return out;
    }
    bool any = false;
    const auto open = [&](const char* name, std::size_t width) -> std::optional<Numbers>
    {
        const std::int32_t list = index_in(field(lists, name));
        if (list < 0)
        {
            return std::nullopt;
        }
        Numbers own = Numbers::open(file, list, width);
        if (any && own.count() != out.count)
        {
            throw Refused{cut_short};
        }
        any = true;
        out.count = own.count();
        return own;
    };
    out.move = open("TRANSLATION", 3);
    out.turn = open("ROTATION", 4);
    out.size = open("SCALE", 3);
    return out;
}
std::int32_t attribute(const tg3_primitive& piece, std::string_view name)
{
    for (std::uint32_t i = 0; i < piece.attributes_count; ++i)
    {
        if (view(piece.attributes[i].key) == name)
        {
            return piece.attributes[i].value;
        }
    }
    return -1;
}
std::optional<Vec3> direction(const Vec3& v)
{
    const Real largest = std::max({std::abs(v.x), std::abs(v.y), std::abs(v.z)});
    if (!(largest > 0.0) || !math::is_finite(v))
    {
        return std::nullopt;
    }
    const Vec3 scaled = v / largest;
    const Real length = math::length(scaled);
    return length > 0.0 && math::is_finite(scaled) ? std::optional{scaled / length}
                                                   : std::nullopt;
}
} // namespace malloy::gltf::detail
