#include <malloy/gltf/gltf.hpp>

#include <algorithm>
#include <cmath>
#include <map>
#include <new>
#include <optional>
#include <string>
#include <string_view>
#include <utility>

#include "kinds.hpp"
#include "places.hpp"

// The numbers and names in here follow the glTF 2.0 specification of the Khronos Group,
// https://registry.khronos.org/glTF/specs/2.0/glTF-2.0.html
namespace malloy::gltf
{
namespace
{
using namespace detail;

// Lists that go with the points of one piece. Real files have a tenth of these.
constexpr std::uint32_t max_attributes = 64;
// Pieces of meshes, shapes they can change into and the lists of both, in all parts together.
constexpr std::uint64_t max_entries = 5'000'000;
// Numbers that are read for bones and mixed-in shapes, in all parts together. That many take
// up to four seconds, and a figure of a million points with four bones each needs a tenth.
constexpr std::uint64_t max_mixing = 1'000'000'000;
constexpr std::size_t max_credit = 2'000; // bytes

std::string many(std::size_t n, const char* one, const char* more)
{
    return std::to_string(n) + ' ' + (n == 1 ? one : more);
}

// A part of 1. Anything outside, and what is no number, is brought inside.
float part_of_one(Real value, float otherwise)
{
    return std::isfinite(value) ? static_cast<float>(std::clamp(value, 0.0, 1.0)) : otherwise;
}

// What a piece of a mesh draws: triangles in one of three orders, or something without a surface.
bool has_surface(const tg3_primitive& piece)
{
    return (piece.mode == -1 || piece.mode == TG3_MODE_TRIANGLES ||
            piece.mode == TG3_MODE_TRIANGLE_STRIP || piece.mode == TG3_MODE_TRIANGLE_FAN) &&
           attribute(piece, "POSITION") >= 0;
}

std::uint64_t corners_of(const tg3_model& file, const tg3_primitive& piece)
{
    const std::int32_t list = piece.indices >= 0 ? piece.indices : attribute(piece, "POSITION");
    if (list < 0 || static_cast<std::uint32_t>(list) >= file.accessors_count)
    {
        throw Refused{cut_short};
    }
    return file.accessors[list].count;
}

std::uint64_t triangles_of(const tg3_model& file, const tg3_primitive& piece)
{
    const std::uint64_t corners = corners_of(file, piece);
    const bool apart = piece.mode == -1 || piece.mode == TG3_MODE_TRIANGLES;
    return apart ? corners / 3 : corners < 3 ? 0 : corners - 2;
}

std::array<float, 3> as_normal(const Vec3& v)
{
    return {static_cast<float>(v.x), static_cast<float>(v.y), static_cast<float>(v.z)};
}

// A list that goes with the points, or none when the file has it not or not for all of them.
std::optional<Numbers> beside(const tg3_model& file, const tg3_primitive& piece,
                              const std::string& name, std::uint64_t points, std::size_t width)
{
    const std::int32_t list = attribute(piece, name);
    if (list < 0)
    {
        return std::nullopt;
    }
    Numbers out = Numbers::open(file, list, width);
    return out.count() == points ? std::optional{out} : std::nullopt;
}

constexpr Vec3 upward{0.0, 0.0, 1.0}; // the normal of what has none

class Reader
{
public:
    Reader(const tg3_model& file, Read& out) : file_{file}, out_{out}, model_{out.model} {}

    void run()
    {
        read_looks();
        model_.made_by = plain(file_.asset.generator);
        model_.copyright = plain(file_.asset.copyright, max_credit);

        const std::vector<Place> places = places_of(file_);
        const std::vector<std::uint32_t> nodes = shown(file_);
        check_size(nodes);
        for (const std::uint32_t n : nodes)
        {
            if (file_.nodes[n].mesh >= 0)
            {
                const Copies copies = copies_of(file_, file_.nodes[n]);
                for (std::uint64_t i = 0; i < copies.count; ++i)
                {
                    read_part(file_.nodes[n], places, places[n] * copies.place(i));
                }
            }
        }
        if (model_.parts.empty())
        {
            throw Refused{"There is nothing with a surface in this file."};
        }
        measure();
        keep_used_pictures();
        say_what_is_missing();
    }

private:
    void read_looks()
    {
        if (file_.materials_count > max_looks)
        {
            throw Refused{"This file has " + std::to_string(file_.materials_count) +
                          " materials, and at most " + std::to_string(max_looks) +
                          " can be opened."};
        }
        for (std::uint32_t t = 0; t < file_.textures_count; ++t)
        {
            sources_.push_back(source_of(file_.textures[t]));
        }
        for (std::uint32_t m = 0; m < file_.materials_count; ++m)
        {
            const tg3_material& own = file_.materials[m];
            const tg3_pbr_metallic_roughness& surface = own.pbr_metallic_roughness;
            Look look;
            look.name = plain(own.name);
            for (std::size_t i = 0; i < 4; ++i)
            {
                look.color[i] = part_of_one(surface.base_color_factor[i], 1.0F);
            }
            for (std::size_t i = 0; i < 3; ++i)
            {
                look.glow[i] = part_of_one(own.emissive_factor[i], 0.0F);
            }
            look.metal = part_of_one(surface.metallic_factor, 1.0F);
            look.rough = part_of_one(surface.roughness_factor, 1.0F);
            look.both_sides = own.double_sided != 0;
            look.see_through = view(own.alpha_mode) == "BLEND";
            look.cut =
                view(own.alpha_mode) == "MASK" ? part_of_one(own.alpha_cutoff, 0.5F) : 0.0F;
            Spots spots;
            look.picture = picture_of(surface.base_color_texture.index);
            spots.set = surface.base_color_texture.tex_coord;
            spots.take(extension(surface.base_color_texture.ext, "KHR_texture_transform"));
            // Pictures of where a surface glows, shines or is rough are not read. Their numbers
            // alone would make the whole of it glow or look like bare metal.
            Missing missing;
            missing.pictures = own.normal_texture.index >= 0 || own.occlusion_texture.index >= 0;
            if (own.emissive_texture.index >= 0 && look.glow != std::array<float, 3>{})
            {
                look.glow = {0.0F, 0.0F, 0.0F};
                missing.pictures = true;
            }
            const bool is_older =
                extension(own.ext, "KHR_materials_pbrSpecularGlossiness") != nullptr;
            if (surface.metallic_roughness_texture.index >= 0 && !is_older)
            {
                look.metal = 0.0F;
                missing.pictures = true;
            }
            missing.glass = number_in(field(extension(own.ext, "KHR_materials_transmission"),
                                            "transmissionFactor"),
                                      0.0) > 0.0;
            read_older_look(own, look, spots, missing);
            model_.looks.push_back(std::move(look));
            spots_.push_back(spots);
            missing_.push_back(missing);
        }
    }

    // What a look has in the file and not here.
    struct Missing
    {
        bool pictures{false};
        bool glass{false};
    };

    // Where a look finds its picture: which list of places, and how they are moved.
    struct Spots
    {
        std::int32_t set{0};
        std::array<Real, 2> move{0.0, 0.0};
        std::array<Real, 2> size{1.0, 1.0};
        Real turn{0.0};

        // KHR_texture_transform: sizes first, then the turn, then the move.
        void take(const tg3_value* own)
        {
            if (own == nullptr)
            {
                return;
            }
            move = {number_in(field(own, "offset"), 0, 0.0),
                    number_in(field(own, "offset"), 1, 0.0)};
            size = {number_in(field(own, "scale"), 0, 1.0),
                    number_in(field(own, "scale"), 1, 1.0)};
            turn = number_in(field(own, "rotation"), 0.0);
            if (const std::int32_t other = index_in(field(own, "texCoord")); other >= 0)
            {
                set = other;
            }
        }
        std::array<float, 2> at(Real u, Real v) const
        {
            const Real x = u * size[0];
            const Real y = v * size[1];
            return {static_cast<float>(std::cos(turn) * x + std::sin(turn) * y + move[0]),
                    static_cast<float>(-std::sin(turn) * x + std::cos(turn) * y + move[1])};
        }
    };

    // KHR_materials_pbrSpecularGlossiness, which many files from before 2022 have instead.
    void read_older_look(const tg3_material& own, Look& look, Spots& spots,
                         Missing& missing) const
    {
        const tg3_value* older = extension(own.ext, "KHR_materials_pbrSpecularGlossiness");
        if (older == nullptr)
        {
            return;
        }
        for (std::uint32_t i = 0; i < 4; ++i)
        {
            look.color[i] = part_of_one(number_in(field(older, "diffuseFactor"), i, 1.0), 1.0F);
        }
        look.metal = 0.0F;
        look.rough = part_of_one(1.0 - number_in(field(older, "glossinessFactor"), 1.0), 1.0F);
        if (field(older, "specularGlossinessTexture") != nullptr)
        {
            look.rough = 1.0F; // or the whole of it would be a mirror
            missing.pictures = true;
        }
        const tg3_value* picture = field(older, "diffuseTexture");
        look.picture = picture_of(index_in(field(picture, "index")));
        spots = Spots{};
        spots.set = std::max(index_in(field(picture, "texCoord")), 0);
        spots.take(field(field(picture, "extensions"), "KHR_texture_transform"));
    }

    // The number of an image in the file. keep_used_pictures() gives them their own.
    std::uint32_t picture_of(std::int32_t texture) const
    {
        return texture < 0 || static_cast<std::size_t>(texture) >= sources_.size()
                   ? none
                   : sources_[texture];
    }

    std::uint32_t source_of(const tg3_texture& own) const
    {
        std::int32_t source = own.source;
        // One that is there only as another kind of picture is kept, so that it is counted.
        for (const char* other : {"EXT_texture_webp", "KHR_texture_basisu"})
        {
            source = source < 0 ? index_in(field(extension(own.ext, other), "source")) : source;
        }
        return source < 0 || static_cast<std::uint32_t>(source) >= file_.images_count
                   ? none
                   : static_cast<std::uint32_t>(source);
    }

    const tg3_mesh& mesh_of(const tg3_node& node) const
    {
        if (static_cast<std::uint32_t>(node.mesh) >= file_.meshes_count)
        {
            throw Refused{cut_short};
        }
        return file_.meshes[node.mesh];
    }

    // Everything that is taken memory for, before any is.
    void check_size(const std::vector<std::uint32_t>& nodes)
    {
        std::map<std::int32_t, MeshSize> sizes;
        std::uint64_t triangles = 0;
        std::uint64_t entries = 0;
        std::uint64_t parts = 0;
        for (const std::uint32_t n : nodes)
        {
            if (file_.nodes[n].mesh < 0)
            {
                continue;
            }
            const std::uint64_t copies = copies_of(file_, file_.nodes[n]).count;
            parts += copies;
            if (copies > max_parts || parts > max_parts)
            {
                throw Refused{"This file has more than " + std::to_string(max_parts) +
                              " parts, and that many can't be opened."};
            }
            // No sum of these goes past what fits, since none of them is above its limit.
            const tg3_mesh& mesh = mesh_of(file_.nodes[n]);
            const auto [found, is_new] = sizes.try_emplace(file_.nodes[n].mesh);
            if (is_new)
            {
                found->second = size_of_mesh(mesh);
            }
            triangles += found->second.triangles * copies;
            if (triangles > max_triangles)
            {
                throw Refused{too_many_triangles()};
            }
            entries += found->second.entries * copies;
            if (entries > max_entries)
            {
                throw Refused{too_much};
            }
        }
    }

    struct MeshSize
    {
        std::uint64_t triangles{0};
        std::uint64_t entries{0}; // pieces, shapes and their lists, all walked for each part
    };

    MeshSize size_of_mesh(const tg3_mesh& mesh) const
    {
        MeshSize out;
        for (std::uint32_t p = 0; p < mesh.primitives_count; ++p)
        {
            const tg3_primitive& piece = mesh.primitives[p];
            if (piece.attributes_count > max_attributes)
            {
                throw Refused{"A part of this file has more than " +
                              std::to_string(max_attributes) +
                              " lists for its points, and that many can't be opened."};
            }
            const std::uint64_t own = has_surface(piece) ? triangles_of(file_, piece) : 0;
            out.triangles += own;
            if (own > max_triangles || out.triangles > max_triangles)
            {
                throw Refused{too_many_triangles()};
            }
            out.entries += std::uint64_t{1} + piece.attributes_count + piece.targets_count;
            for (std::uint32_t t = 0; t < piece.targets_count; ++t)
            {
                out.entries += piece.target_attribute_counts[t];
            }
        }
        return out;
    }

    static std::string too_many_triangles()
    {
        return "This model has more than " + std::to_string(max_triangles) +
               " triangles, and that many can't be opened. Make it simpler in the program it "
               "came "
               "from.";
    }

    void read_part(const tg3_node& node, const std::vector<Place>& places, const Place& place)
    {
        const tg3_mesh& mesh = mesh_of(node);
        Part part;
        for (std::uint32_t p = 0; p < mesh.primitives_count; ++p)
        {
            const tg3_primitive& piece = mesh.primitives[p];
            if (has_surface(piece))
            {
                read_piece(piece, node, mesh, Bones{file_, piece, node.skin, places}, place,
                           part);
                changes_shape_ = changes_shape_ || piece.targets_count > 0;
            }
            else
            {
                ++without_surface_;
            }
        }
        if (part.triangles.empty())
        {
            return;
        }
        part.name = plain(node.name);
        if (part.name.empty())
        {
            part.name = plain(mesh.name);
        }
        if (part.name.empty())
        {
            part.name = "Part " + std::to_string(model_.parts.size() + 1);
        }
        model_.parts.push_back(std::move(part));
    }

    std::vector<std::uint64_t> corner_list(const tg3_primitive& piece, std::uint64_t points) const
    {
        std::vector<std::uint64_t> out(static_cast<std::size_t>(corners_of(file_, piece)));
        if (piece.indices < 0)
        {
            for (std::size_t i = 0; i < out.size(); ++i)
            {
                out[i] = i;
            }
            return out;
        }
        const Numbers list = Numbers::open(file_, piece.indices, 1);
        if (!list.whole())
        {
            throw Refused{cut_short};
        }
        for (std::size_t i = 0; i < out.size(); ++i)
        {
            out[i] = list.index(i);
            if (out[i] >= points)
            {
                throw Refused{cut_short};
            }
        }
        return out;
    }

    // Three corners of the file for each triangle, in the order of section 3.7.2.1.
    static std::vector<std::array<std::uint64_t, 3>>
    triangle_list(const tg3_primitive& piece, const std::vector<std::uint64_t>& corners)
    {
        std::vector<std::array<std::uint64_t, 3>> out;
        if (piece.mode == TG3_MODE_TRIANGLE_STRIP || piece.mode == TG3_MODE_TRIANGLE_FAN)
        {
            const bool fan = piece.mode == TG3_MODE_TRIANGLE_FAN;
            for (std::size_t i = 0; i + 2 < corners.size(); ++i)
            {
                const std::size_t odd = i % 2;
                out.push_back(
                    fan ? std::array{corners[i + 1], corners[i + 2], corners[0]}
                        : std::array{corners[i], corners[i + 1 + odd], corners[i + 2 - odd]});
            }
            return out;
        }
        for (std::size_t i = 0; i + 2 < corners.size(); i += 3)
        {
            out.push_back({corners[i], corners[i + 1], corners[i + 2]});
        }
        return out;
    }

    // The points that some triangle uses, in the order of the file, each once.
    static std::vector<std::uint64_t>
    used_points(const std::vector<std::array<std::uint64_t, 3>>& triangles)
    {
        std::vector<std::uint64_t> out;
        out.reserve(3 * triangles.size());
        for (const auto& triangle : triangles)
        {
            out.insert(out.end(), triangle.begin(), triangle.end());
        }
        std::sort(out.begin(), out.end());
        out.erase(std::unique(out.begin(), out.end()), out.end());
        return out;
    }

    void read_piece(const tg3_primitive& piece, const tg3_node& node, const tg3_mesh& mesh,
                    const Bones& bones, const Place& place, Part& part)
    {
        const Numbers points = Numbers::open(file_, attribute(piece, "POSITION"), 3);
        const std::vector<std::array<std::uint64_t, 3>> triangles =
            triangle_list(piece, corner_list(piece, points.count()));
        if (triangles.empty())
        {
            return;
        }
        const std::optional<Numbers> normals = beside(file_, piece, "NORMAL", points.count(), 3);
        const Mixed mixed{file_, piece, node, mesh, points.count()};

        // Where each point is, and whether it is in a place that is turned over, as a mirrored
        // copy is.
        const std::vector<std::uint64_t> used = used_points(triangles);
        mixing_ += used.size() * (bones.cost() + mixed.cost());
        if (mixing_ > max_mixing)
        {
            throw Refused{"Too many bones or shapes hold the points of this model for it to be "
                          "opened."};
        }
        std::vector<Vec3> at;
        std::vector<std::optional<Vec3>> normal(used.size());
        std::vector<std::uint8_t> over;
        at.reserve(used.size());
        over.reserve(used.size());
        for (std::size_t i = 0; i < used.size(); ++i)
        {
            const Place here = bones.any() ? bones.at(used[i]).value_or(place) : place;
            at.push_back(checked(
                here.turn * (points.vec3(used[i]) + mixed.point(used[i])) + here.move, used[i]));
            over.push_back(determinant(here.turn) < 0.0 ? std::uint8_t{1} : std::uint8_t{0});
            if (normals)
            {
                // A normal turns as the plane it stands on does: with the inverse of the matrix,
                // turned over. Times the determinant that is the matrix of its minors.
                const math::Mat3 minors{math::cross(here.turn.col1, here.turn.col2),
                                        math::cross(here.turn.col2, here.turn.col0),
                                        math::cross(here.turn.col0, here.turn.col1)};
                normal[i] = direction(minors * (normals->vec3(used[i]) + mixed.normal(used[i])) *
                                      (over[i] != 0 ? -1.0 : 1.0));
            }
        }

        const std::size_t first = part.points.size();
        std::vector<std::uint64_t> source; // the point of the file behind each new one
        if (normals)
        {
            source = used;
            part.points.insert(part.points.end(), at.begin(), at.end());
        }
        for (const auto& triangle : triangles)
        {
            std::array<std::size_t, 3> own{};
            for (std::size_t i = 0; i < 3; ++i)
            {
                own[i] = static_cast<std::size_t>(
                    std::lower_bound(used.begin(), used.end(), triangle[i]) - used.begin());
            }
            if (over[own[0]] + over[own[1]] + over[own[2]] >= 2)
            {
                std::swap(own[1], own[2]);
            }
            const std::optional<Vec3> flat =
                direction(math::cross(at[own[1]] - at[own[0]], at[own[2]] - at[own[0]]));
            std::array<std::uint32_t, 3> made{};
            for (std::size_t i = 0; i < 3; ++i)
            {
                if (normals)
                {
                    made[i] = static_cast<std::uint32_t>(first + own[i]);
                    normal[own[i]] = normal[own[i]] ? normal[own[i]] : flat;
                    continue;
                }
                // Without normals each triangle is flat (section 3.7.2.1), so each has its own
                // points.
                made[i] = static_cast<std::uint32_t>(part.points.size());
                source.push_back(used[own[i]]);
                part.points.push_back(at[own[i]]);
                part.normals.push_back(as_normal(flat.value_or(upward)));
            }
            part.triangles.push_back(made);
        }
        if (normals)
        {
            for (const std::optional<Vec3>& own : normal)
            {
                part.normals.push_back(as_normal(own.value_or(upward)));
            }
        }

        const bool painted = piece.material >= 0 &&
                             static_cast<std::uint32_t>(piece.material) < model_.looks.size();
        const std::uint32_t look = painted ? static_cast<std::uint32_t>(piece.material) : none;
        part.look.resize(part.triangles.size(), look);
        put_spots(piece, points.count(), look, source, part);
        put_colors(piece, points.count(), source, part);
    }

    void put_spots(const tg3_primitive& piece, std::uint64_t points, std::uint32_t look,
                   const std::vector<std::uint64_t>& source, Part& part) const
    {
        std::optional<Numbers> list;
        if (look != none && model_.looks[look].picture != none)
        {
            list =
                beside(file_, piece, "TEXCOORD_" + std::to_string(spots_[look].set), points, 2);
        }
        if (!list)
        {
            part.spots.resize(part.spots.empty() ? 0 : part.points.size());
            return;
        }
        part.spots.resize(part.points.size() - source.size());
        for (const std::uint64_t corner : source)
        {
            // What is no number, before or after it is moved, is 0.
            const auto real = [](auto v) { return std::isfinite(v) ? v : decltype(v){0}; };
            const std::array<float, 2> own =
                spots_[look].at(real(list->get(corner, 0)), real(list->get(corner, 1)));
            part.spots.push_back({real(own[0]), real(own[1])});
        }
    }

    void put_colors(const tg3_primitive& piece, std::uint64_t points,
                    const std::vector<std::uint64_t>& source, Part& part) const
    {
        constexpr std::array<float, 4> white{1.0F, 1.0F, 1.0F, 1.0F};
        const std::int32_t place = attribute(piece, "COLOR_0");
        const bool there =
            place >= 0 && static_cast<std::uint32_t>(place) < file_.accessors_count;
        const std::size_t width = there && file_.accessors[place].type == TG3_TYPE_VEC4 ? 4 : 3;
        const std::optional<Numbers> list =
            there ? beside(file_, piece, "COLOR_0", points, width) : std::nullopt;
        if (!list)
        {
            part.colors.resize(part.colors.empty() ? 0 : part.points.size(), white);
            return;
        }
        part.colors.resize(part.points.size() - source.size(), white);
        for (const std::uint64_t corner : source)
        {
            std::array<float, 4> own = white;
            for (std::size_t i = 0; i < width; ++i)
            {
                own[i] = part_of_one(list->get(corner, i), 1.0F);
            }
            part.colors.push_back(own);
        }
    }

    Vec3 checked(const Vec3& at, std::uint64_t corner) const
    {
        const auto fits = [](Real v) { return std::abs(v) <= model::max_number; };
        // None of them fits when it is no number.
        if (!fits(at.x) || !fits(at.y) || !fits(at.z))
        {
            throw Refused{"Point " + std::to_string(corner + 1) +
                          " of a part in this file is not at a real place. Export it again."};
        }
        return at;
    }

    void measure()
    {
        Vec3 low = model_.parts.front().points.front();
        Vec3 high = low;
        for (const Part& part : model_.parts)
        {
            for (const Vec3& p : part.points)
            {
                low = Vec3{std::min(low.x, p.x), std::min(low.y, p.y), std::min(low.z, p.z)};
                high = Vec3{std::max(high.x, p.x), std::max(high.y, p.y), std::max(high.z, p.z)};
            }
        }
        model_.box = {low, high};
    }

    void keep_used_pictures()
    {
        std::vector<std::uint8_t> used(model_.looks.size(), 0);
        for (const Part& part : model_.parts)
        {
            for (const std::uint32_t look : part.look)
            {
                if (look != none)
                {
                    used[look] = 1;
                }
            }
        }
        std::map<std::uint32_t, std::uint32_t> number;
        std::size_t bytes = 0;
        for (std::size_t l = 0; l < model_.looks.size(); ++l)
        {
            Look& look = model_.looks[l];
            more_pictures_ = more_pictures_ || (used[l] != 0 && missing_[l].pictures);
            glass_ = glass_ || (used[l] != 0 && missing_[l].glass);
            if (used[l] == 0 || look.picture == none)
            {
                look.picture = none;
                continue;
            }
            const auto [found, is_new] = number.try_emplace(
                look.picture, static_cast<std::uint32_t>(model_.pictures.size()));
            if (is_new)
            {
                std::vector<std::uint8_t> own = bytes_of(file_.images[look.picture]);
                bytes += own.size();
                if (model_.pictures.size() == max_pictures || bytes > max_bytes)
                {
                    throw Refused{"This file has too many pictures to be opened."};
                }
                count_kind(own);
                model_.pictures.push_back(
                    {plain(file_.images[look.picture].name), std::move(own)});
            }
            look.picture = found->second;
        }
    }

    std::vector<std::uint8_t> bytes_of(const tg3_image& image) const
    {
        if (image.buffer_view < 0)
        {
            return written_out(view(image.uri));
        }
        if (static_cast<std::uint32_t>(image.buffer_view) >= file_.buffer_views_count)
        {
            return {};
        }
        const tg3_buffer_view& own = file_.buffer_views[image.buffer_view];
        if (own.buffer < 0 || static_cast<std::uint32_t>(own.buffer) >= file_.buffers_count)
        {
            return {};
        }
        const tg3_span_u8& bytes = file_.buffers[own.buffer].data;
        if (bytes.data == nullptr || own.byte_offset > bytes.count ||
            own.byte_length > bytes.count - own.byte_offset)
        {
            return {};
        }
        return {bytes.data + own.byte_offset, bytes.data + own.byte_offset + own.byte_length};
    }

    // A picture that stands in the text itself, as "data:image/png;base64,iVBORw0...", six bits
    // to a letter (RFC 4648). Nothing for the name of another file.
    static std::vector<std::uint8_t> written_out(std::string_view link)
    {
        constexpr std::string_view mark = ";base64,";
        constexpr std::string_view letters =
            "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
        const std::size_t at = link.substr(0, 5) == "data:" ? link.find(mark) : link.npos;
        std::vector<std::uint8_t> out;
        if (at == link.npos)
        {
            return out;
        }
        std::uint32_t bits = 0;
        int have = 0;
        for (const char c : link.substr(at + mark.size()))
        {
            const std::size_t value = letters.find(c);
            if (value == letters.npos)
            {
                break; // the = at its end
            }
            bits = (bits << 6U) | static_cast<std::uint32_t>(value);
            have += 6;
            if (have >= 8)
            {
                have -= 8;
                out.push_back(static_cast<std::uint8_t>(bits >> have));
            }
        }
        return out;
    }

    void count_kind(std::span<const std::uint8_t> picture)
    {
        if (picture.empty())
        {
            ++pictures_elsewhere_;
        }
        else if (kind_of(picture) != PictureKind::Png)
        {
            ++pictures_of_other_kinds_;
        }
    }

    void say_what_is_missing()
    {
        const auto note = [&](std::string text) { out_.notes.push_back(std::move(text)); };
        if (pictures_elsewhere_ > 0)
        {
            note(many(pictures_elsewhere_, "picture is", "pictures are") +
                 " not in this file, so those surfaces show their plain color.");
        }
        if (pictures_of_other_kinds_ > 0)
        {
            note(many(pictures_of_other_kinds_, "picture is", "pictures are") +
                 " not PNG, the one kind that can be read, so those surfaces show their plain "
                 "color.");
        }
        if (more_pictures_)
        {
            note("Pictures of where a surface glows, shines or has bumps are left out.");
        }
        if (glass_)
        {
            note("Glass is drawn as a plain surface.");
        }
        if (without_surface_ > 0)
        {
            note("Pieces without a surface, such as lines, are left out.");
        }
        if (file_.scenes_count > 1)
        {
            note("This file has " + std::to_string(file_.scenes_count) +
                 " scenes, and this is the one it opens with.");
        }
        if (file_.animations_count > 0)
        {
            note("The model stands still: its movements are left out.");
        }
        if (changes_shape_)
        {
            note("The model keeps the shape it has here. Others that it can change into are left "
                 "out.");
        }
    }

    const tg3_model& file_;
    Read& out_;
    Model& model_;
    std::vector<std::uint32_t> sources_; // the image of each texture, or none
    std::vector<Spots> spots_;           // one for each look
    std::vector<Missing> missing_;       // the same
    std::uint64_t mixing_{0};
    std::size_t without_surface_{0};
    std::size_t pictures_elsewhere_{0};
    std::size_t pictures_of_other_kinds_{0};
    bool changes_shape_{false};
    bool more_pictures_{false};
    bool glass_{false};
};
} // namespace

std::size_t Model::points() const
{
    std::size_t out = 0;
    for (const Part& part : parts)
    {
        out += part.points.size();
    }
    return out;
}

std::size_t Model::triangles() const
{
    std::size_t out = 0;
    for (const Part& part : parts)
    {
        out += part.triangles.size();
    }
    return out;
}

Read read(std::span<const std::uint8_t> file)
{
    Read out;
    try
    {
        const Opened opened{check_outside(file)};
        check_needs(*opened);
        Reader{*opened, out}.run();
    }
    catch (const Refused& refused)
    {
        out = Read{};
        out.problem = refused.why;
    }
    catch (const std::bad_alloc&)
    {
        out = Read{};
        out.problem = too_much;
    }
    return out;
}
} // namespace malloy::gltf
