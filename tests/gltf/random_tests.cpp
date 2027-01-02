#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <iostream>
#include <limits>
#include <map>
#include <random>
#include <string>
#include <vector>

#include <malloy/gltf/gltf.hpp>
#include <malloy/math/math.hpp>

#include "gltf/files.hpp"
#include "gltf/tests.hpp"
#include "test_check.hpp"

// Files put together by chance from everything the specification allows at once: objects inside
// objects, turned over and slanted, numbers of every kind stored in every way, strips and fans,
// bones, mixed-in shapes, copies, colors and places on a picture. What should come out is worked
// out here with matrices of four by four, and not with the code of the reader.
namespace gltf_test
{
namespace
{
using namespace malloy;
using math::Real;
using math::Vec3;
using Matrix = std::array<std::array<Real, 4>, 4>; // rows of columns

Matrix identity()
{
    Matrix out{};
    for (std::size_t i = 0; i < 4; ++i)
    {
        out[i][i] = 1.0;
    }
    return out;
}

Matrix times(const Matrix& a, const Matrix& b)
{
    Matrix out{};
    for (std::size_t r = 0; r < 4; ++r)
    {
        for (std::size_t c = 0; c < 4; ++c)
        {
            for (std::size_t i = 0; i < 4; ++i)
            {
                out[r][c] += a[r][i] * b[i][c];
            }
        }
    }
    return out;
}

Vec3 moved(const Matrix& m, const Vec3& p)
{
    const auto row = [&](std::size_t r)
    { return m[r][0] * p.x + m[r][1] * p.y + m[r][2] * p.z + m[r][3]; };
    return {row(0), row(1), row(2)};
}

Real determinant_of(const Matrix& m)
{
    return m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) -
           m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0]) +
           m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
}

// With the inverse of the upper three by three, turned over (section 3.7.2.1 by way of any book
// on surfaces): what stands on a plane still stands on it after the plane was moved.
Vec3 normal_moved(const Matrix& m, const Vec3& n)
{
    const Real det = determinant_of(m);
    const auto minor = [&](std::size_t r, std::size_t c)
    {
        const std::size_t r1 = (r + 1) % 3;
        const std::size_t r2 = (r + 2) % 3;
        const std::size_t c1 = (c + 1) % 3;
        const std::size_t c2 = (c + 2) % 3;
        return (m[r1][c1] * m[r2][c2] - m[r1][c2] * m[r2][c1]) / det;
    };
    const auto row = [&](std::size_t r)
    { return minor(r, 0) * n.x + minor(r, 1) * n.y + minor(r, 2) * n.z; };
    const Vec3 out{row(0), row(1), row(2)};
    return out / math::length(out);
}

// y up in the file, z up here.
Vec3 z_up(const Vec3& p) { return {p.x, -p.z, p.y}; }

std::string text_of(Real value)
{
    char out[40];
    std::snprintf(out, sizeof out, "%.17g", value);
    return out;
}

std::string text_of(const std::vector<Real>& values)
{
    std::string out = "[";
    for (std::size_t i = 0; i < values.size(); ++i)
    {
        out += (i == 0 ? "" : ",") + text_of(values[i]);
    }
    return out + "]";
}

enum class Kind
{
    Float,
    Byte,
    UByte,
    Short,
    UShort,
    UInt
};

struct Stored
{
    int list{-1};
    std::vector<Real> values; // as they come out of the file, which is not always as they went in
};

struct Corner
{
    Vec3 at;
    Vec3 normal;
    bool has_normal{false};
    std::array<Real, 4> color{1.0, 1.0, 1.0, 1.0};
    std::array<Real, 2> spot{0.0, 0.0};
};
struct Triangle
{
    std::array<Corner, 3> corners;
    bool sure{true}; // whether its front can be told from its back
    std::uint32_t look{gltf::none};
};

class Maker
{
public:
    explicit Maker(std::uint32_t seed) : chance_{seed} {}

    Bytes file;
    std::map<std::string, std::vector<std::vector<Triangle>>> expected; // by name, for each copy

    void make()
    {
        nodes_ = 2 + below(6);
        looks();
        place_nodes();
        for (std::size_t n = 0; n < nodes_; ++n)
        {
            if (n == 0 || below(3) != 0)
            {
                add_mesh(n);
            }
        }
        std::string nodes;
        for (std::size_t n = 0; n < nodes_; ++n)
        {
            std::string children;
            for (std::size_t c = 1; c < nodes_; ++c)
            {
                children += parent_[c] == n ? (children.empty() ? "" : ",") + std::to_string(c)
                                            : std::string{};
            }
            nodes += (n == 0 ? "{\"name\":\"" : ",{\"name\":\"") + name(n) + "\"" + own_[n] +
                     (children.empty() ? "" : ",\"children\":[" + children + "]") + "}";
        }
        out_.text = "\"extensionsUsed\":[\"KHR_mesh_quantization\",\"EXT_mesh_gpu_instancing\"],"
                    "\"meshes\":[" +
                    meshes_ + "],\"nodes\":[" + nodes + "],\"scenes\":[{\"nodes\":[0]}]" +
                    (skins_.empty() ? "" : ",\"skins\":[" + skins_ + "]") + looks_;
        file = out_.glb();
    }

private:
    std::uint32_t below(std::uint32_t n) { return static_cast<std::uint32_t>(chance_() % n); }
    Real between(Real low, Real high)
    {
        return low + (high - low) * static_cast<Real>(chance_()) / 4294967295.0;
    }
    static std::string name(std::size_t n) { return "Object " + std::to_string(n); }

    // Two looks. The first has a picture, whose places are sized, turned and moved.
    void looks()
    {
        const Bytes red = png(1, 1, 2, {{255, 0, 0}});
        const int picture = out_.view(red.data(), red.size());
        size_ = {between(-2, 2), between(0.1, 3)};
        move_ = {between(-1, 1), between(-1, 1)};
        turn_ = between(-3, 3);
        looks_ = ",\"images\":[{\"bufferView\":" + std::to_string(picture) +
                 "}],\"textures\":[{\"source\":0}],\"materials\":[{\"pbrMetallicRoughness\":{"
                 "\"baseColorTexture\":{\"index\":0,\"texCoord\":1,\"extensions\":{"
                 "\"KHR_texture_transform\":{\"scale\":" +
                 text_of({size_[0], size_[1]}) + ",\"offset\":" + text_of({move_[0], move_[1]}) +
                 ",\"rotation\":" + text_of(turn_) + "}}}}},{}]";
    }

    Matrix turned(std::array<Real, 4> q) const
    {
        const Real size = std::sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
        for (Real& v : q)
        {
            v /= size;
        }
        const auto [x, y, z, w] = q;
        Matrix out = identity();
        out[0] = {1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w), 0};
        out[1] = {2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w), 0};
        out[2] = {2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y), 0};
        return out;
    }

    static Matrix put_together(const std::vector<Real>& move, const Matrix& turn,
                               const std::vector<Real>& scale)
    {
        Matrix out = turn;
        for (std::size_t r = 0; r < 3; ++r)
        {
            for (std::size_t c = 0; c < 3; ++c)
            {
                out[r][c] *= scale[c];
            }
            out[r][3] = move[r];
        }
        return out;
    }

    Real some_scale() { return between(0.3, 2.0) * (below(4) == 0 ? -1.0 : 1.0); }

    void place_nodes()
    {
        for (std::size_t n = 0; n < nodes_; ++n)
        {
            parent_.push_back(n == 0 ? 0 : below(static_cast<std::uint32_t>(n)));
            Matrix own = identity();
            std::string text;
            if (below(4) == 0)
            {
                // Any matrix, a slanted one too. Column after column in the file.
                std::vector<Real> all;
                for (std::size_t c = 0; c < 4; ++c)
                {
                    for (std::size_t r = 0; r < 4; ++r)
                    {
                        if (r < 3)
                        {
                            own[r][c] += between(-0.6, 0.6);
                        }
                        all.push_back(own[r][c]);
                    }
                }
                text = ",\"matrix\":" + text_of(all);
            }
            else
            {
                std::vector<Real> move{0, 0, 0};
                std::vector<Real> scale{1, 1, 1};
                std::array<Real, 4> turn{0, 0, 0, 1};
                if (below(3) != 0)
                {
                    move = {between(-5, 5), between(-5, 5), between(-5, 5)};
                    text += ",\"translation\":" + text_of(move);
                }
                if (below(3) != 0)
                {
                    scale = {some_scale(), some_scale(), some_scale()};
                    text += ",\"scale\":" + text_of(scale);
                }
                if (below(3) != 0)
                {
                    turn = some_turn();
                    text += ",\"rotation\":" + text_of({turn[0], turn[1], turn[2], turn[3]});
                }
                own = put_together(move, turned(turn), scale);
            }
            own_.push_back(text);
            place_.push_back(n == 0 ? own : times(place_[parent_[n]], own));
        }
    }

    std::array<Real, 4> some_turn()
    {
        return {between(-1, 1), between(-1, 1), between(-1, 1), between(0.2, 1)};
    }

    static std::size_t bytes_in(Kind kind)
    {
        return kind == Kind::Byte || kind == Kind::UByte     ? 1
               : kind == Kind::Short || kind == Kind::UShort ? 2
                                                             : 4;
    }

    // Writes one number, and says what stands for it then.
    static Real write(Bytes& to, std::size_t at, Kind kind, bool part_of_one, Real value)
    {
        const auto whole = [&](auto zero, Real most)
        {
            using T = decltype(zero);
            const auto low = static_cast<Real>(std::numeric_limits<T>::lowest());
            const auto high = static_cast<Real>(std::numeric_limits<T>::max());
            const auto own = static_cast<T>(
                std::clamp(std::round(part_of_one ? value * most : value), low, high));
            std::memcpy(to.data() + at, &own, sizeof own);
            return part_of_one ? std::max(static_cast<Real>(own) / most, -1.0)
                               : static_cast<Real>(own);
        };
        switch (kind)
        {
        case Kind::Byte:
            return whole(std::int8_t{}, 127.0);
        case Kind::UByte:
            return whole(std::uint8_t{}, 255.0);
        case Kind::Short:
            return whole(std::int16_t{}, 32767.0);
        case Kind::UShort:
            return whole(std::uint16_t{}, 65535.0);
        case Kind::UInt:
            return whole(std::uint32_t{}, 1.0);
        case Kind::Float:
            break;
        }
        const auto own = static_cast<float>(value);
        std::memcpy(to.data() + at, &own, sizeof own);
        return static_cast<Real>(own);
    }

    // `values` as a list, with gaps between its entries, something before it, and some entries
    // put in afterward (section 3.6.2.3), each or none of them by chance.
    Stored store(const std::vector<Real>& values, std::size_t width, Kind kind, bool part_of_one,
                 bool for_points = true)
    {
        static const std::map<std::size_t, const char*> types{
            {1, "SCALAR"}, {2, "VEC2"}, {3, "VEC3"}, {4, "VEC4"}, {16, "MAT4"}};
        static const std::map<Kind, int> numbers{{Kind::Byte, 5120},  {Kind::UByte, 5121},
                                                 {Kind::Short, 5122}, {Kind::UShort, 5123},
                                                 {Kind::UInt, 5125},  {Kind::Float, 5126}};
        const std::size_t count = values.size() / width;
        const std::size_t item = width * bytes_in(kind);
        // Each entry for a point begins at a whole number of 4 bytes.
        const bool gaps = for_points && (item % 4 != 0 || below(2) == 0);
        const std::size_t stride = gaps ? (item + 3) / 4 * 4 + 4 * std::size_t{below(3)} : item;
        const std::size_t before = 4 * std::size_t{below(3)};
        Bytes all(before + (count - 1) * stride + item, 0xAB);
        Stored out;
        const bool some_later = below(4) == 0;
        std::vector<std::size_t> later;
        for (std::size_t i = 0; i < count; ++i)
        {
            const bool put_later = some_later && below(3) == 0;
            for (std::size_t k = 0; k < width; ++k)
            {
                const std::size_t at = before + i * stride + k * bytes_in(kind);
                out.values.push_back(write(all, at, kind, part_of_one, values[i * width + k]));
                if (put_later)
                {
                    write(all, at, kind, part_of_one, 1.0);
                }
            }
            if (put_later)
            {
                later.push_back(i);
            }
        }
        std::string more = before == 0 ? "" : ",\"byteOffset\":" + std::to_string(before);
        more += part_of_one && kind != Kind::Float ? ",\"normalized\":true" : "";
        const int view = out_.view(all.data(), all.size(),
                                   gaps && stride != item ? static_cast<int>(stride) : 0);
        if (!later.empty())
        {
            Bytes which(4 + 4 * later.size(), 0xCD);
            Bytes what(8 + later.size() * item, 0xEF);
            for (std::size_t i = 0; i < later.size(); ++i)
            {
                write(which, 4 + 4 * i, Kind::UInt, false, static_cast<Real>(later[i]));
                for (std::size_t k = 0; k < width; ++k)
                {
                    write(what, 8 + i * item + k * bytes_in(kind), kind, part_of_one,
                          values[later[i] * width + k]);
                }
            }
            const int which_view = out_.view(which.data(), which.size());
            const int what_view = out_.view(what.data(), what.size());
            more += ",\"sparse\":{\"count\":" + std::to_string(later.size()) +
                    ",\"indices\":{\"componentType\":5125,\"byteOffset\":4,\"bufferView\":" +
                    std::to_string(which_view) +
                    "},\"values\":{\"byteOffset\":8,\"bufferView\":" + std::to_string(what_view) +
                    "}}";
        }
        out.list = out_.list(view, numbers.at(kind), count, types.at(width), more);
        return out;
    }

    Kind some_kind() { return static_cast<Kind>(below(5)); }

    std::vector<Real> some(std::size_t n, Real low, Real high)
    {
        std::vector<Real> out;
        for (std::size_t i = 0; i < n; ++i)
        {
            out.push_back(between(low, high));
        }
        return out;
    }

    // Points from -1 to 1 when they are parts of one, and up to 100 when they are whole.
    Stored some_points(std::size_t n)
    {
        const Kind kind = some_kind();
        const bool part = below(2) == 0;
        return kind == Kind::Float || part ? store(some(3 * n, -1, 1), 3, kind, part)
                                           : store(some(3 * n, -100, 100), 3, kind, false);
    }

    struct Bones
    {
        int skin{-1};
        std::vector<Matrix> places;
    };

    Bones some_bones()
    {
        Bones out;
        const std::size_t count = 1 + below(4);
        std::vector<Real> back;
        std::vector<Matrix> own;
        std::string joints;
        for (std::size_t j = 0; j < count; ++j)
        {
            // One after the other, since the order of arguments is not the same everywhere.
            const std::vector<Real> move = some(3, -2, 2);
            const Matrix turn = turned(some_turn());
            const Matrix m = put_together(move, turn, std::vector<Real>(3, some_scale()));
            for (std::size_t c = 0; c < 4; ++c)
            {
                for (std::size_t r = 0; r < 4; ++r)
                {
                    back.push_back(m[r][c]);
                }
            }
        }
        const bool given = below(3) != 0;
        const Stored stored = given ? store(back, 16, Kind::Float, false, false) : Stored{};
        for (std::size_t j = 0; j < count; ++j)
        {
            Matrix m = identity();
            for (std::size_t i = 0; given && i < 16; ++i)
            {
                m[i % 4][i / 4] = stored.values[16 * j + i];
            }
            const std::uint32_t node = below(static_cast<std::uint32_t>(nodes_));
            joints += (j == 0 ? "" : ",") + std::to_string(node);
            out.places.push_back(times(place_[node], m));
        }
        skins_ += (skins_.empty() ? "{\"joints\":[" : ",{\"joints\":[") + joints + "]" +
                  (given ? ",\"inverseBindMatrices\":" + std::to_string(stored.list) : "") + "}";
        out.skin = skin_count_++;
        return out;
    }

    void add_mesh(std::size_t n)
    {
        const bool posed = below(4) == 0;
        const Bones bones = posed ? some_bones() : Bones{};
        std::vector<Matrix> copies{place_[n]};
        if (posed)
        {
            own_[n] += ",\"skin\":" + std::to_string(bones.skin);
        }
        else if (below(4) == 0)
        {
            copies = some_copies(n);
        }
        const std::size_t shapes = below(3) == 0 ? 1 + below(3) : 0;
        const std::vector<Real> in_mesh = some(shapes, -1, 1);
        const std::vector<Real> in_node = some(shapes, -1, 1);
        const bool by_node = shapes > 0 && below(2) == 0;
        if (by_node)
        {
            own_[n] += ",\"weights\":" + text_of(in_node);
        }

        std::vector<std::vector<Triangle>> all(copies.size());
        std::string pieces;
        const std::uint32_t count = 1 + below(3);
        for (std::uint32_t p = 0; p < count; ++p)
        {
            pieces +=
                (p == 0 ? "" : ",") + add_piece(copies, bones, by_node ? in_node : in_mesh, all);
        }
        own_[n] += ",\"mesh\":" + std::to_string(mesh_count_++);
        meshes_ += (meshes_.empty() ? "{\"primitives\":[" : ",{\"primitives\":[") + pieces + "]" +
                   (shapes > 0 ? ",\"weights\":" + text_of(in_mesh) : "") + "}";
        expected[name(n)] = std::move(all);
    }

    std::vector<Matrix> some_copies(std::size_t n)
    {
        const std::size_t count = 1 + below(4);
        const Stored moves = store(some(3 * count, -9, 9), 3, Kind::Float, false);
        const std::vector<Real> q = some(4 * count, 0.1, 1);
        const Stored turns = store(q, 4, below(2) == 0 ? Kind::Float : Kind::Short, true);
        const Stored scales = store(some(3 * count, 0.5, 2), 3, Kind::Float, false);
        own_[n] += ",\"extensions\":{\"EXT_mesh_gpu_instancing\":{\"attributes\":{"
                   "\"TRANSLATION\":" +
                   std::to_string(moves.list) + ",\"ROTATION\":" + std::to_string(turns.list) +
                   ",\"SCALE\":" + std::to_string(scales.list) + "}}}";
        std::vector<Matrix> out;
        for (std::size_t i = 0; i < count; ++i)
        {
            const auto at = [i](const Stored& from, std::size_t width)
            {
                const auto first = from.values.begin() + static_cast<std::ptrdiff_t>(i * width);
                return std::vector<Real>(first, first + static_cast<std::ptrdiff_t>(width));
            };
            const std::vector<Real> own = at(turns, 4);
            out.push_back(times(place_[n], put_together(at(moves, 3),
                                                        turned({own[0], own[1], own[2], own[3]}),
                                                        at(scales, 3))));
        }
        return out;
    }

    std::string add_piece(const std::vector<Matrix>& copies, const Bones& bones,
                          const std::vector<Real>& weights,
                          std::vector<std::vector<Triangle>>& all)
    {
        const std::size_t points = 3 + below(9);
        const Stored at = some_points(points);
        std::string attributes = "\"POSITION\":" + std::to_string(at.list);
        std::string more;

        Stored normals;
        if (below(2) == 0)
        {
            const Kind kind = std::array{Kind::Float, Kind::Byte, Kind::Short}[below(3)];
            normals = store(some(3 * points, 0.3, 1), 3, kind, true);
            attributes += ",\"NORMAL\":" + std::to_string(normals.list);
        }
        Stored colors;
        const std::size_t color_width = 3 + below(2);
        if (below(3) == 0)
        {
            const Kind kind = std::array{Kind::Float, Kind::UByte, Kind::UShort}[below(3)];
            colors = store(some(color_width * points, 0, 1), color_width, kind, true);
            attributes += ",\"COLOR_0\":" + std::to_string(colors.list);
        }
        std::uint32_t look = below(3); // the third is no look at all
        Stored spots;
        if (below(3) != 0)
        {
            const Kind kind = std::array{Kind::Float, Kind::UByte, Kind::UShort}[below(3)];
            const Stored other = store(some(2 * points, 0, 1), 2, Kind::Float, false);
            spots = store(some(2 * points, 0, 1), 2, kind, true);
            attributes += ",\"TEXCOORD_0\":" + std::to_string(other.list) +
                          ",\"TEXCOORD_1\":" + std::to_string(spots.list);
        }
        more += look < 2 ? ",\"material\":" + std::to_string(look) : "";

        // The shapes that are mixed in.
        std::vector<Real> mixed = at.values;
        std::vector<Real> mixed_normals = normals.values;
        std::string targets;
        for (const Real weight : weights)
        {
            const Stored shape = store(some(3 * points, -1, 1), 3, Kind::Float, false);
            std::string own = "\"POSITION\":" + std::to_string(shape.list);
            for (std::size_t i = 0; i < mixed.size(); ++i)
            {
                mixed[i] += weight * shape.values[i];
            }
            if (normals.list >= 0)
            {
                const Stored lean = store(some(3 * points, 0, 0.05), 3, Kind::Float, false);
                own += ",\"NORMAL\":" + std::to_string(lean.list);
                for (std::size_t i = 0; i < mixed.size(); ++i)
                {
                    mixed_normals[i] += weight * lean.values[i];
                }
            }
            targets += (targets.empty() ? "{" : ",{") + own + "}";
        }
        more += targets.empty() ? "" : ",\"targets\":[" + targets + "]";

        // Where each point ends up, for each copy.
        std::vector<std::vector<Matrix>> places;
        for (const Matrix& copy : copies)
        {
            places.emplace_back(points, copy);
        }
        if (bones.skin >= 0)
        {
            places[0] = posed(points, bones, attributes);
        }

        // Which corners are drawn, and as what.
        const std::uint32_t mode = std::array<std::uint32_t, 3>{4, 5, 6}[below(3)];
        std::vector<std::size_t> corners;
        if (below(4) == 0)
        {
            for (std::size_t i = 0; i < points; ++i)
            {
                corners.push_back(i);
            }
        }
        else
        {
            std::vector<Real> own;
            const std::size_t count = 3 * (1 + below(5));
            for (std::size_t i = 0; i < count; ++i)
            {
                corners.push_back(below(static_cast<std::uint32_t>(points)));
                own.push_back(static_cast<Real>(corners.back()));
            }
            const Kind kind = std::array{Kind::UByte, Kind::UShort, Kind::UInt}[below(3)];
            more += ",\"indices\":" + std::to_string(store(own, 1, kind, false, false).list);
        }
        more += mode == 4 && below(2) == 0 ? "" : ",\"mode\":" + std::to_string(mode);

        for (std::size_t c = 0; c < copies.size(); ++c)
        {
            for (std::size_t t = 0;
                 mode == 4 ? 3 * t + 2 < corners.size() : t + 2 < corners.size(); ++t)
            {
                // The three formulas of section 3.7.2.1.
                const std::array<std::size_t, 3> which =
                    mode == 4   ? std::array{3 * t, 3 * t + 1, 3 * t + 2}
                    : mode == 5 ? std::array{t, t + (1 + t % 2), t + (2 - t % 2)}
                                : std::array{t + 1, t + 2, std::size_t{0}};
                Triangle own;
                own.look = look < 2 ? look : gltf::none;
                int over = 0;
                for (std::size_t k = 0; k < 3; ++k)
                {
                    const std::size_t p = corners[which[k]];
                    const auto three = [p](const std::vector<Real>& from)
                    { return Vec3{from[3 * p], from[3 * p + 1], from[3 * p + 2]}; };
                    const Matrix& place = places[c][p];
                    const Real det = determinant_of(place);
                    over += det < 0.0 ? 1 : 0;
                    own.sure = own.sure && std::abs(det) > 1e-4;
                    Corner& corner = own.corners[k];
                    corner.at = z_up(moved(place, three(mixed)));
                    if (normals.list >= 0)
                    {
                        corner.has_normal = true;
                        corner.normal = z_up(normal_moved(place, three(mixed_normals)));
                    }
                    for (std::size_t i = 0; colors.list >= 0 && i < color_width; ++i)
                    {
                        corner.color[i] =
                            std::clamp(colors.values[color_width * p + i], 0.0, 1.0);
                    }
                    if (spots.list >= 0 && look == 0)
                    {
                        const Real u = spots.values[2 * p] * size_[0];
                        const Real v = spots.values[2 * p + 1] * size_[1];
                        corner.spot = {std::cos(turn_) * u + std::sin(turn_) * v + move_[0],
                                       std::cos(turn_) * v - std::sin(turn_) * u + move_[1]};
                    }
                }
                if (over >= 2)
                {
                    std::swap(own.corners[1], own.corners[2]);
                }
                all[c].push_back(own);
            }
        }
        return "{\"attributes\":{" + attributes + "}" + more + "}";
    }

    std::vector<Matrix> posed(std::size_t points, const Bones& bones, std::string& attributes)
    {
        std::vector<Matrix> out(points, Matrix{});
        std::vector<Real> total(points, 0.0);
        const std::size_t sets = 1 + below(2);
        for (std::size_t s = 0; s < sets; ++s)
        {
            std::vector<Real> which;
            for (std::size_t i = 0; i < 4 * points; ++i)
            {
                which.push_back(below(static_cast<std::uint32_t>(bones.places.size())));
            }
            const Stored joints =
                store(which, 4, below(2) == 0 ? Kind::UByte : Kind::UShort, false);
            const Kind kind = std::array{Kind::Float, Kind::UByte, Kind::UShort}[below(3)];
            const Stored shares = store(some(4 * points, 0.05, 1), 4, kind, true);
            attributes += ",\"JOINTS_" + std::to_string(s) + "\":" + std::to_string(joints.list) +
                          ",\"WEIGHTS_" + std::to_string(s) + "\":" + std::to_string(shares.list);
            for (std::size_t i = 0; i < 4 * points; ++i)
            {
                const Matrix& bone = bones.places[static_cast<std::size_t>(which[i])];
                total[i / 4] += shares.values[i];
                for (std::size_t k = 0; k < 16; ++k)
                {
                    out[i / 4][k / 4][k % 4] += shares.values[i] * bone[k / 4][k % 4];
                }
            }
        }
        for (std::size_t i = 0; i < 16 * points; ++i)
        {
            out[i / 16][i % 16 / 4][i % 4] /= total[i / 16];
        }
        return out;
    }

    std::mt19937 chance_;
    File out_;
    std::size_t nodes_{0};
    std::vector<std::size_t> parent_;
    std::vector<std::string> own_; // the text of each object
    std::vector<Matrix> place_;
    std::string meshes_;
    std::string skins_;
    std::string looks_;
    int mesh_count_{0};
    int skin_count_{0};
    std::array<Real, 2> size_{};
    std::array<Real, 2> move_{};
    Real turn_{0.0};
};

// The same three corners in the same turn, whichever of them comes first.
int same_triangle(const gltf::Part& part, std::size_t t, const Triangle& expected)
{
    constexpr Real reach = 1e-9;
    std::size_t first = 3;
    for (std::size_t start = 0; start < 3 && first == 3; ++start)
    {
        bool all = true;
        for (std::size_t k = 0; k < 3; ++k)
        {
            all = all && math::length(part.points[part.triangles[t][(start + k) % 3]] -
                                      expected.corners[k].at) < reach;
        }
        first = all ? start : first;
    }
    if (first == 3 && !expected.sure)
    {
        return 0;
    }
    MALLOY_CHECK_TRUE(first < 3);
    const Vec3 flat = math::cross(expected.corners[1].at - expected.corners[0].at,
                                  expected.corners[2].at - expected.corners[0].at);
    for (std::size_t k = 0; k < 3; ++k)
    {
        const std::uint32_t p = part.triangles[t][(first + k) % 3];
        const Corner& own = expected.corners[k];
        const Vec3 normal{part.normals[p][0], part.normals[p][1], part.normals[p][2]};
        if (own.has_normal && expected.sure)
        {
            MALLOY_CHECK_TRUE(math::length(normal - own.normal) < 1e-5);
        }
        else if (!own.has_normal && math::length(flat) > 1e-9)
        {
            MALLOY_CHECK_TRUE(math::length(normal - flat / math::length(flat)) < 1e-4);
        }
        for (std::size_t i = 0; i < 4; ++i)
        {
            const Real color = part.colors.empty() ? 1.0 : static_cast<Real>(part.colors[p][i]);
            MALLOY_CHECK_NEAR(color, own.color[i], 1e-6);
        }
        for (std::size_t i = 0; i < 2; ++i)
        {
            const Real spot = part.spots.empty() ? 0.0 : static_cast<Real>(part.spots[p][i]);
            MALLOY_CHECK_NEAR(spot, own.spot[i], 1e-5);
        }
    }
    MALLOY_CHECK_EQ(part.look[t], expected.look);
    return 0;
}

int compare(const Maker& made)
{
    const gltf::Read read = gltf::read(made.file);
    MALLOY_CHECK_EQ(read.problem, std::string{});
    std::map<std::string, std::size_t> seen;
    std::size_t parts = 0;
    for (const auto& [name, copies] : made.expected)
    {
        parts += copies.size();
    }
    MALLOY_CHECK_EQ(read.model.parts.size(), parts);
    Vec3 low{HUGE_VAL, HUGE_VAL, HUGE_VAL};
    Vec3 high = low * -1.0;
    for (const auto& [name, copies] : made.expected)
    {
        for (const std::vector<Triangle>& copy : copies)
        {
            for (const Triangle& triangle : copy)
            {
                for (const Corner& corner : triangle.corners)
                {
                    const Vec3& p = corner.at;
                    low = Vec3{std::min(low.x, p.x), std::min(low.y, p.y), std::min(low.z, p.z)};
                    high =
                        Vec3{std::max(high.x, p.x), std::max(high.y, p.y), std::max(high.z, p.z)};
                }
            }
        }
    }
    MALLOY_CHECK_TRUE(math::length(read.model.box.low - low) < 1e-9);
    MALLOY_CHECK_TRUE(math::length(read.model.box.high - high) < 1e-9);
    for (const gltf::Part& part : read.model.parts)
    {
        const auto found = made.expected.find(part.name);
        MALLOY_CHECK_TRUE(found != made.expected.end());
        const std::size_t copy = seen[part.name]++;
        MALLOY_CHECK_TRUE(copy < found->second.size());
        const std::vector<Triangle>& expected = found->second[copy];
        MALLOY_CHECK_EQ(part.triangles.size(), expected.size());
        MALLOY_CHECK_EQ(part.look.size(), expected.size());
        MALLOY_CHECK_EQ(part.normals.size(), part.points.size());
        MALLOY_CHECK_TRUE(part.colors.empty() || part.colors.size() == part.points.size());
        MALLOY_CHECK_TRUE(part.spots.empty() || part.spots.size() == part.points.size());
        for (std::size_t t = 0; t < expected.size(); ++t)
        {
            MALLOY_CHECK_EQ(same_triangle(part, t, expected[t]), 0);
        }
    }
    return 0;
}
} // namespace

int random_files()
{
    for (std::uint32_t seed = 1; seed <= 1'000; ++seed)
    {
        Maker made{seed};
        made.make();
        if (compare(made) != 0)
        {
            std::cerr << "in the file of seed " << seed << '\n';
            return 1;
        }
    }
    return 0;
}
} // namespace gltf_test
