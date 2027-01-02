#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <malloy/math/mat3.hpp>
#include <malloy/math/math.hpp>

#include "numbers.hpp"

// Where the points of a file are: its objects, one on another, the bones that hold a figure, and
// the shapes that are mixed into a piece.
namespace malloy::gltf::detail
{
// Sets of four bones that hold one piece, and shapes that are mixed into it. Most files have one
// set and a few shapes.
inline constexpr int max_bone_sets = 4;
inline constexpr std::size_t max_mixed = 64;

// Turns and sizes, then a move.
struct Place
{
    math::Mat3 turn{math::identity3()};
    Vec3 move{};
};

inline Place operator*(const Place& a, const Place& b)
{
    return {a.turn * b.turn, a.turn * b.move + a.move};
}
inline Real determinant(const math::Mat3& m)
{
    return math::dot(m.col0, math::cross(m.col1, m.col2));
}
// Sizes first, then the turn, then the move.
Place sized(const math::Quat& turn, const Vec3& size, const Vec3& move);

// Where each object of the file is, in meters with z up.
std::vector<Place> places_of(const tg3_model& file);
// The objects that the file shows, parents first and in the order of the file.
std::vector<std::uint32_t> shown(const tg3_model& file);

// The places of an object that is there many times (EXT_mesh_gpu_instancing), each from the
// object's own. One that says nothing of it is there once.
struct Copies
{
    std::optional<Numbers> move;
    std::optional<Numbers> turn;
    std::optional<Numbers> size;
    std::uint64_t count{1};

    Place place(std::uint64_t i) const
    {
        const Vec3 moved = move ? move->vec3(i) : Vec3{};
        const math::Quat turned =
            turn ? math::Quat{turn->get(i, 3), turn->vec3(i)} : math::Quat{};
        return sized(turned, size ? size->vec3(i) : Vec3{1.0, 1.0, 1.0}, moved);
    }
};
Copies copies_of(const tg3_model& file, const tg3_node& node);

std::int32_t attribute(const tg3_primitive& piece, std::string_view name); // the list, or -1

// What holds the points of a mesh to the bones of a figure, for the pose that the file shows.
class Bones
{
public:
    Bones(const tg3_model& file, const tg3_primitive& piece, std::int32_t skin,
          const std::vector<Place>& places)
        : places_{&places}
    {
        if (skin < 0 || static_cast<std::uint32_t>(skin) >= file.skins_count)
        {
            return;
        }
        skin_ = &file.skins[skin];
        if (skin_->inverse_bind_matrices >= 0)
        {
            back_ = Numbers::open(file, skin_->inverse_bind_matrices, 16);
            if (back_->count() < skin_->joints_count)
            {
                throw Refused{cut_short};
            }
        }
        for (int set = 0;; ++set)
        {
            const std::int32_t which = attribute(piece, "JOINTS_" + std::to_string(set));
            const std::int32_t how_much = attribute(piece, "WEIGHTS_" + std::to_string(set));
            if (which < 0 || how_much < 0)
            {
                break;
            }
            if (set == max_bone_sets)
            {
                throw Refused{"Some points of this model are held by more than " +
                              std::to_string(4 * max_bone_sets) +
                              " bones, and that many can't be opened."};
            }
            sets_.emplace_back(Numbers::open(file, which, 4), Numbers::open(file, how_much, 4));
        }
    }

    bool any() const { return !sets_.empty(); }

    // What one point takes, in reads of a number. Putting a bone in its place is as much again.
    std::uint64_t cost() const
    {
        constexpr std::uint64_t matrix = 12;
        std::uint64_t out = 0;
        for (const auto& [which, how_much] : sets_)
        {
            out += 4 * (which.cost() + how_much.cost() +
                        matrix * (1 + (back_ ? back_->cost() : std::uint64_t{0})));
        }
        return out;
    }

    // Where they put a point, or nothing when none of them holds it.
    std::optional<Place> at(std::uint64_t point) const
    {
        Place out{math::diagonal3(Vec3{}), Vec3{}};
        Real total = 0.0;
        for (const auto& [which, how_much] : sets_)
        {
            if (point >= which.count() || point >= how_much.count())
            {
                throw Refused{cut_short};
            }
            for (std::size_t i = 0; i < 4; ++i)
            {
                const Real share = how_much.get(point, i);
                const Real joint = which.get(point, i);
                if (!(share > 0.0))
                {
                    continue;
                }
                if (!(joint >= 0.0 && joint < static_cast<Real>(skin_->joints_count)))
                {
                    throw Refused{cut_short};
                }
                const Place own = bone(static_cast<std::uint32_t>(joint));
                out.turn = out.turn + own.turn * share;
                out.move += own.move * share;
                total += share;
            }
        }
        if (!(total > 0.0))
        {
            return std::nullopt;
        }
        return Place{out.turn * (1.0 / total), out.move / total};
    }

private:
    Place bone(std::uint32_t joint) const
    {
        const std::int32_t node = skin_->joints[joint];
        if (node < 0 || static_cast<std::size_t>(node) >= places_->size())
        {
            throw Refused{cut_short};
        }
        Place back;
        if (back_)
        {
            const auto column = [&](std::size_t c)
            {
                return Vec3{back_->get(joint, 4 * c), back_->get(joint, 4 * c + 1),
                            back_->get(joint, 4 * c + 2)};
            };
            back = {math::Mat3{column(0), column(1), column(2)}, column(3)};
        }
        return (*places_)[node] * back;
    }

    const std::vector<Place>* places_;
    const tg3_skin* skin_{nullptr};
    std::optional<Numbers> back_;
    std::vector<std::pair<Numbers, Numbers>> sets_;
};

// The shapes that the file mixes into a piece as it stands, with how much of each.
class Mixed
{
public:
    Mixed(const tg3_model& file, const tg3_primitive& piece, const tg3_node& node,
          const tg3_mesh& mesh, std::uint64_t points)
    {
        const double* weights = node.weights_count > 0 ? node.weights : mesh.weights;
        const std::uint32_t count =
            std::min(node.weights_count > 0 ? node.weights_count : mesh.weights_count,
                     piece.targets_count);
        for (std::uint32_t t = 0; t < count; ++t)
        {
            if (weights[t] == 0.0)
            {
                continue;
            }
            Shape own;
            own.share = weights[t];
            for (std::uint32_t i = 0; i < piece.target_attribute_counts[t]; ++i)
            {
                const tg3_str_int_pair& list = piece.targets[t][i];
                if (view(list.key) == "POSITION" || view(list.key) == "NORMAL")
                {
                    Numbers numbers = Numbers::open(file, list.value, 3);
                    if (numbers.count() < points)
                    {
                        throw Refused{cut_short};
                    }
                    (view(list.key) == "NORMAL" ? own.normals : own.points) = numbers;
                }
            }
            shapes_.push_back(own);
            if (shapes_.size() > max_mixed)
            {
                throw Refused{"A part of this file is mixed from more than " +
                              std::to_string(max_mixed) +
                              " shapes, and that many can't be opened."};
            }
        }
    }

    std::uint64_t cost() const // of one point, as above
    {
        std::uint64_t out = 0;
        for (const Shape& shape : shapes_)
        {
            out += 3 * ((shape.points ? shape.points->cost() : 0) +
                        (shape.normals ? shape.normals->cost() : 0));
        }
        return out;
    }

    Vec3 point(std::uint64_t i) const { return sum(i, &Shape::points); }
    Vec3 normal(std::uint64_t i) const { return sum(i, &Shape::normals); }

private:
    struct Shape
    {
        Real share{0.0};
        std::optional<Numbers> points;
        std::optional<Numbers> normals;
    };

    Vec3 sum(std::uint64_t i, std::optional<Numbers> Shape::*list) const
    {
        Vec3 out{};
        for (const Shape& shape : shapes_)
        {
            if (shape.*list)
            {
                out += (shape.*list)->vec3(i) * shape.share;
            }
        }
        return out;
    }

    std::vector<Shape> shapes_;
};

// The direction of a vector, also of one so small that its square is 0. Nothing when it has none.
std::optional<Vec3> direction(const Vec3& v);
} // namespace malloy::gltf::detail
