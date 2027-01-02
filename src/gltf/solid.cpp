#include <malloy/gltf/gltf.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <new>
#include <optional>
#include <string>
#include <utility>

#include <malloy/math/mat3.hpp>
#include <malloy/math/math.hpp>

namespace malloy::gltf
{
namespace
{
// Two points of a part are one when they are this much of its size apart. A file holds 7
// digits, and the two sides of a hard edge are written from the same number.
constexpr Real same_place = 1e-6;
constexpr Real smallest_reach = 1e-30; // m, so that a part without a size is seen to have none
// What the check may look at. That takes up to 40 seconds, and a good model of two million
// triangles needs nearly all of it.
constexpr std::uint64_t max_steps = 2'000'000'000;
// It asks about every two triangles whose boxes meet. Most models with more pairs than this are
// known by a look at a few of their triangles, so that nobody waits for the rest.
constexpr Real max_pairs = 5e7;
constexpr std::size_t asked_pairs_of = 256; // triangles that stand for all of them
constexpr std::uint32_t highest_material = 255;

Real size_of(const std::vector<Vec3>& points)
{
    if (points.empty())
    {
        return 0.0;
    }
    Vec3 low = points.front();
    Vec3 high = low;
    for (const Vec3& p : points)
    {
        low = Vec3{std::min(low.x, p.x), std::min(low.y, p.y), std::min(low.z, p.z)};
        high = Vec3{std::max(high.x, p.x), std::max(high.y, p.y), std::max(high.z, p.z)};
    }
    return std::max({high.x - low.x, high.y - low.y, high.z - low.z});
}

// Puts the faces of one mesh into another and joins nothing.
bool add(model::Mesh& to, const model::Mesh& from)
{
    std::vector<model::Id> place(from.points().size(), model::none);
    for (model::Id p = 0; p < place.size(); ++p)
    {
        if (from.point_alive(p))
        {
            place[p] = to.add_point(from.at(p));
        }
    }
    bool all = true;
    for (model::Id f = 0; f < from.faces().size(); ++f)
    {
        if (from.face_alive(f))
        {
            std::vector<model::Id> ring = from.corners(f);
            for (model::Id& p : ring)
            {
                p = place[p];
            }
            all = to.add_face(ring, from.faces()[f].material) != model::none && all;
        }
    }
    return all;
}

// The parts one by one, each joined in itself. Two parts that touch stay two pieces, since
// an edge that both have would belong to four faces.
struct Joined
{
    model::Mesh mesh;
    std::string problem;
    std::size_t dropped{0};
    std::size_t turned{0};        // faces
    std::size_t turned_pieces{0}; // all of their faces
    std::size_t crowded{0};
};

Joined join(const Model& model, std::span<const std::size_t> parts, bool turn)
{
    Joined out;
    for (const std::size_t part : parts)
    {
        const model::Loose faces = loose(model, std::span{&part, 1});
        const Real reach = std::max(size_of(faces.points) * same_place, smallest_reach);
        model::Tidied tidied = model::tidy(faces, reach, turn);
        if (!tidied.ok())
        {
            out.problem = std::move(tidied.problem);
            return out;
        }
        out.dropped += tidied.dropped_faces;
        out.turned += tidied.turned_faces;
        out.turned_pieces += tidied.turned_pieces;
        out.crowded += tidied.crowded_edges;
        if (parts.size() == 1)
        {
            out.mesh = std::move(tidied.mesh);
        }
        else if (!add(out.mesh, tidied.mesh))
        {
            out.problem = "These parts can't be put together as one body.";
            return out;
        }
    }
    return out;
}

// About how many pairs of faces have boxes that meet: counted for some faces, spread evenly
// over the list, and then for all.
Real pairs_to_check(const model::Mesh& mesh)
{
    struct Bounds
    {
        Vec3 low;
        Vec3 high;
    };
    std::vector<Bounds> all;
    all.reserve(mesh.face_count());
    for (model::Id f = 0; f < mesh.faces().size(); ++f)
    {
        if (!mesh.face_alive(f))
        {
            continue;
        }
        const model::Id first = mesh.faces()[f].half;
        Bounds own{mesh.at(mesh.halves()[first].point), mesh.at(mesh.halves()[first].point)};
        for (model::Id h = mesh.halves()[first].next; h != first; h = mesh.halves()[h].next)
        {
            const Vec3 p = mesh.at(mesh.halves()[h].point);
            own.low = Vec3{std::min(own.low.x, p.x), std::min(own.low.y, p.y),
                           std::min(own.low.z, p.z)};
            own.high = Vec3{std::max(own.high.x, p.x), std::max(own.high.y, p.y),
                            std::max(own.high.z, p.z)};
        }
        all.push_back(own);
    }
    const std::size_t step = std::max<std::size_t>(all.size() / asked_pairs_of, 1);
    std::size_t asked = 0;
    std::size_t met = 0;
    for (std::size_t i = 0; i < all.size(); i += step)
    {
        const Bounds& a = all[i];
        ++asked;
        for (const Bounds& b : all)
        {
            met += a.low.x <= b.high.x && b.low.x <= a.high.x && a.low.y <= b.high.y &&
                           b.low.y <= a.high.y && a.low.z <= b.high.z && b.low.z <= a.high.z
                       ? std::size_t{1}
                       : std::size_t{0};
        }
    }
    return asked == 0 ? 0.0
                      : static_cast<Real>(met) / static_cast<Real>(asked) *
                            static_cast<Real>(all.size()) / 2.0;
}

// What is wrong with a surface. One that is open has no inside, whatever else it has, so then
// nothing else is asked. Nothing when the check would take too long.
std::optional<model::Trouble> judge(const model::Mesh& mesh)
{
    model::Trouble open;
    for (model::Id e = 0; e < mesh.marks().size(); ++e)
    {
        if (mesh.edge_alive(e) && (mesh.halves()[2 * e].face == model::none ||
                                   mesh.halves()[2 * e + 1].face == model::none))
        {
            open.open_edges.push_back(e);
        }
    }
    if (!open.open_edges.empty())
    {
        return open;
    }
    return pairs_to_check(mesh) > max_pairs ? std::nullopt
                                            : model::look_for_trouble(mesh, max_steps);
}

std::string why_no_mass(const Joined& joined, const model::Trouble& trouble)
{
    std::string out = trouble.sentence();
    if (joined.crowded > 0)
    {
        out += (out.empty() ? "" : " ") + std::to_string(joined.crowded) +
               (joined.crowded == 1 ? " edge belongs" : " edges belong") +
               " to more than two faces.";
    }
    return out + " So its mass can't be worked out from its shape.";
}
} // namespace

model::Loose loose(const Model& model, std::span<const std::size_t> parts)
{
    model::Loose out;
    std::size_t points = 0;
    std::size_t triangles = 0;
    for (const std::size_t p : parts)
    {
        points += p < model.parts.size() ? model.parts[p].points.size() : 0;
        triangles += p < model.parts.size() ? model.parts[p].triangles.size() : 0;
    }
    out.points.reserve(points);
    out.faces.reserve(triangles);
    out.material.reserve(triangles);
    for (const std::size_t p : parts)
    {
        if (p >= model.parts.size())
        {
            continue;
        }
        const Part& part = model.parts[p];
        const auto first = static_cast<std::uint32_t>(out.points.size());
        out.points.insert(out.points.end(), part.points.begin(), part.points.end());
        for (std::size_t t = 0; t < part.triangles.size(); ++t)
        {
            std::vector<std::uint32_t> face;
            for (const std::uint32_t corner : part.triangles[t])
            {
                // One that is not there must not become a point of the next part.
                face.push_back(corner < part.points.size() ? first + corner : none);
            }
            out.faces.push_back(std::move(face));
            const std::uint32_t look = t < part.look.size() ? part.look[t] : none;
            out.material.push_back(look <= highest_material ? static_cast<std::uint8_t>(look)
                                                            : std::uint8_t{0});
        }
    }
    return out;
}

namespace
{
Solid solid_of(const Model& model, std::span<const std::size_t> parts)
{
    Solid out;
    Joined joined = join(model, parts, false);
    if (joined.problem.empty() && joined.mesh.face_count() == 0)
    {
        joined.problem = "There is no surface here with an area.";
    }
    if (!joined.problem.empty())
    {
        out.mesh = std::move(joined.mesh);
        out.problem = std::move(joined.problem);
        return out;
    }
    std::optional<model::Trouble> found = judge(joined.mesh);
    if (!found)
    {
        out.mesh = std::move(joined.mesh);
        out.problem = "Too many faces of this model are in the same place to check them. So its "
                      "mass can't be worked out from its shape.";
        return out;
    }
    model::Trouble trouble = std::move(*found);
    if (!trouble.mass_known())
    {
        // Faces that point the wrong way look like holes, since the two sides of an edge then
        // don't fit. So ask again with all of them turned outward.
        Joined other = join(model, parts, true);
        if (other.problem.empty() && other.turned + other.turned_pieces > 0)
        {
            std::optional<model::Trouble> left = judge(other.mesh);
            if (left &&
                (left->mass_known() || left->open_edges.size() < trouble.open_edges.size()))
            {
                joined = std::move(other);
                trouble = std::move(*left);
                out.turned = true;
            }
        }
    }
    if (out.turned && joined.turned_pieces > 0)
    {
        out.notes.push_back(joined.turned_pieces == 1
                                ? std::string{"One piece was inside out and was turned."}
                                : std::to_string(joined.turned_pieces) +
                                      " pieces were inside out and were turned.");
    }
    if (out.turned && joined.turned > 0)
    {
        out.notes.push_back(std::to_string(joined.turned) +
                            (joined.turned == 1 ? " face pointed inward and was turned."
                                                : " faces pointed inward and were turned."));
    }
    if (joined.dropped > 0)
    {
        out.notes.push_back(std::to_string(joined.dropped) +
                            (joined.dropped == 1
                                 ? " face without an area, or there twice, was left out."
                                 : " faces without an area, or there twice, were left out."));
    }
    if (!trouble.mass_known())
    {
        out.problem = why_no_mass(joined, trouble);
    }
    else
    {
        // A closed surface can still be flat, and have no volume.
        const std::vector<Real> any(highest_material + 1, 1000.0);
        out.problem = model::weigh(joined.mesh, trouble, any).reason;
    }
    out.mesh = std::move(joined.mesh);
    out.trouble = std::move(trouble);
    return out;
}
} // namespace

Solid solid(const Model& model, std::span<const std::size_t> parts)
{
    try
    {
        return solid_of(model, parts);
    }
    catch (const std::bad_alloc&)
    {
        Solid out;
        out.problem = "There is not enough memory to work out what this model weighs.";
        return out;
    }
}

rigid::MassProperties3D spread_over_surface(const model::Loose& faces, Real mass)
{
    if (!(mass > 0.0) || !math::is_finite(mass) ||
        !(size_of(faces.points) > model::smallest_weighed))
    {
        return {};
    }
    // From a point of its own, so that a model far out is as exact as one in the middle.
    Vec3 near{};
    for (const Vec3& p : faces.points)
    {
        near += p / static_cast<Real>(faces.points.size());
    }

    Real area = 0.0;
    Vec3 weighted{};
    math::Mat3 spread = math::diagonal3(Vec3{});
    const auto take = [&](const Vec3& a, const Vec3& b, const Vec3& c)
    {
        const Real own = math::length(math::cross(b - a, c - a)) / 2.0;
        const Vec3 sum = a + b + c;
        area += own;
        weighted += sum * (own / 3.0);
        // The mean of x y over a triangle is (the sum of x y at its corners + the product of
        // the sums) / 12.
        spread = spread + (math::outer(a, a) + math::outer(b, b) + math::outer(c, c) +
                           math::outer(sum, sum)) *
                              (own / 12.0);
    };
    for (const std::vector<std::uint32_t>& face : faces.faces)
    {
        if (std::any_of(face.begin(), face.end(),
                        [&](std::uint32_t p) { return p >= faces.points.size(); }))
        {
            return {};
        }
        std::vector<Vec3> corners;
        Vec3 normal{};
        for (std::size_t i = 0; i < face.size(); ++i)
        {
            corners.push_back(faces.points[face[i]] - near);
            normal += math::cross(faces.points[face[i]] - near,
                                  faces.points[face[(i + 1) % face.size()]] - near);
        }
        if (corners.size() == 3)
        {
            take(corners[0], corners[1], corners[2]);
            continue;
        }
        for (const auto& [a, b, c] : model::triangulate(corners, normal))
        {
            take(corners[a], corners[b], corners[c]);
        }
    }
    if (!(area > 0.0) || !math::is_finite(area))
    {
        return {};
    }

    const Vec3 center = weighted / area;
    const math::Mat3 about_center = (spread * (1.0 / area) - math::outer(center, center)) * mass;
    const math::Mat3 inertia =
        math::diagonal3(Vec3{1.0, 1.0, 1.0} * math::trace(about_center)) - about_center;
    if (!math::is_finite(inertia))
    {
        return {};
    }
    const math::SymmetricEigen own = math::eigen_symmetric(inertia);
    return {mass, near + center, own.values, math::to_quat(own.vectors)};
}

SizeQuestion ask_about_size(const model::Box& box)
{
    // Above this a model is more often drawn in other units than really as large.
    constexpr Real large = 100.0;
    constexpr Real very_large = 2'000.0;
    constexpr Real small = 0.002;
    const Real size = box.size();
    const auto ask = [](Real shown, const char* unit, const char* question, Real factor)
    {
        char number[32];
        std::snprintf(number, sizeof number, "%.3g", shown);
        const bool whole = shown >= 999.5 && shown < 1e15; // three digits would round to 1e+03
        std::string digits = whole ? std::to_string(std::llround(shown)) : std::string{number};
        for (std::size_t at = digits.size(); whole && at > 3;)
        {
            at -= 3;
            digits.insert(at, ",");
        }
        return SizeQuestion{"This model is " + digits + ' ' + unit +
                                " long. Files of this kind are in meters. " + question,
                            factor};
    };
    if (size > very_large)
    {
        return ask(size, "m", "Was it drawn in millimeters?", 0.001);
    }
    if (size > large)
    {
        return ask(size, "m", "Was it drawn in centimeters?", 0.01);
    }
    if (size > 0.0 && size < small)
    {
        return ask(size * 1000.0, "mm", "Should it be 1,000 times as large?", 1000.0);
    }
    return {};
}

std::string resize(Model& model, Real factor)
{
    if (!(factor > 0.0) || !math::is_finite(factor))
    {
        return "A size is multiplied with a number above 0.";
    }
    const auto reach = [](const Vec3& p)
    { return std::max({std::abs(p.x), std::abs(p.y), std::abs(p.z)}); };
    if (!(std::max(reach(model.box.low), reach(model.box.high)) * factor <= model::max_number))
    {
        return "The model would be too large.";
    }
    if (model.box.size() > 0.0 && !(model.box.size() * factor >= model::smallest_weighed))
    {
        return "The model would be too small.";
    }
    for (Part& part : model.parts)
    {
        for (Vec3& p : part.points)
        {
            p = p * factor;
        }
    }
    model.box.low = model.box.low * factor;
    model.box.high = model.box.high * factor;
    return {};
}
} // namespace malloy::gltf
