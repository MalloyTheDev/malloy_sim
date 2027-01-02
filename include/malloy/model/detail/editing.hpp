#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <iomanip>
#include <numbers>
#include <span>
#include <sstream>
#include <string>
#include <vector>

#include <malloy/math/math.hpp>
#include <malloy/model/mesh.hpp>
#include <malloy/model/steps.hpp>

// What the tools and the modifiers share. Not for users of the library.
namespace malloy::model::detail
{
inline constexpr Real pi = std::numbers::pi_v<Real>;

// --- Judging ---

inline bool is_number(Real value)
{
    return math::is_finite(value) && std::abs(value) <= max_number;
}

// A whole number in a range. To be asked before any cast to an integer.
inline bool is_whole(Real value, int low, int high)
{
    return value >= low && value <= high && value == std::floor(value);
}

inline bool in_reach(const Vec3& place)
{
    return is_number(place.x) && is_number(place.y) && is_number(place.z);
}

inline bool all_in_reach(const Mesh& mesh)
{
    return std::all_of(mesh.points().begin(), mesh.points().end(),
                       [](const Point& p) { return !p.alive || in_reach(p.at); });
}

inline constexpr const char* out_of_reach =
    "That would put a part of the model more than a billion meters away.";

// Whether this many more can be made. A number that was used stays taken, so what counts is
// how long the lists are.
inline bool has_room(const Mesh& mesh, std::size_t edges, std::size_t faces)
{
    return edges <= max_edges && mesh.marks().size() <= max_edges - edges &&
           faces <= max_faces && mesh.faces().size() <= max_faces - faces;
}

inline constexpr const char* no_room =
    "That would be more than 4 million faces or 12 million edges.";
inline constexpr const char* too_many_corners =
    "That would make a face with more than 4,096 corners.";

inline std::string in_millimeters(Real meters)
{
    std::ostringstream out;
    out << std::setprecision(3) << meters * 1000.0 << " mm";
    return out.str();
}

// --- Places ---

// Points nearer to a plane than this lie on it: a billionth of the model, whatever its size.
// Far from the middle of its own space, where the doubles are wider apart than that, it is a
// few of their last bits.
inline Real flat_slack(const Mesh& mesh)
{
    const Box box = bounds(mesh);
    Real reach = 0.0;
    for (const Real c : {box.low.x, box.low.y, box.low.z, box.high.x, box.high.y, box.high.z})
    {
        reach = std::max(reach, std::abs(c));
    }
    return std::max(Real{1e-9} * box.size(), Real{0x1p-49} * reach);
}

inline Real angle_between(const Vec3& a, const Vec3& b)
{
    return std::atan2(math::length(math::cross(a, b)), math::dot(a, b));
}

// --- Tools. Each returns a sentence when it can't, and an empty text when it is done ---
//
// These leave the mesh as it was when they refuse:

std::string add_shape(Mesh& mesh, const Step& step); // Box, Cylinder, Ball
std::string pull(Mesh& mesh, const Step& step);
std::string inset(Mesh& mesh, const Step& step);
std::string ring_cut(Mesh& mesh, const Step& step);
std::string plane_cut(Mesh& mesh, const Step& step);
std::string join_points(Mesh& mesh, const Step& step);
std::string bridge(Mesh& mesh, const Step& step);

// Rounds or flattens the given edges, for the tool and the modifier. 1 to max_round_steps
// steps.
std::string round_edges(Mesh& mesh, std::vector<Id> edges, Real width, int steps);

// This one may leave it half cut, so give it a copy. Cuts every face along a plane, or only
// the faces in `only` when it is not empty. Points nearer to the plane than `slack` are put
// on it.
std::string cut_by_plane(Mesh& mesh, const Vec3& point, const Vec3& normal, Real slack,
                         std::span<const Id> only);

// --- Helpers ---

inline Vec3 three(const Step& step, std::size_t at)
{
    return Vec3{step.numbers[at], step.numbers[at + 1], step.numbers[at + 2]};
}

// Every point that a step names, by itself or as an end or a corner, in order and once.
std::vector<Id> chosen_points(const Mesh& mesh, const Step& step);
// The edges of these faces, in order and once.
std::vector<Id> edges_of(const Mesh& mesh, std::span<const Id> faces);
// The loop of points around the hole on the open side of a half-edge. Empty if it has a face.
std::vector<Id> hole_from(const Mesh& mesh, Id half);
} // namespace malloy::model::detail
