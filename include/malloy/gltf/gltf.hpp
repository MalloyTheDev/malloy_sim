#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <vector>

#include <malloy/math/vec3.hpp>
#include <malloy/model/check.hpp>
#include <malloy/model/mesh.hpp>
#include <malloy/model/tidy.hpp>
#include <malloy/rigid/mass_properties3d.hpp>

// Models that were made in another program, in the one-file form of glTF 2.0 (.glb).
//
// A file is a stranger's. Nothing in it is believed until it was checked, no other file is
// opened for it, and each refusal is a sentence or two for the person who picked it. This is the
// only library that has the outside code that reads such files: tinygltf for the file and
// Wuffs for its pictures (ADR 0030). No header shows either of them.
//
// Nothing here is a part of a run. read(), solid() and unpack() say so when memory runs out, and
// the other functions then throw std::bad_alloc.
namespace malloy::gltf
{
using math::Real;
using math::Vec3;

// What a file may hold at most. Counts are asked about before any memory is taken for them,
// and a mesh that is in the model ten times counts ten times.
inline constexpr std::size_t max_bytes = std::size_t{256} << 20U;
inline constexpr std::size_t max_triangles = 2'000'000; // and three times as many points
inline constexpr std::size_t max_parts = 10'000;
inline constexpr std::size_t max_looks = 10'000;
inline constexpr std::size_t max_pictures = 1'000;
inline constexpr std::uint32_t max_picture_side = 4096; // pixels

// No look, or no picture.
inline constexpr std::uint32_t none = 0xffffffff;

// How a surface looks, which says nothing of what it is made of or weighs. Colors are linear,
// from 0 to 1.
struct Look
{
    std::string name; // as in the file, made plain. May be empty
    std::array<float, 4> color{1.0F, 1.0F, 1.0F, 1.0F}; // and how solid it is
    std::array<float, 3> glow{0.0F, 0.0F, 0.0F};
    // Where the file has a picture of what glows or of what is metal, the glow or the metal is 0
    // here, since those pictures are not read.
    float metal{1.0F};
    float rough{1.0F};
    std::uint32_t picture{none}; // place in Model::pictures, multiplied with the color
    bool both_sides{false};      // the back of a face is drawn too
    bool see_through{false};     // by the fourth number of the color
    float cut{0.0F};             // where that is below this, there is nothing at all
};

// A picture as it is in the file, still packed.
struct Picture
{
    std::string name;
    std::vector<std::uint8_t> bytes; // empty when the file only points to it
};

// One object of the file with the triangles to draw: what has a name there and a place.
struct Part
{
    std::string name; // never empty: "Part 3" when the file has none
    // In meters with z up, where they are in the whole model. Where a surface has a hard edge
    // or another look, there are several points at one place.
    std::vector<Vec3> points;
    std::vector<std::array<float, 3>> normals; // one for each point, of length 1
    // One for each point, or none at all.
    std::vector<std::array<float, 2>> spots;  // on the picture, 0 0 at its upper left
    std::vector<std::array<float, 4>> colors; // multiplied with that of the look
    // Counter-clockwise from outside.
    std::vector<std::array<std::uint32_t, 3>> triangles;
    std::vector<std::uint32_t> look; // one for each triangle: place in Model::looks, or none
};

struct Model
{
    std::vector<Part> parts; // at least one, and each has a triangle
    std::vector<Look> looks;
    std::vector<Picture> pictures;
    std::string made_by;   // the program that wrote the file
    std::string copyright; // what the file says of it, to keep with the model. Up to 2,000 bytes
    model::Box box;        // around all parts, m

    std::size_t points() const;
    std::size_t triangles() const;
};

struct Read
{
    Model model;
    std::string problem;            // why there is no model, else empty
    std::vector<std::string> notes; // what was left out, a sentence each

    bool ok() const { return problem.empty(); }
};

Read read(std::span<const std::uint8_t> file);

// A file is always in meters. When the longest side makes that unlikely, the question to ask,
// with the factor that a yes stands for. Empty for the size of most things.
struct SizeQuestion
{
    std::string text;
    Real factor{1.0};
};
SizeQuestion ask_about_size(const model::Box& box);

// Everything larger or smaller, from the middle of the file's own axes. Empty when done, or a
// sentence when the factor is no number above 0 or the model would be too large or too small.
std::string resize(Model& model, Real factor);

// --- What it weighs ---

// The loose faces of some parts, for model::tidy(). A look is the material there, up to 255,
// and the looks above that are 0.
model::Loose loose(const Model& model, std::span<const std::size_t> parts);

// A part, or some of them as one body, as a solid.
struct Solid
{
    model::Mesh mesh; // triangles with shared points. Empty when none could be made
    // What is wrong with it: of an open surface only its open edges, and nothing at all when the
    // check took too long. So ask ok(), and not this, whether it has a mass.
    model::Trouble trouble;
    std::string problem; // why it has no mass from its shape, else empty
    std::vector<std::string> notes;
    bool turned{false}; // some faces pointed inward and were turned

    bool ok() const { return problem.empty(); }
};

Solid solid(const Model& model, std::span<const std::size_t> parts);

// The balance point and the turning inertia of `mass` kg spread evenly over the surface. It is
// a guess for a model that is only a skin, such as a car, whose mass the person types. Works
// for an open surface. A zero mass when the mass is none or there is no surface.
rigid::MassProperties3D spread_over_surface(const model::Loose& faces, Real mass);

// --- Pictures ---

struct Pixels
{
    std::uint32_t width{0};
    std::uint32_t height{0};
    std::vector<std::uint8_t> rgba; // 4 bytes for each pixel, the upper row first
    std::string problem;            // why there are none, else empty

    bool ok() const { return problem.empty(); }
};

// Reads PNG. Where the file names one color as see-through, those pixels are 0 in all four
// numbers. Another kind, JPEG among them, is a problem with a sentence, and the model is
// then drawn in its color alone.
Pixels unpack(std::span<const std::uint8_t> picture);
} // namespace malloy::gltf
