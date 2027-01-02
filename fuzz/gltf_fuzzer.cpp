// libFuzzer entry point for malloy_gltf (ADR 0030): models and pictures that came from people
// nobody knows. Build and run it with the recipe in fuzz/parse_scenario_fuzzer.cpp, and add
// -DMALLOY_BUILD_GLTF=ON to its configure line; it is `malloy_gltf_fuzzer` there. Its seeds are
// the files in fuzz/gltf, and it is steered by the words of the text in such a file:
//
//   cmake -E make_directory out/fuzz/gltf_corpus
//   out/fuzz/malloy_gltf_fuzzer out/fuzz/gltf_corpus fuzz/gltf -dict=fuzz/gltf.dict
//         -max_total_time=60 -timeout=10 -artifact_prefix=out/fuzz/
//
// The first byte says what the rest is:
//
//   '0'  a .glb file, as it is;
//   '1'  a picture, as it is and then with the check numbers of its chunks made right, since
//        hardly any damaged picture gets past those;
//   '2'  the text of a model up to the first byte that is 0, and after it the block of numbers.
//        They are put into a .glb that is right from outside, so that the text gets read.
//
// Any other byte counts as one of these. What is promised of each input, and checked on every
// one, is:
//
//   - a file that is refused leaves no model, and says why in one line;
//   - one that opens keeps every promise of the header: how long the lists are, what they
//     point to, that every number is finite, and the limits;
//   - a part that has a mass from its shape can be weighed, and one that has none says why;
//   - a mass that is spread over a surface has a balance point inside the model's box;
//   - a picture has all of its pixels, or a line that says why there are none.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <numeric>
#include <span>
#include <string>
#include <vector>

#include <malloy/gltf/gltf.hpp>

#include "gltf/files.hpp"

namespace
{
using namespace malloy;
using Bytes = std::span<const std::uint8_t>;

// The check of a surface can take a minute for a large one, which a fuzzer has no use for.
constexpr std::size_t weighed_triangles = 3'000;

[[noreturn]] void fail(const char* why)
{
    std::fprintf(stderr, "gltf_fuzzer: %s\n", why);
    __builtin_trap();
}

void check(bool holds, const char* why)
{
    if (!holds)
    {
        fail(why);
    }
}

void check_line(const std::string& text)
{
    check(!text.empty() && text.size() <= 1000 && text.find('\n') == std::string::npos,
          "a sentence is not one short line");
}

template <std::size_t N>
bool finite(const std::array<float, N>& numbers)
{
    return std::all_of(numbers.begin(), numbers.end(), [](float v) { return std::isfinite(v); });
}

template <std::size_t N>
bool share_of_one(const std::array<float, N>& numbers)
{
    return std::all_of(numbers.begin(), numbers.end(),
                       [](float v) { return v >= 0.0F && v <= 1.0F; });
}

bool inside(const math::Vec3& p, const model::Box& box, double room)
{
    return p.x >= box.low.x - room && p.x <= box.high.x + room && p.y >= box.low.y - room &&
           p.y <= box.high.y + room && p.z >= box.low.z - room && p.z <= box.high.z + room;
}

void check_part(const gltf::Model& model, const gltf::Part& part)
{
    check(!part.name.empty() && part.name.size() <= 200 &&
              part.name.find('\n') == std::string::npos,
          "a part has no good name");
    check(!part.triangles.empty(), "a part has no triangle");
    const std::size_t points = part.points.size();
    check(part.normals.size() == points && part.look.size() == part.triangles.size() &&
              (part.spots.empty() || part.spots.size() == points) &&
              (part.colors.empty() || part.colors.size() == points),
          "the lists of a part are not equally long");
    for (const math::Vec3& p : part.points)
    {
        // Nothing that is no number is inside a box.
        check(inside(p, model.box, 0.0), "a point is outside the box");
    }
    for (const std::array<float, 3>& n : part.normals)
    {
        check(std::abs(n[0] * n[0] + n[1] * n[1] + n[2] * n[2] - 1.0F) < 1e-4F,
              "a normal is not of length 1");
    }
    check(std::all_of(part.spots.begin(), part.spots.end(), finite<2>) &&
              std::all_of(part.colors.begin(), part.colors.end(), finite<4>),
          "a number of a point is not finite");
    for (const auto& [a, b, c] : part.triangles)
    {
        check(a < points && b < points && c < points,
              "a triangle has a corner that is not there");
    }
    for (const std::uint32_t look : part.look)
    {
        check(look == gltf::none || look < model.looks.size(), "a look is not there");
    }
}

void check_mass(const gltf::Model& model, const std::vector<std::size_t>& parts)
{
    const gltf::Solid solid = gltf::solid(model, parts);
    check(solid.mesh.is_sound(), "the mesh of a solid is damaged");
    for (const std::string& note : solid.notes)
    {
        check_line(note);
    }
    if (solid.ok())
    {
        check(solid.trouble.mass_known(), "a solid is fine and has trouble");
        const std::array<double, 1> water{1000.0};
        const model::Weight weight = model::weigh(solid.mesh, solid.trouble, water);
        if (weight.known)
        {
            check(weight.total.mass > 0.0 && std::isfinite(weight.total.mass),
                  "a known mass is none");
        }
        else
        {
            check(!(model.box.size() > model::smallest_weighed),
                  "a solid is fine and has no mass");
        }
    }
    else
    {
        check_line(solid.problem);
    }

    const rigid::MassProperties3D spread =
        gltf::spread_over_surface(gltf::loose(model, parts), 7.0);
    if (spread.mass != 0.0)
    {
        check(spread.mass == 7.0, "the mass that was given is another one");
        const double size = model.box.size();
        check(inside(spread.center_of_mass, model.box, 1e-6 * size + 1e-300),
              "the balance point is outside the model");
        const math::Vec3 own = spread.inertia;
        check(std::isfinite(own.x + own.y + own.z), "a turning inertia is not finite");
        // Of something smaller than an atom only the rounding is left.
        check(!(size > model::smallest_weighed) ||
                  std::min({own.x, own.y, own.z}) >= -1e-6 * 7.0 * size * size,
              "a turning inertia is below 0");
    }
}

void check_picture(Bytes bytes)
{
    const gltf::Pixels pixels = gltf::unpack(bytes);
    if (!pixels.ok())
    {
        check_line(pixels.problem);
        check(pixels.rgba.empty(), "a picture that was refused left something");
        return;
    }
    check(pixels.width >= 1 && pixels.width <= gltf::max_picture_side && pixels.height >= 1 &&
              pixels.height <= gltf::max_picture_side &&
              pixels.rgba.size() == std::size_t{4} * pixels.width * pixels.height,
          "a picture has not all of its pixels");
}

void check_model(Bytes file)
{
    gltf::Read read = gltf::read(file);
    gltf::Model& model = read.model;
    if (!read.ok())
    {
        check_line(read.problem);
        check(model.parts.empty() && model.looks.empty() && model.pictures.empty(),
              "a file that was refused left something");
        return;
    }
    for (const std::string& note : read.notes)
    {
        check_line(note);
    }
    check(!model.parts.empty() && model.parts.size() <= gltf::max_parts &&
              model.looks.size() <= gltf::max_looks &&
              model.pictures.size() <= gltf::max_pictures &&
              model.points() <= 3 * gltf::max_triangles &&
              model.triangles() <= gltf::max_triangles,
          "a model is past the limits");
    check(model.copyright.size() <= 2'000 && model.made_by.size() <= 2'000,
          "a text of the file is too long");
    check(std::isfinite(model.box.size()) &&
              inside(model.box.low, {{-1e9, -1e9, -1e9}, {1e9, 1e9, 1e9}}, 0.0) &&
              inside(model.box.high, {{-1e9, -1e9, -1e9}, {1e9, 1e9, 1e9}}, 0.0),
          "a model is too large");
    for (const gltf::Part& part : model.parts)
    {
        check_part(model, part);
    }
    for (const gltf::Look& look : model.looks)
    {
        check(share_of_one(look.color) && share_of_one(look.glow) &&
                  share_of_one(std::array{look.metal, look.rough}),
              "a number of a look is not from 0 to 1");
        check(look.picture == gltf::none || look.picture < model.pictures.size(),
              "a picture is not there");
    }
    for (const gltf::Picture& picture : model.pictures)
    {
        check_picture(picture.bytes);
    }

    if (model.triangles() <= weighed_triangles)
    {
        std::vector<std::size_t> all(model.parts.size());
        std::iota(all.begin(), all.end(), std::size_t{0});
        check_mass(model, {0});
        check_mass(model, all);
    }

    const gltf::SizeQuestion question = gltf::ask_about_size(model.box);
    if (!question.text.empty())
    {
        check_line(question.text);
        // Something tiny that is very far out can't be made larger.
        if (const std::string why = gltf::resize(model, question.factor); !why.empty())
        {
            check_line(why);
        }
        for (const gltf::Part& part : model.parts)
        {
            check_part(model, part);
        }
    }
}

// Each chunk of a PNG is its length, its name, its bytes and a check number over the last two.
std::vector<std::uint8_t> with_right_checks(Bytes picture)
{
    std::vector<std::uint8_t> out(picture.begin(), picture.end());
    for (std::size_t at = 8; out.size() >= 12 && at <= out.size() - 12;)
    {
        const std::size_t length = std::size_t{out[at]} << 24U | std::size_t{out[at + 1]} << 16U |
                                   std::size_t{out[at + 2]} << 8U | std::size_t{out[at + 3]};
        if (length > out.size() - at - 12)
        {
            break;
        }
        gltf_test::Bytes right;
        gltf_test::put32_big(right, gltf_test::crc(Bytes{out}.subspan(at + 4, length + 4)));
        std::copy(right.begin(), right.end(),
                  out.begin() + static_cast<std::ptrdiff_t>(at + 8 + length));
        at += length + 12;
    }
    return out;
}
} // namespace

extern "C" int LLVMFuzzerTestOneInput(const std::uint8_t* data, std::size_t size)
{
    if (size == 0 || size > 20'000)
    {
        return -1;
    }
    const Bytes rest{data + 1, size - 1};
    switch (data[0] % 3)
    {
    case '0' % 3:
        check_model(rest);
        break;
    case '1' % 3:
        check_picture(rest);
        check_picture(with_right_checks(rest));
        break;
    default:
    {
        const auto end = std::find(rest.begin(), rest.end(), std::uint8_t{0});
        gltf_test::File file;
        if (end != rest.end())
        {
            file.block.assign(end + 1, rest.end());
        }
        check_model(file.glb(std::string(rest.begin(), end)));
        break;
    }
    }
    return 0;
}
