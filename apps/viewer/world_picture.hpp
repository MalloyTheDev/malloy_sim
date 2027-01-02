#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <map>
#include <optional>
#include <vector>

#include <malloy/scene/scene.hpp>
#include <malloy/view3d/view3d.hpp>

#include "land.hpp"
#include "picture.hpp"
#include "window.hpp"

// The full look of a world (docs/12, section 11), as plain data: a sky, a light,
// a floor, balls, blocks and lines, each with the surface it is given. It is made
// from the same frame as the simple picture, and places everything where the
// render model has it. What is chosen here is only how things look.
//
// Lengths are in units of the scene's radius and measured from the camera's
// target, so float keeps its precision and one set of shader constants suits an
// atom and a solar system alike.
namespace viewer
{
struct Float3
{
    float x{0.0F};
    float y{0.0F};
    float z{0.0F};
};

// A rotation, scalar part first, as math::Quat has it.
struct Float4
{
    float w{1.0F};
    float x{0.0F};
    float y{0.0F};
    float z{0.0F};
};

enum class Place
{
    Space,    // stars all round, and light from the star in the scene if it has one
    Workshop, // a plain room with a light from above
    Road,     // a road through hills by day
};

// What a ball is made of. The kinds of world are for bodies that are points, whose
// looks the simulation says nothing about.
enum class Surface
{
    Plain,
    Striped, // shows that it turns
    Rock,
    Ocean,
    Giant,
    Star,
    Desert,
    Ice,
    Cloud,
};
inline constexpr std::size_t surface_count = 9;

struct Ball
{
    Float3 at{};
    float radius{0.0F};
    Float4 turn{};
    Surface surface{Surface::Plain};
    Rgb color{};
    bool ring{false};
};

struct Block
{
    Float3 at{};
    Float3 half{};
    Float4 turn{};
    Rgb color{};
    bool wood{true};
};

// A round bar, from -half to half along its own z axis.
struct Bar
{
    enum class Stuff
    {
        Solid,
        Cone,  // as wide as `radius` at the one end, and a point at the other
        Water, // which one sees into
        Glass, // open at both ends
    };
    Float3 at{};
    float radius{0.0F};
    float half{0.0F};
    Float4 turn{};
    Rgb color{};
    Stuff stuff{Stuff::Solid};
};

// A plane that things rest on, seen from the side they are on. It ends where
// another floor is above it, and at `reach` from the middle of the scene, or at
// the horizon when that is zero.
struct Floor
{
    Float3 normal{0.0F, 0.0F, 1.0F};
    float offset{0.0F}; // dot(normal, p) on the plane
    Float3 u{1.0F, 0.0F, 0.0F};
    Float3 v{0.0F, 1.0F, 0.0F};
    // Where the target is between two lines of the grid, along u and along v.
    float u_offset{0.0F};
    float v_offset{0.0F};
    float reach{0.0F};
    bool solid{true}; // without a floor to rest on there are only faint lines
};
inline constexpr std::size_t most_floors = 8; // drawn with the full look

// A line of even width on screen, which may fade along its way.
struct Ribbon
{
    struct Part
    {
        Float3 at{};
        float strength{1.0F};
    };
    Rgb color{};
    float pixels{2.0F};
    std::vector<Part> parts;
};

// A car on its wheels (land.hpp).
struct Car
{
    Float3 at{}; // on the road, under its middle
    Float4 turn{};
    float rolled{0.0F}; // the turn of its wheels, in radians
    Rgb color{};
};

struct WorldPicture
{
    Place place{Place::Workshop};
    CameraSetup camera{}; // in the units above
    Float3 middle{};      // of the scene
    Float3 to_light{0.0F, 0.0F, 1.0F};
    std::optional<Float3> star; // where the light comes from, in front of the eye or not
    float grid{0.1F};           // between two heavy lines
    std::vector<Floor> floors;
    std::vector<Ball> balls;
    std::vector<Block> blocks;
    std::vector<Bar> bars; // what one can see through is at the end, in the order to draw it in
    std::vector<Ribbon> ribbons;

    // At a road only.
    const Land* land{nullptr};
    Float3 land_at{}; // its base
    float meter{1.0F};
    std::vector<Car> cars;
};

// What one picture shows besides the frame.
struct WorldChoices
{
    Place place{Place::Workshop};
    malloy::view3d::Bounds bounds{};  // of the scene
    TrailList trails; // none where they are not wanted
    double scale{1.0};               // window pixels per logical pixel
    // The bodies' lasting numbers, by their places in the frame. Each keeps its look when
    // one before it is taken away. Without them they are 1, 2, 3.
    std::vector<malloy::scene::Id> ids;
    // The looks of WorldLooks. Without them they are world_surfaces().
    std::vector<Surface> surfaces;
    malloy::scenario::Units units{malloy::scenario::Units::None};
    const Land* land{nullptr};              // at a road
    const malloy::cars::CarWorld* cars{nullptr};
    std::vector<std::size_t> turns; // which of the paints each car has
};

WorldPicture world_picture(const malloy::view3d::Frame& frame, const Look& look,
                           const WorldChoices& choices);

// The frame without the planes that the full look leaves out: one seen from behind,
// and any after the first `most_floors`. What is not drawn cannot be clicked.
malloy::view3d::Frame without_unseen_planes(malloy::view3d::Frame frame,
                                            const malloy::math::Vec3& eye);

// The look of each point of a frame that stands for a mass, by its body: the
// heaviest is a star when it outweighs every other at least twenty times, but for
// up to three that are about as heavy and stars as well, small
// ones are rocks, and the rest take turns in the order of the list. Where a star has worlds
// as light beside it as the Earth is beside the Sun, each has the look of the planet of ours
// that is about as heavy. Where masses are in kilograms that is so for every body, and a star
// is one that is heavy enough to shine.
std::vector<Surface> world_surfaces(
    const malloy::view3d::Frame& frame, const std::vector<malloy::scene::Id>& ids = {},
    malloy::scenario::Units units = malloy::scenario::Units::None);

// Those looks as a scene goes on. They are chosen by what a body weighs beside the others,
// so a change of one would give the rest another look. Each keeps its own until its mass is
// changed, and a star is one whenever nothing is heavier.
class WorldLooks
{
public:
    void begin(const malloy::view3d::Frame& frame, const std::vector<malloy::scene::Id>& ids,
               malloy::scenario::Units units = malloy::scenario::Units::None);
    // What a body that is about to be there looks like.
    void give(malloy::scene::Id id, Surface surface) { given_[id] = surface; }
    // Something was changed.
    void update(const malloy::view3d::Frame& frame, const std::vector<malloy::scene::Id>& ids);
    const std::vector<Surface>& surfaces() const { return surfaces_; } // by body

private:
    struct Known
    {
        malloy::view3d::Real weight{0.0};
        Surface surface{Surface::Rock};
        bool star{false}; // when nothing is heavier
    };
    malloy::scenario::Units units_{malloy::scenario::Units::None};
    std::map<malloy::scene::Id, Known> known_;
    std::map<malloy::scene::Id, Surface> given_;
    std::vector<Surface> surfaces_;
};
Rgb surface_color(Surface surface); // of its trail, and wherever it is named

// How much to draw, when the computer does not keep up: the full look, the full
// look at a lower resolution, and the simple picture. It only ever steps down by
// itself, after twenty pictures in a row that took too long on average, so the
// look does not go back and forth.
enum class Detail
{
    Full,
    Low,
    Simple,
};

class DetailChooser
{
public:
    // After each picture, with the seconds that drawing it took. One very long
    // picture says nothing about the next: the window was moved or hidden.
    void note(double seconds);
    Detail detail() const { return detail_; }
    void reset(Detail detail);

private:
    static constexpr int pictures = 20;
    static constexpr double too_long = 0.045;
    static constexpr double most_counted = 0.25;

    Detail detail_{Detail::Full};
    int seen_{-5}; // the first pictures make things that the later ones reuse
    double seconds_{0.0};
};
} // namespace viewer
