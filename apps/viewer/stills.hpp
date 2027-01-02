#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>

#include <malloy/scene/timeline.hpp>
#include <malloy/scene/worlds.hpp>

#include "land.hpp"
#include "picture.hpp"
#include "world_picture.hpp"

// Small pictures of scenes, for the tiles of the interface (docs/12, section 8). Each is made
// once, in the look that the world itself has, and is no part of any run.
namespace viewer
{
Place place_of(const malloy::scene::Worlds& worlds);

// What one shows besides the scene.
struct StillLook
{
    std::optional<Surface> surface; // of every body in space
    std::optional<std::size_t> paint; // of the cars, or each in its turn
    double turn{0.0};               // from where a run is first looked at, in radians
    double raise{0.0};
    double nearer{0.0};             // steps of the wheel
};

class Stills
{
public:
    // Draws one in a corner of the window, where the next frame covers it, and returns the
    // number the interface shows it by. 0 when it could not be made. Call it before present().
    std::uint64_t draw(const malloy::scene::Timeline& run, const StillLook& look, int width,
                       int height, Detail detail);

private:
    Landscape landscape_;
    Painter painter_;
    DrawList list_;
};
} // namespace viewer
