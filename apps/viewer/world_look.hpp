#pragma once

#include <memory>

#include "window.hpp"
#include "world_picture.hpp"

// The full look of a world, drawn with OpenGL 3.3 through raylib's low-level layer
// (the plain one is present() itself, in window.cpp). Used by window.cpp alone;
// no raylib type is named here.
namespace viewer
{
class WorldLook
{
public:
    WorldLook();
    ~WorldLook();
    WorldLook(const WorldLook&) = delete;
    WorldLook& operator=(const WorldLook&) = delete;

    // Call once there is a window. False when this computer cannot draw the full
    // look: a shader or a picture to draw into was refused. Nothing is then left
    // behind, and draw() may not be called.
    bool start();

    // Whether it can draw this kind of world. What a road needs of its own is made when
    // the first one is asked about, and a computer that refuses it still has the rest.
    bool can_draw(Place place);

    // Draws into the part of the window the world has, over what is there, and
    // leaves the drawing state as the interface expects to find it. `resolution`
    // is the size of the picture against the size it is shown at. False when the
    // pictures to draw into cannot be made at this size; nothing is drawn then.
    bool draw(const WorldPicture& picture, const Viewport& viewport, float resolution);

private:
    struct State;
    std::unique_ptr<State> state_;
};
} // namespace viewer
