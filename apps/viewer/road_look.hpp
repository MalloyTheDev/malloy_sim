#pragma once

#include <cstdint>
#include <vector>

#include "gl_parts.hpp"

// A road by day, the part of the full look that draws the land, the road and its cars. Used by
// world_look.cpp, which gives it a target to draw into and finishes the picture.
namespace viewer
{
class RoadLook
{
public:
    // False when a program is refused. Nothing is then left behind by unload().
    bool start();
    void unload();

    // Into the map of shadows, with the program for depths. Returns what takes a place to
    // a place in the map.
    Matrix draw_shadows(const WorldPicture& picture, const View& view, const Shading& depth,
                        Material& material);
    // Into the picture, over everything.
    void draw(const WorldPicture& picture, const View& view, const Matrix& light_matrix,
              unsigned int shadow_map, unsigned int whole, Material& material);

private:
    struct Piece
    {
        const Mesh* mesh{nullptr};
        Matrix at{};
        int surface{0};
        Vector3 tint{};
    };
    void take(const Land& land);
    std::vector<Piece> pieces(const WorldPicture& picture, const View& view) const;
    void drop_land();

    Shading sky_;
    Shading outdoors_;
    Mesh car_{};
    Mesh wheel_{};
    Mesh crown_{};
    Mesh far_crown_{};
    Mesh trunk_{};
    Mesh ground_{};
    Mesh road_{};
    Mesh fittings_{};
    std::uint64_t made_{0}; // of the land that is on the graphics card
};
} // namespace viewer
