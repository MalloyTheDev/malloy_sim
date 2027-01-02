#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include <malloy/model/mesh.hpp>

// From loose faces to a mesh that can be edited.
namespace malloy::model
{
// Loose faces, as a file or a damaged model has them.
struct Loose
{
    std::vector<Vec3> points;
    std::vector<std::vector<std::uint32_t>> faces; // places in `points`
    std::vector<std::uint8_t> material;            // one per face, or empty for all 0
};

// Without marks, and the walls of Hollow as plain faces: their materials are then only a look.
Loose to_loose(const Mesh& mesh);

struct Tidied
{
    Mesh mesh;
    std::string problem; // why the whole of it was refused, and the mesh is empty. Else empty
    std::size_t joined_points{0};
    std::size_t dropped_faces{0}; // without an area, twice, or with a corner that is no place
    std::size_t turned_faces{0};
    std::size_t turned_pieces{0};
    std::size_t crowded_edges{0}; // with three or more faces
    std::size_t loose_faces{0};   // that got points of their own

    bool ok() const { return problem.empty(); }
};

// Joins points no further apart than `reach`, m, drops faces that are none, and with `turn`
// turns faces so that neighbors agree and the outside is outside. An edge with three or more
// faces can't be kept, so the faces that come last there get points of their own.
//
// Turning makes every piece a solid, also one that is the hollow inside of another. So leave
// it out for a file whose faces are known to be right.
Tidied tidy(const Loose& loose, Real reach, bool turn = true);

// Faces of one material that lie in one plane, by this many degrees from 0 to 180, and share
// an edge become one face, where the outline of them all is one simple loop. Returns how many
// faces went away.
std::size_t merge_flat(Mesh& mesh, Real degrees);
} // namespace malloy::model
