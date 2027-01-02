#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <span>
#include <string>
#include <utility>
#include <vector>

#include <malloy/model/mesh.hpp>
#include <malloy/rigid/mass_properties3d.hpp>

// What a model weighs, and whether that number can be believed.
namespace malloy::model
{
// Flat triangles with shared points, and the face that each one came from. Those of one face
// follow each other.
struct Triangles
{
    std::vector<Vec3> points;
    std::vector<rigid::MeshTriangle> triangles;
    std::vector<Id> face;
};

Triangles triangulate(const Mesh& mesh);

// The triangles of one polygon by the places of its corners, also when it is not convex.
// `normal` is the side they face. None for fewer than three corners.
std::vector<std::array<std::uint32_t, 3>> triangulate(std::span<const Vec3> corners,
                                                      const Vec3& normal);

// How much a search has looked at: boxes, and triangles in them. It gives up at `most`. A step
// takes about a hundred-millionth of a second.
struct Steps
{
    std::uint64_t most{std::numeric_limits<std::uint64_t>::max()};
    std::uint64_t done{0};

    bool too_many() const { return done >= most; }
};

// A tree of boxes over triangles. A search that gives up has no answer, so ask `steps` before
// believing one.
class Tree
{
public:
    explicit Tree(const Triangles& all);

    // How many times the surface goes round a point, counted along a line: 1 inside, 0
    // outside. Only for a closed surface. Nothing for a point that lies on it.
    std::optional<int> winding(const Vec3& point, Steps& steps) const;
    std::optional<int> winding(const Vec3& point) const;

    Real distance(const Vec3& point) const; // to the surface, infinity when there is none

    struct Meetings
    {
        // Pairs of triangles that pass through each other, lower number first.
        std::vector<std::pair<std::uint32_t, std::uint32_t>> crossing;
        // 1 for every triangle that may touch one it shares less than an edge with, also
        // where they cross by no more than rounding.
        std::vector<std::uint8_t> touching;
    };
    // The search stops soon after `limit` crossings. `touching` is then not complete.
    Meetings meetings(std::size_t limit, Steps& steps) const;
    Meetings meetings(std::size_t limit) const;

private:
    struct Branch
    {
        Box box{};
        std::uint32_t first{0}; // triangle, or child when count is 0
        std::uint32_t count{0}; // of triangles
    };
    void split(std::uint32_t at, std::uint32_t first, std::uint32_t count);

    std::vector<std::array<Vec3, 3>> corners_;
    std::vector<std::array<std::size_t, 3>> index_;
    std::vector<std::uint8_t> folds_; // which sides are folds inside one face, one bit each
    std::vector<std::uint32_t> number_;
    std::vector<Branch> branches_;
};

// An open model has no inside, so `inside_out`, `hidden`, `doubled`, `too_fine` and `pieces` are
// not worked out for it.
struct Trouble
{
    std::vector<Id> open_edges;              // with a face on one side only
    std::vector<std::pair<Id, Id>> crossing; // faces that go through each other
    std::vector<Id> through_itself;          // bent faces whose own triangles cross
    std::vector<Id> inside_out;              // faces with the solid on their outer side
    std::vector<Id> hidden;                  // walls with solid on both sides
    std::vector<Id> doubled; // faces inside another piece, whose space would count twice
    std::vector<Id> too_fine; // of pieces with sides too small to be asked about
    std::vector<Id> bent;    // faces far from flat, so that where they fold changes the mass
    std::size_t pieces{0};   // that don't hang together, but move as one body

    bool mass_known() const
    {
        return open_edges.empty() && crossing.empty() && through_itself.empty() &&
               inside_out.empty() && doubled.empty() && too_fine.empty();
    }
    std::string sentence() const; // for a person, empty without trouble. Not about `bent`
};

Trouble look_for_trouble(const Mesh& mesh);

// The same, or nothing when it would take more steps. For a model from a file: a good one of a
// million triangles takes about a thousand million, and faces that all lie in one place could
// take days.
std::optional<Trouble> look_for_trouble(const Mesh& mesh, std::uint64_t most_steps);

// The number of the piece that each face hangs together with, none for a face that is gone.
std::vector<Id> pieces_of(const Mesh& mesh, std::size_t& count);

struct Weight
{
    bool known{false};
    std::string reason; // when it is not known. The numbers below are then not to be used
    rigid::MassProperties3D total;
    std::vector<std::pair<std::uint8_t, Real>> by_material; // kg, lower material first
    Real volume{0.0};                                       // of the solid, m^3
};

// The longest side that a model needs to be weighed, m. Smaller than atoms.
inline constexpr Real smallest_weighed{1e-12};

// The whole solid in the main material. With a wall from Hollow, each piece of wall is of
// the material of its face, and what is painted on a solid is only its look. A face of
// material 0 is of the main one.
//
// `trouble` is what look_for_trouble() said of this same mesh, which has to be larger than
// smallest_weighed. `densities` are in kg/m^3, the
// one for material m at place m. The mass is not known when one that is needed is missing,
// not finite, or not above 0.
Weight weigh(const Mesh& mesh, const Trouble& trouble, std::span<const Real> densities,
             std::uint8_t main = 0);

// How even a wall from Hollow is: the distance from each corner of the inside to the outside.
struct Wall
{
    Real thinnest{0.0};
    Real thickest{0.0};
    // The share of the inside's area whose corners are all within a tenth of what was asked.
    Real even{0.0};
};

Wall wall_of(const Mesh& mesh, Real asked); // all 0 for a mesh without a wall
} // namespace malloy::model
