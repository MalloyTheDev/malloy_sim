#pragma once

#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <vector>

#include <malloy/math/vec3.hpp>

namespace malloy::model
{
using math::Real;
using math::Vec3;

// The number of a point, an edge, a half-edge or a face: its place in a list. A number is
// never used again, and the lists only grow while a mesh is edited.
using Id = std::uint32_t;
inline constexpr Id none{0xffffffff};

// What no step, modifier or import may go past. Each one refuses first and changes nothing.
// What was deleted counts too, since its place stays taken. At the limit one mesh takes about
// 0.6 GB, and looking for trouble in it about four times as much.
inline constexpr std::size_t max_faces{4'000'000};
inline constexpr std::size_t max_edges{12'000'000};
// On one face. Cutting a face into triangles takes the square of this many steps or more.
// Tools that add corners to the faces beside them (the cuts, Pull and Inset) may go past.
inline constexpr std::size_t max_corners{4096};
// The largest typed number, and the largest coordinate, m.
inline constexpr Real max_number{1e9};

enum class RoundMark : std::uint8_t
{
    ByAngle,
    Always,
    Never
};

// What a person said about one edge.
struct Mark
{
    RoundMark round{RoundMark::ByAngle}; // under Round edges
    bool sharp{false};                   // stays sharp under Smooth

    friend bool operator==(const Mark&, const Mark&) = default;
};

struct Half
{
    Id point{none}; // where it starts
    Id next{none};  // along the face, none where there is no face
    Id prev{none};
    Id face{none};
    Id beside{none}; // the next half-edge that starts at the same point, in no special order
    Id beside_back{none};

    friend bool operator==(const Half&, const Half&) = default;
};

struct Point
{
    Vec3 at{};
    Id first{none}; // one half-edge that starts here
    bool alive{false};

    friend bool operator==(const Point& a, const Point& b)
    {
        return a.at.x == b.at.x && a.at.y == b.at.y && a.at.z == b.at.z && a.first == b.first &&
               a.alive == b.alive;
    }
};

struct Face
{
    Id half{none};
    Id partner{none}; // Hollow: the face on the other side of the wall
    std::uint32_t corners{0};
    std::uint8_t material{0}; // 0 is the main material
    bool rim{false};          // Hollow: joins the two sides at an open edge
    bool alive{false};

    friend bool operator==(const Face&, const Face&) = default;
};

// A mesh that a person can edit. A face has any number of corners, counter-clockwise from
// outside. An edge is two half-edges that run in opposite directions, each on the face to
// its left, so an edge knows both of its faces and a walk around a point costs a few steps
// (Botsch, Steinberg, Bischoff and Kobbelt 2002, "OpenMesh"). Edge e is the half-edges 2e
// and 2e + 1.
//
// Everything is walked in the order of the numbers, so the same steps give the same mesh.
//
// The members below take numbers that are there and alive. apply() is what judges a step
// that came from a person or a file.
class Mesh
{
public:
    Id add_point(const Vec3& at);

    // False when there are fewer than three corners, a corner repeats, a point is gone, or an
    // edge already has a face on that side.
    bool can_add(std::span<const Id> ring) const;
    Id add_face(std::span<const Id> ring, std::uint8_t material = 0); // none when it can't
    void remove_face(Id face); // with the edges and points that nobody uses then

    // To give faces new corners and keep their numbers: detach all of them, attach all of
    // them, then tidy their old edges. Edges between the two calls keep their marks.
    void detach(Id face);
    bool attach(Id face, std::span<const Id> ring);
    void tidy(std::span<const Id> edges);

    // The new point. `edge` keeps the part at its start.
    Id split_edge(Id edge, Real along);
    // The new edge, or none. `face` keeps the part from `from` to `to`.
    Id split_face(Id face, Id from, Id to);

    static Id twin(Id half) { return half ^ 1U; }
    static Id edge_of(Id half) { return half >> 1U; }

    Id find(Id from, Id to) const; // the half-edge, or none
    bool point_alive(Id point) const { return point < points_.size() && points_[point].alive; }
    bool edge_alive(Id edge) const
    {
        return edge < marks_.size() && halves_[2 * edge].point != none;
    }
    bool face_alive(Id face) const { return face < faces_.size() && faces_[face].alive; }

    std::vector<Id> corners(Id face) const;
    std::vector<Id> loop(Id face) const; // its half-edges
    // The half-edges that start at a point, counter-clockwise from outside. At an open edge
    // it starts at the clockwise end. Empty when the point joins two separate fans.
    std::vector<Id> around(Id point) const;
    std::vector<Id> edges_at(Id point) const;

    Vec3 normal(Id face) const;      // unit, from all corners. Zero for a face without an area
    Vec3 area_normal(Id face) const; // as long as the face is large, m^2
    Vec3 middle(Id face) const;      // mean of the corners

    const std::vector<Point>& points() const { return points_; }
    const std::vector<Half>& halves() const { return halves_; }
    const std::vector<Face>& faces() const { return faces_; }
    const std::vector<Mark>& marks() const { return marks_; } // one per edge
    Vec3 at(Id point) const { return points_[point].at; }

    void move(Id point, const Vec3& to) { points_[point].at = to; }
    void set_mark(Id edge, Mark mark) { marks_[edge] = mark; }
    void set_material(Id face, std::uint8_t material) { faces_[face].material = material; }
    // Hollow made walls in it. That stays so when they are changed and no longer have partners.
    bool hollow() const { return hollow_; }
    void set_hollow() { hollow_ = true; }
    void set_partner(Id a, Id b); // and hollow
    void set_rim(Id face) { faces_[face].rim = true; }

    // Of what is alive.
    std::size_t face_count() const { return face_count_; }
    std::size_t point_count() const { return point_count_; }
    std::size_t edge_count() const { return edge_count_; }

    // Every rule the structure has to keep. Empty when all hold, else the first that does not.
    std::string broken_rule() const;
    bool is_sound() const { return broken_rule().empty(); }

    void reserve(std::size_t points, std::size_t edges, std::size_t faces);

    // The same numbers, the same places and the same marks.
    friend bool operator==(const Mesh&, const Mesh&) = default;

private:
    Id make_edge(Id from, Id to);
    void drop_edge(Id edge);
    void part(Id face); // from its partner: the wall between them is no longer one block
    void link(Id half);
    void unlink(Id half);

    std::vector<Point> points_;
    std::vector<Half> halves_;
    std::vector<Mark> marks_;
    std::vector<Face> faces_;
    std::size_t face_count_{0};
    std::size_t point_count_{0};
    std::size_t edge_count_{0};
    bool hollow_{false};
};

struct Box
{
    Vec3 low{};
    Vec3 high{};

    Real size() const; // the longest side
};

Box bounds(const Mesh& mesh); // all 0 for a mesh without points
} // namespace malloy::model
