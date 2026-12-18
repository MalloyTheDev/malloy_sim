#pragma once

#include <cstddef>
#include <vector>

#include <malloy/math/quat.hpp>
#include <malloy/math/vec3.hpp>
#include <malloy/rigid/rigid_body3d.hpp>

namespace malloy::rigid
{
// One solid uniform sphere, a part of a compound body. Its own density, so a
// body can be made of parts of different materials, a dense core inside a
// lighter shell.
struct SolidSphere
{
    math::Vec3 center{};
    math::Real radius{0.0};
    math::Real density{1.0};
};

// One solid uniform box, the second mass primitive (M26). Centred at `center`,
// with half-widths `half_extents` along its OWN axes, turned by `orientation`.
// Unlike a sphere, a box has three distinct principal moments and a definite
// orientation, so a single tilted box already gives an inertia tensor that is
// not diagonal in the lab frame.
struct SolidBox
{
    math::Vec3 center{};
    math::Vec3 half_extents{}; // half the width along each of the box's own axes
    math::Quat orientation{};  // the box frame in the lab frame
    math::Real density{1.0};
};

// One triangle of a mesh: three indices into the vertex list, wound
// counter-clockwise as seen from OUTSIDE, so the face normal (v1-v0) x (v2-v0)
// points out of the solid. Winding is what carries the sign in the volume
// integral, so a mesh wound the wrong way describes negative volume and is
// rejected rather than silently giving a body inside out.
struct MeshTriangle
{
    std::size_t v0{};
    std::size_t v1{};
    std::size_t v2{};
};

// A solid uniform body bounded by a closed, outward-wound triangle mesh (M26's
// third mass primitive, and the general one: the sphere and the box are shapes
// this could also describe). Its mass properties are the volume integrals over
// the enclosed solid, computed as a signed sum of tetrahedra spanned from a
// point of the mesh's own (the mean of its vertices) to each triangle, so
// neither the world origin nor that point needs to be inside the mesh or at the
// centre of mass, and the precision depends on the mesh's size, not on how far
// it sits from the origin (issue #45).
struct SolidMesh
{
    std::vector<math::Vec3> vertices;
    std::vector<MeshTriangle> triangles;
    math::Real density{1.0};
};

// The mass distribution of a compound body, ready to drop into a RigidBody3D.
// The 3D sibling of MassProperties (ADR 0007's step 2), and the piece that lets
// a body's physical properties be COMPUTED from its geometry rather than typed
// in by hand: mass and inertia follow from shape and density.
//
// Unlike the 2D version, the inertia is not one number but three PRINCIPAL
// moments plus the orientation of the principal-axis frame in the frame the
// parts were given in. A compound body's inertia tensor is generally not
// diagonal in the lab frame; diagonalizing it is what produces these, and it is
// exactly what RigidBody3D stores (three moments and an orientation), so the
// result drops straight in.
struct MassProperties3D
{
    math::Real mass{0.0};
    math::Vec3 center_of_mass{};
    // Principal moments about the centre of mass, ascending, matching
    // RigidBody3D::inertia once the body carries `orientation`.
    math::Vec3 inertia{};
    // The principal-axis frame: a body with this orientation and these moments
    // has the compound body's full inertia tensor in the lab frame.
    math::Quat orientation{};
};

// Compute the mass properties of a body made of solid uniform spheres.
//
// Mass is density times volume per part; the centre of mass is the mass-weighted
// mean of the centres; the inertia tensor about that centre is the sum of each
// sphere's own tensor ((2/5) m r^2, isotropic) shifted by the parallel-axis
// theorem, m (|d|^2 I - d d^T); and the three principal moments and their frame
// are that tensor diagonalized.
//
// Returns a zero-mass result (nothing usable) for an empty list, or if any part
// has a non-positive or non-finite radius or density, rather than a meaningless
// number. This mirrors the 2D convention.
MassProperties3D mass_properties_3d(const std::vector<SolidSphere>& parts);

// The mass properties of a single solid box. The principal moments are
// (1/12) m (w_j^2 + w_k^2) about each of its own axes (w the full widths),
// carried into the lab frame by its orientation, normalized after passing
// math::is_unit. Invalid input yields a zero-mass result. A single sphere
// goes through the list overload above (a one-element vector).
MassProperties3D mass_properties_3d(const SolidBox& box);

// The moments of a solid uniform box of `mass` about its OWN axes, in the box's
// own x, y, z order: (1/3) m (hy^2 + hz^2), (1/3) m (hx^2 + hz^2) and
// (1/3) m (hx^2 + hy^2). Unlike MassProperties3D::inertia these are NOT sorted,
// so they belong to a body that keeps the box's own frame, with `half_extents`
// along its x, y and z. That is how to build a box BODY: going through
// rigid_body_from(mass_properties_3d(box)) instead sorts the moments and puts
// the permutation into the orientation, so the same half-widths would then lie
// along the wrong body axes (issue #21). Zero for a non-positive or non-finite
// half-width or mass, so the body that receives it fails validation.
math::Vec3 box_inertia(const math::Vec3& half_extents, math::Real mass);

// The mass properties of a solid uniform body bounded by a closed triangle
// mesh, the general primitive. Mass is density times the enclosed volume; the
// centre of mass and the inertia tensor are the volume integrals of position
// and of position-squared, each accumulated as a signed sum over the tetrahedra
// spanned by the mean of the vertices and every triangle (the divergence
// theorem), then the tensor is shifted to the centre of mass and diagonalized.
// An axis-aligned box mesh reproduces `SolidBox` exactly.
//
// Spanning from the vertex mean rather than the world origin is what keeps a
// mesh far from the origin precise. From the origin the cancelling terms grow
// like (distance / size)^3, so a 1 cm cube 50 m out came back with negative
// moments (issue #45); from the vertex mean every coordinate is at most the
// mesh's size, and what is left is the rounding already in the vertices
// themselves, about eps * distance / size relative.
//
// Returns a zero-mass result for a malformed mesh (fewer than four vertices or
// triangles, a triangle index out of range, a triangle that repeats a vertex, a
// non-finite vertex, a non-positive or non-finite density), for one that is not
// CLOSED and consistently wound (every edge must be traversed exactly once in
// each direction, by indices, so the mesh must share its vertices; issue #34),
// or for one whose enclosed volume is not positive and finite, which is what an
// inside-out winding or a degenerate mesh produces. This mirrors the sphere and
// box convention.
MassProperties3D mass_properties_3d(const SolidMesh& mesh);

// Merge two mass-property sets into one body, the way a compound is assembled
// from primitives of any kind. Masses add, the centre of mass is their
// mass-weighted mean, and each tensor is reconstructed (R diag(moments) R^T),
// shifted to the shared centre by the parallel-axis theorem, summed, and
// diagonalized again. Combining is commutative and associative up to the
// eigenvalue ordering, so the order parts are given in does not matter.
//
// A zero-mass operand is the identity: it returns the other unchanged, so a
// fold over parts can start from an empty body. For two positive-mass operands,
// each frame must pass math::is_unit and is then normalized when reconstructing
// its tensor. A malformed frame yields a zero-mass result. Check that result
// before folding it into another part, since zero mass is the identity.
MassProperties3D combine(const MassProperties3D& a, const MassProperties3D& b);

// Build a RigidBody3D at rest (no velocity, no spin) from mass properties: the
// position is the centre of mass, and the inertia and orientation are the
// principal ones. The collision radius is left zero; a caller that wants the
// body to collide sets it.
RigidBody3D rigid_body_from(const MassProperties3D& properties);
} // namespace malloy::rigid
