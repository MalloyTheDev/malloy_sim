#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

#include <malloy/model/model.hpp>

// What the tests of malloy_model share. A helper that fails says so and counts it, and main()
// asks for the count after every test.
namespace model_tests
{
using malloy::math::Real;
using malloy::math::Vec3;
using namespace malloy::model;

int failures();
void fail(const char* what, const std::string& why);

// kg/m^3 by material: aluminum, glass, steel, rubber, titanium. Typed by hand for the tests.
inline constexpr std::array<Real, 5> densities{2700.0, 2500.0, 7850.0, 1100.0, 4430.0};

Mesh box(Real x = 1, Real y = 1, Real z = 1, const Vec3& center = {});
// Does a step, which has to work and to leave a sound mesh.
void act(Mesh& mesh, const Step& step);
// The same for a modifier.
Mesh made_with(const Mesh& mesh, const Modifier& modifier);

// Faces that look one way, in order.
std::vector<Id> facing(
    const Mesh& mesh, const Vec3& normal,
    const std::function<bool(const Vec3&)>& where = [](const Vec3&) { return true; });
Id edge_near(const Mesh& mesh, const Vec3& place); // the one whose middle is nearest
std::vector<Id> all_points(const Mesh& mesh);
std::vector<Id> all_faces(const Mesh& mesh);

Weight weight_of(const Mesh& mesh, std::uint8_t main = 0);
Real volume_of(const Mesh& mesh);     // by its weight, which has to be known
Real volume_of(const Triangles& all); // by the divergence theorem, whatever they are
int euler(const Mesh& mesh); // points less edges plus faces: 2 for a ball, 0 for a ring

// How much of all directions the triangles take up seen from a point, signed: 1 inside a
// closed surface and 0 outside (Van Oosterom and Strackee 1983). Another way to ask what
// Tree::winding() answers, one triangle after the other.
Real solid_angle(const Triangles& all, const Vec3& point);

// Every bit of two meshes, where == takes 0.0 for -0.0.
bool same_bits(const Mesh& a, const Mesh& b);
} // namespace model_tests
