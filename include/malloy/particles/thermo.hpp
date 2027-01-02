#pragma once

#include <cstddef>
#include <optional>
#include <vector>

#include <malloy/collide/shapes.hpp>
#include <malloy/collide/shapes3d.hpp>
#include <malloy/math/real.hpp>
#include <malloy/math/vec2.hpp>
#include <malloy/particles/particle2d.hpp>
#include <malloy/particles/particle3d.hpp>
#include <malloy/particles/particle3d_world.hpp>
#include <malloy/particles/particle_world.hpp>
#include <malloy/particles/splitmix64.hpp>

// Kinetic theory over the particle lists (M38): what a box of colliding
// particles looks like as a GAS. Nothing here changes a trajectory. These are
// pure functions of the particle state (and, for pressure, of the wall tally),
// so the same dynamics that M10 and M32 already validated are simply read as
// temperature, pressure and a velocity distribution. Like ballistics in M12,
// this is measurement on an existing domain, not a new one: no new world,
// settings type or scenario `type`. The two emission samplers at the end (M39)
// are the exception: they advance the generator they are handed, which is how a
// thermal wall draws, and are public so a test can check their distributions
// and the order a world draws them in.
//
// Units are the project's normalized ones with Boltzmann's constant k_B = 1, so
// temperature is an energy (docs/04).
namespace malloy::particles
{
// Temperature: the mean kinetic energy per degree of freedom, 2 KE / (d N) with
// d = 2 here (d = 3 for the 3D overload). Measured in the lab frame, so a gas
// drifting as a whole counts its drift as heat; a box gas has no net drift once
// the walls have absorbed it. 0 for an empty list.
math::Real temperature(const std::vector<Particle2D>& particles);
math::Real temperature3d(const std::vector<Particle3D>& particles);

// The ratio <v^4> / <v^2>^2 over all particles, a one-number shape of the
// speed distribution. It is exactly 1 when every particle has the same speed
// (a `lattice` start) and is 2 for a 2D Maxwell-Boltzmann gas (5/3 in 3D),
// whatever the temperature, so its climb from 1 is relaxation made visible.
// Unweighted by mass, so those targets hold for a gas of equal masses. 0 for an
// empty list or one where nothing moves.
math::Real speed_ratio(const std::vector<Particle2D>& particles);
math::Real speed_ratio3d(const std::vector<Particle3D>& particles);

// How many of them have each speed: as many counts as there are bins from 0 to `top`, each as
// wide as the others, and one more for what is faster. No bins for a `top` that is not above 0.
std::vector<std::size_t> count_speeds3d(const std::vector<Particle3D>& particles,
                                        math::Real top, std::size_t bins);

// The distribution of speeds in a settled gas of equal masses, Maxwell and Boltzmann's:
// 4 pi v^2 (m / (2 pi T))^(3/2) exp(-m v^2 / (2 T)), the share of them for each unit of speed.
math::Real settled_speeds3d(math::Real speed, math::Real mass, math::Real temperature);

// The fraction of particles whose v^2 is below the mean v^2. For a 2D
// Maxwell-Boltzmann gas v^2 is exponentially distributed, so the fraction is
// 1 - 1/e = 0.632; in 3D it is 0.608 (a chi-squared with three degrees of
// freedom, below its mean). Ill-conditioned when every speed is equal, because
// then each comparison is decided by rounding, so read it after relaxation and
// use speed_ratio for the start. 0 for an empty list.
math::Real slow_fraction(const std::vector<Particle2D>& particles);
math::Real slow_fraction3d(const std::vector<Particle3D>& particles);

// Pressure on the walls: the total normal impulse they have delivered, divided
// by the elapsed time and by the total length of wall, the box's perimeter
// 2 (W + H). It is a time average from the start of the run, which is what a
// gauge on the wall reads. For point particles of an ideal gas it obeys
// P A = N T (A = W H) to within a bound: the fixed step's wall clamp lands a
// particle ON the wall and lowers each bounce rate by at most v dt / L, and a
// finite run counts whole bounces (docs/04). Finite radii raise it (excluded
// area).
//
// Empty when `elapsed` is not a positive finite time: before any time has
// passed no impulse has been measured, so no pressure exists rather than a 0.
std::optional<math::Real> pressure(const WallImpulse2D& impulse,
                                   const collide::Aabb& bounds,
                                   math::Real elapsed);

// The 3D sibling: impulse over elapsed time and total wall AREA,
// 2 (W H + H D + D W). An ideal gas of point particles obeys P V = N T.
std::optional<math::Real> pressure3d(const WallImpulse3D& impulse,
                                     const collide::Aabb3& bounds,
                                     math::Real elapsed);

// The share of a 3D Maxwell-Boltzmann gas that is slower than the root mean square speed,
// erf(sqrt(3/2)) - sqrt(6/pi) exp(-3/2): what slow_fraction3d() goes to.
inline constexpr math::Real settled_slow_fraction3d = 0.6083748237289110;

// What a gauge over all the walls of a box reads from that many equal spheres at this
// temperature, once they have spread out: the equation of state of Carnahan and Starling
// (1969), with the two effects of walls that are near (docs/04). The centers keep a radius
// away from every wall, and are a little denser against it, which is counted to the lowest
// order. Good to 2 or 3 % where the spheres fill up to 4 % of the box and the box is eight of
// them wide or more; 4 % too low at 6.5 % filled, and 8 % at a tenth. Nothing where they do not fit or
// are no fluid, and N T / V for points.
std::optional<math::Real> settled_pressure3d(std::size_t count, math::Real radius,
                                             const collide::Aabb3& bounds,
                                             math::Real temperature);

// How long a sphere goes on average from one collision to the next in such a gas: one over
// sqrt(2) pi sigma^2 n v, with sigma twice the radius and v the mean speed. Infinity for
// points.
math::Real mean_free_time3d(std::size_t count, math::Real mass, math::Real radius,
                            const collide::Aabb3& bounds, math::Real temperature);

// A deterministic gas start: nx by ny particles of one mass and radius, centred
// in the cells of a uniform grid that tiles `bounds`, every one at the same
// `speed`. Directions come in exactly opposite pairs (particles 2k and 2k+1),
// with pair k at angle k times the golden angle, so neighbouring pairs point
// unrelated ways, the directions cover the circle evenly, and the total momentum
// is exactly zero for an even count (an odd count leaves its last particle
// unpaired, carrying one particle's momentum). No random numbers are involved,
// so the start, and therefore the run, is repeatable (docs/04).
//
// Preconditions, enforced by the scenario parser rather than here: nx and ny are
// at least 1 and the grid spacing is at least 2 * radius, so no two particles
// start overlapping. Mass, radius and speed are left to validate().
std::vector<Particle2D> lattice_gas(const collide::Aabb& bounds, int nx, int ny,
                                    math::Real mass, math::Real radius,
                                    math::Real speed);

// The 3D sibling on an nx by ny by nz grid. Pair k points along azimuth k times
// the golden angle and height z = 1 - 2 frac((k + 1/2) sqrt 2), two independent
// equidistributed sequences, so the directions cover the sphere evenly; pairs
// are exactly opposite, as in 2D.
std::vector<Particle3D> lattice_gas3d(const collide::Aabb3& bounds, int nx, int ny,
                                      int nz, math::Real mass, math::Real radius,
                                      math::Real speed);

// --- Thermal walls (M39) ---
//
// A thermal wall at temperature T re-emits a particle of mass m from the
// distribution a wall at T emits: the flux of a Maxwell-Boltzmann gas leaving
// it, |v_n| f_MB(v; T) on the half-space into the box (Maxwell 1879; the
// fully accommodating, diffuse wall). Its normal speed is therefore
// flux-weighted (a Rayleigh law, density (m/T) v exp(-m v^2 / (2T))) and each
// tangential component is Gaussian with variance T/m. A half-Gaussian normal
// law would be wrong: it does not bring a gas to T (Tehver, Toigo, Koplik and
// Banavar 1998). A colliding gas settles at d/(d+1) of T instead; collisionless
// points settle lower still, at about half of T in a 2D box. The emitted
// kinetic energy averages (d+1) T / 2.

// The normal speed of an emission: sqrt(-2 (T/m) ln u), the inverse of the
// Rayleigh distribution function, from ONE uniform u in (0, 1). At most 8.57
// sqrt(T/m) (docs/04), since u is never below 2^-53. Finite for T/m up to about
// 2.4e306 and positive for any T/m that is not subnormal; past that range the
// world's non-finite check rolls the step back.
math::Real emission_normal_speed(SplitMix64& random, math::Real temperature,
                                 math::Real mass);

// Two independent tangential components of an emission, each Gaussian with mean
// 0 and variance T/m, from TWO uniforms in order (Box and Muller 1958): radius
// sqrt(-2 (T/m) ln u1), angle 2 pi u2, giving (r cos, r sin). A 3D wall uses
// both; a 2D wall uses the first and discards the second, so a thermal bounce
// costs exactly three draws in either dimension and no spare is carried over.
math::Vec2 emission_tangent(SplitMix64& random, math::Real temperature,
                            math::Real mass);
} // namespace malloy::particles
