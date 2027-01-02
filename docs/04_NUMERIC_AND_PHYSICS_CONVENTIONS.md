# 04 - Numeric and Physics Conventions

> These conventions are in force in every domain of the shipped code, through
> M41. Where a rule belongs to one domain (the softening formula to
> `malloy_nbody` and `malloy_charges`, the gas definitions to
> `malloy_particles`), its section says so.

Use:

```cpp
using Real = double;
```

Location:

```text
include/malloy/math/real.hpp
```

Namespace:

```cpp
malloy::math::Real
```

`Vec2`, `Vec3`, `Quat` and `Mat3` all store `Real`. They are separate concrete
types, not templates on dimension: `cross` is a scalar in two dimensions and a
vector in three, so a template would need specializing exactly where it matters
(ADR 0009, amendment at M19).

## Floating point rules

- Use `double` for positions and velocities.
- Do not use `float` for simulation state.
- Do not enable fast-math. MSVC builds use `/fp:precise`, and GCC and Clang
  builds use `-ffp-contract=off`, so no compiler fuses `a*b+c` into an FMA and
  changes a result (`CMakeLists.txt`).
- Do not use `==` for floating-point simulation comparisons.
- Use explicit tolerances.
- Write a number to a scenario file as the shortest decimal that reads back as
  the same double, with a decimal point in every locale (`format_exact()`, ADR
  0018). A written scenario then starts from the same bits. The exceptions are
  values that a file holds in another form: a turned 3D body's orientation is an
  axis and an angle there, and changed by at most 4.44e-16 in a component over
  1,000,000 random ones, and a slanted plane's normal is scaled to length 1 when
  it is read.

## Determinism scope

Do not claim cross-platform bitwise determinism. Version 0.1.0 does not promise it.
Write new code so that it stays possible (decided on 2027-01-01). `malloy_pipes` is
the first library since then that does not: its friction needs a logarithm and powers (ADR 0026).
Charges, rigid bodies and a gas with warm walls already used such functions.

V1 determinism means same binary, same platform, same initial state, same fixed timestep, same update order, same seed (M39, ADR 0010), the same changes at the same ticks if a world is changed while it runs (ADR 0020), and the same result exactly.

Update order is part of each world's documented step contract, because
floating-point addition is not associative: particle and body pairs in
ascending `(i, j)` order, springs in declaration order (ADR 0008), particle
walls particle by particle with x before y (before z), contacts before ground
planes, vessels and pipes in the order of their lists (ADR 0026), and random draws in
a fixed order and count (ADR 0010). Changing any of them changes results and is a
deliberate act.

## Units

A `.scn` file has no units unless it says so. A new scene is in SI, and says so (ADR
0016). Its constants of nature then start at the measured values: G = 6.67430e-11
m^3 / (kg s^2) and the Coulomb constant 8.9875517862e9 N m^2 / C^2 (CODATA 2022).
Changing one is allowed and gives a warning. Nothing is ever converted or guessed from
the numbers. Boltzmann's constant is 1 in the particle library (M38), in a scene too, so
a gas temperature is an energy.

ADR 0005 records the normalized values of the first N-body demo only. It is
not a project-wide units policy.

A template may use SI-like magnitudes once it declares its units. That
declaration mechanism is planned under
[#107](https://github.com/MalloyTheDev/malloy_sim/issues/107),
and it is not implemented yet. Until it lands, these eight templates already
use SI-like gravity and keep their current numbers:

- `bouncing_sphere.scn`
- `box_stack.scn`
- `box_stack2d.scn`
- `dropped_bodies.scn`
- `flat_ground.scn`
- `projectile_arc.scn`
- `rolling_and_slipping.scn`
- `rolling_sphere.scn`

They will declare units once that mechanism lands. The domain
libraries have no unit system, and nothing converts to SI.

## Integration and contacts

The particle, rigid and spring worlds advance with semi-implicit (symplectic)
Euler: velocities first, then positions from the updated velocities. Gravity and
charges move half a step on each side of the kick instead ("How gravity and
charges step", below), a car on a road takes an explicit midpoint ("How a car
steps", below), and water in pipes an implicit one ("How pipes step", below). The
specializations:

- **Charges** (2D and 3D): half the move, half the electric kick, an EXACT
  rotation of the velocity by the magnetic field, the other half of the kick,
  then the other half of the move (the Boris order, issues #42 and #19). A
  magnetic field alone preserves every speed to rounding error, with no error of
  any order in dt. In uniform E and B fields, crossed or not, the energy is kept
  to rounding for any dt, and across B the drift is exactly perpendicular to E. A
  particle the field does not turn gets one whole kick.
- **3D rigid bodies**: the applied torque is one KICK to the angular velocity
  before the contact solve, and after it each body rotates freely by a
  symmetric splitting of its energy about the median principal moment, every
  piece an exact rotation (issue #88). The world angular momentum and |L| are
  kept exactly, so under a torque the world momentum follows L(0) + torque t at
  every step. The rotation is exact for every sphere and axisymmetric body and
  second order otherwise; the energy of three distinct moments carries a
  second-order error that stayed bounded in every measured case, which is not a
  general guarantee. Under a torque the orientation is first order from the
  synchronous state (the stored spin is the start-of-step value; there is no
  half kick). The quaternion is renormalized every step. The forward-Euler step
  this replaced grew |L| and the energy every step, without bound.
- **2D rigid bodies**: the angle accumulates by addition and is not wrapped;
  its drift is bounded and pinned (ADR 0007).

Gravity is an acceleration, not a force, so it does not scale with mass. The 3D
rigid domain's applied force (M28) and torque (M21) are single constant
settings applied as forcing, not force or torque accumulators (`CLAUDE.md`
rule 5). Only `malloy_springs` accumulates forces, through its own network
(ADR 0008).

Since M40 rigid contacts are solved PER POINT, iteratively (ADR 0011), in a
fixed order (body pairs ascending, then body against plane; points in the
collide layer's order):

- **Detect** at the start-of-step poses. The queries are speculative: a pair
  still apart by up to 1e-4 of the smaller body's size is kept, at a negative
  penetration.
- **Impact phase,** only when the restitution is above 0. Points approaching
  faster than `4 dt (|g| + |F| / m_min)` at the middle of the step's forcing
  leave at `e` times that approach. Points that were not approaching take no
  part.
- **Forcing,** exactly as before.
- **Rest phase.** Sequential impulses drive every point to zero normal velocity,
  or to `-gap/dt` for a point still apart.
  - Impulses are accumulated and clamped: the normal never below 0, the
    friction within `mu` times that point's accumulated normal impulse.
  - In 3D the friction disc is projected in the tangent effective-mass metric
    (Coulomb's maximum-dissipation law).
  - The phase is warm-started from the last step's impulses.
- **Integrate positions** from the solved velocities.
- **Project positions** (nonlinear Gauss-Seidel, 3 passes). This removes the
  penetration beyond a slop of 1e-6 of the size, keeping the world angular
  momentum, so it adds no kinetic energy.

Each phase stops when no point's constraint is violated by more than `1e-8`
(rest) or `1e-12` (impact) times the velocity scale, or after 100 sweeps. The
state decides the count, so a run repeats exactly.

What this gives, and its limits:

- **Rest.** A body resting on the ground has zero velocity: there is no
  micro-bounce, a tilted box comes to rest, and short stacks stand.
- **Friction holds.** Contacts are solved before positions move, so static
  friction holds on a slope.
- **Energy.** The velocity phases never raise the kinetic energy. Measured
  energy can rise only by the projection lifting a body out of a penetration
  it sank into after a fast impact.
- **Limits.** Stacks taller than about five boxes may need more than the sweep
  cap. A body much heavier than the one under it (1e4 times) still sinks,
  slowly and without gaining energy.

## Fast pairs and the timestep

Contacts are looked for only at step boundaries. Two bodies that move too far in
one step can pass through each other without colliding, and the step still
returns `Ok` (issue #90).

Take two round bodies with combined radius R whose paths would pass at distance
b. With nothing else acting on them they always collide when

```text
|v_rel| dt <= sqrt(R^2 - b^2)
```

This is half the length of the overlap, not all of it. A pair first seen after
its closest approach is already separating, so it gets no impulse and is pushed
out of the far side. The limit says nothing about a pair that other contacts,
forces or turning affect during the step. The speculative margin of the rigid
worlds does not raise it: that margin is for resting contacts.

The particle and rigid worlds count these passes in `missed_pairs()`. A pair is
counted when all three hold (`collide/sweep.hpp`):

- its relative movement in the step is more than half its combined half-thickness
  (a radius, or a box's smallest half-width);
- its path goes inside sqrt(3)/2 (87 per cent) of the distance at which it
  touches;
- at the end of the step it is apart, or no longer being pushed back.

A pair of rigid bodies that had a contact in the step is never counted: the solver
dealt with it.

So a run in which every pair moves less than half its combined half-thickness per
step is never warned about. A count above 0 means real collisions were missed:
use a smaller dt. The terminal app says so on stderr after the run, with its
results and its exit code unchanged, and the viewer's readouts gain a row.

A count of 0 does not prove that every collision was right:

- Shallow hits (b above 0.87 R) are left out, because every gas has a few at any
  timestep.
- For discs, spheres and particles the count follows the rule exactly. For boxes it
  leaves some out, most of them corners clipped slowly. Of 20,000 random throws of
  one 3D box at another, without spin, it left out 6 to 7 per cent of the deep
  passes at 0.8 times the combined half-thickness per step, and 1 per cent at 3
  times. For a thin plate at 0.8 times it was about 1 in 5.
- Boxes are judged as if they did not turn during the step, so a spinning rod that
  sweeps through a body is not counted, and boxes that turn a lot within one step
  can be judged wrongly either way.
- A pair that does collide can leave in the wrong direction. The contact is taken
  where the step ends, not where the surfaces first met, so its normal is off by more
  the further the pair moves in a step. Thrown at a fixed ball of restitution 1 from
  within half of R, a ball left 4 degrees off on average at R/4 per step, and 24
  degrees off at 0.8 R. Only a smaller dt helps.

Counting changes nothing else: not the motion, not the energy, not the step
status. A failed step restores the count.

The walls of a particle box and ground planes cannot be passed. A wall made of an
immovable 2D body can. A particle that overshoots a wall is put back in the same
step. A rigid body can sink into the ground by up to one step's movement before it
is pushed out.

## Principal frames for 3D mass properties

A change of frame rotates the inertia tensor without changing its
principal moments. For a solid box or a pair of positive-mass parts,
the builder checks each input orientation with `math::is_unit` and
normalizes the accepted quaternion before forming `R diag(I) R^T`.
The unit check allows a squared norm error of 1e-12. Using that input
directly can stretch the axes enough to give impossible moments for a
thin plate (#105).

An invalid frame in either calculation gives a zero-mass result. Check
for failure after each calculation. Combining a zero-mass operand with
another part returns the other part unchanged, so a later merge can
hide an earlier error.

### Physical principal moments

A 3D rigid body's principal moments about its center of mass must be
positive and finite. They must also satisfy each triangle inequality
(#86). For example, `Ix + Iy - Iz = 2 integral z² dm >= 0`. Equality
is possible for a flat plate. This condition concerns the distribution
of mass. It does not require a particular collider.

For the check only, order the moments as `a <= b <= c`. The largest is
the only possible offending moment. Compute `excess = (c - b) - a`.
If it is positive, reject when `excess / c > 16 epsilon`, where epsilon
is the distance from 1 to the next larger binary64 number. This avoids
overflow from adding large moments. The comparison uses the rounded
operations in that order. Values extremely close to the cutoff can
fall on either side of the exact real-number comparison.

The allowance accommodates roundoff from forming and diagonalizing
inertia tensors for thin boxes. It admits very small violations and
does not bound cancellation in an arbitrary mesh. Accepted moments
remain unchanged. A violation returns `InvalidState` before stepping.

Passing the check does not guarantee that all intermediate values
are representable. A free body at rest skips the rotational flow, so
positive subnormal moments do not cause an unnecessary reciprocal overflow.
For a free rotation with all three moments below sqrt(DBL_MIN), the flow
temporarily scales all moments by the same power of two so the largest is in
[0.5, 1). Scaling the moments and angular momentum together leaves the
rotation and conversion back to angular velocity unchanged. The stored
moments, applied torque and contact solve are not scaled. The ordinary
moment path is unchanged. A non-finite rotation is refused before quaternion
normalization and the step rolls back (#106).

A contact needs the inverse of each moment. Below about 5.6e-309 that is infinite, so
a step in which such a body is within reach of a contact returns `InvalidState` and
changes nothing.

This does not promise that torque, extremely disparate moments or every very small or
large spin and timestep are representable. Just above the limit of sqrt(DBL_MIN), about
1.5e-154, a slow spin still does not turn the body: 1e-9 radians per unit of time at a
moment of 1.6e-154. The free-rotation working scale is not a general extension
of the supported numeric range.

## Models made by hand

What `malloy_model` (ADR 0028) means by its numbers:

- **Units.** Meters, and kilograms per cubic meter for a density, so the mass is in kilograms. The
  library converts nothing. A model has no scale of its own: a new size moves its points.
- **Axes and winding.** Right-handed. The corners of a face run counter-clockwise as seen from
  outside, as in `rigid::SolidMesh`, so its normal points out of the solid.
- **How a face is split.** A face with more than three corners need not be flat, and where it is
  folded changes the volume. One fixed rule splits it, and the same triangles are for weighing,
  drawing and touching.
- **A known mass.** The mass is known when every edge has a face on both sides, no two faces go
  through each other, every face has the solid on its inner side, no piece lies inside another,
  and every density that is needed is there and above 0. Otherwise there is a reason and no mass.
  `rigid::mass_properties_3d()` alone does not look for faces that go through each other.
- **The mass of what is shown.** It is that of the flat faces. A cylinder with 32 sides weighs 0.64
  per cent less than a round one, and one with 64 sides 0.16 per cent less.
- **Exact signs.** Which side of a plane a point is on is worked out in plain numbers, and exactly
  when the result is smaller than its own rounding (Shewchuk 1997). That answer decides whether
  faces cross. Faces that cross by no more than rounding moves their corners only touch.
- **The same steps give the same mesh,** on the same program and platform. Another computer or a later
  version may give another one. So what is saved is the mesh, and not its steps alone.

## Models from other programs

What `malloy_gltf` (ADR 0030) means by its numbers:

- **Units and axes.** A file is in meters with y up. What comes out is in meters with z up, where the
  parts stand in the whole model. Nothing is scaled unless a person answers the question about the
  size.
- **Precision.** A file holds places as `float`, with 7 digits. They are kept as `Real`, and that adds
  none. Two points of a part are one when they are a millionth of its size apart.
- **Winding.** Counter-clockwise from outside, as for models made by hand. A part that the file mirrors
  has its triangles turned over, so that this holds.
- **Looks.** Colors are linear and go from 0 to 1. They, and the normals, are `float`, since they
  are for drawing alone.
- **A mass from the shape** is known by the same rules as above. **A typed mass** is spread evenly over the
  surface to get a balance point and a turning inertia. That is a guess.

## Spring network timesteps

Both spring worlds check the complete network before taking a fixed step
(#89). An isolated spring can be safe while a light endpoint shared by two
springs oscillates too fast for the chosen step. With masses (100, 0.01, 100)
on a line joined by two undamped unit springs at rest, the largest squared
angular frequency along the line is 200.01. Each pair alone gives 100.01.
At `dt = 0.17` each pair passes but the collective mode grows exponentially.
The worlds return `InvalidSettings` before changing the state. Choose a
smaller fixed timestep and check convergence for the observable of interest.

For step h, give each edge e between bodies i and j weight
`w_e = h² k_e + 2 h c_e`. Stiffness k has units mass/time² and axial damping
c has units mass/time, so w has mass units. Both scores are dimensionless.

```text
A = max_i sum over incident e of w_e (1/m_i + 1/m_j)
B = max_i sum over incident e of 2 w_e / m_i
accept the timestep only if min(A, B) < 4
```

Include parallel and coincident edges. A coincident edge can activate later.
Empty sums and empty maxima are zero. Take both maxima over the entire
network before taking their minimum. Choosing the smaller estimate at each
body can underestimate the highest frequency. A single active edge recovers
the pair criterion, including the pure damper limit `h < 2 mu / c` for
reduced mass mu. Equality is refused. An undamped critical mode can grow
linearly with alternating sign.

### Why damping enters the bound

Consider a fixed linearization about a stationary equilibrium with positive
edge lengths. Let q be displacement, v velocity, M the positive diagonal mass
matrix and K and C the symmetric stiffness and damping matrices. Assume both
K and C are positive semidefinite. The kick uses the old axial velocity. The
drift uses the new velocity v'. In exact arithmetic define

```text
M (v' - v) = -h (K q + C v)       q' = q + h v'
s = (v' + v) / 2                  R = M - h C / 2
G = R - h² K / 4
2 E = v^T R v + q^T K (q - h v)
    = v^T G v + (q - h v/2)^T K (q - h v/2)
```

Since `q' - h v' = q`, the displacement term in the first form changes by
`2 h s^T K q`. The velocity term changes by `2 s^T R (v' - v)`. Substitution
of `R (v' - v) = -h (K q + C s)` gives `E' - E = -h s^T C s <= 0`.
Thus positive definite G bounds velocities and displacements in directions
with positive stiffness, even if K and C have different modes. Free
translations can drift. The physical energy shown in a report can oscillate.

For axial unit vector n, the elastic tangent has eigenvalue k along n and
`k (1 - rest_length / length)` across it. The damper acts only along n.
For any vector y of body displacements, the quadratic form of `h² K + 2 h C`
is therefore at most the sum of `w_e |y_i - y_j|²`. Bound each squared
difference by weighted Cauchy-Schwarz or by the elementary two-term bound

```text
|y_i - y_j|² <= (1/m_i + 1/m_j) (m_i |y_i|² + m_j |y_j|²)
|y_i - y_j|² <= 2 (|y_i|² + |y_j|²)
```

Summing gives A and B times `y^T M y` as separate upper bounds. Either
score below four makes G positive definite. The test can reject a stable
network. It gives no accuracy guarantee and cannot rule out buckling,
changing geometry or the position derivative of damping at a moving state.
Compressed springs can have negative transverse stiffness. Coincidence
has no defined axis and the force kernel skips that edge.

### Arithmetic and ownership

Construction checks the topology and caches the decision in O(bodies +
springs) time with two temporary sums per body. Body storage is copied so
an alias into a moved input vector cannot change a mass behind the cache.
Validation still checks current body state and separations on every step.
An unrepresentable reduced mass still yields `InvalidState`.

Each endpoint contribution is evaluated with separate binary exponents for
the positive products and division. This avoids forming an overflowing
`k / mu` or an underflowing `h²`. Under binary64 round-to-nearest with
gradual underflow, rounding each positive operation conservatively upward
and saturating each bound independently at four prevents downward rounding
from admitting a critical mode. A timestep just below the mathematical
cutoff may be refused. This check does not guarantee representable forces
or accelerations. Integration and accumulation order remain unchanged.

## Kinetic theory (M38)

A box of colliding particles is read as a gas (`include/malloy/particles/thermo.hpp`).
Each definition below is the one the code computes and the templates check.

- **Boltzmann's constant is 1**, in keeping with the normalized units, so a
  temperature is an energy.
- **Temperature** is the mean kinetic energy per degree of freedom,
  `T = 2 KE / (d N)` with `d` = 2 or 3. It is measured in the lab frame, so a
  gas drifting as a whole counts its drift as heat; a gas in a box has none once
  the walls have absorbed it.
- **Pressure** is the total NORMAL impulse the walls have delivered since the run
  began, divided by the elapsed time and by the total length of wall (the
  perimeter `2 (W + H)`) or, in 3D, the total wall area. It is a time average
  over the whole run, what a gauge covering every wall would read. Before any
  time has passed it does not exist (an empty value, not 0). Friction's
  tangential impulse is along a wall, not into it, and is not counted.
- **The ideal gas** is the point-particle limit: particles of radius 0 never
  collide, and obey `P A = N T` in 2D and `P V = N T` in 3D. Two effects bound
  the measured error: the wall clamp lands a particle ON the wall and
  wastes part of a step, lowering each bounce rate by at most `v dt / L`; and a
  finite run counts whole bounces, so each particle's tally is within one bounce
  of its mean.
- **Finite radii raise the pressure** by the excluded-volume factor `Z` of the
  bulk gas (Henderson's equation for hard disks, Carnahan-Starling for hard
  spheres). In a box this small two wall effects matter as much: a centre cannot
  come within `r` of a wall, so the gas fills the box shrunk by `r` on every
  side and is denser against the walls than in the bulk (first-order adsorption
  `(2/3) rho^2 sigma^3` per unit length in 2D, `pi rho^2 sigma^4 / 4` per unit
  area in 3D, with `sigma = 2r`); and particles touch only the part of each wall
  `r` in from its ends, while the gauge spreads that force over the whole wall.
  `hard_disk_gas.scn` works the numbers through. `settled_pressure3d()` does it for equal
  spheres: with `V'` and `S'` the volume and the surface of the shrunken box, it solves
  `N = rho V' + S' pi rho^2 sigma^4 / 4` for the density `rho`, and gives
  `rho T Z S' / S`. The 144 spheres of `hard_sphere_gas.scn` read 0.2498 after 30 T, and it
  says 0.2463. How far a run may stray by chance is taken as twice
  `sqrt(3 N) sqrt(2 pi m T) / (A t)`, since each of `N` spheres has met the walls of each of
  the three directions about once more or less than on average, and 3 % for the formula. The
  adsorption is its lowest order in the density, so the formula reads low in a crowded box:
  by 4 % at 6.5 % filled and by 8 % at a tenth, measured with 125 spheres in a box 12 of them
  wide. The lab uses it up to 4 % filled in a box at least eight of them wide, where it is
  within 3 %, and only for a gas that began with about as much
  motion along each axis.
- **`speed_ratio`** is `<v^4> / <v^2>^2`: exactly 1 when every speed is equal,
  2 for a 2D Maxwell-Boltzmann gas, 5/3 in 3D. **`slow_fraction`** is the share
  of particles with `v^2` below the mean: `1 - 1/e = 0.632` in 2D, 0.608 in 3D.
  Both are unweighted by mass, so those targets are for a gas of equal masses.
  `slow_fraction` is decided by rounding when every speed is equal, so it is read
  after relaxation, and `speed_ratio` describes the start.
- **The speeds of a settled gas** in 3D are `settled_speeds3d()`, the distribution of
  Maxwell and Boltzmann. `mean_free_time3d()` is how long a sphere goes between two
  collisions, and a gas that began with equal speeds is taken as settled after five times
  that, if it then moves about as much along each axis.
- **A deterministic start.** A gas starts from `lattice`: a grid with every
  speed equal and directions in exactly opposite pairs, pair `k` at `k` golden
  angles (2D) or on two independent equidistributed sequences (3D). Collisions
  do the randomizing.

## Thermal walls and randomness (M39)

A wall at temperature `T_w > 0` is THERMAL; 0 is the ordinary specular wall.

- **Emission.** A thermal wall fully accommodates: it forgets how a particle
  arrived and re-emits it from the flux of a Maxwell-Boltzmann gas at `T_w`
  leaving it. The normal speed is flux-weighted, a Rayleigh law
  `sqrt(-2 (T_w/m) ln u)`, and each tangential component is Gaussian with
  variance `T_w/m` (Box-Muller). A half-Gaussian normal law would leave a
  colliding gas at `d/(d+1)` of `T_w` (collisionless points in a 2D box at
  about half of it). The particle stays on the wall, and restitution and
  friction do not apply there.
- **Tallies.** The impulse tally records the true normal momentum change,
  `m (|v_n,in| + v_n,out)`. The heat tally records the kinetic energy after
  minus before, positive into the gas. It records only thermal re-emission, so
  a specular wall's entry is 0 by definition, not because the wall exchanges no
  energy: at restitution below 1 a specular wall absorbs energy that no tally
  shows. With restitution 1, no friction and no gravity, the gas's kinetic
  energy changes by exactly the summed heat; pair and wall friction dissipate
  even at restitution 1, so the identity needs all three conditions.
- **The generator.** SplitMix64 (`include/malloy/particles/splitmix64.hpp`),
  one stream per world, seeded from the `seed` setting. Deviates are strictly
  inside (0, 1), so no logarithm is ever infinite. A failed step restores the
  stream. Draws come only at thermal bounces, three per bounce, by particle
  index then wall axis. Order and count are observable behaviour (ADR 0010).
- **Determinism.** The integer stream is the same everywhere. The doubles derived
  from it pass through `log`, `cos` and `sin`, so bitwise agreement across
  platforms is still not claimed.
- **Two fixed-step biases.**
  - A wall clamp wastes part of a step per bounce, which raises a point gas's
    temperature by about `dt / (2 d E[tau])`, with `E[tau]` the mean flight
    time between walls. That is 0.4 per cent in a unit box at `dt = 0.01`.
  - The same lag adds `dt` to each round trip in free-molecular heat flow. The
    closed form between a hot and a cold wall, per particle, is
    `q = ((d+1)/2) (T_h - T_c) / (L sqrt(pi m / 2) (T_h^-1/2 + T_c^-1/2) + dt)`.
- **Choosing dt.** An emitted normal speed can reach `8.57 sqrt(T_w/m)` (the
  smallest deviate is 2^-53), and the whole emitted speed, normal and
  tangential together, about `12.1 sqrt(T_w/m)`. Keep that times `dt` well
  under a particle diameter.

## Typed formulas

`malloy_formula` (ADR 0027) reads one line by these rules:

- A power binds first and from the right, then a sign, then `*` and `/`, then `+` and `-`, both
  from the left. So `-2 ^ 2` is -4, `2 ^ 3 ^ 2` is 512 and `2 ^ -1` works. There is no
  multiplying without `*`.
- Angles are in radians and have no unit. `log` is the natural logarithm.
- Units are powers of meter, kilogram, second, coulomb and kelvin. A bare number has no unit,
  so 2 meters has to be a name with a unit. Only a plain 0 fits every unit.
- What is the same for all values is worked out while reading, by the same operations.
- A part that is not a number makes the whole not a number, also in `min`, `max`, `clamp`,
  a comparison and a power, where the C++ functions would hide it. The side of an `if` that
  is not taken does not count.
- A slope is exact but for rounding, and not a difference of two values. At a corner it is
  that of the side the value came from, and 0 for `abs` at 0. It can be infinite or not a
  number where the value is a good one, as for `sqrt(y)` at 0. Whoever uses a slope checks it.
- `exp`, `log`, `sin`, `cos`, `tan`, `atan2` and powers can round differently on another system
  (Determinism scope). No formula is used in a step.

## N-body softening

Use softening from the first N-body implementation.

Formula:

```text
delta = other.position - current.position
r2 = dot(delta, delta) + softening * softening
inv_r = 1 / sqrt(r2)
inv_r3 = inv_r * inv_r * inv_r
acceleration += G * other.mass * delta * inv_r3
```

**A round path.** Two bodies that are alone go round each other on circles when their
speed beside each other is `v^2 = G (M + m) r^2 / (r^2 + softening^2)^(3/2)`, which is
`G (M + m) / r` without softening. `circular_velocity()` gives it to a body that is added.
With others about, or with a step that is long beside a turn, the path is only nearly round.

## How gravity and charges step

One step of `NBodyWorld`, `NBody3DWorld`, `ChargeWorld` and `Charge3DWorld`:

```text
x  = x + v dt / 2        half the move, with the velocity as it is
v  = v + a(x) dt         the whole kick, from the middle of the step
x  = x + v dt / 2        the other half, with the new velocity
```

With a magnetic field the kick is split in two around the exact turn. This is the
leapfrog, also called position Verlet. Hairer, Lubich and Wanner cover it in
"Geometric numerical integration" (section I.1 for the scheme, VI.3 for why it is
symplectic, chapter IX for the nearby energy it keeps). The code and the formulas
below are worked out from the equations, and the tests hold them to it.

What it gives, for one evaluation of the forces a step:

- **Second order.** Halving dt divides the error by four. On an orbit of
  eccentricity 0.5, started at its closest point with about 1600 steps a turn, the
  position after 1.3 turns is off by 1.9e-4 of the orbit's half-length. The step
  used before (issue #19) was off by 1.4e-2, and halving dt only halved that.
- **Its own reverse.** Turn every velocity round and the same number of steps leads
  back to the start, to rounding. Together with being symplectic, this is why the
  energy of a bounded orbit swings and does not drift.
- **Exact under a steady force.** The path is the parabola at any dt, and the energy
  is exact in uniform E and B fields.
- **One moment.** The position and velocity that a world shows belong to the same
  moment, and it keeps nothing else. So a run can be stopped, saved, changed and
  continued without a new start-up error.

What is left is an error of order dt^2, and it has a known form: to that order a run
follows exactly the orbit of a nearby energy, H - (dt^2/24) v.V''.v + (dt^2/12)
|grad V|^2, written here for one unit mass in a fixed potential V. On a circular
orbit of radius R that adds (R/8)(Omega dt)^2 (1 - cos Omega t) to the radius, 2.5e-7
at most in `scenarios/two_body.scn`. In a magnetic field alone the circle comes out smaller by
(Omega dt)^2 / 12 of its radius, 3.3e-6 for the first one in
`scenarios/cyclotron.scn`. The old step drew it larger by half that share, so a very
coarse run has the size of a circle a little worse than before: at 10 steps a turn it
is 3.3 per cent small, where it was 1.7 per cent large. The particle itself is still
about ten times closer to where it should be there, because the old circle was also in
the wrong place.

Two other ways to fix the start were measured on the same orbit, and both had about
twice this error there. From the far point of the orbit all three are about level.
Starting the old step with half a kick makes the positions second order, but it
leaves the stored velocity half a step away from the position beside it, so every
energy, save and change needs a correction. Kicking at both ends of the
move has to store the last pull in the world to keep to one evaluation a step.

**The exact paths** that a run can be held against are in the same domains.
`two_body_motion()` is where one of two bodies is as seen from the other after any time, on
a path that closes, one that does not, and for two that push each other away. It solves
Kepler's equation in the universal variable (E. Stiefel and G. Scheifele, "Linear and
regular celestial mechanics", 1971), with Newton's method held between two bounds.
`in_uniform_fields()` is a single charge in uniform E and B. The tests hold both against a
fourth order method of Runge and Kutta with tiny steps.

**An orbit as numbers** is an `OrbitShape` (`nbody/orbit.hpp`): the path of one of two bodies
as seen from the other, and where on it that one is. The libraries take angles in radians.

| Number | From where to where |
|---|---|
| `semi_major` | half the long way across a closed path. For an open one (eccentricity from 1) the distance at the nearest point |
| `eccentricity` | 0 is round, below 1 is closed |
| `inclination` | from the xy plane to the plane of the path, 0 to pi. Above pi/2 it goes round z by the left hand |
| `node` | in the xy plane, from x toward y, to where it goes up through that plane |
| `argument` | along the path, from the node to the nearest point |
| `true_anomaly` | along the path, from the nearest point to where it is now |

`on_orbit()` gives the place and the velocity, and `orbit_shape()` the numbers back. The
strength they take is `G (M + m)`, with no softening in it. Where an angle does not exist it is
0, and the next one is counted from where that one would be: on a round path there is no
argument, and in the xy plane no node. The place never jumps there. A straight fall has no
`OrbitShape`.

Many lists print the mean anomaly, which grows evenly with time, in place of the true one.
`true_anomaly()` turns one into the other for a closed path. It solves Kepler's equation
`E - e sin E = M` by Newton's method from above, where it cannot overshoot, and writes the
left side as `(1 - e) E + e (E - sin E)` with a series for small E, so that it keeps its
digits for every eccentricity below 1. `orbit_period()` is the time once round,
`2 pi sqrt(a^3 / (G (M + m)))`.

A close pass still needs a small enough dt. A fixed step has no way to slow down for
it, and softening stays the way to keep a close encounter well behaved.

## How a car steps

A car on a road (`malloy_cars`, ADR 0024) has one place s along the road and one speed v.
With m its mass, mt its turning parts, M = m + mt, and theta the slope it is on:

```text
M dv/dt = drive - m g sin(theta) - sign(v) (A + B |v| + C v^2 + brake)

drive = min( throttle x min(most push, power / |v|), grip limit )      below the speed limit
drive = what holds the limit, if it has that much, at it, and 0 above it
brake = brake pedal x grip limit
grip limit of a push d (+1 forwards, -1 back) = grip M g cos(theta) - d mt g sin(theta)
```

The drive and the grip limit are never below 0. A hill can push a car past its speed
limit, since the drive does not brake. Gravity pulls on m alone: wheels are harder to speed
up and not heavier. The brakes stop the wheels too, which the tires never feel, so the
grip limit has both masses in it. Then full braking without a road load slows the car by
exactly g (grip cos + sin), and it holds at rest up to a grade of exactly its grip. At rest
the constant part A and the brake hold a car as long as they can.

One step is the explicit midpoint for the force and the mean speed for the move, with a
the whole force over M:

```text
vh = v + a(v) dt / 2
v' = v + a(vh) dt
s' = s + (v + v') / 2 dt
```

**It is cut in three places,** and the force is taken again after each:

- **where the slope changes,** at the join of two stretches. Without this cut a car at its
  speed limit that crosses a crest is off by an error of first order;
- **where the car comes to rest.** For the rest of the step it stands, or starts to go the
  other way. It starts from rest once in a step at most, or a car without drag at the
  bottom of a dip would stop and start without end;
- **where the car reaches its speed limit,** from below or from above. Without this cut a
  hill that carries the car on past the limit loses it the rest of that step, which is an
  error of first order.

It is not cut where the push gives way to the power limit. That leaves an error of order
dt^2 like the rest.

What it gives:

- **Second order** in place and speed. The cars in `real_cars.hpp`, coasting for two
  minutes from 60 mph, are off by at most 4e-5 m at dt 1/60.
- **One moment.** The place and the speed that a world shows belong to the same moment, as
  in gravity and charges.
- **The books close.** Each force works over the distance moved, which is the mean speed
  times the time. So the work of the drive, less the heat to the road load and the brakes,
  is the change of (1/2) M v^2 + m g h to rounding, at any dt, on any road, with any pedals.
  This shows that nothing is lost, and not that a car is right: a wrong drag balances
  just as well.
- **No momentum is reported.** A road takes it up without limit.

**The limits of dt.**

- `dt (|B| + 2 C |v|)` has to stay below M. Above it the drag of one step could not be worked
  out from its middle, and the car is refused as `InvalidState`. For the cars in
  `real_cars.hpp` at dt 1/60 that is above 50 km/s.
- **Not refused:** a strong push on next to no power, at a crawl, where power / v changes
  within a step. Keep `dt F^2 / (M P)` below 1, with F the most push and P the power. It is 0.006
  for a 2007 Ford Focus at dt 1/60. At 4, a car of 1500 kg with 6 kN and 100 W climbed a
  30 per cent hill at half to three quarters of its right speed. At 20, on 20 W, it did not
  move, although `forces()` shows a push.

The step uses sums, products, divisions and square roots, and no sine, cosine or tangent,
so that the same result on every computer stays possible. A slope comes from its grade by
one square root.

The library takes any consistent units, except that gravity is 9.80665 unless it is set and
the cars in `real_cars.hpp` are in SI. Nothing is converted.

## How pipes step

Tanks, pipes and pumps (`malloy_pipes`, ADR 0026) are the one science here with an implicit
step: all flows and levels are solved together, once for each step. H is the energy of the
water as a height, in m: height + pressure / (density g) + v^2 / 2g. Q is a flow in m3/s, above
0 from `from` to `to`, and A the area of the bore. Then

```text
pipe:      length / (g A) dQ/dt = H_from - H_to + pump - (f length / D + loss + valve + leaving) v |v| / 2g
tank:      area dL/dt           = what flows in - what flows out - what spills over the rim
junction:  0                    = what flows in - what flows out
lake:      its surface stays where it is
```

**The laws in it.**

- f, the friction, is 64 / Re up to a Reynolds number of 2,000 and Colebrook's equation from
  4,000. Between them is a cubic that meets both with their slopes. It is there so that
  nothing jumps, and real pipes differ there.
- valve = (1 / (o c) - 1)^2 with c = 0.63 + 0.37 o^3, after Weisbach, and o the share of the
  area that is open. It is rough, and too low above 0.6.
- leaving is 1 where a pipe ends in a tank, a lake or the air, 0 at a junction, and more for
  a jet that is narrower than the bore.
- pump = head (s^2 - s^(2-n) (Q / Qmax)^n), with s its speed and n the bend of its curve. Water
  driven through faster than it lifts finds it in the way, like a bend. That part is a guess.
- Water enters a mouth only while the surface is above it. A tank gives its mouths at most
  1000 area / dt for each metre over them, so it runs down to a mouth and not below. What is
  taken at a junction comes in full from 0.1 m of head on, and less below.

**The step.** With Q0 and Q1 the flow at its start and its end, the flow that moves the
water of the step is

```text
Q = Q0 + w (Q1 - Q0)        and the same for a level, with a weight of its own
```

- **w = 1/2** is the implicit midpoint. It is taken while z = dt x (how fast the thing gives
  way) is at most 2.
- **Above that w = 1 - 1/z.** What is left of a difference after one step,
  (1 - (1 - w) z) / (1 + w z), is then 0, where the midpoint would give it the other sign in
  every step and ring. A short pipe or a small hole at an ordinary dt is such a thing.
- **Pipes that hang together through junctions share one w,** the largest, or what runs at a
  junction would not add up at the end of the step, and the pressure there would flicker for
  ever. It is 1 for the step after a valve was shut, a tap was turned or a pipe was joined
  on, and while a demand is changed in every step or only partly met. The pipes of a tank
  are taken no earlier than its level.
- w is 1 too where a flow would end the step running a way that it cannot, and for a pipe
  that is starved.

**How it is solved.** Newton's method on the heads, with a sparse matrix. If it stalls, one
vessel at a time by halving, and then Newton again. If that fails as well, the step is taken
in two halves, with the same books. Water that is pressed into junctions which it cannot
leave is found before solving, as a largest-flow problem. Then `step()` returns
`InvalidState`, nothing has changed, and `trapped_junction()` names a place.

What it gives:

- **No largest step.** With a long one the fast things are only less exact.
- **Second order** while dt can follow the water. At dt 1/60 a swing in a U-tube is off by
  1.9e-4 of its size.
- **No water is lost, at any dt,** to rounding. The same Q dt leaves one end and enters the
  other.
- **The books close.** Each pipe's line times Q dt adds up over the network. So what pumps,
  inflow and lakes bring is the change of what is stored plus what friction, bends, falls,
  jets, spills and lakes take, to rounding, at any dt.
- **What the step itself costs is a line of its own,** `step_loss`. With I = length / (g A) it is

  ```text
  density g I (w - 1/2) (Q1 - Q0)^2       for a pipe
  density g area (w - 1/2) (L1 - L0)^2    for a tank
  ```

  It is never below 0, and 0 where w is 1/2. Water that is stopped or jolted at once goes to
  `stopped_energy`, since no shorter step would save it. The books show that the sums lose
  nothing, and not that a pipe is right.
- **Flows and levels belong to one moment,** the end of the step. The heads and pressures of
  `reading()` are those at which the NEXT step takes its flows: half a step ahead, or up to
  a whole one.
- **No momentum is reported.** The walls take it up.

**Pressures that are not fixed.** Where nothing runs and a valve cuts a part of the network
off, many pressures would do. Behind a pump or a check valve the part gets the least that keeps the
valve shut, as a real valve leaves it. With only a limit from above it gets the most that lets
nothing out. A closed ring has no limit, and `reading()` says `unknown`. In the one step in which
something was done at once it says `jolted`: the pressure of that step depends on dt and means
nothing.

**Where it is less exact.** A small hole, or a short pipe with a big loss, is fast, and makes
all that hangs on its junction less exact. A U-tube of 2 m with a 1 mm hole at its lowest
point has 77 mm of its swing left after 12 s at dt 1/60 where 115 would be right, and 113 at
dt 1/1000. `step_loss` shows it.

**Not the same on two computers.** Friction takes a logarithm and powers, and math libraries
differ in their last digits. So this library does not follow "write new code so that it stays
possible" above (ADR 0026). The same program on the same system repeats a run to the last
bit.

The library is in SI: its defaults are water at 20 C, `water_at()` gives SI values, and the
0.1 m above is a length in metres. Nothing is converted.

## The stored velocity is half a step behind, in the other worlds

Worth knowing before reading the energy of a thrown or falling body.

The particle, rigid and spring worlds use semi-implicit Euler. Eliminating the
velocity from its two update lines gives

```text
x[n+1] - 2 x[n] + x[n-1] = dt^2 a(x[n])
```

which is exactly the Stormer-Verlet position recurrence. The trajectory is
therefore second-order accurate once started right, but the STORED velocity,
`v[n+1] = (x[n+1] - x[n]) / dt`, is a backward difference: it approximates the
true velocity at `t[n+1] - dt/2`, not at `t[n+1]`.

Two consequences, both first order in dt.

Supplying a physically self-consistent `(x, v)` pair at t=0 is a half-step
inconsistency: a body let go under gravity is `g t dt / 2` ahead of the parabola
after a time t. And every reported energy carries an offset of `(dt/2) dV/dt`, so
the energy of a spring swings about a mean, and the energy of a falling body drops by
`m g^2 dt^2 / 2` a step.

Gravity and charges had the same lag until issue #19. In `scenarios/two_body.scn`
it made the separation wobble by 5e-4, about 500 times the physical 1e-6.

## Coordinate magnitude budget

Two distinct limits, neither of them `DBL_MAX`, and the smaller one is the one
worth remembering.

### The one you can actually reach: about 1e12

In the particle, rigid, spring and car worlds `position += velocity * dt` stops advancing
once `|v * dt|` falls below half an ulp of the coordinate, and rounds to a FULL ulp
when it sits just above half one. The threshold is `|x| > 2 v dt / eps`, which is `9.0e15 * (v dt)`.

Measured, one body drifting at 1 m/s with `dt = 1e-3` for 5000 steps, so it
should travel exactly 5.0:

| coordinate | travelled | error |
|---|---|---|
| 1e12 | 4.8828125 | 2.3 per cent short |
| 1e13 | 9.765625 | 1.95x too far |
| 1e14 | 0.0 | frozen |

Gravity and charges move twice a step by `velocity * dt / 2`, so for them the
threshold is half of that, `4.5e15 * (v dt)`: the same body travels 4.8828125 at 1e12,
9.765625 at 5e12 and is frozen at 1e13.

The row that goes too far is the one to fear: the body moves at almost exactly twice its
stated speed. And nothing in the output can show it, because every diagnostic
is computed from `velocity`, which the rounding never touches. Energy and
momentum read as perfectly conserved throughout.

**Budget: keep `|x|` below about 1e12 for metre-scale motion at millisecond
steps.** Scale it with `v * dt` if either differs. No world refuses to go beyond it, because
the useful limit depends on how much precision a given simulation needs, not on what is
representable.

**A run says so when something in it is too far out** (issue #109, ADR 0029,
`malloy/scenario/rounding.hpp`). For each thing that can move, scenes and the terminal app add
up the most that rounding can have taken from its moves, in each step and along each axis
`min(ulp(x) / 2, |v| dt)`, and for gravity and charges twice that with `dt / 2`. The thing is
marked when the length of this sum is more than

- a thousandth of its size (the radius, or the smallest half width of a box), or of the
  distance to the middle of the nearest other thing. Alone and without a size: of the way
  that it has gone since it was placed or last pushed, against what was lost since then, and
  after a thousand steps.
- and a billionth of the way it has gone since it was placed or last pushed.

The sums are compared at every tenth step. How late a mark can be is in the ADR. One that is
placed where `ulp(x)` is more than that thousandth is marked before its first
step. Nothing in the run changes. What the sum does not count: the error of the integrator,
what pull makes of an error afterward, turning, and position correction in contacts. A
library that is used on its own does not warn.

### The one that is validated: about 1.34e154

Everything that squares a vector reaches infinity above `sqrt(DBL_MAX)`, while
the vector itself is still finite. `is_valid` used to test only `is_finite`,
which accepts up to 1.8e308, so a window covering the entire upper half of the
exponent range reported a world as sound while every energy it printed was
`inf`.

Every body type now requires `math::is_squarable` on its position and velocity,
so that window is closed. The same reasoning bounds `softening` in the N-body
and charge domains, and the endpoint separation of a spring.

Two neighbouring windows have since closed as well. A rigid body's own kinetic
energy (2D), or its momentum and spin (3D), must now be finite or squarable, so
a huge mass or inertia is refused rather than printing `inf` (issue #51); and a
particle step whose wall tallies overflow is rolled back like any other
non-finite state (issue #50).

## Validation rules

Every world has a `validate()` that returns a `sim_core::StepStatus`: `Ok`,
`InvalidSettings` (a setting is unusable: `dt <= 0`, a restitution outside
[0, 1], a negative friction, `G`, Coulomb constant or softening, a wall
temperature that is negative or not finite, a timestep outside the spring network
bound) or
`InvalidState` (a body is unusable: a non-positive mass, a position or velocity
that is not squarable). Each world's header lists exactly what its
`validate()` checks.

`step()` validates before and after the update. On a failure it restores the
pre-step state (in the particle worlds that includes the wall tallies and the
random stream) and returns the failing status. Nothing throws for a normal
validation failure, and the scenario parser returns a status rather than
throwing too. The parser checks only syntax and resource caps; semantic rules
live in exactly one place, the world's own `validate()`.

For both charge worlds, the Coulomb constant is finite and non-negative (#108),
as the N-body gravitational constant is. Zero switches off the pairwise forces;
each particle's charge keeps its sign. A negative constant parses as a number, and
the world refuses it as `InvalidSettings`, also when it is set in a running world or
by a change in a scene file. A future custom-universe mode (#107) will need rules of
its own for the laws it allows.

A `StepStatus` is a category and names no body. For a scenario that is refused
before it runs, `scenario::problems()` finds the object and the reason (#71). It
asks the same `is_valid()` that `validate()` asks, about one value at a time, and
adds no rule (ADR 0018). A step that fails still reports only the category. In a
`PipeWorld` the usual reason can be asked for: `trapped_junction()` names a junction that
more water is put into than can leave it. `validate()` does not refuse that, because the
valves that a person shuts can bring it about.

Some starts pass `validate()` and are still probably mistakes: overlapping
bodies, a body below a ground plane, a particle outside its walls.
`scenario::warnings()` lists them for the 3D types. They stop nothing.

## State accessors

Every world exposes its live state through a const reference to a vector it
owns: `bodies()` in the N-body, rigid and spring worlds, `particles()` in the
particle and charge worlds, `cars()` and `tallies()` in the car world, `vessels()`,
`pipes()`, `vessel_tallies()`, `pipe_tallies()` and `heads()` in the pipe world, and
`warm_contacts()` in the two rigid worlds.
The same contract applies to all twelve worlds: `NBodyWorld`, `NBody3DWorld`,
`ParticleWorld`, `ParticleWorld3D`, `RigidWorld`, `Rigid3DWorld`,
`SpringWorld`, `SpringWorld3D`, `ChargeWorld`, `Charge3DWorld`, `CarWorld` and `PipeWorld`.

The returned reference stays valid for the world's lifetime. Pointers,
iterators and `.data()` taken from it do not survive a call to `step()`. A
successful step writes the new state into that vector. A step that fails
after the update rolls back by swapping the live vector with the world's
snapshot, so a pointer, iterator or `.data()` obtained before the step then
names the discarded buffer, which typically holds the invalid values the
step just rejected. The accessor itself still reports the rolled-back
pre-step state. Call the accessor again after each `step()`, and do not
keep a pointer, iterator or span into the vector across a step. The rigid
worlds swap the warm-start contacts with the bodies (ADR 0011). A call that
changes a world between steps (ADR 0020) ends such pointers as a step does.

A scenario can hold a world's bodies, its settings and its random stream, but not its elapsed
time, its tallies or the warm-start contacts. So a run started from another
run's present state (`scenario::moment()`) begins at tick 0. Measured from the
midpoint of each 3D template, it was bit-identical to the run it came from in 14
of 15, and in `box_stack.scn`, where bodies rest on each other, within 1.7e-6 over
the next 2,500 steps.

Infinite mass and inertia are allowed in one place: a 2D rigid body, where
they mean immovable, per quantity (`docs/03`, `malloy_rigid`). The 3D rigid
domain has no
immovable bodies, only ground planes
([#74](https://github.com/MalloyTheDev/malloy_sim/issues/74)).
