# 07 - Post-M5 Roadmap

M1-M41 are complete, so this is the live roadmap for what comes next.

Treat each entry as its own milestone: start it when the project lead has planned it, and
build one milestone at a time. The all-in-one goal (`CLAUDE.md`,
`docs/decisions/0006-multi-domain-dispatch.md`) does not license building ahead.
Breadth is earned by finishing domains, not by scaffolding for them.

`docs/decisions/0013-the-roadmap-after-m41-is-gated.md`, accepted by the owner with
changes on 2027-01-01, holds what comes next to three gates (publication, correctness,
library) and classifies every candidate as a foundation, a scientific domain, a pack, or
an application before it is scheduled. The order of work below was approved the same
day. It records priority, not authorization, and every step still needs its own scope
report. Milestones are planned by the project lead without per-milestone owner approval.
These still escalate to the owner, unchanged: spending or paid compute, licensing,
public releases and tags, force-push or history rewrites, disabling security controls,
branch-protection changes, and hard-to-reverse decisions about public APIs, file formats
or architecture. Proposed ADRs still need the owner's decision before they are accepted.

## The bar for "done"

A domain is finished when it has all four (`CLAUDE.md` rule 16):

1. validation of its own settings and state, returning status rather than throwing;
2. an invariant or conserved quantity checked by tests;
3. malformed and boundary input tests;
4. at least one scenario template in `scenarios/`, with a documented expected
   result and at least one `# check` line (`docs/05`).

A pack (ADR 0021) is finished when it has a model its library accepts, a known answer
written before the run, a test that fails when the model is broken, a trust label and
its credits.

## Complete

```text
M6  - stabilize N-body diagnostics      [done]
M7  - minimal scenario/config loading   [done]
M8  - simple 2D debug visualization     [done]
M9  - collision primitives              [done]
M10 - colliding particles               [done]
M11 - 2D rigid body basics              [done]
M12 - ballistics/projectiles            [done]
M13 - springs and oscillators           [done]
M14 - rigid-body contact response       [done]
M15 - gravity for rigid bodies          [done]
M16 - halfplanes, for true flat ground  [done]
M17 - Coulomb friction                  [done]
M18 - charged particles (E and B)       [done]
M19 - Vec3 and 3D gravity               [done]
M20 - Quat and torque-free 3D rotation  [done]
M21 - constant applied torque on a 3D body [done]
M22 - a sphere bouncing on a 3D ground plane [done]
M23 - Coulomb friction for 3D contacts     [done]
M24 - sphere against sphere                [done]
M25 - 3D mass properties (inertia tensor)  [done]
M26 - box mass properties and combine      [done]
M27 - mesh mass properties (any shape)     [done]
M28 - a constant applied force (wrench)    [done]
M29 - charged particles in three dimensions [done]
M30 - an oriented box on a ground plane     [done]
M31 - spring networks in three dimensions   [done]
M32 - colliding particles in three dimensions [done]
M33 - box against box (SAT)                 [done]
M34 - box against a sphere                  [done]
M35 - Coulomb friction for particles        [done]
M36 - 2D oriented boxes (SAT)               [done]
M37 - a 2D box on a ground plane            [done]
M38 - a hard-disk gas (kinetic theory)      [done]
M39 - thermal walls (heat flow)             [done]
M40 - per-point iterative contact solver    [done]
M41 - real-time 3D rendering                [done]
```

## The order of work

Approved by the owner on 2027-01-01 (ADR 0013, section 8). The same day the owner
added step 6b and, as a direction only, steps 19 to 24 (ADR 0021). Step 7b was added on
2027-01-02 (ADR 0028). "Direction" means where the work is meant to go. This
is the only copy of the order.
The steps are not milestone numbers: a milestone gets its number when it starts.

| Step | What it brings | State |
|---|---|---|
| 1 | Change a running world: add, remove, replace and push things between steps (ADR 0020) | Under way: in the libraries. The viewer adds, changes, throws and removes things and changes settings |
| 2 | One scene: one set of units, materials, one undo and one file for every science (`malloy_scene`, ADR 0022; ADR 0016 for units) | Under way: one science, units, changes, undo and the scene file are in the library, and the viewer runs on it, opens it and saves it. Materials wait for friction and bounce per object in `malloy_rigid` |
| 3 | A world view and a lab view of the same scene, with the error shown (#64 is a first part) | Under way: both views are in the viewer. Things can be changed in them while the scene runs. What a run is compared with is not in |
| 4 | A car on a straight road (`malloy_cars`, ADR 0024) | Under way: the library is in, and cars in a scene with six scene files, which the viewer draws, changes and adds to. What a run is compared with is not in |
| 5 | Everyday pressure: tanks, pipes, pumps (`malloy_pipes`, ADR 0026) | Under way: the library is in, and tanks and pipes in a scene with six scene files, which the viewer draws and changes. Two graphs of the lab, and water in scripts, are not |
| 6 | Continuum heat, and hot metal in water | |
| 6b | Rates: one solver library for amounts that change each other. The first three packs are a heartbeat, a crop, and an outbreak with births and deaths (ADR 0021) | |
| 7 | Nodes, scripts and imported models that fill a scene, and one run tried many times | Under way: scripts are in the library `malloy_script` and the Script tab (ADR 0025), and nodes in `malloy_nodes`, with nodes that people make themselves and typed formulas (ADR 0027). The Nodes tab shows a graph, changes it and builds from it. The library that reads models from other programs is in too (`malloy_gltf`, ADR 0030), and a scene can hold them (ADR 0031). One scene can be tried many times with one number changed, in the library (ADR 0032). Saying yes to a script in a node of one's own, models on a screen, and a screen for "try many" are not in |
| 7b | Models made by hand: a tab to shape points, edges and faces and to stack modifiers, with the real mass (`malloy_model`, ADR 0028) | The library is in. The tab, the scene's part and the nodes are not built and come after step 7 |
| 8 | A steady force and turning push on one body, solved with its contacts (`CLAUDE.md` rule 5). On it, a person's own typed forces and When rules ("when this happens, do that"), approved on 2027-01-02 | |
| 9 | The car on four wheels, and boats that float | |
| 10 | The tides of a planet, then ponds and floods | |
| 11 | A kettle, a wheel and a lamp, then a small factory | |
| 12 | Imported shapes that collide, then joints and motors | |
| 13 | A power plant, checked against real ones | |
| 14 | Shape, material and texture nodes, and cutting one shape with another | Waits for step 7b |
| 15 | Chemistry and circuits. The reactions are packs on the rates library | |
| 16 | Large piles of bodies, fast enough for a game (#85) | |
| 17 | Materials up close, sound and light | |
| 18 | Flow, soft and breaking solids, magnetic fields, relativity, and quantum, the last of the physics steps | |
| 19 | Life, bodies and climate, as packs on the rates library | Direction |
| 20 | Chance: random events counted over many tries | Direction |
| 21 | Agents: many individuals with simple rules | Direction |
| 22 | Queues and events: jobs that wait, get served and move on | Direction |
| 23 | Best choice and control: a search for the best value or the right control | Direction |
| 24 | Symbols and logic: one exact step at a time | Direction |

What depends on what:

- Everything from step 3 on needs step 2.
- After it, three lines of work can mostly move side by side: motion (4, 8, 9, 12,
  16), the app (3, 7, 7b, 14), and water, heat, rates and power (5, 6, 6b, 10, 11, 13).
- Rates needs the scene with its units, and the shared check reader (#64). It comes
  right after heat because more sciences share it than any other kind of math.
- Step 7b needs step 7, and step 14 needs step 7b. A model made by hand touches as one box
  until step 12.
- Boats also need step 5, shapes that collide need step 7, and the kettle's wheel
  needs step 8.
- Step 15 comes after the third line, although chemistry itself needs only steps 6
  and 6b. Steps 17 and 18 are the last of the physics.
- Step 19 can start as soon as 6b works. Steps 21 and 22 need 20. Step 23 needs 6b,
  for the things it controls. Steps 20 and 24 need only the scene. None of steps 19 to
  24 needs step 18, so any of them can move up once what it needs is in. "Need" is
  about order: no solver library links another (ADR 0006).

"Side by side" says what does not wait for what. Work is still one milestone at a
time.

Decided with it:

- **Gravity and charges get a half-step start,** before version 0.1.0 is public.
  **Done** (issue #19), as half the move on each side of the kick, which is more
  accurate again than a start-up kick alone. Five templates move, each closer to the
  exact answer (`CHANGELOG.md`, [Unreleased]).
- **Water is several small libraries,** one for each kind of water, so that each can
  be proven. Water made of particles comes last.
- **Results that are the same on every computer** are not promised in 0.1.0
  (`docs/04`, Determinism scope).

Approved by the owner on 2027-01-02: the code for nodes (ADR 0027) and for the ocean, a
person's own typed forces and When rules in step 8, and four third-party libraries:
imgui-node-editor (MIT), tinygltf (MIT) and Wuffs (Apache 2.0 or MIT) for step 7, and
Manifold (Apache 2.0), kept to one exact version, for cutting shapes at step 14 (ADR 0028).
Each part still waits for its turn in the order. imgui-node-editor is in the viewer, and tinygltf
and Wuffs are in, inside `malloy_gltf` alone (ADR 0030). Manifold is not.

These still need the owner's own yes: making 0.1.0 public, and any other new third-party
library.

## What is next: milestone candidates

One milestone is under way: the GUI over the viewer
([#81](https://github.com/MalloyTheDev/malloy_sim/issues/81)), authorized on
2027-01-01. The GUI is in the repository (`CHANGELOG.md`, [Unreleased]); its
checks on a Windows display are still to do, and it has no number until they
are done.

Making scenarios in the app is under way beside it, approved by the owner on
2027-01-01 (ADR 0018, `docs/research/scenario-making/SCOPE.md`). Its library part
is in the repository, and so is the library for scripts (ADR 0025). In the window a scene
begins on the start screen, is filled by hand or with a script, and is saved.

Changing a simulation while it runs was approved later that day (ADR 0020,
`docs/research/live-changes/SCOPE.md`). The worlds have the calls for it, and the
scene records the changes and goes back (step 2 above). The viewer adds, changes,
throws and removes things with them. Neither this nor
making scenarios has a number.

Nodes that fill a scene (step 7 above) were approved on 2027-01-02 (ADR 0027,
`docs/research/nodes/SCOPE.md`). The library part is in the repository: typed formulas,
graphs that a scene keeps, and the nodes that build. So is the Nodes tab of the viewer, with
making nodes of one's own, all but saying yes to a script in one. It has no number.

Importing models belongs to the same step and was approved the same day (ADR 0030,
`docs/research/gltf/SCOPE.md`). The library `malloy_gltf` is in the repository, and so are models
in a scene and its file (ADR 0031). Drawing one and opening it in the window are not built.

One scene tried many times belongs to it too and was approved with it (ADR 0032). The library part is
in `malloy_scene`. The panel, the graph and the thread for it in the window are not built.

A car on a straight road (step 4 above) was approved on 2027-01-01 (ADR 0024,
`docs/research/car/SCOPE.md`). Its library is in the repository, and so are cars in a scene
with their scene files, which the terminal app runs and the viewer draws. The domain meets `CLAUDE.md` rule 16.
The step is not done until its screens are, and it has no number.

Tanks, pipes and pumps (step 5 above) were approved on 2027-01-02 (ADR 0026,
`docs/research/everyday-pressure/SCOPE.md`). The library is in the repository, and so are
tanks and pipes in a scene with their scene files, which the viewer draws and changes. The domain meets
`CLAUDE.md` rule 16. The step is not done until its screens are, and it has no number.

Models made by hand (step 7b above) were approved on 2027-01-02 (ADR 0028,
`docs/research/model/SCOPE.md`). The library `malloy_model` is in the repository, and only
`malloy_gltf` uses it yet, to weigh. It has no number.

Packaging the libraries for other projects
([#82](https://github.com/MalloyTheDev/malloy_sim/issues/82)) was approved
by the owner on 2027-01-01 and is in the repository (ADR 0019,
`docs/research/issue-82/SCOPE.md`, `docs/13_USING_THE_LIBRARIES.md`). The first
release is not made: it waits for the owner.

The smaller candidates are open GitHub issues (#64 and #85 belong to steps 3 and
16 above), labelled
`milestone candidate`, each with a scope sketch; none is started until the
project lead plans it, and it gets a number only then.

| Issue | Candidate | Track |
|---|---|---|
| [#74](https://github.com/MalloyTheDev/malloy_sim/issues/74) | immovable 3D bodies (parity with 2D `rigid_static`) | 4 |
| [#48](https://github.com/MalloyTheDev/malloy_sim/issues/48) | box against disc in 2D (until then, a 2D file that mixes the two is refused) | 1 |
| [#75](https://github.com/MalloyTheDev/malloy_sim/issues/75) | a piston (moving wall) to do work on a gas | 3 |
| [#76](https://github.com/MalloyTheDev/malloy_sim/issues/76) | per-wall accommodation coefficients (partially diffuse thermal walls) | 3 |
| [#77](https://github.com/MalloyTheDev/malloy_sim/issues/77) | a local temperature and density profile measurement | 3 |
| [#79](https://github.com/MalloyTheDev/malloy_sim/issues/79) | a uniform-grid broadphase for the particle domain | 3 |
| [#78](https://github.com/MalloyTheDev/malloy_sim/issues/78) | uniform gravity for spring networks | 1 |
| [#64](https://github.com/MalloyTheDev/malloy_sim/issues/64) | one shared `# check` evaluator for the tests and the app | 2 |
| [#85](https://github.com/MalloyTheDev/malloy_sim/issues/85) | a rigid broadphase and a runtime contact-work budget, so large rigid scenes run | 4 |

Open bugs are issues too; the ones that qualify a claim are noted where the
claim is made. Fixing a bug is not a milestone, but a fix that changes an integrator or a template's numbers
is a deliberate change recorded in `CHANGELOG.md`.

## The gates after M41 (ADR 0013)

Three gates, in order:

1. **Publication.** M41 is reviewed, its Linux CI job runs green on a branch
   and pull request, and the owner approves the merge. **Passed for M41 on
   2026-10-12:** CI was green on pull request #87, the owner merged it
   (`2910de8`), CI was green again on `main`, and the manual input and HiDPI
   checks were done (`CHANGELOG.md`, [M41], Verified after merge).
2. **Correctness remains open.** Each numerical fix requires separate
   review, regression tests and scientific documentation.
   - The 3D rotation fix (#88, PR #91, `dcef752`) replaced forward Euler
     with symmetric splitting. The contact geometry (#57, PR #102),
     check harness (#63, PR #103) and template checks (#67, PR #104)
     have also landed.
   - Both spring worlds now enforce the [network timestep
     bounds](04_NUMERIC_AND_PHYSICS_CONVENTIONS.md#spring-network-timesteps)
     for stiffness and axial damping (#89).
   - The free-precession test now uses physical moments (#94). Mass
     builders normalize accepted frames (#105). The rigid world checks
     the principal moments and the gyroscope uses a physical body (#86).
   - Fast pairs can still pass through each other between steps, by
     decision: the limit is stated in docs/04, the particle and rigid worlds
     count the passes, and the app warns (#90). No result changed. Continuous
     collision would be its own milestone.
   - Gravity and charges take a second-order step, so an orbit's error falls with
     the square of the timestep (#19).
   - A 3D ball whose centre a step leaves on a box's face now bounces off that face
     (`docs/research/box-sphere-contact/SCOPE.md`).
3. **Library.** [#82](https://github.com/MalloyTheDev/malloy_sim/issues/82)
   meets the acceptance criteria in ADR 0013, including a minimal external
   consumer: a separate project that installs the packages, links only
   `malloy::nbody`, and reproduces a verified N-body test case directly through
   the installed public API, without the scenario dispatcher. **Built on
   2027-01-01,** beside the open #90 by the owner's decision, and checked by
   `malloy_package_consumers` (ADR 0019). The first release waits for the owner.

Beside the order of work above, these are scheduled by dependency:

- **A real application integration.** One of the owner's own projects
  consumes the installed packages. This is distinct from the library gate's
  minimal consumer test.
- **The shared spatial index,** a design candidate for
  [#79](https://github.com/MalloyTheDev/malloy_sim/issues/79) and
  [#85](https://github.com/MalloyTheDev/malloy_sim/issues/85). It is
  justified once both show compatible requirements.
- **Small extensions of existing domains,** each when a demonstrated
  dependency or consumer requires it.

**The GUI** ([#81](https://github.com/MalloyTheDev/malloy_sim/issues/81)) is
not scheduled by ADR 0013. It is an application milestone that needed its own
authorization, and the owner gave it on 2027-01-01 with the choice of toolkit
(ADR 0017). Its scope report is `docs/research/issue-81/SCOPE.md`.

**Every candidate is classified first:**

- **Foundation:** reusable support with no physics of its own, extracted only
  when a second real consumer demonstrates the need.
  - Units were triggered: the scene, materials and every new domain need them
    (ADR 0016, in for scenes).
  - The trigger of the spatial index has not been met.
  - [#64](https://github.com/MalloyTheDev/malloy_sim/issues/64), the shared
    check evaluator, is testing and validation infrastructure.
- **Scientific domain:** a new library, or an extension or measurement of an
  existing one.
- **Pack:** one science as text files on a solver library that is already here
  (ADR 0021). Population and agent models (ecology, epidemiology, planetary
  generators) are packs. None is started without its own scope report.
- **Application or integration:** a consumer of the libraries.

## Track 1: classical mechanics depth (complete)

This was the committed stretch after M5. It turned one working domain into
five, produced the first real template library, and is now complete; its
remaining depth is in the candidates above (#48, #78), and M40 (the per-point
contact solver, ADR 0011) returned to it.

M9 shipped as a support library rather than a domain: `malloy_collide` works on
shapes, not bodies, so it has no world and no scenario template, and rule 16
does not apply to it any more than it does to `malloy_ascii`. M10 is what makes
collision demonstrable.

Track 1 is complete, including the rigid-body contact response that M11
promised and left unnumbered. It became M14.

M14 gave `RigidBody2D` a collision radius and made infinite mass and inertia
mean immovable, which is the representation M11 deliberately deferred on the
grounds that nothing needed statics until contact response did (ADR 0007).
Contacts were disc against disc: oriented boxes and SAT were left to their own
milestones, which became M33 (3D) and M36 (2D).

M15 added a uniform gravity field to the rigid domain, applied before the
position update so the integration stays semi-implicit Euler. It is an
acceleration rather than a force, so it does not scale with mass and static
bodies are skipped explicitly. Rotation under gravity is emergent: the field
acts through the centre of mass and generates no torque on its own, but a
contact away from the centre of mass does, so bodies rock and tumble without
any new machinery. `malloy_rigid` still has no force or torque accumulators.

M16 added `collide::Halfplane` and ground planes in `RigidSettings`. Before it,
a floor had to be built from overlapping discs, whose contact normal swings by
up to 14.48 degrees as a body moves along it, because it points at whichever disc
centre is nearest. A plane's normal never turns. It is also the only pair in
`malloy_collide` with no degenerate case, since the plane supplies the direction
instead of it being inferred from two centres.

M17 added Coulomb friction, which is what makes the flat normal worth having.
A tangential impulse clamped to the friction coefficient times the normal
impulse gives rolling, spin-down, backspin reversal and static holding, none of
which existed before, and it needs no new state on a body and no force
accumulator: friction is computed and consumed inside a contact exactly as
restitution is. Until M40 static holding was not exact: gravity moved a body
before friction acted, so a body inside the friction cone crept down a slope at
`g sin(theta) dt` per unit time. M40 solves contacts before positions move,
which closed issue #44.

What M17 makes visible is the next pressure point. Friction makes stacking look
achievable, and the solver is a single pass with no iteration, so a stack will
not stand. That is where sequential-impulse iteration and then a constraint
solver start pulling, and a constraint solver is where a `Constraint` base class
grows. Rule 12 exists to stop exactly that, so it is named here and deferred
rather than left to drift in. The box contacts of M30 to M37 sharpened it: even
one box on a floor did not fully come to rest. M40 built the per-point solver
without that base class: plain per-point structs local to each world, warm-
started, stopped at a tolerance with a fixed cap (ADR 0011).

M13 shipped as a separate `malloy_springs` domain rather than as springs inside
`ParticleWorld`, because a spring network is interaction topology rather than
environmental configuration. It also introduced the first many-to-one force
pipeline here. `SpringWorld` is deliberately a local composition boundary and
not the engine-wide force architecture
(`docs/decisions/0008-spring-world-is-a-local-composition-boundary.md`).

M12 shipped as uniform gravity in `malloy_particles` rather than a separate
library. A 2D projectile is a colliding particle under gravity, and a dedicated
domain would have duplicated almost all of `malloy_particles` for one extra
setting. Gravity is world configuration, not body state, so no body type
changed and ADR 0006 is unaffected. It defaults to zero, so every earlier
scenario runs bit-identically.

M11 promised that rigid-body contact response would be "its own milestone", but
no such milestone was ever numbered until M14. It was the gap between M9
(collision geometry) and M11 (rigid bodies), and it also needed static,
infinite-mass bodies, which M11 deliberately left unrepresented.

M11 shipped as free motion plus impulses: no persistent forces, no force or
torque accumulators, and no rigid-body contact response. Forces belong with
ballistics, where gravity is the point, and contact response is its own
milestone.

M10 was re-scoped from rigid bodies to colliding particles, so that collision
became demonstrable one milestone sooner and the project gained a second real
domain. Rigid bodies (orientation, angular velocity, torque) moved to M11.

M11's ownership boundary was settled in advance and recorded in
`docs/decisions/0007-rigid-bodies-own-their-state.md`: a dedicated
`RigidBody2D`, not a widened `Body2D`. 2D only, so scalar angle and scalar
inertia; quaternions and inertia tensors stayed with the 3D milestones.

## Track 2: the multi-domain shell

The scenario `type` key and the dispatch switch landed in M10, because that is
when a genuine second world type first existed. It now selects between ten
scenario types across the five domains. What remains is hardening, and it is
deliberately not numbered: a number written down before the work is assigned is
a number that collides with whatever actually ships. This block used to read
`M14`, which M14 then became something else.

Since M14 the shell has gained, without a milestone number: `# check` lines
compared against a real run, documentation counts derived from the code, the
layering test, resource caps on the scenario file, escaped error messages, and
fuzz targets (`docs/05`, `docs/06`). The open hardening work is tracked as
issues, among them one shared `# check` evaluator so a user's own scenario
checks can run ([#64](https://github.com/MalloyTheDev/malloy_sim/issues/64))
and template coverage gaps
([#70](https://github.com/MalloyTheDev/malloy_sim/issues/70)). Continuous
integration has run the builds, every test and a short fuzz run on every push
since issue #66.

## Track 3: wider domains (direction, not commitment)

Candidates, roughly in order of how well they fit the existing foundation.
Some now have a step in the order of work above. The others are not scheduled.

```text
thermodynamics, beyond M39: a piston (#75), accommodation coefficients (#76),
    a temperature and density profile (#77), a particle broadphase (#79)
continuum heat (step 6, the third new science)
waves (a later candidate)
fluids (SPH, 2D), the last kind of water, after the neighbour search
solids (FEM), deferred; rotational objectivity to be validated for
    finite-rotation use
vehicles (a car on a straight road at step 4, which runs from scene files; on four
    wheels at step 9)
water in tanks, pipes and pumps (step 5, which runs from scene files); water hammer and air
    in pipes are not scheduled
```

Electromagnetism came off this list and shipped as M18. Thermodynamics started
as M38, and like ballistics in M12 it was measurement on an existing domain, not
a new one: a box of `malloy_particles` particles read as a gas, with a
temperature, a wall-impulse tally giving the pressure, relaxation statistics,
and a deterministic `lattice` start. The two hard-gas templates match Henderson
(2D) and Carnahan-Starling (3D) once the walls are accounted for.
M39 added thermal walls, which needed the project's first random numbers: a
seeded SplitMix64 owned by the particle world, consumed in a fixed order and
rolled back with a failed step (ADR 0010). A gas now relaxes to its walls'
temperature and conducts heat between a hot and a cold wall, and the
free-molecular heat flow between two thermal walls is tested against its
closed form. What follows needs a moving wall: a piston, and with it work
(#75). Accommodation coefficients (#76) would change the number of random draws
per bounce, so they are an ADR-level change to the draw-order contract.
Fluids (SPH) would be a genuinely new domain, with a neighbour search that the
O(N^2) pair loop cannot afford; the particle broadphase (#79) is the first step
in that direction.

ADR 0013 records what some of the new sciences are checked against. The others get
that in their scope reports:

- **Continuum heat** comes third, after a car on a straight road and everyday
  pressure. Its scheme has an exact discrete reference. Under forward-time
  centred-space differencing, a sine mode of wavenumber k is multiplied every step by
  1 - 4 r sin^2(k dx / 2), with r = alpha dt / dx^2. That is exact for the
  recurrence, not for continuous diffusion, which needs its own convergence
  study.
- **Waves have a matching test** only for the standard centred one-dimensional
  scheme at Courant number 1, with a consistently initialized one-way wave on a
  periodic grid.
- **SPH waits** for the neighbour search.
- **A FEM proposal** must show it gives no stress under a rigid rotation
  within its stated validity regime.

Unnumbered on purpose. These were once written as M15 to M18, and M15 then
shipped as gravity for rigid bodies, so the labels pointed at the wrong
work. A candidate gets a number when it is started, not before.

## Track 4: dimension and presentation

This is where the project is ultimately headed, and the reason it is worth
saying so is that it changes how the current code should be read.

```text
Vec3 and 3D gravity    [done, M19]
quaternions and torque-free 3D rotation [done, M20]
a constant applied torque on a 3D body [done, M21]
sphere against a ground plane          [done, M22]
friction for 3D contacts                [done, M23]
sphere against sphere                   [done, M24]
a general inertia tensor               [done, M25: compound spheres, parallel axis, diagonalized]
a box mass primitive, and combine      [done, M26: three moments, tilt, compound assembly]
mass properties of an arbitrary mesh   [done, M27: signed-tetrahedron volume integrals]
a translational force on a 3D body     [done, M28: constant force setting, F/m, no accumulator; the `force` key since #47]
an oriented box against a plane        [done, M30: penetrating corners; every corner solved since M40]
box against box (SAT, edge-edge)       [done, M33: the clipped manifold; every point solved since M40]
box against a sphere                    [done, M34: the box's nearest point to the sphere centre, the last movable pair in 3D]
3D versions of every domain            [done: nbody M19, rigid M20, charges M29, springs M31, particles M32; not for a car on a road, which moves along a line, or for water in pipes, which knows only heights]
immovable 3D bodies                     [candidate, #74]
a per-point iterative contact solver    [done, M40: resting boxes and short stacks, ADR 0011]
rendering in 3D         [done, M41: malloy_viewer over the run layer and malloy_view3d, ADR 0012]
a GUI, UI and UX        [under way, #81: the GUI is in (ADR 0017); its checks on a Windows display are not done]
models made by hand                     [under way, ADR 0028: the library is in; the tab, the scene's part and the nodes are not built]
making scenarios in the app             [under way, ADR 0018: new scenes, adding, saving and scripts are in the window]
nodes that make things for a scene      [under way, ADR 0027: the library and the Nodes tab are in; saying yes to a script in a node is not]
the libraries as a CMake package        [in, #82: eleven libraries, ADR 0019; no release yet]
```

M19 took the first step and deliberately took the smallest one. N-body is the
only domain with no contacts and no orientation, so it needed `Vec3` and
nothing else, which let quaternions and inertia tensors stay deferred rather
than be built speculatively.

M20 scoped the same way and got the sharper physics for it. Torque-free
rotation needs no contacts, no collision geometry, no forces and no solver, so
none of those had to be built ahead of their milestone; what it does need is
the one thing 3D has that 2D does not. `RigidBody3D` therefore stores three
principal moments rather than a 3x3 matrix, and still does: M25 to M27 brought
the general tensor as a construction step, diagonalized before it reaches a
body (ADR 0007).

Unnumbered, like Tracks 2 and 3, for the same reason: a milestone gets a number
when it starts. These were once M19 to M21, and other work has since shipped
into the numbers below them.

**3D is the destination, not a possibility left open.**
`docs/decisions/0009-three-dimensions-are-the-destination.md` records what that
means for the code: which 2D decisions are deliberate specializations of their
3D forms and which would have to be replaced. In short, the scalar angle and
scalar inertia in `malloy_rigid` are the 2D cases of a quaternion and an
inertia tensor, and the integrator, the fixed timestep, the validation and
status model, the scenario dispatch and the impulse formulas carried over
almost unchanged, as the amendments to ADR 0009 record. `malloy_ascii`
and the 2D area properties do not carry over; the terminal app draws a 3D
world as an orthographic flattening onto the xy plane, and since M41 the viewer
draws it in 3D.

M41 provides the existing 3D viewer; further 3D, viewer and GUI capabilities
remain milestone-gated. Nothing more is added before its own milestone, and
the 2D types stay supported (`CLAUDE.md` rule 6). M41 chose raylib 6.0 and
confined it to the viewer (ADR 0012); the GUI (#81) is built over the
same run layer and render model, with its toolkit confined to the viewer too
(ADR 0017). The simulation libraries stay free of any graphics dependency, so
the rendering consumes them the way another project would.

## Track 5: quantum, and the sciences that are packs

```text
quantum (unnumbered)
sciences as packs on shared solver libraries (ecology, epidemiology, planetary
    generators and other population or agent models among them; steps 6b and
    19 to 24; ADR 0021)
```

Quantum is the last of the physics steps, as its own library here, after an isolated
prototype (the owner's decision, 2027-01-01). It needs clean boundaries and must not
pollute the classical simulation types. This line once read `M22 - quantum`; M22 shipped
as a sphere bouncing on a 3D ground plane, which is why nothing here carries a number.
