# CLAUDE.md - MalloySim Project Instructions

This file is for Claude or any AI coding assistant working inside this repository.

## Role

Act as a strict technical co-developer and reviewer.

Your job is to help build MalloySim one milestone at a time without scope creep.

## Project identity

MalloySim is a from-scratch **all-in-one science simulator** in C++20. It started with
physics, and physics is all it runs today.

The goal is a robust, flagship-quality simulator spanning every science that has
something to work out, each shipping ready-to-run templates with a known answer and a
label that says how far to trust it (ADR 0021).

It is meant to become a science workstation: people build a world of any kind, run
it, read exact numbers from it, and take the result into their own projects. The
world can be a planet, a road with a car, a power plant or a bench. The owner approved that goal
and the order of work on 2027-01-01 (ADR 0013, `docs/07_POST_M5_ROADMAP.md`).
Today each domain still runs alone.

It is built as **many concrete domain simulations behind a thin shared shell**,
not as one generic engine. That is the central architectural commitment
(`docs/decisions/0006-multi-domain-dispatch.md`), and it is what makes the
all-in-one goal compatible with rules 11 to 13 below.

Simulation-first. MalloySim is meant to be SEEN: the destination is a
simulator rendered in 3D, with a GUI, UI and UX on top. The simulation comes
first only because the system has to exist, and be proven correct, before an
interface is built over it. Since M41 the 3D scenario types are drawn in real
time by `malloy_viewer`, which since #81 has a GUI; the terminal app remains the
base the project is built and verified on, and neither is the final product.
Depth over breadth: a domain is not finished
because it runs, it is finished when it validates its input, conserves what it
should, holds determinism, and ships tested templates.

### What it will never be

- a game engine clone
- a Unity/Godot/Unreal replacement
- a render-first project (it WILL be rendered, but the rendering is built over
  a finished simulation, never the other way round)
- a general-purpose editor (the app makes and changes scenes, and only what a
  scene file can hold, the models of a scene among it: ADR 0028)
- a plugin framework (a node that a person makes is data, ADR 0027)
- a scripting framework (a script or a node makes objects for a scene and never
  computes physics)
- a source for making, improving, aiming or spreading a weapon, a germ or a poison, or
  a judge of whether a real person is ill, guilty or dangerous, or how they
  will vote (ADR 0021, section 5)

Those are rejected on purpose, not deferred. ECS is a separate case: not
rejected, but not adopted until real access-pattern pressure exists (rule 3).

### Where it is going

**MalloySim is intended to become a 3D simulator, and as of M19 it has
started.** `math::Vec3`, `math::Quat`, `nbody::NBody3DWorld` and
`rigid::Rigid3DWorld` exist and ship with templates, so gravity runs in three
dimensions and rigid bodies rotate there, tumbling freely (M20), turning under
an applied torque (M21), bouncing off ground planes under gravity (M22),
rolling with friction (M23), colliding with each other (spheres in M24,
oriented boxes by the separating-axis test in M33, a box against a sphere in
M34), and pushed by a constant applied force to go with the torque (M28), and
their mass and inertia can be computed from geometry (M25), for spheres, boxes
and arbitrary triangle meshes (M27) assembled into compound bodies (M26). All
five domains now have a 3D form as well as a 2D one, and any two 3D primitives
collide. A sixth, a car on a road (below), has neither form: it moves along one
line. Nor has a seventh, water in pipes (below), which knows only heights. Rendering
landed in M41 (below); what remains of the 3D arc is immovable 3D bodies (#74) and the
last checks of the GUI (#81, below), each its own milestone.

Quantum is the last of the physics, as its own library here, and has not started
(ADR 0013).

**It is rendered.** Showing the simulation in 3D is the point of the 3D arc. M41 (issue #80, ADR
0012) added real-time rendering as a separate front end: `malloy_viewer` draws the five 3D types,
cars on a road, and water in tanks and pipes, with raylib 6.0 (pinned by SHA-256), over two pure
layers it shares with the terminal app, the run layer (`include/malloy/scenario/run.hpp`) and the
render model (`malloy_view3d`). The GUI (issue #81) is built over the same layers. The owner
authorized it on 2027-01-01 and chose its toolkit, Dear ImGui through rlImGui, for `malloy_viewer`
only (ADR 0017). The GUI is in: a start screen with the kinds of world, a list of scenes, run
controls, a timeline that goes back to any step, the things in a scene with their numbers, a Build
tab with a list of them and a tall timeline, and a lab with graphs, the readouts and what theory
says (`scene/answers.hpp`). It runs on `scene::Timeline` (ADR 0022) and never holds an index into a
world. Its checks on a Windows display are still to do, and the milestone is not complete until they
are. The settings and the things of a running scene can be changed in it, with Undo, and things can
be added, moved, turned, thrown and sized with the mouse, by the owner's decisions of 2027-01-01. It
opens scene files and saves into them, and writes no scenario file (`docs/11_GUI_SPEC.md`,
`docs/research/issue-81/SCOPE.md`).

**Scenarios will be made in it.** The owner approved this on 2027-01-01 (ADR
0018): a draft in editable fields, with Save, and then Lua scripts, which only make
objects for a scene (ADR 0025). A draft is the values of a scenario file and runs only by
being written and read back, so the parser and `validate()` stay the only judges.
The library part is in `malloy_scenario`: the writer, drafts, named errors and
warnings. The scripts are in `malloy_script`, the only library that has Lua
(`docs/16_SCRIPTS.md`, `docs/research/scenario-making/SCOPE.md`). The Script tab runs
them beside the window (`script_desk.hpp`).
**Nodes make things for a scene, as scripts do** (ADR 0027, approved 2027-01-02). A kind of
node is a value of an enum, and a person's own node is data: a group, formulas or a script.
The scene keeps the graph as text, a recipe, and `malloy_nodes` builds from it. A formula is
checked once (`malloy_formula`), and a scene file may hold one only in a recipe. The library
part is in (`docs/17_NODES.md`, `docs/research/nodes/SCOPE.md`), and the Nodes tab shows,
changes and builds a graph (`node_desk.hpp`, `gui_nodes.cpp`) and makes nodes of one's own
(`gui_own_nodes.cpp`, `own_nodes.hpp`). **NOT built:** the yes to a script in one.
**Models from other programs come in as glTF** (ADR 0030, `docs/research/gltf/SCOPE.md`, approved
2027-01-02). The library is in: `malloy_gltf`, the only one that has tinygltf and Wuffs. A file is a
stranger's: our own code asks about every number in it, no other file is opened, and a refusal is one
sentence. A look says nothing of what a thing weighs. A mass comes from a closed shape or from
the person, never from an open one. A scene holds such models by the hash of their files, which are
copied into the folder `models` beside the scene file (ADR 0031), and a name in a scene file never
leads out of that folder. A body made from one is a `Shape3`: it has the moments of the model and touches as
one box around its balance point. Keeping a model is no change of the run. `malloy_scene` and
`malloy_gltf` do not know each other. Models on a screen are NOT built.
**One scene is tried many times** (ADR 0032, `scene/try_many.hpp`, approved 2027-01-02). Each run is
a copy with one number changed and with the changes that the run has. Opened from `record_of()` it
gives the same bits. A run that never comes to its end has no result. The panel, the graph and the
thread in the window are NOT built.
**A running world can be changed between steps** (ADR 0020, approved 2027-01-01).
Every world has its own calls to add, remove and replace an object, to replace its
settings and to push an object. A refused call changes nothing, and the same
changes at the same ticks give the same run. Push a body with an impulse, never by
replacing it. In the app only the scene makes these calls. The viewer adds, changes, throws
and removes things and changes settings; what it adds is in `scene/ready.hpp`,
and what a new scene begins with in `scene/starts.hpp`
(`docs/research/live-changes/SCOPE.md`).

**One scene will hold every science.** The owner approved this on 2027-01-01 (ADR
0013, section 3). A scene is plain data: objects with a lasting number, in one set
of units, with one list of changes, one undo and one file. It lives in a library of its
own, `malloy_scene`, above every domain (ADR 0022,
`docs/research/scene/SCOPE.md`). A world view and a lab view will show the same scene.
At first a scene is one place with one clock. **Built:** a scene with ONE science, its
units (ADR 0016), the list of changes, going back, undo, and the scene file
(`docs/14_SCENE_FILE.md`), which the terminal app runs. **NOT built:** several sciences
in one scene, links and materials. A run is
changed only through `scene::Timeline`. Do not add a second list of changes or a second undo.

**Sciences that share a kind of math will be packs.** The owner approved this on
2027-01-01 (ADR 0021). One solver library will serve many sciences, and each of those is
then a folder of text files with no code in it, a known answer, a trust label and
credits. Life, medical and social sciences come in this way. The first such library is
rates, step 6b of the order of work. NONE of this is built.

**A car on a straight road is the first new science.** The owner approved it on 2027-01-01
(ADR 0024, `docs/research/car/SCOPE.md`). Its library, `malloy_cars`, is in. A car's place and
speed are one number each, and `CarWorld` alone moves it. Cars touch nothing, and every
number of a real car is published or is a named guess. Cars run in a scene, with changes and
undo, from six scene files (`scenes/car_*.mscene`), which are its templates for rule 16. No
scenario file can name them (`ScenarioType::Cars` is for the scene alone). The viewer draws
them, changes them and adds them.

**Tanks, pipes and pumps are the second.** The owner approved everyday pressure on 2027-01-02
(ADR 0026, `docs/research/everyday-pressure/SCOPE.md`). Its library, `malloy_pipes`, is in. A
hole, a valve and a pump are values of the one kind of pipe. Pipes are always full, and water
does not give way. All flows and levels are solved together in an implicit step with no largest
dt, and what the step itself costs is counted on a line of its own: never hide it in friction. A
vessel that a pipe holds is not removed. The push of this science is `pour()`. Its runs are not
promised to be the same on two computers, and nowhere may a screen or a document say that it is
fit for designing a real water supply, a dam or a pressure vessel. The network solver
(headers in `pipes/detail/`) stays there until a second science needs it. Tanks, junctions, lakes
and pipes are objects of a scene (`ScenarioType::Pipes`, for the scene alone), with changes, undo
and six scene files (`scenes/water_*.mscene`), which are its templates for rule 16. The viewer
draws them (`view3d/water.hpp`). No script makes any yet.

**Models will be made by hand in it.** The owner approved this on 2027-01-02 (ADR 0028,
`docs/research/model/SCOPE.md`), as step 7b: a tab where a person shapes points, edges and
faces, stacks modifiers on them, sees the real mass, and puts the shape in the running world.
**Built:** the library `malloy_model`, which has no window, no scene and no world. Only
`malloy_gltf` uses it yet. **NOT built:** the tab, the scene's part and the nodes. A change to a model is on the scene's
one list and one undo, but going back in time neither drops nor hides it. Only Use in world
follows the clock. The mass of a shape is known or it is not: never show the last good one.

**Its libraries are foundations.** The domain libraries are meant to be reused
as the base of other science projects, linked on their own. That is one more
reason for rules 12 to 15: each domain stands alone on `malloy_math` and the
tiny `malloy_sim_core`, its public headers are its API, and nothing a library
needs lives in the app. Eleven of them install as one CMake package, `malloy`
(issue #82, ADR 0019, `docs/13_USING_THE_LIBRARIES.md`). So their public headers
are an API that other projects compile against: a change that breaks code using
one, or that changes the numbers of a correct run, raises the minor version, and
a library's own build flags never reach a consumer. `malloy_package_consumers`
checks the package from outside. Publishing a version is the owner's decision.

Rules 6 and 7 below still gate what follows. Each remaining piece of 3D is its
own milestone, and the 2D types stay supported rather than being replaced.

## Current phase

```text
M1-M41 complete: math, time, sim_core, N-body, terminal demo, diagnostics,
scenario loading, ASCII debug view, collision primitives, colliding particles
with multi-domain scenario dispatch, 2D rigid bodies, ballistics, spring
networks with deterministic force accumulation, rigid-body contact
response, uniform gravity for rigid bodies, halfplane ground, Coulomb
friction, charged particles in electric and magnetic fields, the first
three-dimensional domain, quaternions with torque-free 3D rotation, a constant
applied torque on a 3D body, a sphere bouncing on a 3D ground plane, Coulomb
friction for 3D contacts, sphere-against-sphere collisions, 3D mass
properties (inertia from geometry), box mass properties with compound
assembly, mesh mass properties for arbitrary shapes, a constant applied
force on a 3D body, charged particles in three dimensions, an oriented box
resting and tumbling on a ground plane, spring networks in three dimensions,
colliding particles in three dimensions, box-against-box collision,
box-against-sphere collision, Coulomb friction for particle contacts,
box-against-box collision in two dimensions, a 2D box on a ground plane, the
kinetic theory of a hard-disk gas (temperature, pressure, relaxation), thermal
walls with seeded randomness (heat flow through a gas), and a per-point
iterative contact solver for rigid bodies (boxes come to rest, short stacks
stand), and real-time 3D rendering (a viewer over a shared run layer and a
pure render model).
```

Active track: **classical mechanics depth**, now complete. M9 (collision
geometry), M10 (colliding particles, which introduced the multi-domain `type`
key), M11 (2D rigid bodies), M12 (ballistics, as uniform gravity in the particle
domain), M13 (spring networks and deterministic force accumulation), M14
(rigid-body contact response) and M15 (uniform gravity in the rigid domain)
M16 (halfplanes, giving true flat ground), M17 (Coulomb friction) and M18
(charged particles, the first domain with a velocity-dependent force), M19
(Vec3 and 3D gravity, the first step off the plane), M20 (quaternions and
torque-free rotation in three dimensions), M21 (a constant applied torque on a
3D body), M22 (a sphere bouncing on a 3D ground plane), M23 (Coulomb friction
for 3D contacts), M24 (sphere-against-sphere collisions), M25 (3D mass
properties: mass and inertia computed from geometry), M26 (box mass
properties and combine: compound bodies assembled from primitives), M27
(mesh mass properties: the inertia of an arbitrary triangle mesh), M28 (a
constant applied force on a 3D body, the translational half of a wrench) and M29
(charged particles in three dimensions, with the full vector Lorentz force and
helical motion) and M30 (an oriented box resting and tumbling on a ground
plane, the first non-sphere 3D collision), M31 (spring networks in three
dimensions: deformable structures), M32 (colliding particles in three
dimensions, the last domain to gain a 3D form) and M33 (box against box, by the
separating-axis test, the first non-sphere 3D body-vs-body collision), M34
(box against a sphere, the last movable pair in 3D, by the box's nearest point
to the sphere centre), M35 (Coulomb friction for particle contacts, in two
and three dimensions) and M36 (box against box in the 2D rigid domain, by the
separating-axis test, the first non-disc 2D collision) and M37 (a 2D box
resting on a ground plane, the 2D sibling of M30) are all done. See
`docs/07_POST_M5_ROADMAP.md`.

M38 opened the next track, **thermodynamics**, the way M12 added ballistics: as
measurement on an existing domain rather than a new one. A box of
`malloy_particles` particles is read as a gas: `particles::temperature`, a
per-wall impulse tally on each particle world (`wall_impulse()`) and
`particles::pressure` from it, the relaxation statistics `speed_ratio` and
`slow_fraction`, and a deterministic `lattice`/`lattice3` scenario key that lays
out a whole gas (`include/malloy/particles/thermo.hpp`). No new world, settings
type, `type` key or test executable. M39 added THERMAL WALLS: a wall at a
temperature re-emits each particle it meets from that temperature's
distribution, drawing from a seeded SplitMix64 generator owned by the particle
world (`include/malloy/particles/splitmix64.hpp`, ADR 0010), so heat flows
through the gas; a per-wall heat tally (`wall_heat()`) records it, and the
`wall_temperature` and `seed` scenario keys set it up. Randomness is seeded,
fully specified, consumed in a fixed order and rolled back with a failed step,
and a box without a thermal wall never draws (ADR 0010). A moving piston (work,
#75) is a milestone candidate, its own milestone if asked for.

M40 returned to the rigid domain with the PER-POINT ITERATIVE CONTACT SOLVER
(issue #73, ADR 0011): every manifold point is solved by sequential impulses,
warm-started from the last step and stopped at a tolerance with a fixed cap,
with contacts detected at the start of the step, an impact phase for
restitution, a rest phase, and a nonlinear Gauss-Seidel position projection. A
tilted box comes to rest, short stacks stand, static friction holds, and a
nudged box at restitution 1 no longer gains energy (issues #41, #44, #83).

M41 added real-time 3D rendering (issue #80, ADR 0012), described above. What
follows M41 is in `docs/decisions/0013-the-roadmap-after-m41-is-gated.md`, which the
owner accepted with changes on 2027-01-01: publication, numerical
correctness and library gates, in that order, and a classification of every
capability (foundation, scientific domain, pack, application) before it is scheduled.
The order of work has 24 numbered steps, a 6b and a 7b, the last six as a direction only,
listed in `docs/07_POST_M5_ROADMAP.md`. Step 1 is in (ADR 0020). Step 2, the
scene, is under way. Step 4, the car on a straight road, has its library, its scene files and
its place in the viewer, which draws, changes and adds cars and road (ADR 0024). Step 5,
everyday pressure, has its library, its scene files and its place in the viewer (ADR 0026).
Step 7 has its libraries for scripts, nodes and models from other programs (ADR 0025, ADR 0027,
ADR 0030), and its part of the scene (ADR 0031, ADR 0032).
The order is not authorization: each milestone or numerical fix still needs its own
scope report. Milestones are planned by the project lead without per-milestone owner
approval. These still escalate to the owner, unchanged: spending or paid compute,
licensing, public releases and tags, force-push or history rewrites, disabling security
controls, branch-protection changes, and hard-to-reverse decisions about public APIs,
file formats or architecture. Proposed ADRs still need the owner's decision before they
are accepted.

The milestone under way is the GUI (#81). Its code is in; the manual list in
`docs/research/issue-81/SCOPE.md`, section 9, is still to be done on a Windows
display. It has no number until it is complete.

Making scenarios in the app (ADR 0018) is under way beside it, by the owner's
approval of 2027-01-01, within its own scope report. Its library part is in. So are
the calls that change a running world (ADR 0020), and a scene with one science that
records the changes and undoes them (ADR 0022).

Packaging the libraries (#82) was approved the same day and is in. The first
release, 0.1.0, waits for the owner's word.

Do not start any further milestone unless the project lead has planned it, and
then work only on that one milestone at a time. The all-in-one goal does not
license building ahead: it is reached one finished domain at a time.

## M1-M5 order (all complete)

```text
M1: CMake skeleton + smoke test        [done]
M2: malloy_math                        [done]
M3: malloy_time + tiny malloy_sim_core [done]
M4: malloy_nbody                       [done]
M5: terminal N-body demo               [done]
```

## Rules

1. Do not jump ahead; work one milestone at a time.
2. Rendering exists since M41 and lives ONLY in `malloy_viewer` (`apps/viewer`): no library links a graphics library or includes its headers, which `malloy_layering_tests` enforces. The viewer reads world state between fixed steps and never changes it, until the scene is built (the end of this rule); geometry comes from `malloy_view3d` and world building from the run layer (ADR 0012). The GUI is its own milestone (#81, under way); its toolkit is confined to `malloy_viewer` and its interface tests in the same way (ADR 0017). The panels are handed values and never see a world. Terminal-first remains the build ORDER: physics is proven through the terminal app and the tests, without a window, before it is shown. Approved on 2027-01-01 for the scene, and in force for each part in the commit that builds it (ADR 0012): one thread steps the run, only through whole steps, and it may be a thread of its own once a science needs more than a frame. The screen never reads a world. It reads a finished copy that carries its step number, and it alters a run only by handing a change to the scene. A scene runs until somebody stops it. Another thread may step other whole runs, made from copies, and may run a script, read a file and build a shape (approved on 2027-01-02, ADR 0032). It gets a copy and hands back a finished thing, and no library starts a thread.
3. Do not add ECS (wait for real access-pattern pressure).
4. Collision geometry landed in M9, non-rotational contact response in M10, rotational (rigid-body) contact response in M14, halfplanes in M16, and Coulomb friction in M17. M22 added the first 3D collision, `collide::Sphere` against `collide::Plane3`, with a normal-impulse response, M23 added Coulomb friction to it (a sphere rolls without slipping at 5/7 of its sliding speed), and M24 added sphere-against-sphere collisions. M30 added `collide::Box3` against a plane (an oriented box's penetrating corners, resolved as one centroid contact), so a box can rest and tumble on the ground, and M33 added box-against-box in 3D by the separating-axis test (`collide::overlaps`/`contact(Box3, Box3)`), and its clipped contact manifold (`collide::contacts(Box3, Box3)`) is resolved as one contact at the manifold's centroid (a bounce, not a stack; a single face-corner contact until the review pass after M37, which invented torque on head-on hits). M34 added box-against-sphere in 3D (`collide::contact(Box3, Sphere)`, the box's nearest point to the sphere centre), so every 3D movable pair now collides. M36 added box-against-box in 2D (`collide::Obb2` and its SAT), so 2D body against body is disc-disc or box-box, and M37 added a 2D box against a `Halfplane` ground (the 2D sibling of M30, penetrating corners reduced to one centroid contact), so boxes rest on the floor in both dimensions; box against disc in 2D is still deferred, and since issue #48 a 2D file that mixes a box with a disc that collides is refused at load. M40 replaced every single-contact reduction described above: each rigid world now solves EVERY manifold point with its own per-point iterative solver (ADR 0011), in 2D and 3D, so a box comes to rest and short stacks stand. The collide layer gained margin-aware (speculative) queries for it, and the 3D box-box SAT prefers a face axis over an edge axis within 5 per cent, adopted only with a randomized proof that no contact point leaves either box (the defect that removed an earlier version in issue #22). M35 gave particle contacts Coulomb friction (a tangential impulse clamped to the normal one, in 2D and 3D, for particle/particle and particle/wall), so they are no longer normal-only; a particle has no orientation, so it imparts no spin.
5. Rigid bodies landed in M11, gained contact response in M14, a uniform gravity field in M15, and Coulomb friction in M17. Friction is a contact impulse clamped to the normal impulse, not a persistent force; since M40 it is accumulated PER POINT and clamped to friction times that point's accumulated normal impulse (in 3D a disc projected in the tangent effective-mass metric). The M40 solver is a per-step list of plain structs local to each world, warm-started from the last step's impulses, which are world state rolled back with the bodies; there is no Constraint type and no solver interface (ADR 0011). Gravity is a setting applied as an acceleration, not a force. M21 added a constant applied TORQUE and M28 a constant applied FORCE, each a single constant SETTING applied as forcing (F/m for the force, one kick a step for the torque, issue #88), NOT a force/torque ACCUMULATOR: do not add an accumulator that sums many force producers, or persistent per-body forces, to `malloy_rigid` until their dedicated milestone. That milestone is step 8 of the order in `docs/07_POST_M5_ROADMAP.md`, approved on 2027-01-01 (a person's own typed forces and When rules with it, on 2027-01-02) and not started: a force and a turning push given to one body for one step, solved together with its contacts.
6. 3D began in M19 (`math::Vec3`, `nbody::NBody3DWorld`), grew in M20 (`math::Quat`, `rigid::Rigid3DWorld`), M21 (a constant applied TORQUE), M22 (`collide::Sphere`/`Plane3`, gravity and restitution contacts against ground planes), and M23 (Coulomb FRICTION for those contacts, the first 3D contact that imparts spin), M24 (sphere-against-sphere collisions, two movable bodies through one shared impulse core), M25 (`math::Mat3` and 3D mass properties: a compound body's inertia TENSOR, computed from geometry by the parallel-axis theorem and diagonalized to principal moments), M26 (`SolidBox` mass properties and `combine`, so a compound body is assembled from primitives of any kind, plus `math::to_mat3`), M27 (`SolidMesh` mass properties: the inertia of any closed triangle mesh by signed-tetrahedron volume integrals, plus `math::trace`), M28 (a constant applied FORCE, the translational half of a wrench, as the acceleration F/m, plus `total_force_potential3d`), M29 (charged particles in three dimensions: the full vector Lorentz force and helical motion) and M30 (`collide::Box3` against a plane, so an oriented box rests and tumbles on the ground; the box collider is `RigidBody3D::half_extents`). M31 promoted springs to 3D (`SpringWorld3D` beside `SpringWorld`, reusing the dimension-agnostic `Spring`/`SpringNetwork`), M32 promoted colliding particles to 3D (`ParticleWorld3D`, confined to a `collide::Aabb3`), the last domain to gain a 3D form, and M33 added box-against-box collision by the separating-axis test (its clipped manifold, `collide::contacts(Box3, Box3)`, resolved through the shared impulse core as one contact at the manifold's centroid: a bounce, not a stack), and M34 added box-against-sphere collision (`collide::contact(Box3, Sphere)`, the box's nearest point to the sphere centre), the last movable pair in 3D. Mass properties now cover an arbitrary shape, a body can be both pushed (M28 force) and turned (M21 torque), and every 3D movable pair now collides; M40 added the per-point iterative contact solver for resting and stacking (ADR 0011); box against disc (2D), immovable 3D bodies, are NOT started and each needs its own milestone (rendering landed in M41, ADR 0012). (M36 added box-against-box in the 2D rigid domain, `collide::Obb2` and its SAT, mirroring M33; M37 added a 2D box on a `Halfplane` ground, mirroring M30.) The 3D contacts are impulses, gravity is an acceleration, and the force and torque are constant settings applied as forcing (the M10/M15/M17/M21 pattern), NOT force/torque accumulators (rule 5). `RigidBody3D` still stores three principal moments rather than a 3x3 matrix, deliberately: M25 to M27 diagonalize the tensor at construction, so the body never has to carry one. Do not add any of it speculatively; the 2D types stay supported.
7. Do not add quantum until its dedicated milestone. It is the last of the physics, as its own library here, after an isolated prototype.
8. Do not add a package manager unless a milestone explicitly needs one.
9. Do not add Catch2/GoogleTest unless explicitly asked.
10. Do not create empty architecture folders.
11. Do not create speculative abstractions.
12. Do not create `ISimulation`, `WorldBase`, `Engine`, `Scheduler`, `EventBus`, `ServiceLocator`, or plugin systems. All-in-one is reached with concrete worlds and a dispatch key, never with a base class. `malloy_scene` may step several concrete worlds in one hand-written function. It is not a base for anything.
13. Keep `malloy_sim_core` tiny. Adding a domain must not grow it.
14. Keep both front ends dumb (the terminal app and, since M41, the viewer). World building, readouts and the report line live in the run layer (`malloy_scenario`, `run.hpp`), with loading, units, number formats, the inspector's values and plot samples beside them (#81), and the scenario writer, drafts, problems and warnings (ADR 0018), and every piece of geometry, picking included, in `malloy_view3d`, so no value the GUI shows is computed in an app. What is the viewer's own (run controls, layout, picker, plot arithmetic, camera) is kept free of the window and the toolkit in `apps/viewer`, where `malloy_viewer_tests` covers it. A scene of several sciences, its change list, its undo and its file live in `malloy_scene` (ADR 0022; so far one science). Graphs that build are in `malloy_nodes` and typed formulas in `malloy_formula` (ADR 0027). Models from other programs are read in `malloy_gltf` (ADR 0030).
15. Put reusable physics logic in libraries, not in `main.cpp`.
16. A domain is not done until it has validation, an invariant checked by tests, malformed-input tests, and at least one scenario template; for a domain that comes after the scene, that is a scene file with checks and no new `.scn` type (ADR 0022). A pack (ADR 0021) is not done until it has a model its library accepts, a known answer written before the run, a test that fails when the model is broken, a trust label and its credits.
17. `SpringWorld` is a local composition boundary, not the engine-wide force architecture (`docs/decisions/0008-spring-world-is-a-local-composition-boundary.md`). Do not generalise it into a shared force-provider API until several genuinely different force producers exist. If a third domain independently needs the same translational integration path, reassess extracting a shared integrator.

## Multi-domain architecture

Each physics domain is its own library with its own concrete world type, its own
settings type, and its own test executable. Domains share only `malloy::math`
and the tiny `malloy::sim_core` vocabulary (`SimulationSettings`, `StepStatus`,
`StepResult`). No domain knows that any other domain exists.

Domains are selected by a `type` key in the scenario file, dispatched with a
plain switch to one concrete loader and one concrete world per domain.

Implemented in M10, once `malloy_particles` gave the format a second domain to
dispatch to:

```text
type nbody          # or: particles, rigid, springs, charges, nbody3d,
                    #     rigid3d, charges3d, springs3d, particles3d
dt 0.001
steps 10000
```

`type` defaults to `nbody` when absent, so scenarios written before the key
existed keep working unchanged. A key belonging to another domain is a parse
error, so a typo in `type` surfaces immediately instead of silently running the
wrong simulation.

## Template library

`scenarios/` is a first-class deliverable, not a scratch folder. Every template:

- states in a header comment what it demonstrates;
- runs to completion with the shipped binary;
- has a documented expected result;
- carries at least one machine-checkable `# check` line.

The last one is not the same as the third, and both are required. Prose can go
stale silently and has done so twice here. A `# check` line is compared against
a real run by the scenario tests:

```text
# check step <n> <quantity> <value> tol <t>
```

`step 0` is the state before any step, matching the column the app prints. The
tolerance is ABSOLUTE and required rather than defaulted, so a template states
the precision it claims instead of inheriting one.

Quantities available in every domain with a `type` key: `energy`, which is the TOTAL mechanical
energy wherever a domain has a potential (issue #63), `kinetic`, `momentum_x`
and `momentum_y`; every 3D domain adds `momentum_z`. (A car on a road, which has
no `type`, has no momentum to check: the road takes it up, ADR 0024. Nor has water in
pipes, ADR 0026.) Also
`angular` in the 2D nbody and rigid domains, with `angular_x`, `angular_y` and `angular_z` in
nbody3d and rigid3d instead; `elastic` in springs and springs3d; and `speed` in
charges and charges3d. rigid3d carries more, because what one body does is the
claim a 3D contact template makes: `spin_x`, `spin_y`, `spin_z` and
`rotational` (the first body's angular velocity and rotational energy, in its
own body frame), `position_x/y/z` and `velocity_x/y/z` (the first body's),
`potential`, and `total_energy`, an older alias of `energy` now that the two
agree. Since M38, particles and particles3d also have `temperature`,
`pressure`, `speed_ratio` and `slow_fraction`; pressure does not exist before
any time has passed, so a `step 0 pressure` check fails. Since M39 they also
have the per-wall heats `heat_min_x`, `heat_max_x`, `heat_min_y` and
`heat_max_y` (particles3d adds `heat_min_z` and `heat_max_z`). Naming a
quantity a domain does not have FAILS rather than being skipped, so a check
cannot quietly stop checking, and since issue #63 so does a line that only
LOOKS like a check: `#check` with no space, any other case of `check`, a
negative step, or tokens after the tolerance are reported as malformed instead
of being read as prose. A check on a statistical quantity carries a DERIVED
tolerance, stated beside it, never one fitted to the run
(`docs/05_TESTING_STRATEGY.md`).

`scenes/` holds scene files (`docs/14_SCENE_FILE.md`), under the same four rules. What a
scene demonstrates and what is expected stand in its notes, the latter from a line that
starts `# Expected`, and its checks are `check` statements. `scripts/` holds scripts. Each
says in its first comment what it makes and for which science, and
`malloy_script_tests` runs it at both ends of every parameter.

## Testing policy

The project uses:

```text
CTest + tiny custom CHECK macros (tests/test_check.hpp)
```

Do not replace this with Catch2 or GoogleTest unless explicitly asked.

## Numeric policy

Use:

```cpp
using Real = double;
```

No `float` for simulation positions/velocities.

No fast-math.

No cross-platform bitwise determinism claims.

V1 determinism means:

```text
same binary + same platform + same initial state + same fixed timestep + same update order + same seed = repeatable output
```

## Build commands

```powershell
cmake --preset windows-msvc-debug
cmake --build --preset windows-msvc-debug
ctest --preset windows-msvc-debug
```

## Expected app output

The terminal app's first line is its identity, followed by the periodic demo
output: one diagnostics line (separation, total energy, total angular momentum)
and one ASCII view frame per report.

```text
MalloySim nbody_terminal
```

The viewer (`malloy_viewer [scenario | scene]`, no 2D types) opens a window titled
with the template's name, or on the start screen when none is given;
`--headless` prints the terminal app's report lines instead, which its app
checks compare with the terminal app's byte for byte.

## When helping

Before proposing code, identify which milestone the task belongs to.

If the user asks for something outside the current milestone, warn that it is out of scope and suggest the correct milestone.

Do not produce a giant codebase.
