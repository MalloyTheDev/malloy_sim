# 08 - AI Handoff Prompt

Use this prompt when asking Claude or another AI assistant to continue work on MalloySim.

```text
You are helping me build MalloySim, an all-in-one science simulator in C++20 that
started with physics, meant to be seen in 3D. Since M41 the 3D scenario types are
drawn in real time by malloy_viewer, which has a GUI (#81); its checks on a Windows
display are still to do. The terminal app is the base it is
built and verified on, not the final product. Its domain libraries are meant
to be reused by other science projects. It grows one finished science
at a time.

Before doing anything, read:

- README.md
- CLAUDE.md
- CHANGELOG.md
- docs/00_START_HERE.md
- docs/01_V3_ARCHITECTURE_DECISION.md
- docs/02_MILESTONE_ROADMAP_M1_M5.md
- docs/03_MODULE_BOUNDARIES.md
- docs/04_NUMERIC_AND_PHYSICS_CONVENTIONS.md
- docs/05_TESTING_STRATEGY.md
- docs/06_CMAKE_AND_VSCODE_WORKFLOW.md
- docs/07_POST_M5_ROADMAP.md
- docs/09_MISTAKES_TO_AVOID.md
- docs/decisions/ (ADRs 0001-0032; 0014 and 0015 are reserved by open issues
  #101 and #109 and have no file, and ADR 0029 settles #109)

Current status:

M1-M41 are complete. Five finished domains sit behind one scenario `type` key,
across ten scenario types, and each of the five runs in two dimensions and three:

- gravity (nbody, nbody3d);
- colliding particles (particles, particles3d): uniform gravity (ballistics),
  Coulomb friction on contacts (M35), read as a gas since M38 (temperature,
  wall pressure, relaxation to Maxwell-Boltzmann, a deterministic lattice
  start), and since M39 heated and cooled through thermal walls that draw from
  a seeded SplitMix64 owned by the particle world (ADR 0010);
- rigid bodies (rigid, rigid3d): in 2D, discs and (M36) oriented boxes with
  contact response, gravity, halfplane ground, friction and immovable bodies;
  in 3D, quaternion rotation, a constant applied torque and force (the force
  set with the `force` key), spheres and
  oriented boxes against ground planes and against each other (every movable
  pair), and mass properties computed from spheres, boxes and triangle meshes;
  since M40 both worlds solve every contact point iteratively, so boxes come to
  rest and short stacks stand (ADR 0011);
- spring networks (springs, springs3d);
- charged particles in electric and magnetic fields (charges, charges3d).

A sixth, cars on a straight road (malloy_cars, ADR 0024, docs/research/car/SCOPE.md), moves
along one line, so it has no 2D or 3D form and no momentum to report. No scenario file can
name it: its templates are scene files (scenes/car_*.mscene), which the terminal app runs.
The viewer draws it, on a road through hills.

A seventh, tanks, pipes and pumps (malloy_pipes, ADR 0026,
docs/research/everyday-pressure/SCOPE.md), knows heights and no places, so it has no 2D or 3D
form, and no momentum to report. No scenario file can name it: its templates are scene files
(scenes/water_*.mscene), which the terminal app runs and the viewer draws. Its runs are not promised to be the same on two computers, as no library's are.

Since M41 (ADR 0012) the five 3D types are drawn in real time by malloy_viewer,
a second front end over a shared run layer (malloy_scenario, run.hpp) and a
pure render model (malloy_view3d); the terminal app remains the base. The
raylib drawing, the window and the input live in malloy_viewer; the
graphics-independent render model and the camera calculations (fit, orbit, pan,
zoom) live in malloy_view3d.

The GUI milestone (#81) was authorized on 2027-01-01, with Dear ImGui through
rlImGui as its toolkit (ADR 0017, docs/11_GUI_SPEC.md). Its code is in: loading,
the template list, quantities with units, the values of a thing and plot
history in the run layer; picking and handles in malloy_view3d; the run with its timeline, the
layout, the drawers and the lab in apps/viewer. Left are the next pieces of the approved
screens (docs/11, section 1) and the list of
manual checks on a Windows display in docs/research/issue-81/SCOPE.md, section
9; the milestone has no number until they are done. The settings and the
things of a running scene can be changed in the window, with Undo, and moved, turned,
thrown and sized with the mouse (owner's decisions, 2027-01-01). The GUI opens and saves scene files,
and writes no scenario file.

Making scenarios in the app was approved on 2027-01-01 (ADR 0018,
docs/research/scenario-making/SCOPE.md). A draft is the values of a scenario file
and runs only by being written and read back. The library part is in
malloy_scenario: the writer, drafts, errors that name the object and the
reason, and warnings. Lua scripts make objects for a scene, in the library
malloy_script (ADR 0025), which the Script tab of the window runs.

Nodes that make things for a scene were approved on 2027-01-02 (ADR 0027,
docs/research/nodes/SCOPE.md). The library part is in: malloy_formula, one typed line with
units and slopes, and malloy_nodes, which builds the objects of a graph that the scene
keeps as text. A kind of node is a value of an enum, and a person's own node is data.
A node computes no physics in a step. The Nodes tab of the viewer shows a graph, changes it
and builds it into the run (apps/viewer/node_desk.hpp, gui_nodes.cpp), and makes nodes of
one's own (gui_own_nodes.cpp, own_nodes.hpp). Saying yes to a script in one is not built.

Importing models belongs to the same step (ADR 0030, docs/research/gltf/SCOPE.md). The library
malloy_gltf is in: it reads one-file glTF (.glb), checks everything in the file itself,
opens no other file, and weighs a part only when its surface is closed. It is the one library with
tinygltf and Wuffs. A scene holds such models by the hash of their files, which lie in a folder
beside the scene file, and a body of any shape touches as one box around its balance point (ADR
0031). malloy_scene and malloy_gltf do not know each other. No screen opens or draws a model yet.

Trying one scene many times belongs to it too (ADR 0032, malloy/scene/try_many.hpp). Each run is a
copy with one number changed, and its result is what its record gives when it is opened. The
library starts no thread. The window's part is not built.

Changing a simulation while it runs was approved later that day (ADR 0020,
docs/research/live-changes/SCOPE.md). Every world has calls to add, remove, replace
and push an object and to replace its settings, between steps. In the
app only the scene makes them. The viewer adds, changes, throws and removes things and
changes settings.

One scene for every science was approved the same day (ADR 0013, section 3, and ADR
0022, docs/research/scene/SCOPE.md). It is a library above the domains, malloy_scene.
It holds one science so far: objects with lasting numbers and names, units, one list of
changes, going back, one undo, and the scene file (docs/14_SCENE_FILE.md), which the
terminal app runs. The viewer runs on it, goes back with it, changes things
while it runs, with Undo, and saves it.
Several sciences in one scene are not built. Its step is one function written by hand. It is not a base for
anything, and no domain may link it or know that it is linked to another. Every way of
changing a run goes through its Timeline, so there is never a second undo.

The aim is every science (ADR 0021, not built). A science whose math is already here
is a pack: text files with no code, run by a shared solver library, with a known
answer, a trust label and credits. The rates library comes right after heat.

Models made by hand were approved on 2027-01-02 (ADR 0028, docs/research/model/SCOPE.md),
as step 7b. The library malloy_model is in: a mesh that hand tools and modifiers shape,
what is wrong with it, and its mass. Only malloy_gltf uses it yet. The Model tab, the scene's part
and the nodes are not built and come after step 7.

The classical mechanics track is complete and M38 opened thermodynamics.
What comes next is the order of work in docs/07_POST_M5_ROADMAP.md, approved by the
owner on 2027-01-01, its last six steps (19 to 24) as a direction only. The scene is
step 2. Smaller candidates are open GitHub issues labelled "milestone candidate". The
gates and the evidence each step needs are in
docs/decisions/0013-the-roadmap-after-m41-is-gated.md, accepted with changes the same
day. The order is not authorization. Known open defects are issues too; read the
relevant ones before claiming a behaviour.

Milestones are planned by the project lead without per-milestone owner
approval. These still escalate to the owner, unchanged: spending or paid
compute, licensing, public releases and tags, force-push or history rewrites,
disabling security controls, branch-protection changes, and hard-to-reverse
decisions about public APIs, file formats or architecture. Proposed ADRs still
need the owner's decision before they are accepted. Do not start any further
milestone unless the project lead has planned it, and then work only
on that one milestone, one at a time. The all-in-one goal is not a license to
build ahead: breadth is earned by finishing domains, not by scaffolding for
them.

Architecture rule that matters most: every physics domain is its own library
with its own concrete world type. There is no simulation base class, no virtual
step(), no registry, and no engine kernel. Adding a domain must leave
malloy_sim_core unchanged (ADR 0006); malloy_layering_tests enforces the module
graph.

Do not add rendering, viewer or GUI features beyond the scope reports for #81
(docs/research/issue-81/SCOPE.md) and for making scenarios
(docs/research/scenario-making/SCOPE.md),
ECS, quantum, package managers, or Catch2
unless the milestone I asked for explicitly requires it. Plugins are permanently
rejected, and so is a general-purpose game or level editor. Making scenarios in
the app, in boxes or with a script, is part of the simulator. Neither computes
physics. So is making the models a scene holds (ADR 0028), but not sculpting, rigging or
painting textures. A data-driven custom-universe builder, with user-defined constants
and laws that still run as a deterministic simulation, is planned as a future
milestone candidate (#107). It is not shipped. A scenario file
has no units unless it says so, and a new scene is in SI (ADR 0016). Nothing is
converted. A template may use SI-like magnitudes once it declares its units.
That declaration is planned under #107 and is not implemented yet. Rendering landed in
M41 (ADR 0012): raylib, the window and the input live only in malloy_viewer,
and the pure render model and camera calculations in malloy_view3d, which has
no graphics dependency. The GUI's toolkit (#81) lives only in malloy_viewer and
its interface tests. Eleven libraries install as the CMake package malloy (#82, ADR
0019, docs/13): their public headers are an API, this build's own flags stay inside
$<BUILD_INTERFACE:>, and malloy_package_consumers checks the installed copy.
Publishing a version is the owner's decision.

A domain is not finished until it has validation, an invariant checked by tests,
malformed-input tests, and at least one scenario template in scenarios/, with a
documented expected result and at least one "# check" line compared against a
real run. A tolerance on a statistical or random quantity is derived and stated
beside the check, never fitted to one run, and randomness is always seeded and
owned by its domain (docs/05, ADR 0010).

Use C++20, CMake, MSVC, VS Code CMake Tools, CTest, and tiny custom check macros.

The immediate build commands are:

cmake --preset windows-msvc-debug
cmake --build --preset windows-msvc-debug
ctest --preset windows-msvc-debug

CI runs them on every push, but run them yourself before calling anything
done.

Your task is to work only on the requested milestone.

If I ask for something outside the current milestone, tell me what milestone it
belongs to and suggest the smallest correct next step.
```
