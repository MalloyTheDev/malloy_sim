# 00 - Start Here

**MalloySim C++** is an all-in-one science simulator in C++20 that started with physics,
meant to be seen: its destination is a simulator rendered in 3D, with a GUI, UI and UX.
It is built simulation-first: the terminal app is the base it is built and verified on,
and since M41 a real-time viewer draws the 3D scenario types (ADR 0012); neither is the
final product, and its domain libraries are meant to be the foundation of other science
projects. It grows one finished science at a time, each shipping tested scenario
templates, with no engine kernel and no simulation base class
(`docs/decisions/0006-multi-domain-dispatch.md`).

M1-M41 are complete: the math, time, sim-core, N-body, scenario, ASCII, view3d, collide, particles,
rigid, springs and charges libraries are built, the terminal app runs all ten scenario types, and
the viewer draws the five 3D ones, cars on a road and water in pipes. Gravity, colliding particles,
rigid bodies, spring networks and charged particles are the finished domains, and all five of them
run in three dimensions as well as two. Cars on a straight road are the sixth (`malloy_cars`, ADR
0024). They move along a line, run from scene files in the terminal app, and are drawn in the
viewer. A seventh, tanks, pipes and pumps (`malloy_pipes`, ADR 0026), runs from scene files in both.
Thirty-three templates in `scenarios/` cover all ten types, and six scenes each in `scenes/` cover
the cars and the water. See `README.md`, `docs/15_USER_GUIDE.md` and `CHANGELOG.md`.

## Where this is going

MalloySim is intended to become a 3D simulator, and it is well under way.
M19 shipped `Vec3` and a 3D gravity world; M20 `Quat` and torque-free
rigid-body rotation, the first piece of 3D with no 2D form at all (a body with
three distinct principal moments tumbles under no torque); M21 a constant
torque, so a gyroscope precesses; M22 to M24 a sphere bouncing on a ground
plane, rolling with friction, and colliding with another sphere; M25 to M27 a
body's mass and inertia computed from its geometry, for spheres, boxes and any
closed triangle mesh; M28 a constant applied force; M29, M31 and M32 the charge,
spring and particle domains in three dimensions; and M30, M33 and M34 the
oriented box, resting on a plane and colliding with boxes and spheres. All five
domains now run in space as well as the plane, and any two 3D primitives
collide. M36 and M37 brought the box back to the plane: 2D box against box, and
a 2D box on the ground.

M40 gave both rigid worlds a per-point iterative contact solver, so a box that
lands tilted comes to rest and short stacks stand (ADR 0011). M41 added
real-time 3D rendering: `malloy_viewer` over a shared run layer and a pure render
model (ADR 0012). What remains of the 3D arc is listed in
`docs/07_POST_M5_ROADMAP.md`: immovable 3D bodies (#74) and the GUI (#81), each
its own milestone. The GUI is in; its checks on a Windows display are still to
do.

That destination is why some of the current code looks the way it does: the
scalar angle and scalar inertia in `RigidBody2D` are 2D specializations of the
quaternion and the principal moments in `RigidBody3D` rather than an
alternative to them. See
`docs/decisions/0009-three-dimensions-are-the-destination.md`.

## Read order

1. `README.md`
2. `CLAUDE.md`
3. `docs/01_V3_ARCHITECTURE_DECISION.md`
4. `docs/02_MILESTONE_ROADMAP_M1_M5.md`
5. `docs/03_MODULE_BOUNDARIES.md`
6. `docs/04_NUMERIC_AND_PHYSICS_CONVENTIONS.md`
7. `docs/05_TESTING_STRATEGY.md`
8. `docs/06_CMAKE_AND_VSCODE_WORKFLOW.md`
9. `docs/07_POST_M5_ROADMAP.md`
10. `docs/08_AI_HANDOFF_PROMPT.md`
11. `docs/09_MISTAKES_TO_AVOID.md`
12. `docs/10_CHANGELOG_TEMPLATE.md`
13. `docs/11_GUI_SPEC.md`
14. `docs/12_GUI_DESIGN_RULES.md`
15. `docs/13_USING_THE_LIBRARIES.md`
16. `docs/14_SCENE_FILE.md`
17. `docs/15_USER_GUIDE.md`
18. `docs/16_SCRIPTS.md`
19. `docs/17_NODES.md`
20. `docs/decisions/` (ADRs 0001-0032; 0014 and 0015 are reserved by open issues #101 and #109 and have no file, and ADR 0029 settles #109)

`CHANGELOG.md` is the record of what each milestone actually shipped, and the
open GitHub issues are the record of known defects and milestone candidates.

## Build and test

```powershell
cmake --preset windows-msvc-debug
cmake --build --preset windows-msvc-debug
ctest --preset windows-msvc-debug
```

All 22 test executables should pass, and the three that come with the viewer
(`malloy_viewer_gui_tests`, `malloy_script_tests` and `malloy_gltf_tests`), and
`out/build/windows-msvc-debug/Debug/malloy_nbody_terminal.exe` should run to
completion. CTest runs 69 tests in all: the executables, twenty-six checks that
run the terminal app, seventeen of the viewer and one of the installed libraries. CI runs the Debug and
Release builds with every test, a Linux clang build with every test and the
viewer's pixel self-test, a Linux GCC build in Debug and Release, every test of
the build without the viewer under ASan
and UBSan, and a short fuzz run, on every push and pull request to `main`
(`.github/workflows/ci.yml`).

To run one template:

```powershell
out/build/windows-msvc-debug/Debug/malloy_nbody_terminal.exe scenarios/heat_conduction.scn
```

A scene file, with the changes of its run and its checks, runs the same way:

```powershell
out/build/windows-msvc-debug/Debug/malloy_nbody_terminal.exe scenes/orbit_transfer.mscene
```

To choose and watch the 3D ones and the scene files in a window:

```powershell
out/build/windows-msvc-debug/Debug/malloy_viewer.exe
```

## What's next

M1-M41 are done. The classical mechanics track is complete, including the
rigid-body contact response that M11 promised and never numbered, which became
M14, and each of the five domains has its 3D form. M38 then opened thermodynamics, reading a
box of colliding particles as a gas: its temperature, the pressure on its walls,
and its relaxation to Maxwell-Boltzmann. M39 gave its walls a temperature, so
heat flows through the gas, using the project's first random numbers: seeded,
fully specified and owned by the particle domain (ADR 0010). M40 returned to
the rigid domain with a per-point iterative contact solver (ADR 0011), and M41
drew the 3D scenario types in real time (ADR 0012). Five finished domains sit
behind multi-domain dispatch, across ten scenario types.

The GUI over the viewer (#81, the destination) is the milestone under way. The
owner authorized it on 2027-01-01 and chose Dear ImGui through rlImGui (ADR
0017). The GUI is in the repository (`CHANGELOG.md`, [Unreleased]), and since part three
the world fills its window: a start screen with the kinds of world, a list of scenes with
pictures, run controls, a timeline that goes back to
any step, the things in the scene with their numbers, which can be changed while it runs
and taken back with Undo, tools to move, turn, throw and size them with the mouse, an eye to hide them, a Build tab
with the list of things and a tall timeline, a lab with
graphs, the readouts and what theory says they must be, scene files to open and save, cars on their road, and a shelf of
ready-made things to add. Its checks on a Windows display are still to do, so the milestone
is not complete and has no number. The scope report is
`docs/research/issue-81/SCOPE.md`, with the list of those checks in section 9,
and the design is `docs/11_GUI_SPEC.md`, with the rules for how screens look in
`docs/12_GUI_DESIGN_RULES.md`.

Making scenarios in the app is under way beside it. The owner approved the design
on 2027-01-01 (ADR 0018): fields to edit, with Save, and then scripts that build a
starting scenario. The library part is in the repository: it writes scenario
files, holds a draft, and names the object and the reason when a
scenario is refused. Scripts are a library too: one makes objects for a scene
(ADR 0025, `docs/16_SCRIPTS.md`), and the window has a tab for them. A new scene begins on
the start screen and is filled in the window. The scope
report is `docs/research/scenario-making/SCOPE.md`.

The libraries can be used in other projects since the same day: they install as one
CMake package, `malloy` (#82, ADR 0019, `docs/13_USING_THE_LIBRARIES.md`). Its first
release waits for the owner.

Changing a world while it runs was approved the same day (ADR 0020). Every world
has the calls: add, remove, replace, new settings, and a push. The viewer
adds, changes, throws and removes things through the scene
(`docs/research/live-changes/SCOPE.md`).

**One scene for every science is under way.** The owner approved it on 2027-01-01, with
one order of work (`docs/07_POST_M5_ROADMAP.md`, "The
order of work") and ADR 0013 accepted with changes. A scene holds objects of several
sciences in one set of units, with one undo and one file. The library `malloy_scene`
holds one science so far (ADR 0022): objects with lasting numbers and names, units (ADR
0016), a record of every change, going back in a run, undo, and the scene file
(`docs/14_SCENE_FILE.md`), which the terminal app runs. The screens are next. The scope
report is `docs/research/scene/SCOPE.md`.

**The first new science is a car on a straight road** (step 4). The owner approved its design
on 2027-01-01 (ADR 0024, `docs/research/car/SCOPE.md`). The library `malloy_cars` is in: hills,
pedals, road load and grip, tested against formulas and the US EPA's printed coasting times.
So are cars in a scene, with changes, undo and six scene files, and the viewer draws, changes
and adds them.

**The second is everyday pressure: tanks, pipes and pumps** (step 5). The owner approved its
design on 2027-01-02 (ADR 0026, `docs/research/everyday-pressure/SCOPE.md`). The library
`malloy_pipes` is in, tested against formulas, published measurements and its own books of
water and energy. So are tanks and pipes in a scene, with changes, undo and six scene files, and
the viewer draws and changes them. Scripts for water come next.

**Nodes that make things for a scene are under way** (step 7). The owner approved them on
2027-01-02 (ADR 0027, `docs/research/nodes/SCOPE.md`). The library part is in: typed formulas
with units (`malloy_formula`), graphs that a scene keeps and undoes with everything else, and
the nodes that build, with nodes that people make themselves (`malloy_nodes`,
`docs/17_NODES.md`). One scene that ships is made of nodes. The Nodes tab of the viewer shows a
graph, changes it and builds it into the running scene, and makes nodes of one's own from boxes
or from a formula. Saying yes to a script in a node comes next.

**Models from other programs** belong to the same step. The library that reads them, `malloy_gltf`,
is in (ADR 0030, `docs/research/gltf/SCOPE.md`): one-file glTF with its parts, looks and PNG pictures,
and the mass of a part whose surface is closed. A scene can hold such models, each as a file in a
folder beside it (ADR 0031), and have bodies that are made from them. No app opens or draws one yet.

**One scene tried many times** is the end of that step (ADR 0032). The library part is in: runs of
their own with one number changed in each, such as a throw at 41 angles, and what came of each. No
window asks for it yet.

**Models made by hand** (step 7b) were approved on 2027-01-02 (ADR 0028,
`docs/research/model/SCOPE.md`). The library `malloy_model` is in: a mesh that hand tools and
modifiers shape, and its mass. Only `malloy_gltf` uses it, to weigh. The tab for it comes after step 7.

The aim is every science, not only physics (ADR 0021, 2027-01-01). Sciences that
share one kind of math will share one solver library, and each is then a pack of text
files with a known answer and a trust label. None of that is built.

Smaller candidates beside that order are open issues labelled
`milestone candidate`, listed in `docs/07_POST_M5_ROADMAP.md`: immovable
3D bodies (#74), box against disc in 2D (#48), a piston (#75), accommodation coefficients (#76), a
temperature profile (#77), a particle broadphase (#79), gravity for springs
(#78), a rigid broadphase and contact-work budget (#85), and a shared
`# check` evaluator (#64). Work stays gated one milestone at a time, started only
when asked.

The all-in-one goal is not a license to build ahead. Breadth is earned by
finishing domains, not by scaffolding for them
(`docs/09_MISTAKES_TO_AVOID.md`, #10).
