# 15 - User Guide

How to use the two programs, the files they read, and what they cannot do yet. To install
and build, see the [README](../README.md#try-it).

On Linux the programs are `out/linux/malloy_viewer` and `out/linux/malloy_nbody_terminal`.
On Windows, with the release preset, they are in
`out\build\windows-msvc-release\Release\` and end in `.exe`. The examples use the Linux
names and are run from the top folder of the repository.

## The window

`malloy_viewer` runs the five 3D types, cars on a road and water in pipes. Started without a file,
it asks what you want to work with. With a file it plays at once:

```bash
./out/linux/malloy_viewer
./out/linux/malloy_viewer scenarios/box_stack.scn
./out/linux/malloy_viewer scenarios/box_stack.scn --paused
./out/linux/malloy_viewer scenes/car_over_a_hill.mscene
```

On the start screen choose **Space**, **Workshop**, **Empty**, **Road** or **Tanks, pipes and
pumps**. Under them choose what it begins with, such as the Sun and its planets, a tower and a ball,
or a car on a road, and press **Start with**. In Space the masses, distances and times are the real
ones. The scene then waits for Play. **New scene**, in the menu, comes back here, and your scene
waits until you choose or go back to it.

The scenes at the left are ready to try. **All scenes** lists every one that comes with the
program, with pictures, and the words over the list show one kind alone. Double-click one, or
choose **Open this scene**. You can also drop a file on the window.

- **World** fills the window. The timeline runs along the bottom. Press or drag on it to go
  back to any step, or ahead. Click a thing to see its numbers.
- **Change things while it runs.** Drag a number of the thing you clicked to change it, or
  click the number and type. Hold Shift to drag finer. **Undo** and **Redo**, at the top,
  take a change back and make it again. **Delete** takes the thing out. An amber flag on the
  timeline marks where you changed something.
- **Move, Turn, Throw and Size** are in the middle of the bar. Click a thing, choose one, and drag
  its handles. Time holds until you let go. Throw draws an arrow out of the thing, and while
  you aim a dashed line shows the way it will take. Size has a square on
  each side that you can pull, and a ring for the whole thing. The mass stays as it is. Shift
  goes in steps, and Esc puts the thing back.
- **Hide** what is in your way with the eye beside its name in the list of things, or with H.
  It is only out of the picture: everything still stands on it and hits it. **What is shown**
  brings back all that you have hidden.
- **Add,** the blue button in the bar, opens a shelf of things for this kind of scene: boxes
  and balls, planets and moons, balls on springs, charges, or real cars and pieces of road.
  Click one to put it near the middle of the view, or drag it where you want it. A planet
  starts on a round path about the heaviest body, and a moon goes round the body you clicked.
  Rest the pointer on a picture to read how large and heavy the thing is.
- **Save,** at the top, writes the scene with everything you changed, and the step you are at,
  into a scene file (`.mscene`). Open it later and go on from there, or go back and undo.
  "Not saved" stands beside the name while something is in no file, and the window asks
  before it closes then. **Save as a new file,** in the menu, leaves the old file as it was.
  A scene from the list always asks for a new file. Keep yours in a folder of your own: the
  one beside the program is made anew by every build. When a scene has a folder `models`
  beside it, copy that folder along to another place: the window does not do it yet.
- **On a road** the view goes along with the first car. Its throttle and brake are at the top
  of its panel, from 0 to 1. Move puts it elsewhere along the road, and Throw sets how
  fast it goes. The land, the lanes and the size of a car are only for show.
- **Kept copies,** in the menu, is for when you go back and then change something else. The
  later changes are then gone from the run, and the run as it was is kept there.
- **Build** is the same running scene with everything for working on it in sight: the tools at
  the left, the list of things at the right with the numbers of the one you clicked under it,
  and a tall timeline. What you changed is listed there too. Click one to go back to the
  moment you made it. With nothing selected you see what counts for the whole scene, such as
  gravity.
- **Lab** shows the same run beside a graph and its totals. Where theory knows the answer,
  it stands beside what the run measures, and as a dashed green line in the graph: the exact
  path of two bodies, the pressure of a gas, an energy that has to stay. **Apart** says how
  close the two are, and a smaller step size brings them closer. After you change something
  the known answers begin again from there. **Save numbers** writes everything that was
  recorded to a CSV file, which a spreadsheet can open. A `.scn` file has no units of
  its own, so L, M, T and Q stand for its length, mass, time and charge.
- **Script** is for what would take too long by hand, such as a ring of 200 stones. It starts with
  a short script in the language Lua that fits your scene. The numbers it offers are in boxes
  over it, so you can change those without reading it. Under the text you see how many things
  it makes, or which line is wrong. **Add to the scene** puts them in, and Undo takes them out
  again. Then change a number and press **Make it again**. **Examples** has more, and
  [docs/16](16_SCRIPTS.md) lists every word that a script can use.
- **Nodes** makes many things without writing anything. Boxes with wires between them say what to
  make, such as a box, then a ring of twelve of it. **Begin with an example**, press **Build**, then
  change a number and press **Build it again**. Undo takes it back. Scenes of cars and of water have
  no nodes yet. Drag over some boxes and press **Make my node** to have them as one, which can be
  kept for every scene or sent to somebody in a file. [docs/17](17_NODES.md) shows how, and lists
  every node.
- **Follow** is in the panel of the thing you clicked, and under **Camera**. The view then
  moves with that thing.
- **Scene settings,** in the menu, changes the whole scene. Gravity, restitution (how much
  things bounce) and the like change at once, with the same Undo. The step size, the number
  of steps and the seed belong to the start: **Start again with these** starts the same
  scene again with them, and makes your changes again at the same times. **Put back** fills
  in the file's values again. The file itself changes only when you save into it.
- **What is shown** has the full look, with a sky, light and shadows, and a simple one. On
  Automatic the window picks what the computer keeps up with.

| Key or mouse | What it does |
|---|---|
| Space | Play or pause |
| N | One step, while paused |
| R | Back to step 0, paused |
| `]` and `[` | Faster and slower |
| Left drag | Turn the view |
| Right drag, or Shift and left drag | Move the view |
| Wheel | Come closer or go back |
| F | Show everything |
| 1, 2, 3, 4 | Look from the top, the front, the side or a corner |
| A | Keep everything in view, on or off |
| T | Trails on or off, for gravity and charges |
| 5, 6, 7, 8, 9 | Select, Move, Turn, Throw and Size |
| H | Hide the thing you clicked, or show it again |
| Shift+A | Open or close the shelf of things to add |
| Drag a number, or click it | Change it, or type it |
| Ctrl+Z, Ctrl+Y | Undo and redo |
| Delete | Take the selected thing out |
| Ctrl+N | New scene |
| Ctrl+O, Ctrl+T | Open a file, or the list of scenes |
| Ctrl+S, Ctrl+Shift+S | Save, or save as a new file |
| Ctrl+Enter | Add what the script makes, in the Script tab, or build, in the Nodes tab |
| Esc | Close one thing at a time, then the tool, then clear the selection |
| F1, Ctrl+Q | Help with every key, and quit |

The letters, numbers, brackets and Space can be switched off in the menu.
[docs/11](11_GUI_SPEC.md), section 9, is the full list, with moving the view by keyboard.

A run stops at the `steps` of its scene, and Play goes on from there. A 2D scene is
refused with a pointer to the terminal app. What you undid, and kept copies, are not in a saved file, and
**Copy run details** in the lab copies what you changed as text.

The window has been tried by hand on Linux only so far, with software OpenGL. Display
scaling and the dialogs for opening and saving have not been checked on Windows.

## The terminal app

`malloy_nbody_terminal` runs all ten types and scene files. It takes one file and has no
flags:

```bash
./out/linux/malloy_nbody_terminal scenarios/heat_conduction.scn
```

At each report it prints the totals of the run on one line, and a picture in text. With no
file it runs two built-in examples, two bodies and then three. This is the start and end of
each, without the pictures:

```text
MalloySim nbody_terminal

== two-body orbit (normalized units) ==  bodies=2  dt=0.00100000  steps=10000
step      0   sep  1.00000000   E_total  -5.00000000e-07   L_total   1.00000000e-06
...
step  10000   sep  0.99999839   E_total  -5.00000000e-07   L_total   1.00000000e-06

== equilateral three-body (Lagrange) ==  bodies=3  dt=0.00100000  steps=10000
step      0   sep  1.73205081   E_total  -8.66015288e-01   L_total   2.27951999e+00
...
step  10000   sep  1.73206678   E_total  -8.66015288e-01   L_total   2.27951999e+00
```

The three bodies keep their triangle, with sides of about the square root of 3, while
energy and angular momentum stay the same to every digit printed. They are printed in
scientific notation so that a small drift shows at any size. On a stretched orbit
`E_total` swings a little each time round and comes back, by an amount that falls with the
square of the step size. If it kept walking one way, the method would be broken.

This is the picture at step 1000 of the two-body orbit, with the sun on the left and the
planet a sixth of the way round:

```text
+-------------------------------------------------------------+
|                                                             |
|                                                             |
|                                                             |
|                                                             |
|                                *                            |
|                                                             |
|                                                             |
|                                                             |
|                                                             |
|                                                             |
|                                                             |
|                                                             |
|     *                                                       |
|                                                             |
|                                                             |
|                                                             |
|                                                             |
|                                                             |
|                                                             |
|                                                             |
|                                                             |
|                                                             |
|                                                             |
|                                                             |
|                                                             |
+-------------------------------------------------------------+
  view x [-0.10000000, 1.10000000]  y [-1.20000000, 1.20000000]
```

The picture is fitted to the bodies at the start of a run and afterwards only grows. So
all pictures of a run share a scale, a body that hardly moves keeps its place, and none is
ever cut off without notice. The printed range shows when it has grown. A 3D run is drawn
flat, as seen along z. Motion along z does not show, and bodies at different depths can
overlap.

## Scenario files

A scenario file, `.scn`, is the start of one science as plain text. `#` starts a comment.
This is `scenarios/two_body.scn` without its comments:

```text
g 1.0
softening 0.000001
dt 0.001
steps 10000
output_every 1000

body 1.0       0.0  0.0   0.0  0.0
body 0.000001  1.0  0.0   0.0  1.0
```

The `type` line says which science it is. Without one it is `nbody`. The keys of each type,
and the limits on what a file may ask for, are in
`include/malloy/scenario/scenario.hpp`.

A file that cannot be read, that has nothing to simulate, or whose values cannot work is
refused. In the terminal app the message goes to the error stream and the exit code is 1.
For a bad object it names the line, the object and the reason, for the first ten problems:

```text
mine.scn: invalid configuration
  line 13: Body 1: mass must be above 0
```

For a bad setting, such as `dt`, it gives the reason only. The window says only that the
file is invalid, so use the terminal app to find out why.

The terminal app counts objects from 0, each kind in the order of the file. The window
counts everything in the file together, from 1, and can use another word: Body 1 in the
terminal app can be Box 2 in the window.

**Springs.** The step size has to be small enough for the stiffness and damping of the
whole network. If the springs are too stiff for it, the file is refused. Try a smaller
`dt`, and see the
[network timestep bounds](04_NUMERIC_AND_PHYSICS_CONVENTIONS.md#spring-network-timesteps).
Compare results at the same simulated time when you check accuracy.

**Solid bodies in 3D.** A `rigid_body3d` line needs three moments of inertia about the
center of mass, above 0 and finite. The largest cannot be more than the other two together,
apart from a [rounding
allowance](04_NUMERIC_AND_PHYSICS_CONVENTIONS.md#physical-principal-moments). Equal is
right for a flat plate. If a file is refused for this, work the moments out again from the
shape. With `rigid_box3d` you give the mass and the half sizes instead, and the moments are
worked out for you. A `rigid_shape3d` line has both, for a body of another shape that touches
as one box around its balance point. `include/malloy/scenario/scenario.hpp` lists its values.

## Scene files

A scene file, `.mscene`, keeps more: units, the names of things, and every change made
during a run. The window opens and saves them. The terminal app runs one, prints each change
and each check, and exits with 1 when a check fails.

```bash
./out/linux/malloy_nbody_terminal scenes/orbit_transfer.mscene
```

[docs/14](14_SCENE_FILE.md) describes the whole file.

**Made with nodes:** `scenes/satellites_from_nodes.mscene` has three satellites that stand still
in the sky. Nodes put them there, and a typed formula works out how far
([docs/17](17_NODES.md)). The **Nodes** tab shows them.

**Cars on a road** run only from scene files. Six are ready in `scenes/`:

| File | What happens |
|---|---|
| `car_coast_down.mscene` | A 2007 Ford Focus rolls free from 60 mph for two minutes. |
| `car_braking.mscene` | Two cars brake from 80 km/h, one twice as heavy, and stop at the same place. |
| `car_over_a_hill.mscene` | A car rolls over a hill and gets its speed back. |
| `car_full_throttle.mscene` | The Focus goes from 0 past 60 mph. |
| `car_hill_hold.mscene` | One car rolls up a hill and back, and another is held by its brakes. |
| `car_eight_real_cars.mscene` | Eight cars that the US EPA has tested coast from 55 mph side by side. |

Open one in the window and change the slope, the weight or a pedal while it drives, or write
another number into the file with a text editor. Its checks are for the run as it ships, so
they fail after such a change.
Cars pass through each other, and the weight and drag of a real car are published while its
grip, its push, its power at the road and the mass its turning parts add are guesses.

**Water in tanks, pipes and pumps** runs only from scene files too, in the window and in the
terminal app. Six are ready in `scenes/`:

| File | What happens |
|---|---|
| `water_rain_barrel.mscene` | A barrel runs out of a 12 mm hole, slower and slower. Then somebody pours in 50 liters. |
| `water_two_tanks.mscene` | Two tanks level out through a pipe. |
| `water_u_tube.mscene` | Water swings in a bent pipe, and friction slowly damps it. |
| `water_tower.mscene` | A pump fills a tower for five minutes, then stops, and nothing runs back. |
| `water_house.mscene` | A house on a town's mains. Somebody opens the garden tap while the shower runs. |
| `water_siphon.mscene` | A siphon lifts water over the rim of a tank, below the pressure of the air. |

```bash
./out/linux/malloy_nbody_terminal scenes/water_house.mscene
```

In the window the tanks are clear, arrowheads run along with the water, and each thing has its
number beside it. Click a pipe and turn its **Open share** down while it runs, or open **Add** and
put a tap on the selected tank. **Pour a bucket in** adds 10 L to it. A new scene can begin
with water too.

A picture of the terminal app looks from the side: each star is a tank, a junction or a lake at its
height. Pipes are not drawn. Under it are the water in the tanks, what has left them, the energy,
the work of the pumps and the heat of friction. A hole, a tap, a valve and a pump are all values of
a pipe, which docs/14 lists.

**This is not for designing a real water supply, a dam or a pressure vessel.** Pipes are always
full, pressure waves are left out, and how rough a pipe is and what its bends lose are guesses
unless you measured them.

## The templates

Templates are in `scenarios/`. Each says what it shows and what to expect, and has at
least one `# check` line that the tests compare with a real run.

| `type` | Templates (`scenarios/<name>.scn`) |
|---|---|
| `nbody` (the default) | `two_body`, `three_body_triangle` |
| `nbody3d` | `inclined_orbits` |
| `particles` | `bouncing_particles`, `projectile_arc`, `sliding_friction`, `hard_disk_gas`, `thermal_relaxation`, `heat_conduction` |
| `particles3d` | `particle_collision3d`, `hard_sphere_gas` |
| `rigid` | `spinning_bodies`, `tumbling_impact`, `dropped_bodies`, `flat_ground`, `rolling_and_slipping`, `box_collision2d`, `box_drop2d`, `box_stack2d` |
| `rigid3d` | `intermediate_axis`, `gyroscope`, `bouncing_sphere`, `rolling_sphere`, `sphere_collision`, `box_drop`, `box_collision`, `box_sphere_collision`, `applied_force`, `box_stack` |
| `springs` | `spring_chain` |
| `springs3d` | `spring_tetrahedron` |
| `charges` | `cyclotron` |
| `charges3d` | `magnetic_helix` |

## Known limits

Open defects that a run can hit. Each is tracked on GitHub, and this list shrinks as they
close.

- **Large rigid scenes run few steps.** The work budget must charge every
  rigid pair as a worst-case contact, because a crafted file can make every
  pair overlap at once, so 1000 spheres at restitution above 0 get about 74
  steps ([#85](https://github.com/MalloyTheDev/malloy_sim/issues/85)).
- **2D box against disc is not implemented.** A `rigid` scenario that declares
  both a box (`rigid_box`) and a disc that collides (`rigid_body` or
  `rigid_static` with a radius above 0) is refused when it is loaded, until the
  pair exists ([#48](https://github.com/MalloyTheDev/malloy_sim/issues/48)).
- **Small header values print as zero.** Run headers and view extents use eight
  fixed decimals, so a value below 5e-9 (for example `dt 1e-9`) prints as 0
  ([#61](https://github.com/MalloyTheDev/malloy_sim/issues/61)).
- **Long paths do not open.** A scenario file whose full path is over 260
  characters (MAX_PATH) cannot be opened, even with long paths enabled in
  Windows
  ([#62](https://github.com/MalloyTheDev/malloy_sim/issues/62)).
- **Fast pairs can pass through each other.** Contacts are detected from
  positions at step boundaries, so a pair that moves too far in one step can
  miss its collision, and the step still reports Ok. Two round bodies with
  combined radius R whose paths pass at distance b are sure to collide while
  their relative movement per step is at most sqrt(R^2 - b^2). Since
  [#90](https://github.com/MalloyTheDev/malloy_sim/issues/90) the particle and
  rigid worlds count such passes, the terminal app warns about them and the
  viewer lists them in its readouts; a smaller `dt` is the cure. The count leaves
  out shallow hits and turning within a step, so 0 is not proof that none was
  missed ([docs/04](04_NUMERIC_AND_PHYSICS_CONVENTIONS.md#fast-pairs-and-the-timestep)).
- **Things very far from the middle move wrong.** A position has about 16 digits, so
  far out small moves are lost or come out too long: at 4.5e12, where Neptune is, somebody
  who should walk 1 m walks 1.95 m. Since
  [#109](https://github.com/MalloyTheDev/malloy_sim/issues/109) the terminal app warns
  about it and the lab lists it. In the window such a thing has an amber triangle at its name,
  in the world and in the list, and its numbers say what is wrong. They show for every thing
  how much rounding can have taken from its moves. The run goes on. Build such things nearer to
  the middle
  ([docs/04](04_NUMERIC_AND_PHYSICS_CONVENTIONS.md#coordinate-magnitude-budget)).
- **3D rigid multi-point impacts can stop at the sweep cap.** The per-point
  solver stops after 100 sweeps even if the residual is still above tolerance.
  In the measured 3D drops that happened often for frictional multi-point
  impacts; the leftover residuals were small, and no capped impact raised the
  kinetic energy. The 2D cap rate is not measured. This is open
  ([#92](https://github.com/MalloyTheDev/malloy_sim/issues/92)).

Smaller defects, such as some malformed files that load instead of being refused, are on
the [issue tracker](https://github.com/MalloyTheDev/malloy_sim/issues).

## Software by others

The window contains work by others. The configure step fetches the code, and its notices are
in the archives it downloads. The font is in `apps/viewer/fonts` with its license,
`Inter-LICENSE.txt`. Ship all of them with any copy of the program.

| Software | Version | License |
|---|---|---|
| [raylib](https://github.com/raysan5/raylib), with GLFW inside it | 6.0 | zlib |
| [Dear ImGui](https://github.com/ocornut/imgui) | 1.92.7 | MIT |
| [rlImGui](https://github.com/raylib-extras/rlImGui) | commit `3bc5731c` | zlib |
| [imgui-node-editor](https://github.com/thedmd/imgui-node-editor), for the Nodes tab | commit `27bcacec` | MIT |
| [Inter](https://github.com/rsms/inter), three weights with fewer letters | 4.1 | SIL OFL 1.1 |
| [Lua](https://www.lua.org), for scripts | 5.5.1 | MIT |
| [ProggyForever](https://github.com/ocornut/proggyforever), the letters of a script, which comes inside Dear ImGui | as in 1.92.7 | MIT |
