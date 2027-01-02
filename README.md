# MalloySim

MalloySim is a science simulator you can watch, pause, rewind and read the numbers from.
It is written from scratch in C++20, and every scene that ships with it says what should
happen and is checked against it.

[Try it](#try-it) | [User guide](docs/15_USER_GUIDE.md) | [Where it is going](#where-it-is-going)

![Two small bodies circle a bright star on tilted paths, in the World view](docs/images/world.png)

It started with physics, and physics is what it runs today. The aim is to add the other
sciences too, such as chemistry and biology. There are two programs: a window that shows
3D scenes, and a terminal app that runs every scene. It is still being built. No version
has been released, and the window has only been tried on Linux so far.

## What you can do today

- **Run five kinds of physics:** gravity, colliding particles and gases, solid bodies,
  springs, and charged particles. Each works in 2D and in 3D.
- **Watch a 3D scene.** Turn the view, follow a thing, and drag the timeline back to any
  moment. The state there is exactly the one that was there.
- **Build.** Add things, move, throw and size them, and see what you changed on a tall timeline.
- **Read the numbers.** Click a thing for its position, speed and mass, or open the Lab
  for graphs and the totals of the same run.
- **Check it against theory.** Where the answer is known, such as the exact path of two
  bodies or the pressure of a gas, the Lab shows it beside what the run measures.
- **Change the setup** of a scene, such as gravity, bounce (called restitution) or the
  step size, and start it again.
- **Write your own scene** as a short text file.
- **Use the physics in your own C++ project,** without the app.

![The Lab view: a planet on its way to a wider orbit, beside a graph of its distance from the star, what theory says that distance must be, and how far apart the two are](docs/images/lab.png)

Every picture on this page is the real app running a scene from this repository.

## Try it

### Windows

You need [Visual Studio 2026](https://visualstudio.microsoft.com/) with "Desktop
development with C++", Git, and CMake 4.2 or newer. Open **Developer PowerShell** and run:

```powershell
git clone https://github.com/MalloyTheDev/malloy_sim.git
cd malloy_sim
cmake --preset windows-msvc-release
cmake --build --preset windows-msvc-release
.\out\build\windows-msvc-release\Release\malloy_viewer.exe
```

### Linux

These are the packages for Ubuntu 24.04. CMake has to be 3.28 or newer.

```bash
sudo apt install git cmake ninja-build g++ libx11-dev libxrandr-dev \
  libxinerama-dev libxcursor-dev libxi-dev libgl1-mesa-dev
git clone https://github.com/MalloyTheDev/malloy_sim.git
cd malloy_sim
cmake -S . -B out/linux -G Ninja -DCMAKE_BUILD_TYPE=Release -DMALLOY_BUILD_VIEWER=ON
cmake --build out/linux
./out/linux/malloy_viewer
```

On both systems the first configure downloads raylib, Dear ImGui, rlImGui and Lua and checks
each against a fixed SHA-256.

The examples below use the Linux names. On Windows the programs are in
`.\out\build\windows-msvc-release\Release\` and end in `.exe`.

### In the window

It asks what you want to work with. Choose Space, Workshop, Empty, Road or Tanks, pipes and pumps
and press **Start with**, or click one of the scenes at the left. Then press **Space** to play. Drag
with the left button to turn the view, use the wheel to come closer, and press or drag on the
timeline to go back or ahead. Click a thing and drag one of its numbers to change it while it runs,
and press **Ctrl+Z** to take that back. **F1** lists every key. To open one scene at once, name its
file:

```bash
./out/linux/malloy_viewer scenarios/box_stack.scn
```

The **Nodes** tab makes many things at once, such as a ring of stones, from boxes that you join with
wires, and some of them can become a node of your own. The **Script** tab does it from a few lines
of Lua whose numbers stand in boxes. Six more scenes have cars on a road, and six have water in
tanks, pipes and pumps. **Save**, at the top, keeps a scene with everything you changed on the way.

The window shows 3D scenes. The terminal app runs the 2D ones too, and prints the totals
at each report with a small text picture:

```bash
./out/linux/malloy_nbody_terminal scenarios/two_body.scn
```

The [user guide](docs/15_USER_GUIDE.md) has the rest.

## The sciences

| | |
|---|---|
| ![144 colored balls bouncing in a box](docs/images/gas.png) | ![A stack of three wooden boxes with the numbers of the middle one](docs/images/boxes.png) |
| A gas of 144 balls | A stack that has to stay standing |
| ![Four balls joined by springs in a pyramid](docs/images/springs.png) | ![Two charged particles in a magnetic field: one winds upward, the other goes straight up](docs/images/charges.png) |
| Weights joined by springs | Two charges in a magnetic field |

33 templates ship across 10 scenario types, one type for each science in 2D and one in 3D.
A template is a scene with its expected result written in the file, and the tests run
every one of them against it.

| Science | Checked against | Template to try |
|---|---|---|
| Gravity | The exact path of a stretched orbit, and the speeds of a known transfer between two orbits. Momentum does not change, and energy only swings by a tiny amount. | `inclined_orbits` |
| Colliding particles and gases | Exact results for a head-on hit, and published gas laws for the pressure of a gas of hard balls. Heat flow has only a rough check: a model's figure, give or take half. | `hard_sphere_gas` |
| Solid bodies | Exact results for rolling, sliding on a ramp, tumbling, and a spinning top under a steady twist. A stack of boxes must stay where it was put. | `box_stack`, `gyroscope` |
| Springs | Force and stored energy worked out by hand, and how fast damping slows things. Momentum does not change, and energy stays within 2 percent. | `spring_tetrahedron` |
| Charged particles | The exact circle, spiral and drift in electric and magnetic fields. | `magnetic_helix` |

In a few templates some of the later numbers are the program's own earlier results, not an
outside answer. They are there so that a change is noticed. The
[user guide](docs/15_USER_GUIDE.md#the-templates) lists all the templates, and
[docs/04](docs/04_NUMERIC_AND_PHYSICS_CONVENTIONS.md) explains the methods and their
limits.

The same program on the same computer repeats a run exactly. Another compiler or computer
can give slightly different last digits. Where many things collide, as in a gas, those
grow until single balls end up somewhere else. The averages, such as the pressure, still
agree.

## Make your own scene

A scene is a text file. Save this as `mine.scn`:

```text
# A tilted box falls on another one.
type rigid3d
dt 0.002
steps 2500

gravity3 0 0 -9.8
restitution 0.2
friction 0.5
plane3 0 0 1 0

# mass, half sizes, center, turn (axis and angle), velocity, spin
rigid_box3d 2.0  0.5 0.5 0.25   0.0 0.0 0.25   0 0 1 0.0   0 0 0   0 0 0
rigid_box3d 1.0  0.3 0.2 0.15   0.1 0.0 1.50   0 1 0 0.5   0 0 0   0 0 0
```

Then open it in the window, from the menu or by name:

```bash
./out/linux/malloy_viewer mine.scn
```

If the window refuses your file, run it in the terminal app. That gives the reason and, for
a bad object, its line and number.

There is a second kind of file, `.mscene`, that keeps the names of things and every change
made during a run, such as a push on a planet halfway through. **Save** in the window writes
one. [docs/14](docs/14_SCENE_FILE.md) describes the file, and this one moves a planet to a
wider orbit:

```bash
./out/linux/malloy_viewer scenes/orbit_transfer.mscene
```

## Use it in your own project

The physics is a set of plain C++ libraries that need no window and no other library.
They install as one CMake package, `malloy`, and you link only what you use:

```cmake
find_package(malloy 0.1 CONFIG REQUIRED)
target_link_libraries(my_game PRIVATE malloy::rigid)
```

[docs/13](docs/13_USING_THE_LIBRARIES.md) shows how to install it and step a world from a game loop,
and [`examples/inclined_orbits`](examples/inclined_orbits) is a complete project to start from. In
your own program you can also change a world between steps: add, remove or push a body.
`malloy::cars` drives and brakes cars on a straight road with hills, with eight real cars to start
from. `malloy::pipes` works out the water in tanks, pipes and pumps. Scene files can hold them, and
the window and the terminal app run those. None of it is for designing a real water supply, a dam or
a pressure vessel.

## Where it is going

The aim is a whole science workstation that is as easy to play with as a game. You would
build a world of any kind, such as a planet, a road with a car or a power plant, change it
while it runs, and still get numbers you can check. If you make a game, you could try its
physics here first.

The window can change things while a scene runs, with undo. **None of the following works
in it yet.** The next pieces, roughly in order:

1. Several sciences in one scene, with real materials.
2. Scripts for water in tanks and pipes, then heat.
3. Things that change each other over time, such as a heartbeat, a crop or an outbreak.
4. Nodes that you make yourself, importing 3D models, and then shaping models by hand. The
   libraries for the last two are there already, and nothing in the window uses them yet.

Later come boats and tides, a small factory, a power plant, chemistry and circuits, sound
and light, and quantum as the last of the physics. Life, medical and social sciences are
planned as packs of text files. Worlds with constants and laws of your own are planned too
([#107](https://github.com/MalloyTheDev/malloy_sim/issues/107)). The full order is in
[docs/07](docs/07_POST_M5_ROADMAP.md#the-order-of-work).

## What it will not be

- A game engine, or a replacement for one.
- A general level editor, or a framework for plugins.
- A graphics demo. The picture is drawn from the simulation and never changes it.
- A source for making, improving, aiming or spreading a weapon, a germ or a poison, or a
  judge of whether a real person is ill, guilty or dangerous, or how they will vote.

## Known limits

- The new window has not been tried on a real Windows display, or on a graphics card. When
  a computer is too slow for the full picture, it draws a simpler one.
- Two things that move very fast can pass through each other. The terminal app warns about
  the ones it notices, and the Lab lists them. Use a smaller `dt`.
- Large piles of solid bodies can only run a few steps: 1,000 bouncing balls get about 74.
- A 2D scene cannot mix boxes with discs that collide.

The [full list](docs/15_USER_GUIDE.md#known-limits) has the details and the issue numbers.

## For developers

MalloySim is many small libraries, one for each science, with no engine in the middle.
Time moves in fixed steps, and numbers are `double`. CMake builds it, with warnings as
errors. On GitHub, every change to `main` is built with MSVC, Clang and GCC and tested,
with memory checks and a short run of random input files.

22 test executables cover the libraries and the parts of the window that need no screen.
Three more come with the window. To run everything:

```powershell
cmake --preset windows-msvc-debug
cmake --build --preset windows-msvc-debug
ctest --preset windows-msvc-debug
```

```bash
ctest --test-dir out/linux --output-on-failure
```

Milestones M1-M41 are done, and the window is being finished now
([#81](https://github.com/MalloyTheDev/malloy_sim/issues/81)).

| Read | For |
|---|---|
| [Start here](docs/00_START_HERE.md) | where the project stands, and the order to read in |
| [User guide](docs/15_USER_GUIDE.md) | the window, the terminal app, scene files and limits |
| [Using the libraries](docs/13_USING_THE_LIBRARIES.md) | the package, in your own project |
| [Modules](docs/03_MODULE_BOUNDARIES.md) | what each library does and may depend on |
| [Physics and numbers](docs/04_NUMERIC_AND_PHYSICS_CONVENTIONS.md) | the methods, units and accuracy |
| [Testing](docs/05_TESTING_STRATEGY.md) | how results are checked |
| [Building](docs/06_CMAKE_AND_VSCODE_WORKFLOW.md) | CMake, VS Code, sanitizers and fuzzing |
| [Roadmap](docs/07_POST_M5_ROADMAP.md) | what is done, and the order of what comes next |
| [Decisions](docs/decisions) | why it is built the way it is |
| [Changelog](CHANGELOG.md) | every change |

## License

MalloySim is under the [MIT license](LICENSE). The window also contains raylib, Dear
ImGui, rlImGui, Lua and the Inter font. Their versions and licenses are in the
[user guide](docs/15_USER_GUIDE.md#software-by-others).
