# GUI over the 3D viewer

## Status

Design for issue #81, kept in step with what is built. Brendan authorized the
milestone on 2027-01-01 and chose the toolkit, Dear ImGui through rlImGui
(section 13, ADR 0017). The GUI runs alongside the "Correctness gate" milestone
but is not part of it. Its scope report is `docs/research/issue-81/SCOPE.md`.

Parts one and two are in the repository and part three is under way. `CHANGELOG.md` lists
what is in:

- **Part one:** everything that needs no toolkit. That is loading, template
  discovery, readouts with units, the values of a thing, plot history, picking
  and outlines, and the run controls.
- **Part two:** the toolkit and the window. That is choosing a scene, the numbers, the
  dialogs, selection, the plots, and the keyboard and mouse controls below.
- **Part three:** the new screens, which the owner approved on 2027-01-01. The world
  fills the window, and the rest lies over it. They are built one piece at a time. In so
  far: the full look of the world, the frame of section 3, whose run can go back to any
  step, changing things while the scene runs, with Undo, moving, turning, throwing and sizing
  them with the mouse, hiding them, opening and saving scene files, cars on their road, adding
  ready-made things to the running scene, the start screen, the Build and Script tabs, and the
  Nodes tab, all but the nodes that people make themselves.

**The milestone is not complete.** The interface has been run by hand only on
Linux, on a virtual display with software OpenGL. Its checks on a Windows
display are still to do (section 15).

Not built:

- check evaluation (#64), contacts (section 8, #101) and the universe builder
  (section 12, #107);
- making a node of your own in the window (section 7.8). One that is in a scene is shown, set
  and built;
- a draft of a scenario in fields (ADR 0018, `docs/research/scenario-making/SCOPE.md`). The
  library is in. In the window a scene is made by adding things to a new one (section 4, 7.5),
  by hand, with a script (section 7.7) or with nodes (section 7.8), and saved as a scene file;
- declaring units in a scenario, planned under #107 (section 6.1);
- the optional details in sections 6.4 and 6.5, each marked there.

Everything else is described as it works now. How it looks, where things go and
how they are worded is in `docs/12_GUI_DESIGN_RULES.md`. On screen a tick is
called a **step**; this file uses "tick" where it means the count in the code. A
**gap** is something the code
does not expose or do; section 14 lists them. The sizes, refresh rates and
colors are design choices, not measured results, and the tests hold the code to
them.

## 1. Goals and non-goals

### Goals

- Let a user who opens the viewer without a command-line argument choose a
  template from `scenarios/` or open a scenario file, read what it demonstrates,
  and run it.
- Provide run, pause, single step, a timeline that goes back and ahead, and speed
  controls while keeping the scenario's fixed timestep.
- Show every physical quantity with a clear label, a unit label derived from
  the world's unit convention, and, for vectors, the reference frame.
- Let the user select and inspect any body, particle, spring or ground plane
  with the mouse or the keyboard.
- Let the user change the things in a scene and its settings while it runs, take changes
  back, and get the same numbers every time the same changes are made at the same steps.
- Show #81's live diagnostics and plots, `# check` results, and scenario errors,
  as far as the libraries provide them.
- Keep the terminal app as the reference: the same scenario at the same tick
  gives the same state in both front ends.

### Non-goals

- Changing a run in any way but through its list of changes (ADR 0022). Every control hands
  in a change, which is made between two steps or refused whole. No part of the interface
  keeps its own copy of the scene or an undo of its own. A field keeps what was typed until
  it is left, or while it is refused. Things are added in the file, in a text editor, until
  the screen for that is built.
- A game engine or plugin framework. A script makes objects for a scene and does not
  control the interface or compute physics.
- Physics computed in UI code. The GUI is a client of the run layer
  (`malloy_scenario`) and the render model (`malloy_view3d`), per ADR 0012.
- Rendering 2D scenarios in the first version. The viewer draws the five 3D
  types; 2D scenarios remain available in the terminal app.
- Interpolated rendering between steps.
- Running physics backward. Going back takes the nearest copy that the scene kept and
  steps forward from it, so it shows the same states as before, to the last bit.
- Moving a run past a step that failed.
- Starting again from a run's current moment. The library can copy it into a draft
  (ADR 0018), and no screen does yet.
- Converting values between unit systems.

### State ownership

**Nothing in the GUI writes simulation state except the run controls and the list of
changes.** Both act on one `scene::Timeline` and never on a world.

- **The run controls** are Play, Pause, One step, Start, the timeline, the speed, **Start
  again with these**, **Go back to it** (section 5), and opening a scene. Play and One step
  advance the timeline only through its whole step. Opening builds it from a parsed
  `Scenario`. Start and the timeline take a kept copy and step on from it. Pause and the
  speed change only when steps happen.
- **Changes** are the fields of a thing, its name, **Delete**, and the settings that a
  running scene can take. Each is handed to `Timeline::change()` between two steps, which
  takes it whole or says why not. Undo and Redo are the timeline's own.

Camera movement, selection, drawers, tabs, graphs, unit display and copying values never
write to the world. The settings of the start are a pending copy, which takes effect only
when the user applies it and then begins a new run (section 4). If the proposed
contact reporting of #101 is added, turning that read-only reporting on or off
must not change any computed physical result.

All stepping of the run stays on one thread, between frames. Once the scene is built, and a
science needs more than a frame, that one thread may be a thread of its own
(ADR 0012). Other whole runs, made from copies, may be stepped on another thread beside it
(ADR 0032).

## 2. What exists now

- `apps/viewer` (`malloy_viewer`) is the only program that uses raylib, Dear
  ImGui or rlImGui; its interface tests use Dear ImGui too. CMake fetches all three, each pinned by SHA-256. It opens an
  OpenGL 3.3 window. `raylib.h`, `rlgl.h`, GLFW's header and `rlImGui.h` are
  included only by `apps/viewer/window.cpp`, `world_look.cpp`, `road_look.cpp` and
  `gl_parts`; the `gui*.cpp` files,
  `icons.cpp`, `fonts.cpp` and `window.cpp` include Dear ImGui's.
- `malloy_view3d` builds a `Frame` of spheres, boxes, patches, segments, points
  and arrows from a const world. Most primitives carry `source`, the index of
  the entity in the world's list. Coordinates are right-handed with +z up. It
  also picks and outlines objects (`pick.hpp`).
- The `Pacer` uses an absolute wall clock to decide how many fixed steps are
  due. Each frame runs at most the number of steps in a quarter of a second of
  wall-clock time multiplied by playback speed (at least one), and the interactive loop
  stops starting further steps after about 12 ms. Excess time is dropped by
  rebasing, and the viewer reports that it is behind. Steps are never resized
  or skipped.
- The run layer loads and validates a file as a whole (`load.hpp`), lists
  templates (`templates.hpp`), turns readouts and parameters into labelled rows
  with units (`quantity.hpp`), reads one object (`inspect.hpp`), keeps plot
  samples (`history.hpp`), and has one readout struct per world type
  (`run.hpp`). It also has the library part of making scenarios (`draft.hpp`,
  `problems.hpp`, ADR 0018), which the window does not use yet.
- The viewer's own parts, in `apps/viewer`:

| Files | Responsible for |
|---|---|
| `main.cpp` | The command line, `--headless` and `--self-test`, opening the window |
| `program` | One scenario after another in one window; the switch that builds a world for `--headless` |
| `session` | One scene in the window: input to run controls and camera, and each frame |
| `playback` | The run: play, pause, step, going to a step, speed, changes, undo, kept copies, trails and plot samples, on a `scene::Timeline`. Also when the values on show are read again (section 6.2) |
| `headless.hpp` | `--headless`: the scenario's own world, never a scene made from it, so that its lines stay the terminal app's |
| `gui`, `gui_start`, `gui_tools`, `gui_shelf`, `gui_build`, `gui_drawers`, `gui_lab`, `gui_graph`, `gui_dialogs`, `gui_widgets` | The interface, with Dear ImGui: the frame and the bar, the start screen, the tools, the shelf, the Build tab, the drawers and cards, the lab and its graphs, the dialogs, and the controls they are made of. It reads the run and returns what the user asked for; it changes nothing itself |
| `icons`, `fonts`, `fonts/` | Our own icons, drawn from lines, and Inter in three weights, which the build compiles in (ADR 0023) |
| `scenes` | Reading the two kinds of file as one thing to start from, and listing scene files |
| `layout`, `picker`, `plot`, `stage`, `palette.hpp` | Where things go, choosing a scene, plot arithmetic, the camera, and colors. No toolkit, so they are tested without one |
| `shelf`, `stills` | What can be added to the scene that is open, and the small picture of each |
| `world_picture`, `picture` | What the full look and the simple look draw, as plain data, from one frame |
| `land` | The land round a road, its trees, and the shape of a car, as plain data |
| `window`, `world_look`, `road_look`, `gl_parts`, `file_dialog` | raylib, the full look and its shaders (`world_shaders.hpp`, `road_shaders.hpp`), and the system's dialogs for opening and saving |

### Constraints from decisions

| ADR | Constraint on the GUI |
|---|---|
| 0001 | C++20, CMake, MSVC on Windows first. |
| 0002, 0012 | The GUI builds on the run layer and render model. Graphics stay in the viewer target. |
| 0003, 0012 | Tests use CTest and the existing check macros. Dependencies are pinned; there is no package manager. |
| 0004, 0006 | No simulation base class, variant of worlds, registry or plugin system. Each front end dispatches with a plain switch over the scenario type. |
| 0005 | The first N-body demo uses normalized units. |
| 0007, 0009 | Rigid bodies store a unit quaternion and three principal moments. 2D scenarios remain supported by the project. |
| 0008 | Springs connect body centers and have their own force computation. |
| 0010 | Only particle worlds with thermal walls draw random numbers, from a seed. |
| 0011 | Contacts are solved per point. Warm-start records are not a full contact report. |
| 0013 | The GUI needed its own authorization, given on 2027-01-01. One scene will hold every science. |
| 0017, 0023 | The toolkit is Dear ImGui through rlImGui, in `malloy_viewer` only. The font is Inter, compiled in and never loaded from a file. |
| 0018 | Scenarios are made as drafts, which run only by being written and read back. ADR 0025 later had a script fill a scene and not a draft. No draft edits a running world. |
| 0016 | A scene is in SI or has no units. Nothing is converted. A `.scn` file opens as a scene without units. |
| 0020, 0022 | A running world can be changed between steps, and a scene records the changes, goes back and undoes them. The GUI does all of that, and adding things is to come. |

## 3. Information architecture and layout

One main window holds everything. The world fills it, and the rest lies over it:

1. **Top**: the menu and the scene's name at the left; the tabs **World**, **Build**,
   **Nodes**, **Lab** and **Script** in the middle; **Undo** and **Redo** at the right, beside an
   open drawer.
2. **World** tab: the world, with the names of things, notices at the upper left, and a
   short legend of what the world does not say by itself at the lower left.
3. **Build** tab: the same world with its tools at the left, the list of things and the
   numbers of one of them at the right, and a tall timeline (section 7.6).
4. **Lab** tab: the world at the left, and at the right a graph, what theory says
   (section 6.8) and the readouts of section 6.4, of the same run at the same step.
   The **Script** tab has the script at the right in the same place (section 7.7).
   The **Nodes** tab has the nodes under the world (section 7.8).
5. **Bar**: the timeline along its upper edge, with a mark where something was changed, the
   run controls, the time and the step,
   the speed, the tools and **Add** (section 7.5), and at the right end Things in this scene,
   What is shown, Camera and Help.
6. **Start screen**, over all of it, while nothing is open and for a new scene (section 4).
7. **Drawers**: **Scenes** at the left (section 4). At the right **Things in this scene**,
   or the selected thing with its own name as the title (section 7).
8. **Cards** over the world, one at a time: **What is shown**, **Camera**, **Scene
   settings** (section 4) and **Kept copies** (section 5).
9. **Shelf** of things to add, over the lower edge of the world (section 7.5).
10. **Menu**: New scene, Scenes, Open a file, Scene settings, Kept copies, Size of everything,
   Single-key shortcuts, Help, Quit.
11. **Help**: how to start, what the icons of the bar are called, keys, mouse, units.

The scene keeps running whatever is opened or closed over it. There are no detachable
windows, and nothing of the layout is saved when the viewer closes. A **Checks** tab waits
for #64 and **Contacts** for #101; neither is shown until it has something to say.

### World, at 1280 x 720 logical pixels

```text
+------------------------------------------------------------------------------------+
| [=] Box stack              [World] Lab            [<-] [->] | Box 2             [x] |
|                                                            | [Follow][Copy][Delete] |
|                                                            | At step 2              |
|        (the world fills what the drawer leaves)            | Name     [           ] |
|                                                            | Mass     [     2.5 M ] |
|                                                            | 0.9 M at the start     |
|                                                            | Position (world)     L |
|                                                            | [X 0.08][Y 0.04][Z 0.7]|
|                                                      z     | ...                    |
|                                                      | y   | Speed        ... L / T |
| (legend)                                             |/_x  |                        |
|=====O------------------------------------------------------------------------------|
| [|<] (>) [>|]  0.004 T  | [<<]  1 T a second  [>>]    [S][M][T][W][+ Add] [L][V][C][?]|
|                step 2   |                                                          |
+------------------------------------------------------------------------------------+
```

### Lab, at the same size

```text
+------------------------------------------------------------------------------------+
| [=] Box stack              World [Lab]                                  [<-] [->]  |
+----------------------------------+-------------------------------------------------+
|                                  | [Total energy          v]                       |
|                                  | M L^2 / T^2   -- 15.288 ...  - - No more than...|
|                                  | 15.29 |                                         |
|            (world)               | 15.28 |_____________________________ Time (T)   |
|                                  +-------------------------------------------------+
|                                  | Known answers  at step 2                        |
|                                  |              Measured  Known answer (?) Apart(?)|
|                                  | Total energy   15.288    at most 15.288 below it|
|                                  | All numbers                          Change (?) |
|                                  | Total energy          15.288        -2.8e-08 %  |
|                                  | Step size 0.002 T, no units ...                 |
|                                  | [Save numbers] [Copy numbers] [Copy run details]|
|=====O------------------------------------------------------------------------------|
| (the bar)                                                                          |
+------------------------------------------------------------------------------------+
```

Sizes are in `docs/12`, section 2. The camera uses the shape of the part that no drawer
covers, and Fit and Follow use it too. In the lab a drawer stands beside the world and the
numbers while 640 logical pixels are left for them, and over them otherwise.

### Smaller windows

- Below 1000 logical pixels of width one drawer is open at a time and begins under the
  groups at the top. The lab has its numbers under the world, and both stand beside an open
  drawer while there is room.
- Below 700 What is shown, Camera and Help are only in the menu, and the tabs are one
  line each there: **Show the world**, **Show Build**, **Show the lab**. Undo and Redo are lines of the menu
  too. The speed is left out of
  the bar when it has no room, and its keys still work. The tools go to the menu then, and Add after them.
- **Build** has its list and its numbers in the drawer at the right below 1000, one at a
  time, and in a low window too. Where the tall timeline would leave less than 160 of the
  world, the thin one is there.
- A drawer that would leave less than 240 logical pixels of the world covers all of it.
- The scene's name is shortened rather than cut off. The three parts of a vector stand
  under each other where they do not fit side by side.
- What does not fit scrolls. A low window leaves out the description under the list of
  scenes first, and never the buttons.
- The window cannot be made smaller than 480 x 360 logical pixels.

## 4. Scenes: choosing and opening

### Current mechanism

The repository has 33 plain-text templates in `scenarios/`: 15 are 3D and 18
are 2D. `load_scenario_file()` parses a file into a `Scenario`, refuses one
with no entities, and builds the world it declares to `validate()` it. The
`type` key selects one of ten types and defaults to `nbody`. The viewer then
refuses a 2D type. The window opens the rest as a scene; `--headless` dispatches with a
switch to the matching `make_<type>_world()`. The same caps on file content, entities, steps and work
apply to every file.

A **scene file** (`.mscene`, `docs/14`) holds a scene with its names, its units and every change of
its run. `open_scene_file()` reads one and `save_scene()` writes it. `scenes/` has fourteen: six
with cars on a road, six with water in tanks and pipes, one made with nodes and one of an orbit.
`load_file()` in `scenes.hpp` reads either kind (`is_scene_file()` tells them apart) into the one
thing that a run begins from. `--headless` refuses a scene file and names the terminal app, which
runs it.

`list_templates()` finds and describes the scenario files in a folder, and
`list_scene_files()` the scene files. The
build copies `scenarios/` and `scenes/` beside the viewer, and the
**Scenes** drawer reads both folders whatever the working directory is. Every build copies
them afresh, so a file that was renamed or removed does not stay behind.
The viewer has no install rule: the package (#82) holds the libraries only.

### The start screen

It asks what the user wants to work with. There while nothing is open, and over the open
scene after **New scene** in the menu (Ctrl+N). That scene is paused behind it, its keys do
nothing, and **Back to** it, or Esc, returns to it as it was.

- **The kinds of world** are large pictures: Space, Workshop, Empty, Road, and Tanks, pipes and
  pumps. Factory or plant is marked "planned" and cannot be chosen. A line says that materials and
  chemistry are planned too.
- **What it begins with** is chosen under them: for Space the Sun with four or with eight planets,
  the Earth with the Moon, or only the Sun; for Workshop solids, springs, charges or gas, since a
  scene holds one science so far; for Road a car, or only a road; for water a tank with a tap, two
  tanks and a pipe, a pump and a water tower, the pipes of a house, or only the ground. A note says
  what each is, and what about it is not real. The picture shows the chosen one.
- **Start with** and the name of the world, or a double click or Enter on its picture, begins it,
  with the same question as opening a file when something would be lost. The new scene is
  in no file, so Save asks for a name. One that is there to be filled opens the shelf of
  things to add.
- **Try one of these** at the left: five of the scenes that ship, with their pictures. Under
  them All scenes, Open a file and Help. **Bring in a model** is marked "planned".
- In a window narrower than 900 logical pixels that column goes under the worlds. They
  stand in three columns, two or one, and scroll; the button that starts stays in sight.

What a scene begins with is worked out in `malloy_scene` (`starts.hpp`), in meters,
kilograms and seconds. The masses and distances of the Sun, the planets and the Moon are
JPL's (`malloy/nbody/real_bodies.hpp`). In such a scene a body has the look of the one of
ours that is as heavy, and is a star from 0.075 times the mass of the Sun on.

A picture is made of the scene at step 0, in the full look where the computer can draw it:
one in a frame, when it is first in sight, and again when its file or its size has changed
(`gallery.hpp`).

### The Scenes drawer

- List the shipped `*.scn` and `*.mscene` files, in file-name order,
  grouped by domain in the order gravity, particles, rigid bodies, springs,
  charges, cars. Files that do not parse have no domain and come last.
- Show the file name as a person reads it: `title()` in the run layer makes
  "Box stack" of `box_stack.scn`. Before it stands a picture of how it begins, and under it
  its kind. Under the list the chosen one is described.
- Use the first comment paragraph of the file as a short description, without a
  leading `MalloySim scenario:`, or of a scene file's notes. The 3D templates say there, in
  plain words, what happens and what to watch.
- After it come the number of objects, the length in steps and in simulated time, and the
  file name, all from the parsed file. Search matches names, file names and descriptions.
- One entry is always chosen: the first on show until the user picks another.
  Enter in the search field opens it, and so does a double click.
- One kind alone: **All**, **Space**, **Solids**, **Springs**, **Charges**, **Gas**,
  **Road** and **2D**. All leaves out the 2D ones. Those run in the terminal app, a line
  says so, and **Open this scene** is disabled for them.
- A template that fails to parse stays at the end of the list, marked "Error", with its
  message under the list.
- List only the shipped templates automatically. Parse each one with the
  existing parser and its existing caps.

A parsed `Scenario` does not retain comments, because `#` starts a comment that
the parser ignores. `describe()` in the run layer reads the opening comment
instead: at most the first 64 KiB, with control characters turned into spaces.
Do not add a second copy of any physics or check parsing to the viewer.
Deriving descriptions from comments changes no file format.

### Load flow

1. The user selects a template and presses **Open this scene**, or chooses **Open a
   file** there or in the menu. Opening a file
   uses the Windows common file dialog, filtered to scenes, scenarios and scripts with an "All files"
   option, and passes UTF-8 paths. On Linux, and if the Windows dialog cannot be
   shown, a text field asks for the path. Dropping one file onto the window does
   the same as opening it; dropping several is refused. A question or a refusal
   that follows pauses the run, and closes the help or the path field if one is
   open.
2. Call `load_file()`. For a scenario file, `load_scenario_file()` parses it, refuses an
   empty one, and builds and validates a candidate world apart from the current run. A
   scene file is read with its own limits, and its changes must be those of a scene that
   can run.
3. Refuse a 2D scenario that has parsed and is not empty with the existing
   explanation (`is_3d()` of the result's type), whether or not its world
   validates.
4. If any step fails, keep the current run exactly as it was, paused.
5. If the current run has advanced beyond tick 0 and is neither at the scene's end nor
   failed, ask before replacing it: "Open Box stack and leave the current run at
   step N?" with **Open it** and **Cancel**. It also asks, at any step, when changes
   made by hand that are in no file, changed settings or kept copies would be lost, and names
   each. Then **Save first** is there too. Cancel is the
   default focus. The run waits for the answer.
6. On success, replace the session, clear trails and plots, clear the
   selection, close the drawers, fit the camera, set the usual speed (section 5), and hold at tick 0,
   paused, or at the step where a scene file was saved. Move focus to **Play**. A road begins
   with its first car selected and followed.

**Switching types.** The `Scenario` becomes a scene with one science (`open_draft()`), and
a `scene::Timeline` runs it. It holds one of the seven concrete worlds (ADR 0022), so the
window needs no switch over the types and no session of each.

Opening the Scenes drawer leaves the run going, since the world stays in sight beside it.
Opening a file pauses it, because the system's dialog stops the window. Canceling leaves
it paused.

**Open the file again**, in **Scene settings**, opens the current file again through the
same steps, the question included.

### Saving

**Save**, at the top and in the menu, writes the scene as it began, its names and every change
of the run into a scene file, with the step on show. The run from that file is this run, to
the last bit.

- A scene that came from a scene file, or was saved before, goes into that file again. One
  from a scenario file, which could not hold the changes, asks for a new name first. So does
  one that ships with the program, whose folder each build makes anew, or an unchanged copy
  of it, such as the repository's own. So does **Save as a new file**.
- On Windows the system's dialog asks. Elsewhere a text field does, with the name that is
  proposed. It adds `.mscene` when it is not there, and **Replace** takes the place of
  **Save** when there is such a file already.
- The file is written beside the old one and then put in its place (`save_scene()`), so a
  failure leaves the old one whole. The reason stands over the world until the scene is saved
  or another one is opened, and the place of a file that was saved for six seconds.
- **Not saved** stands beside the name of the scene while a change, an undo or other settings
  are in no file. It goes when the run is again what the file has.
- The checks of a file go with it. After a start with another step size each is made at the
  step nearest to its old time, as the changes are.
- **Save first** and then another scene: the file of that scene is read once more, since it
  can be the one that was just written.
- **Quit** asks only then, with **Save first**, **Quit without saving** and **Cancel**, and so
  does the close button of the window.
- Undone changes and kept copies are not in a file.

### First run and command line

- With no argument, the interactive GUI opens on the start screen.
- With a path, load that file into the same window. Preserve the current
  command-line behavior: the run starts immediately unless `--paused` is
  given. A scene opened later in the window waits for **Play**. The window prints no report
  lines; `--headless` does. Headless and
  self-test modes keep their existing arguments, output and exit codes.
- If the command-line file fails in interactive mode, show the error in the
  Scenes drawer, and print the error on stderr. Headless and self-test modes need a
  path and still exit with an error.

### Settings

Issue #81 includes settings panels for a scenario's parameters before a run
and asks where the line is between a settings panel and an editor. Brendan
decided on 2027-01-01 that the settings are editable, and the same day that a running scene
can be changed. **Scene settings**, in the menu, has two parts, and can be open at all
times:

- **What a running scene can take** is changed at once: gravity, restitution, a field and
  the other uniform settings of that domain (section 7.4 has the list). They are fields
  like those of a thing (section 7.2), on the same list of changes, with the same Undo.
- **How it starts** is a form with `dt`, `steps`, `output_every` and `seed` (particles3d),
  which belong to the start of a run and cannot change in it.
- Edits of the form change a pending copy. They are used only through **Start again with
  these**, which begins a new run at tick 0 and leaves it paused. What was changed by hand
  stays: with another step size each change is made at the step nearest to its old time.
  It asks no question, and keeps the camera, the selection and the speed. **Start** then
  goes back to step 0 of this run.
- **Put back** puts the file's values back into the form. A run with changed settings
  keeps them until the form is used again.
- The file on disk is not changed until the scene is saved, and the GUI writes no scenario
  file. A new scene (the start screen, section 4) has the same form for its settings.
- A run that was started with other settings says **Settings changed from the file** over
  the world, and **Modified from file** in **Copy run details**, which also lists each
  changed setting with the file's value. Settings changed back to the file's values are not
  a change. What was changed on the way is not part of this: it has its flags on the
  timeline, and its own list in **Copy run details**.

**What the form shows.** One line says where the form stands: **As in the file**, **Changed
from the file**, or how many changes are not used yet. Under the fields of a setting is a
line for the value they replace (**In this run:**) or, once used, the file's (**In the
file:**). Both are words and not a color alone, and the line is always there, so neither
moves the fields below. The form starts with the full value, so a number that is not edited
is not rounded. Edits that are out of sight, because the card is closed, are named over the
world: **Changed settings are not used yet**.

**What is refused.** A number is read by the parser's rules: decimal, with an
optional sign and exponent. The changed scenario must meet every limit a file has
to meet (`limit_error()`, which the parser asks as well) before a world is
built. That includes changes that look harmless: half the step size over the same time is
twice the steps, and twice the work. Then the world must validate. Every setting
that is refused says under its field what it must be, a line under the buttons says that
they were not used, the first one gets the focus, and the current run is not touched. A limit is
given in the parser's words.

**Opening another scene** asks first when settings were changed, used or not, even at tick
0: "Open {title} and leave the changed settings?" During a run the question names both:
"... and leave the current run at step {N} and the changed settings?"

In a particles3d scenario every particle starts where the file put it, also in a
box of another size. A `lattice3` line is laid out when the file is read, so a
larger box leaves the gas where it was, and in a smaller one the first step puts
the particles that are outside back at the walls, where they can pile up. To tile
the new box, edit the file.

## 5. Run controls

`apps/viewer/playback.hpp` implements the behavior in this table without a window.
The buttons and keys of the interface drive it.

| Control | Behavior |
|---|---|
| **Play** | Runs from the current step as the pacer requires. Disabled when the run has failed and when nothing is open. From the scene's end it goes on past it. |
| **Pause** | The same button while the run plays or is on its way to a step. Stops advancing at the last completed step. Time spent paused is not made up later. |
| **One step** | Enabled only while the run is not moving. Advances exactly one fixed step and remains paused. Holding the button or its key repeats. |
| **Start** | Goes back to step 0 and stays paused. It takes no change back: playing again makes them again at the same steps. Keeps the camera, the selection and the speed. |
| **Timeline** | Goes to the step that is pressed or dragged to, back or ahead, or by the arrow keys on it. A run that was playing plays on from there. Ahead of what was reached the steps are worked out on the way, as many in each frame as there is time for. |
| **Undo, Redo** | Undo takes the last change out of the run and goes to just before it. When the clock stands before that change already, it stays there. Redo makes it again and goes to just after it. A run that was playing plays on from there. One list for the scene, whichever tab is open. Going back to an old change can take a while, as going to a step does. A name moves nothing. |
| **Speed** | Multiplies the number of steps per wall-clock second: **Slower** and **Faster** go by factors of 2 from 1/64 to 64. It reads as the scene's time for each second of waiting, "1/4 T a second". In a scene with units whose steps are long, the usual speed is a round number of minutes, hours or days that up to sixty steps take, "10 days a second", and the time above the step reads "3 y 109 d" (`format_clock()`; a year is 365.25 days). At either end the button that goes further is disabled. Tooltip: "Changes how fast it is shown. The step size stays the same." |

**Going back.** The scene keeps copies of its state as it runs (ADR 0022). Going back takes
the nearest one at or before the step and steps on from it, so the state is the one that
was there, bit for bit, the random stream and the contacts' warm start included. The plot
keeps what it knows of the later steps, because they will be the same. A trail ends at the
present; in a long run it can begin later than it did at first, since only its last 2,048
places are kept.

**Changing a run.** A change is made at the step the run stands at, and a run that plays
plays on. One on its way to a step stops there. One drag, or one number typed, is one
change. A flag on the timeline, and a line in the graph, mark the step where each began.
Flags that would lie over each other are one. Pointing at it says what was changed: "Changed
at step 283: Box 2: Mass 2.5 M". **Copy run details** lists all of them, in full.

**A change made after going back** takes the place of the later changes, because they belong
to a run that will not happen now. That run is kept first, as it was, and a line over the
world says so. It asks nothing. **Kept copies**, in the menu, lists the last five, each with
how many changes it has and what the last one was. **Go back to it** opens one at the step
where it was left, with the settings it was started with, and keeps the run there is now in
its place, if that has changes. They are gone when another scene is opened or MalloySim is closed.

**The end of a scene** is the scenario's `steps`, or a command-line `--stop-at` if that is
lower. A playing run stops there and a line says so. It is not a wall: playing or stepping
on takes it away, and the timeline is then a little longer than what was reached.

Use **Start** everywhere in the GUI for step 0, never "reset" or "restart".

### Timestep and status

The bar shows the time, `tick_count * dt`, with as many digits after the point as the
timestep has, and under it the step. Running and paused are told by the one button that
plays and pauses. What is out of the ordinary stands over the world in words: the end of
the scene, a step that failed, the way to a step, settings that are changed, a run that was
kept, and things that could not be drawn.

The step size, from `Scenario::simulation.dt`, stands in the lab under the numbers and in
Scene settings. The speed never changes it.

When the simulation cannot keep up, a line says **Running behind: this computer cannot
keep up with this speed. Every step is still taken.** It is held for 0.5 s so that it can
be read. The physics is still correct; only the playback is slower.

### Seed and determinism

- **particles3d**: show **Seed** as the full unsigned decimal value from
  `ParticleSettings3D::seed`, including 0. Never convert it to a floating-point
  number, because the seed is a 64-bit integer. If `has_thermal_wall()` is
  false, add "(not used: no thermal walls)".
- **Other 3D types**: show no seed, because nothing draws from one. **Copy run
  details** says "not used".
- Show the configured initial seed, not `random_state()`, which changes as the
  world draws random numbers.
- No 3D template currently has a thermal wall (#70), but a user's file can
  define one.
- A **Copy run details** action copies the file name, type, fixed timestep,
  step count, seed, current tick and the unit convention (`run_details()`), and
  whether the run was modified from the file, with every setting that was. Under them it
  lists what was changed by hand, each with its step.
- Help text: "The same program, platform, start, step size, update order and seed repeat a
  run, with the same changes at the same steps. Pausing, stepping and changing playback
  speed do not change the result at a given step, and neither does going back. ... Identical
  results across different platforms are not guaranteed." (`docs/04`)
- Do not offer a randomize-seed action. The project uses no time-based seeds.

## 6. Live readouts

### 6.1 Units (dependency: #107)

A `.scn` file has no units unless it says so, and a new scene is in SI
(`docs/04_NUMERIC_AND_PHYSICS_CONVENTIONS.md`, ADR 0016; #96 is closed). The screens
show a `.scn` file as a scene without units, and a scenario file has no way to declare any. That declaration
is planned under #107. Until it lands, eight existing templates use SI-like
gravity and keep their current numbers; they will declare units once the
mechanism lands (`docs/04`). Values are plain `double` numbers. Neither
`Scenario` nor any world records a unit system (a scene does), and there is no SI
conversion.

In every table below:

- **L**, **M** and **T** are the world's base units of length, mass and time.
  **Q** is the world's base unit of electric charge, used only for charges3d.
- **Dimension** is the quantity expressed in those base units.
- **SI example** shows only what the label would read for a scenario that
  declares SI units, once the declaration planned under #107 exists, and for a scene
  in SI. It is not the current label of a scenario. In the SI example column, the magnetic field unit is
  written as "T (tesla)" to distinguish it from the time unit T.
- The GUI derives every displayed unit label through one presentation
  function, `unit_label()`, from the quantity's dimension and the units, which it is
  handed. For a scenario those are none. No part of the interface writes a
  unit symbol of its own.
- **Gap:** the scenario format has no unit declaration. Until the one planned under
  #107 lands, the lab says **no units: L, M, T and Q are this world's own**,
  and labels show the dimensional symbols (for example `L / T`). The help
  dialog explains L, M, T and Q.
- The GUI never infers units from the values in a file, such as a gravity of
  -9.81, and never converts values. The syntax of the unit declaration is a
  separate file-format decision under #107.

Boltzmann's constant is 1 in the particle domain. Its temperature is the mean
kinetic energy per degree of freedom, so it has the dimension of energy.
Label it **Gas temperature (k_B = 1)**. Do not label it in kelvin, even under
SI.

### 6.2 Update rates

- **Live**: while running, at most 10 times per wall-clock second (every
  100 ms), and only if the tick changed. Take one consistent set of values
  from the current tick for everything that is shown, and show that tick as
  **at step N**.
- **Immediate**: refresh at once on load, pause, single step, going to a step, selection
  change, a change of the run, undo, redo, finish and failure. A change is made to what the
  thing has at that step, never to the values on show, which can be a tenth of a second
  old.
- Live readouts also use the immediate rule. Whenever the run is not running,
  nothing changes and no readout is recomputed unless the selection or the run is changed.
- **On load**: read when a scenario is opened or started again with other settings.
- The 3D view redraws every rendered frame from the latest completed step,
  without interpolation.
- `output_every` continues to control only the printed report lines. It does
  not control GUI refresh.

### 6.3 Run status

| Quantity | Dimension | SI example | Source | Update rate |
|---|---|---|---|---|
| Tick | count | count | World's `tick_count()`; the end, from `steps` or `--stop-at`, is the right end of the timeline | Every rendered frame |
| Time | T | s | World's `elapsed_time()` | Every rendered frame |
| Step size | T | s | `Scenario::simulation.dt` | On load |
| Speed | T per wall-clock second | s per s | The speed's exponent in `Playback` | On change |
| Seed | none | none | `ParticleSettings3D::seed` | On load |
| Frame rate | frames per wall-clock second | fps | Viewer wall clock | 2 times per wall-clock second |
| Dropped drawing items | count | count | `Frame::dropped`; shown only if greater than 0 | Every rendered frame |

### 6.4 System readouts

All rows in this table come from the run layer's `readout()` for the loaded
world unless noted, as rows made by `quantities()` (the wall impulses by
`wall_impulses()`). Show only the rows for the loaded type. Beside each value
stands how far it is from its start (`changes()` in the run layer): a percentage
of the first value, or the size of the difference where the first value was 0 or
the quantity is a vector. The column is called **Change** and not error, because
friction, a wall or an outside field changes energy and momentum for good
reason. Vectors are in the
world frame and are displayed as X, Y and Z components. An optional collapsed
magnitude is not built; the plots offer each vector's magnitude.

| Type | Quantity label | Dimension | SI example | Source | Update rate |
|---|---|---|---|---|---|
| nbody3d | Total energy | M L^2 / T^2 | J | `NBody3DReadout::energy` (kinetic plus softened gravitational potential) | Live |
| nbody3d | Linear momentum (world) | M L / T | kg m/s | `momentum` | Live |
| nbody3d | Angular momentum (world, about origin) | M L^2 / T | kg m^2/s | `angular_momentum` | Live |
| particles3d | Total energy | M L^2 / T^2 | J | `Particle3DReadout::energy` (kinetic plus gravitational potential) | Live |
| particles3d | Linear momentum (world) | M L / T | kg m/s | `momentum` | Live |
| particles3d | Gas temperature (k_B = 1) | M L^2 / T^2 | J | `temperature` | Live |
| particles3d | Wall pressure (average since start) | M / (L T^2) | Pa | `pressure` | Live |
| particles3d | Heat from wall min_x, max_x, min_y, max_y, min_z, max_z | M L^2 / T^2 | J | `heat`, one row per thermal wall | Live |
| particles3d | Impulse from wall (six walls) | M L / T | N s | `ParticleWorld3D::wall_impulse()`, under its own heading below the rest | Live |
| rigid3d | Total energy | M L^2 / T^2 | J | `Rigid3DReadout::energy` (kinetic plus gravity and applied-force potentials) | Live |
| rigid3d | Linear momentum (world) | M L / T | kg m/s | `momentum` | Live |
| rigid3d | Angular momentum (world, about origin) | M L^2 / T | kg m^2/s | `angular_momentum` | Live |
| particles3d, rigid3d | Missed collisions | none | 3 (first: Sphere 1 and Sphere 2 in step 12) | `missed`, as text; the row is there only once a fast pair has passed through another (#90, `docs/04`) | Live |
| every science | Too far out | none | 2 (first: Walker in step 20) | `Worlds::too_far_out()`, as text; the row is there only once something is too far from the middle to be calculated well (#109, ADR 0029) | Live |
| springs3d | Total energy | M L^2 / T^2 | J | `energy` (kinetic plus elastic; damping removes energy) | Live |
| springs3d | Kinetic energy | M L^2 / T^2 | J | `Spring3DReadout::kinetic` | Live |
| springs3d | Elastic energy | M L^2 / T^2 | J | `elastic` | Live |
| springs3d | Linear momentum (world) | M L / T | kg m/s | `momentum` | Live |
| charges3d | Total energy | M L^2 / T^2 | J | `Charge3DReadout::energy` (kinetic plus Coulomb and uniform electric potentials) | Live |
| charges3d | Linear momentum (world) | M L / T | kg m/s | `momentum` | Live |
| charges3d | "Speed of" and the first charge's name | L / T | m/s | `first_speed` | Live |

Not built: an optional collapsible **Energy details** subsection may show the
component energies that the domain libraries already provide (for example
`total_kinetic_energy3d`). Any such grouping should go through the run layer
so the terminal app and GUI cannot disagree.

A label with a note ends in "(?)". Hovering it, or reaching it with the arrow
keys, shows the note; the Tab key passes it by. The notes explain each energy's
components. Wall heat is positive when the wall
delivers heat to the gas. Gas temperature is measured in the lab frame, so a
drifting gas counts its drift as heat.

**Gaps:** nothing says whether a quantity should have stayed the same, and there is
no local
temperature or density profile (#77). Total angular momentum is not in the
run-layer readouts for particles3d, springs3d or charges3d; particles3d does
provide `total_angular_momentum3d()` in its domain library.

### 6.5 Number formatting

- Format all numbers with the classic "C" locale, using a period as the decimal
  separator, as the existing report lines do. Keep values as `double` until
  formatting; never convert a readout through `float`.
- Use six significant digits, and four for the parts of a vector, whose six are in
  the tooltip. For an exact zero, show `0`.
- For nonzero values with absolute value from 0.001 up to but not including
  1,000,000, use fixed notation and remove trailing fractional zeros. Outside
  that range, use scientific notation with five digits after the decimal
  point in the mantissa, for example `-5.00000e-07`. If rounding carries a
  value across a boundary, choose the format from the rounded value: 999999.7
  becomes `1.00000e+06`.
- The fixed timestep, time, and every other small value use the same rule, so
  a nonzero timestep never displays as zero (see #61).
- Show a negative zero as `0`. Values have no thousands separators.
- Counts and seeds are exact decimal integers. A step or a count of things has commas
  from 1,000 on where it is only read: "step 6,611".
- Vectors: X, Y and Z side by side, each in a column of its own, with the unit at
  the end of the label's line, or in the lab under the label or after it. The minus sign has a place of its own, and every
  digit has the same width (ADR 0023), so live values do not shift.
- `format_number()` and `format_exact()` implement these rules and take no
  locale.
- An empty optional value shows **Not available**, with the reason in a
  tooltip or adjacent text. Pressure at tick 0 reads **Not available before
  the first step**. A wall that is not thermal has no heat row. Never show
  a missing value as zero.
- A non-finite diagnostic shows **Non-finite**, marked as a warning.
- **Copy** copies full-precision values (up to 17 significant digits,
  enough to round-trip a `double`) with labels and unit labels. Showing one
  value in full precision on hover or focus is not built.

### 6.6 Plots

- The graph in the lab shows one selected quantity against **Time**, marks where the run
  is, and says in words what it was at the last sample up to then, with its step. Pointing at the plot shows the nearest sample; with the
  focus on it, Left, Right, Home and End move from sample to sample. Offer the
  energy values, components and magnitudes of linear and angular momentum,
  and, for particles3d, gas temperature, wall pressure and wall heat.
- With water each tank has its depth there too and each pipe its flow, of the first 60 tanks and
  the first 60 pipes (`scene::of_things()`). They are kept by the number of the thing and shown by
  its name, so a new name goes on with the same line (`channel_name()`).
- It begins with what theory says most about: the distance of two bodies, the pressure of a gas, the
  depth of a tank with a hole, and otherwise the energy. Where the quantity has a known value
  (section 6.8), a dashed green line shows it, and under it, where there is height for it, a smaller
  graph shows how far apart the two are, with the most it ever was in words.
- The choice of the quantity names the vertical axis, with the unit under it; the
  time axis carries its name and unit.
- The plot fills its part of the lab and is at least 70 logical pixels high.
- The vertical axis spans the samples. One that is all but constant is widened
  to a ten-thousandth of its size, so the rounding noise of a conserved quantity
  is drawn as the flat line it is.
- Sample at tick 0 and then on the same tick interval the viewer uses for
  trails: every `ceil(steps / 2048)` ticks, at least every tick. Also record
  the final tick when the run finishes. Cap stored samples at 4096 by keeping
  the first and latest samples and halving the older samples if additional
  samples, such as single steps, fill the buffer.
- Record every quantity of the readout from tick 0, each vector as its three
  components and its magnitude, whichever one is plotted. One `readout()`
  computes them together, so recording fewer would save memory and no physics,
  and a quantity the user selects later already has its past. A quantity
  without a value, such as the pressure at tick 0, leaves a gap in its plot.
- **Save numbers** writes all of them to a file, as a table with a line for each sample
  (`table_text()`, CSV as RFC 4180 has it): the step, the time and every quantity, with
  its unit in the first line and every digit. A cell is empty where there was no value.
- `History` in the run layer holds the samples, and the run controls record
  into it between steps. It is handed values and never sees a world, so it
  cannot call `step()` or alter one. Headless and self-test runs do not record.

### 6.7 Checks

Depends on #64. The **Checks** tab will list each `# check` line with its step,
quantity, expected value, actual value, tolerance and result (**Pending**,
**Pass**, **Fail**). The shared evaluator updates results at the ticks the
checks name, including ticks that fall between GUI refreshes, and Start
returns all results to **Pending**. Until #64 lands there is no such tab: one that
can only say that it has nothing to show is in the way. Use only the shared evaluator's definitions; do not reimplement check
evaluation in the GUI.

### 6.8 Known answers

The lab sets what the run has beside what theory says it must have, for the sciences of
today. `malloy_scene` works both out (`answers.hpp`), and the lab only shows them.

| Scene | What is known |
|---|---|
| Gravity | The total energy and the angular momentum. Of exactly two bodies without softening also how far apart they are, from the exact solution of the two-body problem |
| Charges | The total energy. Of a single one how far it has come, and of two without fields or softening how far apart they are |
| Particles that lose nothing at a bounce | The total energy. Of 20 or more equal balls also the share that is slower than the root mean square speed, once they have met often enough, and the pressure on the walls of a box that is at least eight balls wide and no more than 4 % filled |
| Solids | The momentum with no floor or wall, as the pull on all of them changes it; the angular momentum where nothing but a torque acts; the energy of a single free one |
| Springs | The momentum, and the energy without damping |
| Cars | The energy balance: what they have and what became heat, less the work of the engines |
| Water | Two balances: the water that is there and that left, less what came, and the same for the energy. Of a single tank that empties through a hole also how deep it is (Torricelli), without the moment that the water in the hole takes to get going, and not where that counts. How far apart they are is in percent of the depth at the start, since the depth runs down to 0 |

- **From the last change on.** A person who pushes a thing changes what is known about
  it, so the answers begin again at each change that is more than a name, and the title
  says since which step nothing was changed. Going back in time goes back to the answers
  of then. The run keeps the 16 newest of these moments. Going back to between older
  changes, the answers hold from where the run was taken up again.
- **No more than.** Where a bounce, friction or damping turns energy into heat, the
  known value is a limit: "at most 8". A run that has less reads "below it", and one that
  has more reads how much, because nothing can have made it.
- **Apart** is the difference in percent of the known value, or the difference itself where
  that is next to nothing. It reads "rounding" when it is within a ten-billionth of the
  numbers that the two are made of, which may cancel out, and the lower graph and the table
  that is saved then have 0. It reads "within chance" when a gas of so few balls strays as
  far by itself (docs/04, "Kinetic theory"), and "too early" while chance can still do as much
  as there is.
- The name of each has a tooltip that says why it is known.
- **Nothing is made up.** With thermal walls or gravity on a gas, with a third body, or in an
  empty scene, the answers that do not hold are not there.
- **How many balls at each speed** is a second graph for 20 or more equal balls
  that lose nothing and began moving about as much along each axis: a bar for each speed, counted over the later two thirds of the time since the last
  change, and the curve of Maxwell and Boltzmann that they settle to. Pointing at a bar
  says its numbers, and so do the Left and Right keys with the focus on the graph.

Gauges that a person puts at a place, more than one graph at a time and pictures of a graph
are not built.

## 7. The things in a scene and their numbers

### 7.1 Selection

- Single selection only. Hold the selection as the object's Id in the scene (ADR 0022),
  which no later change moves, and ask the scene where it sits. Never keep a pointer,
  iterator or span into a world vector across a step: a step invalidates them, and a
  failed step swaps buffers (docs/04, #99).
- **Things in this scene** lists everything in it, by kind. A click or the Up and Down
  arrow keys select. A double click, Enter or **Open its numbers** opens the thing's own
  drawer.
- In the 3D view, a left click without dragging selects the nearest object
  under the pointer. A left drag still orbits. Treat movement of less than
  4 logical pixels between press and release as a click. A click opens the drawer of what
  it selects. A click on empty space clears the selection and closes it.

Clicking the ground selects a ground plane only when no body or spring is hit.
Rigid body axis segments, where they are drawn, select their body. Trails, walls and field arrows
are not selectable.

`pick()` and `outline()` in `malloy_view3d` (`pick.hpp`) implement this, using
the `source` and `role` of each primitive:

- Nearest means the nearest hit under the pointer, not the nearest center.
  Springs and rigid body axes have a target 8 pixels wide.
- Point masses, charges and spring nodes are drawn as balls (`point_sizes()`), or
  at a fixed screen size with **True size**. They are picked as they are
  drawn, and have a target at least 12 logical pixels in diameter. So do a sphere
  or box that is only a speck, unless another object is under the pointer.
- Inside the disc of a node, a spring that ends there never covers the node.
- An object that the eye is inside, or whose front the near plane cuts away, is
  not picked there and has no outline from inside. The viewer draws nothing of
  it, and a click finds what shows through it.

The selected object gets a two-tone outline (light line with a dark edge) and its name,
or the handles of the tool in place of the name.
The list marks the selected row with a bar at its start and bold text as well as a
background change.

The list draws only visible rows, because a scenario may contain up to 100,000 entities.
Over a list of more than 12 things stands **Find by name or number**, which shows only
the things whose name holds what was typed. Enter selects the first of them.

Names are the scene's (`label()` in `malloy_scene`): the name a thing was given, or its
kind and its number in the scene, such as **Box 2** or **Plane 4**. A `.scn` file has no
names, so there they are kinds and numbers, counted from 1 over everything in the file.
The messages about a file count each kind from 0, as the terminal app does.

**Names** in What is shown writes them over the world. They are on from the start in space
with at most 12 bodies, and can be switched on for up to 60 bodies. One that would stand
on another is left out until there is room.

**Too far out.** A thing that is so far from the middle that its small moves do not come out
right (ADR 0029) has an amber triangle before its name in the world, also where **Names** is
off, and at the end of its row in the list. What is wrong with it stands among its numbers, and
where the pointer rests on its row: "Walker has lost up to 0.98 m to rounding. It is so far
from 0, 0, 0 that small moves do not come out right. Build it nearer." One that stood too far
out when it was put there is told so at once: "it can only be at places 0.002 m apart". The
legend says what the triangle means. Nothing comes up by itself and nothing pauses. The mark
goes when the thing is put where it is not too far out, or the run is taken back to before it.
Marked names are written before the others. Where there are more than 60 bodies, or **Names**
is off, at most 60 of those whose middle is in view have one. Beside the handles of a tool only
the mark is.

**Hiding.** A thing that is hidden is not drawn, has no name, trail or handles over the world,
and cannot be clicked there, so what stands behind it can. It stays in the scene, and the run
goes on with it as before: what rests on it still does, and what is in view does not move. The
eye at the end of its row in the list hides it and shows it again, and so do **Hide** and
**Show** among its numbers and the H key. The legend says how many are hidden, where there is
room for a line, and **What is shown** brings all of them back. A piece of road has no eye,
because the land is drawn in one. A thing that is dropped from the shelf lands on what is seen
there, and on a floor that is hidden too. What is hidden belongs to the window: it is no
change, no Undo takes it back, and no file keeps it. In a kept copy only what the scene began
with is still hidden.

### 7.2 Fields

The drawer of a thing has two groups. The first is what a person can change, as fields: the
name, and the values that a scenario file gives for such a thing, in the same order
(`fields()` in the run layer). The second is what is worked out from those, and can only be
read.

- **A field** is dragged, left and right, or clicked and typed into. With Shift a drag is ten
  times finer. Enter or a press elsewhere hands the number in, and Esc leaves it as it was.
  With the keyboard, Enter opens it. For each pixel a drag moves a length by 0.4 per cent
  of the size of the scene, an angle by half a degree, and another number by about a
  hundredth of itself, or of the largest part of its vector.
- **One part** of a vector changes alone. The others stay what they are at that step.
- **A turn** is an axis, **Turned about (world)**, and degrees, **Turned by**. Under a drag it goes on through 0 to the other side, and
  a thing that is not turned keeps the axis that was chosen for it. While the axis is
  0, 0, 0, as it can be between two numbers, the field says so and the thing stays as it is.
- **What does not change by itself** says what it was, when it is another value now: "0.9 M
  at the start", in amber.
- **A refused value** that was typed stays in its field, which has a red edge, and the reason
  stands under it: "Error: Mass must be above 0." The run is as it was. A drag stops at
  the last value that was taken.
- **Name** is the name of the thing everywhere, and empty is its kind and number again.
- **Delete** takes the thing out of the scene, and with a body the springs that hang on it.
  It asks nothing, because Undo brings them back.
- The ends of a spring or a pipe cannot be changed. Each has a button that goes to that one. An
  end in the open air has none.
- **Water** is given as people give it: the width of a pipe and its roughness in mm, a flow in L/s
  and a pressure in bar (`daily_unit()`, `in_daily_units()` in the run layer). The run, and the lab,
  count in SI. A pipe shows the values of a pump only when it has one. **Put a pump in** gives it
  one (`scene::with_pump()`) and stops water that runs back through it, and a most lift of 0 takes
  it out. What nobody knows without having measured it, such as the roughness, has "(a guess)" after
  its name.
- **Pour a bucket in** and **Take a bucket out**, under the name of a tank, move 10 L at that step
  (`scene::Pour`). It counts as water from outside, so the books add up. When one of these buttons
  is refused the reason stands under them.

On selection, show the values immediately.
`inspect()` in the run layer returns these rows from the world for a kind and
an index, and no rows when the world has no such object. **Copy** has all of them. The drawer
leaves out those that it has a field for; a box's half-extents are its field **Half-widths
(body frame)**, and a field shows a radius of 0 as 0.

| Applies to | Quantity label | Dimension | SI example | Source | Update rate |
|---|---|---|---|---|---|
| All bodies, particles, charges, nodes | Position (world) | L | m | `position` | Live |
| All bodies, particles, charges, nodes | Velocity (world) | L / T | m/s | `velocity` | Live |
| All bodies, particles, charges, nodes | Speed | L / T | m/s | `math::length(velocity)` | Live |
| All bodies, particles, charges, nodes | Mass | M | kg | `mass` | On load, and when changed |
| particles3d | Radius | L | m | `Particle3D::radius`; 0 reads "0 (point particle)" | On load, and when changed |
| charges3d | Charge | Q | C | `ChargedParticle3D::charge` | On load, and when changed |
| charges3d | Sign of charge | none | none | Text: "positive", "negative" or "neutral" | On load, and when changed |
| nbody3d, charges3d, springs3d nodes | Size | none | none | Text: "None (point mass)" or "None (point charge)" | On load |
| rigid3d | Orientation quaternion (W, X, Y, Z) | dimensionless | dimensionless | `RigidBody3D::orientation` | Live |
| rigid3d | Angular velocity (body frame) | rad / T | rad/s | `angular_velocity` | Live |
| rigid3d | Principal moments of inertia (body frame) | M L^2 | kg m^2 | `inertia`, about the center of mass | On load, and when changed |
| rigid3d | Spin angular momentum (world) | M L^2 / T | kg m^2/s | `rigid::spin_angular_momentum()` | Live |
| rigid3d | Rotational kinetic energy | M L^2 / T^2 | J | `rigid::rotational_energy()` | Live |
| rigid3d sphere | Collision shape, radius | L | m | `radius` when the body collides as a sphere | On load, and when changed |
| rigid3d box | Collision shape, half-extents (body frame) | L | m | `half_extents` when all three are positive | On load, and when changed |
| rigid3d without collider | Collision shape | none | none | Text: "None. Drawn as a box with the same inertia." | On load |
| Spring | Endpoints | names | names | `Spring::a`, `Spring::b`; a button for each goes to that node | On load |
| Spring | Rest length | L | m | `rest_length` | On load, and when changed |
| Spring | Current length | L | m | `math::distance()` between endpoint positions | Live |
| Spring | Extension | L | m | Current length less rest length, positive when stretched | Live |
| Spring | Stiffness | M / T^2 | N/m | `stiffness` | On load, and when changed |
| Spring | Damping | M / T | N s/m | `damping` | On load, and when changed |
| Car | Position, velocity | L; L / T | m; m/s | Along the road, one number each | Live |
| Car | What acts on it, where it is and what it has done | as listed | N, J, m, 1 | `forces()`, the road and the car's tally, as `inspect()` lists them | Live |
| Tank, junction, lake | How deep, how high, what it holds and the pressure, and what runs over | as listed | m, m^3, bar, L/s | `inspect()` of the vessel over the next step | Live |
| Pipe | Flow, speed, pressure at both ends, what is lost on the way, its jet and its pump, and a warning where real water would tear or a pipe has too little | as listed | L/s, m/s, bar, m, W, J | `inspect()` of the pipe over the next step | Live |
| Ground plane | Normal (world) | dimensionless | dimensionless | `Rigid3DSettings::ground[i].normal` | On load, and when changed |
| Ground plane | Plane offset | L | m | `Rigid3DSettings::ground[i].offset`; the plane is dot(normal, p) = offset | On load, and when changed |
| Everything that moves | Lost to rounding | L | m | `Worlds::inspect()`, and not `inspect()`: the most that rounding can have taken from its moves since it was put there (#109, ADR 0029) | Live |

**Follow**, under the name of a body and in the Camera card, keeps the camera on it, from
the same side and as near as it was. It turns off **Keep everything in view**, which
decides the same thing, and ends with that, with **Fit everything**, when the view is
moved, or when the body is no longer selected.

The orientation's note says that q and -q represent the same rotation.
Point-like objects explain that their drawn size is a display marker and not a
physical radius.

**Gaps:** per-body net force is not exposed consistently across domains. Do not
show spring forces in the first version: #52 reports that `forces()` is not
empty before the first step and can retain the forces of a rolled-back step.
N-body and charge worlds have `compute_accelerations()` and
`compute_electric_accelerations()`, but calling these pairwise computations on
every refresh is not required for this design.

### 7.3 Moving, turning, throwing and sizing with the mouse

Five tools stand in the middle of the bar: **Select**, **Move**, **Turn**, **Throw** and
**Size**. All but the first put handles on the selected thing. Without one, a line over the bar says
to click a thing. Only bodies have handles: a plane stays where it is, and a spring goes where its
ends go. Turn is for solid bodies and Size for solid bodies and the balls of a gas. Each is disabled
in a scene without them. A car keeps to its road: Move has one arrow, along x, and Throw sets how
fast it goes along the slope. Tanks, junctions and lakes can be moved and no more: over the ground,
which changes nothing but the picture, and up and down, which changes the pressure
(`Worlds::lifting()`, which takes its taps along, as its height in the panel does). A town's main
stays in the ground, and its height is a number.

- **Move** has an arrow along each axis of the world, with its letter, and a ring in the
  middle, which goes where the pointer goes, in the plane that faces the eye. An axis that
  points at the eye has no arrow.
- **Turn** has a ring about each axis of the world, of which the half that faces the eye is
  drawn. A ring that is seen from the side is rolled like a wheel.
- **Throw** has an arrow out of the thing. It ends where the thing would be after one second of
  watching if nothing acted on it, so a faster playback speed gives a longer arrow. For a thing
  so fast that the end would be out of sight it stands for half a second, a quarter, and so on.
  A thing at rest has a ring, and the arrow is drawn out of that. Letting go is a push, at the
  center of the thing (`scene::Push`), so a body at rest on others keeps its contacts.
- **Size** has a square at each of the three sides that face the eye, and a ring beyond its
  outline. A square pulls its side, and the opposite side stays where it is. The ring makes all
  of it larger or smaller, and the point under its middle, as low as it goes, stays. Pushed in
  too far it ends as a very thin one, and not inside out. A ball is as large in every
  direction, so there the squares say which point of it stays. The mass stays too, so a larger
  thing is a lighter kind of stuff, and how hard it is to turn follows from its new size. Only
  a ball that was given moments of inertia of its own keeps those. Its size and its place are
  changed together, in one step of Undo. What has no size of its own has no handles: a point
  mass, a charge and the ball of a spring are points, and the size of a car is for show.
- **The dashed line** is the way the thing will take in the next 20 seconds of watching, or up
  to 200,000 steps. It is no formula: a copy of the scene is stepped ahead
  (`scene::Forecast`), and the run then does the same to the last bit. It is drawn while time
  stands still, as many steps in each frame as there is time for. After going back it ends at
  the next change that the run still has to make.
- **Time holds** while a handle is held, and so does the view. The thing, its fields and its
  rows are shown where the hand has it, in a copy of the scene, and a label at the pointer
  says the place, the degrees, the speed or the size.
- **Letting go** makes one change, which one Undo takes back. Esc puts the thing back, and so
  does a window that loses the mouse, a question that comes up, or the Tab key. Then nothing
  was changed.
- **Numbers come out round**: to a hundredth of a step that can be aimed at, which is 1, 2 or 5
  times a power of ten and about 24 pixels wide, and an angle to a tenth of a degree. With Shift
  to whole steps, and to 15 degrees. What the hand does not move by half a step keeps its
  value to the last bit.
- A thing cannot be taken where it could not be seen, behind the eye or past the far end of
  the view.

`handles.hpp` in `malloy_view3d` has the handles and what a drag means, `sizes.hpp` in
`malloy_scene` how large a thing is and the changes that make it larger, and `hands.hpp` in
the viewer what a hand does to the run.

### 7.4 Scenario settings

Show the settings of the scene in **Scene settings** (section 4). `settings()` in the run
layer lists them. The first three rows are in the form, which `with_settings()` reads back,
and the rest change at once. The file's description stands under the form.

| Quantity label | Dimension | SI example | Source key | Update rate |
|---|---|---|---|---|
| Fixed timestep | T | s | `dt` | On load, and when used |
| Steps, report interval | count | count | `steps`, `output_every` | On load, and when used |
| Seed (particles3d) | count | count | `seed` | On load, and when used |
| Gravitational constant | L^3 / (M T^2) | m^3 / (kg s^2) | `g` | On load, and when changed |
| Softening length | L | m | `softening` | On load, and when changed |
| Gravity (world) | L / T^2 | m/s^2 | `gravity3` | On load, and when changed |
| Applied force on every body (world) | M L / T^2 | N | `force` | On load, and when changed |
| Applied torque on every body (world) | M L^2 / T^2 | N m | `torque` | On load, and when changed |
| Restitution, friction coefficient | dimensionless | dimensionless | `restitution`, `friction` | On load, and when changed |
| Box (min_x to max_z) | L | m | `bounds3` | On load, and when changed |
| Wall temperature (k_B = 1) | M L^2 / T^2 | J | `wall_temperature`; 0 is an ordinary wall | On load, and when changed |
| Coulomb constant | M L^3 / (Q^2 T^2) | N m^2 / C^2 | `coulomb` | On load, and when changed |
| Electric field (world) | M L / (Q T^2) | V/m | `efield3` | On load, and when changed |
| Magnetic field (world) | M / (Q T) | T (tesla) | `bfield3` | On load, and when changed |

### 7.5 Adding things

**Add**, at the end of the tools, opens a shelf over the lower edge of the world with what
there is for this kind of scene, in groups. Each has a picture, its name, and in the tooltip
its size, its weight and what about it is a guess.

- **A click**, or Enter, puts one where there is room near the middle of the view.
- **A drag** puts it where it is let go of. It hangs at the pointer until then. Esc takes it
  back, and so does letting go of it over the shelf.
- It is a change like any other: one Undo takes it back, a scene file has it, and the run
  goes on meanwhile. It is selected, and its numbers are at the right, except in a narrow
  window, where they would hide the shelf.
- **The groups** show one kind alone, and the search finds a thing by its name or its group.

| Scene | What there is | Where it goes |
|---|---|---|
| Solid bodies | Box, Small box, Ball, Heavy ball, Plank, Tower; Floor, Slope, Wall | On the floor, or on what stands there. With a drag on what is under the pointer |
| Gravity | Ocean world, Red world, Cloud world, Ringed giant, Ice giant; Star; Moon, Comet | On a round path about the heaviest body, or about a lighter one in whose Hill sphere it is, the way the others go round. A click finds a distance at which no other body is. Moon goes round the selected body, and Comet starts with half the speed. Star and the heaviest body go round each other, which gives that one a push in the same change |
| Gas | Ball, Big ball, Fast ball | Between the walls, where no other one is |
| Springs | Ball on a spring, Chain; Ball, Heavy ball | The spring holds on to the selected ball, or to the nearest |
| Charges | Positive charge, Negative charge, Neutral particle | Free of the others |
| Road | Ordinary car, and the eight real ones of `real_cars()`; Level road, Uphill, Downhill, Steep hill | 7 m from any other car, and at the end of the road |
| Water | Tank, Water tower; Lake, Town mains; Pipe, Pump, Tap, Hole, Junction | On the ground, which is at height 0, or under the lowest of them where all are more than 50 m up. A pipe starts at the selected thing, or the nearest, and goes to the one nearest to that |

In a scene with units a solid thing is a round number of meters large, and of wood or steel.
Without units things are as large, as heavy and as strong as the middle one of those that the
run began with. A body in space is as heavy beside the heaviest one as the planet it is
named after is beside the Sun, in round numbers.

What a thing is and where it goes is in `malloy_scene` (`ready.hpp`), so a script or a test
can add the same. The round path is `nbody::circular_velocity()`. The pictures are drawn by
the window itself, in the look that the world has, one in a frame while the shelf is open
(`stills`, `shelf`). While it is open the scene is shown in the part of the world above it.

In a scene of gravity with units the shelf has the real planets, the Sun and the Moon
instead, with their real masses. Beside the Sun a planet goes as far out as it is, if there is
room.

### 7.6 Build

The same scene at the same step, with everything for working on it in sight. It changes
nothing by itself: each part is the one of the world, in a place of its own.

- **The tools** stand at the left edge of the world, and not in the bar.
- **In this scene** is the list of section 7.1. Under it are the numbers of the selected
  thing. With nothing selected **The whole scene** has the settings that can change while it
  runs (section 4).
- **What you changed** lists the changes of the run, the last 8 of them, or those of the
  selected thing, the last 30. Each has its step, and a click goes there. The numbers of a
  thing end with the same list over the world.
- **The tall timeline** has the time at round marks, a flag where something was changed, how
  far the run is worked out, and the time of now on the line. Like the thin one it takes a
  press anywhere, a drag, and the keys of section 9. In a scene whose time is told in words
  the marks count years, days, hours or minutes (`clock_unit()`).

Not built, and shown in the approved drawing: the outline of where a thing would be without a
change.

### 7.7 Script

A script in Lua that makes things for the scene (ADR 0025, `docs/16`), beside the world it
adds them to. The world stands at the left as in the lab.

- **To begin with** there is a short script that fits the science of the scene
  (`first_script()`). It gives way to another one when a scene that needs another is opened,
  unless something was written. **Examples** lists it and what is in `scripts/` beside the program,
  each with the comment that it begins with. One that does not run for this scene is disabled
  and says so.
- **The boxes** over the text are the script's `param()` numbers, which drag and type as the
  numbers of a thing do. One that differs from the script has an amber edge. **Numbers of the
  script** puts them back.
- **The text** has the numbers of its lines. Esc leaves it as it is, and so does Tab, which
  goes on to the next control.
- **It runs by itself** 0.35 seconds after the last key, after a change of a box, and when a
  setting of the scene changes, or its units, which it may have read. It gets a copy of the scene and runs on
  another thread, so the window and the run go on. `Limits` stop it after 5 seconds at most.
  When something changed while it ran, that run is stopped and another one begins, so only a
  run of what is there now can be added. Closing the window stops it too.
- **Under the text** is how many things it makes, or the error with its line, which is marked
  in the text, and **Show it** scrolls there. Then come the lines that it printed. After 0.3
  seconds it says that it is running and for how long. A script with an error can stop before
  it has named its numbers, and their boxes then stay as they were.
- **Add to the scene** (Ctrl+Enter) adds all of it at this step, as one change, or none of it
  and why. Pressed while the script still has to run, it waits for that, until the text is
  changed or the tab, the script or the scene is left. It also waits while a question is up.
- **Make it again** has its place while the last change is what the script added, and the run
  is not before it. It undoes
  that and adds what the script makes now, at the same step. When that is refused the run is as
  it was. **Add more** adds without taking anything out.
- **Save script** and Ctrl+S in the text write a `.lua` file, and ask for a new place first
  for one that came with the program, or an unchanged copy of one. **Open**, Ctrl+O and a dropped file take one. The script stays when another
  scene is opened, so only Quit, and another script in its place, ask about one that is not
  saved.
- A scene file has what was made and not the script.

### 7.8 Nodes

Boxes with wires between them that build things in the scene (ADR 0027, `docs/17`). The world
is above and the nodes are under it, over the whole width. The edge between them moves, by the
mouse or with Up and Down, and each keeps at least 150 logical pixels.

- **To begin with** there is an example for the science of the scene, or nothing (`first_nodes()`
  in `node_desk.hpp`). A scene of cars or of water has no nodes, and the panel says so.
- **The text is in the run.** A graph is a recipe of the scene, and every edit goes to it as a
  change that Undo takes back (`Playback::edit_recipe()`). One drag is one change. Such a change
  does not touch a world, so a running scene goes on running, and so it does for its Undo.
- **A box** has its title, what it gives at the right, and under it what it takes: a field, or
  the end of a wire. A field drags and types as the numbers of a thing do. What nobody has set
  is folded away when there is much of it. A number that a node gives stands beside its dot.
- **A wire** is pulled from a dot to another one. It fits or it says why not before it is let go.
  Pulled to an empty place it offers the nodes that take it. Pulled off what takes it, it goes
  elsewhere or away. Where several come in, one is clicked and deleted. Without a mouse, pressing
  the name of what comes in lists what can, and the menu of a box has that list for every input. A
  **Number** that is asked for with a wire begins with the unit and the value that stood there.
- **On its own line** over the map: the name of the graph, which opens the other graphs of the
  scene, **Node**, **Tidy**, **Show all**, what the graph gives or what was changed since it was
  built, and **Build**, or **Build it again**. In a narrow panel Show all and then Tidy go into the
  menu of the graph, and at last the two others are icons: Graphs, and Node.
- **It is tried as it is changed** (`nodes::build()`), so an error stands there at once, in the
  words of `docs/17`, and the box it is in has a red edge. Nothing is built then.
- **Build** (Ctrl+Enter) brings the scene to what the graph gives, at this step, as one change
  (`nodes::rebuild()`). What was changed by hand since stays, and the line says so.
- **A node of one's own** is made of the chosen boxes (**Make my node**) or of a typed formula. Its
  card (`gui_own_nodes.cpp`) has its name, a line about it, what can change in it with unit, start
  and range, and where it is kept. A field is used when it is left, and Esc leaves it as it was.
  What cannot be stands on the card in red. The card says when more than one box uses the node.
- **Inside one** the map shows its own nodes between two boxes, **In** and **Out**, which stand for
  the dots that it has from outside. A wire to their last dot makes one more. They stand at the
  edges and do not move. An arrow before the name over the map, and Esc, go out. Undo of the
  change that made the node goes out too.
- **My nodes** (`own_nodes.hpp`) is a file on the computer, in the list for every scene. It is read
  again before each change, since another window may have written it, and one that cannot be read is
  left alone. A node also goes to a file of its own (`.mnode`) and comes in by Open or by a drop.
  When one of the same origin is here already and differs, it asks: **Keep both**, or **Use the
  new one**.
- **A node that only runs a script** builds nothing yet: saying yes to a script has no screen.
- **A graph that cannot be read,** and a node from a later version, are kept as they are.

## 8. Contacts and solver statistics (depends on #101)

**Proposed, pending ADR 0014 and Brendan's sign-off (#101).** This API does not
exist in the current code. This section follows the proposed ADR 0014. It
covers **Rigid3DWorld only**. Show this section only for rigid3d.

Proposed access: reporting is off by default. `set_step_reporting(bool)`
switches it on or off, clears the stored report, and takes effect from the next
step. `last_step_report()` returns a const reference. The reference itself
lives as long as the world, but the report and any pointers, iterators or
data pointers into its vectors are invalidated by the next `step()` (including
a failed one), by `set_step_reporting()`, by assignment, or by moving or destroying the world. Re-read through
the accessor after each step, and copy the report to keep it. The solver never
reads the report, and recording it changes no computed result.

Use one **Record contacts** control for both the Contacts tab and the contact
overlay, off by default. Switching between panels must not switch reporting,
because doing so would discard the report. When reporting has just been
enabled and no step has run since, show **No contact report yet. The next step
will record one.** Opening a scene and going back bring other worlds; reapply the user's
reporting choice to them.

`Rigid3DWorld::StepReport` contains an optional `tick`, a `contacts` vector
in detection order, and a `phases` vector of `PhaseRecord` in run order. The
tick is the tick count after the reported step. The contacts include every
detected point, speculative ones included. Draw at most the visible rows of
the table.

### Contact readouts

| Quantity label | Proposed field | Dimension | SI example | Update rate |
|---|---|---|---|---|
| Contact report tick | `StepReport::tick` (optional) | count | count | Live |
| Bodies | `ContactReport::a`, `b` | indices | indices | Live |
| Second participant kind | `b_kind`: `BodyKind::body` or `BodyKind::plane` | none | none | Live |
| Contact point (world, start of step) | `point` | L | m | Live |
| Contact normal (world, start of step) | `normal` | dimensionless | dimensionless | Live |
| Penetration (signed) | `penetration` | L | m | Live |
| Impact normal impulse | `impact.normal` | M L / T | N s | Live |
| Impact tangent impulse (world) | `impact.tangent` | M L / T | N s | Live |
| Rest normal impulse | `rest.normal` | M L / T | N s | Live |
| Rest tangent impulse (world) | `rest.tangent` | M L / T | N s | Live |

`a` indexes `bodies()`. `b` indexes `bodies()` when `b_kind` is
`BodyKind::body`, labeled **Body N**, and indexes `settings().ground` when
`b_kind` is `BodyKind::plane`, labeled **Plane N**. Any other kind, should the
enum gain kinds later (for example for the static shapes of #74), shows
**Unknown participant** with its index and is not linked to a body or plane.

The impulses are those each phase accumulated at the point. The normal impulse
acts along the normal and is never negative; the tangent impulse is in the
world frame, in the contact plane. An impulse is zero when its phase did not
run, and the impact impulse is also zero for a point that the impact phase did
not treat as an impact.

- **Point:** the contact point is in world coordinates at the start-of-step
  pose, midway between the two surfaces along the normal, as in
  `collide::Contact3`.
- **Normal:** a unit vector in world coordinates pointing from `a` toward
  `b`, as in `collide::Contact3`. For a ground plane it is the negative of
  the plane's normal.
- **Penetration sign:** as in `collide::Contact3`, positive means overlap,
  zero means touching, and negative means a speculative contact between bodies
  still apart; the negative of the value is then the gap. Show the sign
  explicitly for positive values. Place this explanation under the table and
  in the column tooltip: "Positive: overlap. Negative: speculative gap; the
  size of the value is the distance between the bodies. Zero: touching."
  Optionally add the words "overlap" or "gap" beside the value.
- **Overlay:** an optional **Show contacts (start of step)** toggle draws a
  marker at each contact point and an arrow along each normal. The overlay
  carries the visible label **Contacts: start of step, tick N**, where N is
  the report's tick.
- **Visual offset:** contact points are recorded at the start-of-step pose,
  while the viewer draws bodies at the end-of-step pose. During fast impacts
  the markers can appear separated from the drawn bodies, by about the
  distance the bodies moved in that step. Add this sentence to the Contacts
  tab. Do not move the markers to hide the offset.

### Solver statistics

Show one row per entry in `phases`, in run order. In the proposed solver these
are the impact phase followed by the rest phase, but the GUI iterates over the
vector and does not assume exactly two entries or a fixed order, because a
later solver may run a phase more than once in a step. If a kind occurs more than once,
number its occurrences, for example **Impact 1**, **Impact 2**.

| Quantity label | Proposed `PhaseRecord` field | Dimension | SI example | Update rate |
|---|---|---|---|---|
| Phase | `kind`: `PhaseKind::impact` or `PhaseKind::rest` | none | none | Live |
| Ran | `ran` | yes or no | yes or no | Live |
| Sweeps used | `sweeps` (0 to 100) | count | count | Live |
| Final residual (velocity error) | `residual` | L / T | m/s | Live |
| Tolerance (velocity error) | `tolerance` | L / T | m/s | Live |
| Converged | `converged` | yes or no | yes or no | Live |
| Reached sweep limit | `reached_sweep_limit` | yes or no | yes or no | Live |
| Fallback ran (#92) | `fallback_ran` | yes or no | yes or no | Live |
| Fallback accepted (#92) | `fallback_accepted` | yes or no | yes or no | Live |
| Residual before fallback (velocity error, #92) | `residual_before_fallback` | L / T | m/s | Live |

The residual is the largest constraint violation the solver measures, an
absolute velocity error. The tolerance is the absolute bound it is compared
with: 1e-12 for the impact phase or 1e-8 for the rest phase, multiplied by the
velocity scale of the phase. Show both as values with the derived velocity
unit; do not rescale them in the GUI. Because these values can be very small,
use the formatting rules of section 6.5.

- **Skipped phase:** `ran` is false when there were no contacts, or for the
  impact phase when restitution is 0 or no point was approaching fast enough.
  A skipped phase has zero sweeps and residual, and `converged` is false.
  Show **Not run**, and do not show its zeros as measured values or as a
  failure to converge.
- **Convergence:** `converged` is true when the phase ran and its final
  residual is within its tolerance. Show **Converged** or **Not converged**
  from this field. Do not infer convergence from a successful `step()`.
- **Sweep limit:** if `reached_sweep_limit` is true, show **Sweep limit
  reached** in text. This means all 100 sweeps ran; the phase may still have
  converged on its last sweep, so show its convergence field as well.
- **Fallback (#92):** the planned direct fallback runs only after the impact
  phase reaches the sweep cap, for manifolds of at most 4 points. Before #92
  lands, both fallback flags are false and `residual_before_fallback` equals
  `residual`. If `fallback_ran` is false, show **Fallback: not run** and hide
  the before-fallback residual or show **Not available**. If it is true, show
  **Fallback accepted** or **Fallback not accepted** and both residuals.
  `residual` and `converged` always describe the final result.

### Missing, empty and retained reports

- If `tick` is absent, there is no report: show **No contact report yet**,
  not an empty contact list.
- If a report exists and its contact list is empty, show **No contacts at
  tick N**.
- The report is published only after a successful step. A failed step keeps
  the previous report, which matches the rolled-back world. Do not clear the
  displayed report or overlay after a failed step. Always show **Contact
  report for tick N** at the top of the Contacts tab, and after a failed step
  add: **Step N+1 failed. Showing the previous report, for tick N.** If no
  previous report exists, show **No contact report yet** with the step error.
- If the report's tick differs from the world's current tick, show both ticks
  and the text **This report is not for the current tick.**

The existing `warm_contacts()` is not a substitute: it stores warm-start data
for the next step, with the point in body a's frame and without normals,
penetration or impact impulses. The first GUI version does not display it as
contact geometry.

## 9. Keyboard and mouse

The **Help** dialog lists these keys.

| Input | Action | Notes |
|---|---|---|
| Space | Play or pause | Toggles between running and paused. When another control has the keyboard focus, Space belongs to that control instead. |
| N | One step | Only when paused. Repeat while held advances one step per repeat. |
| Right arrow | One step | Only when the world has focus. In lists and the graph, arrows move within the control. |
| Left / Right arrow | One step back / ahead | On the timeline. |
| Page Down / Page Up | A twentieth of the timeline back / ahead | On the timeline. |
| Home / End | First / last entry; on the timeline the start / the last step reached | |
| R | Start | Back to step 0, paused. Keeps the camera and the selection. |
| ] / [ | Double / halve the speed | |
| F | Fit everything | In the Nodes tab, once the keyboard is there, it brings all nodes into sight. |
| 1, 2, 3, 4 | Look from the top, the front, the side, or a corner | The Camera card. Keep everything in view and Follow stay as they are. |
| A | Keep everything in view, on or off | |
| 5, 6, 7, 8, 9 | Select, Move, Turn, Throw, Size | Section 7.3. |
| H | Hide the selected thing, or show it again | Section 7.1. |
| Shift+A | Add: open or close the shelf | Section 7.5. In it the arrow keys choose and Enter adds. |
| T | Trails, on or off | Enabled for nbody3d and charges3d only, the types that leave trails. |
| Ctrl+Z | Undo | Also while the run plays. |
| Ctrl+Y, Ctrl+Shift+Z | Redo | |
| Delete | Delete the selected thing | Undo brings it back. In the map of nodes, the chosen boxes or wires. |
| Ctrl+O | Open file | Pauses the run. |
| Ctrl+S | Save | Into the scene's own file, or a new one when it has none. In the text of a script it saves the script. |
| Ctrl+Enter | Add to the scene, or Make it again | In the Script tab (section 7.7). In the Nodes tab, Build (section 7.8). |
| Ctrl+D | Another node like the chosen one | In the map of nodes. This and Delete are about the box that the keyboard is in, or else about what is chosen. |
| Ctrl+Shift+S | Save as a new file | |
| Ctrl+N | New scene | The start screen. The run is paused behind it. |
| Ctrl+T | Scenes | The run goes on. |
| F1 | Open help | The run goes on. |
| F6 / Shift+F6 | Move focus to the next / previous part of the window | |
| Tab / Shift+Tab | Move focus to the next / previous control | |
| Enter | Activate the focused control | In the list of scenes and its search field, opens the chosen one. |
| Esc | Close one thing at a time: a dialog or menu, then a card, then Scenes, then the start screen over a run, then the shelf, then the list of things, then the tool. Otherwise clear the selection | It does not quit. Quit with the window close button or Ctrl+Q. |
| Ctrl+Q | Quit | Works in a dialog and in a text field too. Asks when something is not saved. |
| Ctrl+= / Ctrl+- | Increase / decrease UI scale | |
| Ctrl+0 | Size of everything back to 100 percent | |
| Left drag in the world | Turn the view | |
| Left click in the world | Select or clear selection | |
| Right drag, or Shift + left drag | Move the view; ends Keep everything in view and Follow | |
| Wheel over the world | Come closer or go back; ends Keep everything in view | Wheel over a drawer scrolls that drawer only. |
| Left click on a thing of the shelf | Add it | Near the middle of the view. |
| Left drag from the shelf into the world | Put it there | Esc takes it back. |
| Left drag on a handle | Move, turn, throw or size the selected thing | With Shift in steps. Esc puts it back. |
| Press or drag on the timeline | Go to that step | |
| Left drag on a number of a thing or a setting | Change it | With Shift ten times finer. |
| Left click on such a number | Type it | Enter hands it in, Esc leaves it as it was. |
| Left drag from a dot, in the map of nodes | Pull a wire | In an empty place it offers the nodes that fit. |
| Right drag, wheel, right click in the map of nodes | Move it, come closer or go back, add a node or open the menu of one | |

When the 3D view has keyboard focus, the camera moves without a mouse:
Ctrl + Left/Right arrows orbit horizontally, Ctrl + Up/Down arrows orbit
vertically, Shift + arrows pan, and Page Up / Page Down zoom. The increments are
fixed: 5 degrees for orbit, 30 logical pixels for pan and one wheel step for
zoom.

Keyboard input captured by a drawer or a card never also moves the camera. Single-key
shortcuts are disabled while a text field has focus and while a modal dialog
is open, except the dialog's own keys. A switch in the help dialog and a line in the
**Menu** turn off single-key shortcuts entirely; every action remains
available through a visible control.

## 10. Accessibility

### Contrast

Target WCAG 2.2 level AA: at least 4.5:1 for normal text, 3:1 for large text,
and 3:1 for control boundaries, focus indicators and meaningful graphics.
The colors are in `apps/viewer/palette.hpp`, and the table of what they give on every
ground is in `docs/12`, section 4.

`malloy_viewer_tests` computes these ratios, and those of text, boundaries and
the focus mark on the hover, pressed and selected backgrounds. Add a new
background to that test before using it. Contrast on a real screen is part of
the manual list (section 15).

Never use color alone. Run states are words. Positive and negative charges,
which the viewer colors differently, are named in the numbers of the thing. Trails and
plots that distinguish several series also use labels or line patterns.
The view overlay includes a short legend of what the scene does not say by
itself. The looks of the world are in `docs/12`, section 11.

### Scaling

- Read the window's DPI scale and scale the whole interface, including the
  initial window size, fonts, spacing and hit targets. Keep the initial size
  within the display's usable area.
- Offer UI scale settings of 100, 125, 150, 175 and 200 percent, multiplied by
  the system DPI scale. The font is a vector font drawn at the resulting pixel
  size, so text stays sharp.
- The sizes of text are in `docs/12`, section 3.
- Interactive targets are at least 24 x 24 logical pixels, and buttons are 32
  high. Three are smaller: the timeline is 14 pixels high, the scrollbars are 10 wide, and
  the "(?)" notes one line of text high. All have another way, by keyboard or wheel.
- The scale has been tested by telling the program what the display reports, not
  on a display with one (section 15).
- The font is Inter (ADR 0023). Its digits have one width here, so live values do not
  shift. It has Latin, Greek and Cyrillic letters and no Chinese, Japanese or Korean: such
  a character, in a file name or a description, shows as a replacement mark. The file
  still opens, and copied text is complete. Unit labels write powers with a caret.

### Keyboard navigation and assistive technology

- Every control and every sample of a plot is reachable by keyboard. Focus order
  is the world, the top, the lab or the script, the drawers, the card, the bar and the timeline.
- Show a focus indicator at least 2 logical pixels wide, distinct from the
  selection highlight. Focusing a control scrolls it into view.
- Arrow keys move between tabs, and from row to row of the numbers, which scrolls
  to each. They scroll the text of the help. Modal dialogs trap focus and return it to the
  control that opened them.
- A button that becomes disabled under the focus keeps it until the user moves on,
  so that Tab goes on from there.
- A disabled control remains understandable: its reason is available as
  visible text or when the control is focused, not only on mouse hover.
- The camera's own movement (Keep everything in view) can be turned off. Do not use flashing indicators.
- Screen readers are not supported. The toolkit does not expose its
  controls to Windows UI Automation (ADR 0017). Give every control a visible
  text label, keep every function reachable by keyboard, and make
  **Copy** and **Copy run details** available for text access.

## 11. States

| State | What the user sees | Available actions |
|---|---|---|
| Empty | The start screen (section 4). There is no bar and nothing to play. | Begin a new scene, choose a scene, open a file, open help, quit. |
| No templates found | "No scenes were found in <path>. Open a file instead." | Open a file. |
| No search results | "No scene matches "<search>"." or "There is none of this kind." | Show all. |
| Loading | Nothing. A load is synchronous, so the window stands still until it ends. | None. |
| Empty file | Error: "The file defines nothing to simulate (no bodies, particles, charges or springs)." | Choose another file, dismiss. |
| Load error | The Scenes drawer shows the file name and the parser's message as given, including its line number. The previous run is unchanged. Offers **Copy error**. | **Try again**, choose another file, **Dismiss**. |
| Unsupported 2D | "This is a 2D scenario (type <type>). The viewer draws 3D scenarios only. Run it with malloy_nbody_terminal." | Choose another file. |
| Invalid configuration | "<file>: invalid configuration", plus the returned category, **Invalid settings** or **Invalid state**. | Choose another file, try again. |
| At the start | Step 0 and its values. Until the first run has been started the world says "Press Play, or Space, to start". | Play, One step, the timeline, select, open another scene. |
| Running | The button reads Pause, and the time and the step move. | Pause, change speed, Start, the timeline, select, open another scene. |
| Paused | The button reads Play. The world, the numbers and the graph are of the same step and stay still. | Play, One step, the timeline, change speed, select. |
| Going there | "Going to step N. This is step M." | Pause stops on the way; the timeline goes elsewhere. |
| At the end | "The end of this scene. Play goes on from here." | Everything that Paused has. |
| Step failed | "Error", and "Step N failed. <Invalid settings or Invalid state>. This is step N-1, the last one that could be taken. Go back to an earlier moment." | Start, the timeline back, select, open another scene. |
| Changed | An amber flag on the timeline, and under a number what it was at the start. | Undo, Redo. |
| Not saved | "Not saved" beside the name of the scene. Leaving it asks first. | Save, Save as a new file. |
| Saving failed | "The scene could not be saved. <why>" in red. The run and the old file are as they were. | Save, Save as a new file. |
| The steps come out otherwise | "By step N this run is no longer what it was when it was saved. This computer, or this version, computes it a little differently." | Everything. |
| A change is refused | The number stays as it was typed, with a red edge and "Error: <what it must be>." The run is as it was. | Type another, undo, select. |
| A run was kept | "The later changes are gone from this run. It is kept as it was under Kept copies, in the menu." It stands for eight seconds. | Kept copies, in the menu. |
| A script has an error | "Line N: <why>" in red under its text, and the line is marked. Nothing of it can be added. | Show it, change the text. |
| A script takes long | "It is running, for N s so far. It is stopped after 5 s." | Everything. |
| No selection | No drawer for it. The list of things says "Click to select. Double click for its numbers." | Select. |
| No OpenGL | The window cannot open. Keep the existing stderr message and exit code. | None in the window. |

**Gap:** the window does not yet show why a world refuses a file.
`load_scenario_file()` returns every reason with its line and object, such as
"line 12: Body 2: mass must be above 0" (#71, `LoadResult::reasons`); show them.
`step()` still returns only `StepStatus`, so a failed step has no reason to show.
**Gap:** loading is synchronous. A message would not need a second thread: it
could be drawn before parsing starts, if loads turn out to be noticeable.
Cancellation during parsing is not available.

If `Frame::dropped` is greater than zero, show a warning that some objects
could not be drawn because their values were not finite.

## 12. Universe builder (planned, pending #107)

This section describes a later addition for custom-universe mode (#107). #107
lists showing the active constants in the viewer and GUI as a later step, after
the constants and scenario format work. This does not authorize that work.
In a scene a constant of nature is a setting of its science (ADR 0016). The
scenario format change goes to Brendan before it lands.
Behavior below that #107 does not specify is a proposed GUI design; decisions
that #107 leaves open are listed at the end of this section.

### 12.1 Choosing constants and laws

- Real-physics mode is the default, and its validation is unchanged (#107).
  The Scenes drawer and **Scene settings** would offer **Universe**, a form that
  starts from the loaded scenario's values.
- Show only the constants that apply to the scenario's domain. #107 gives G,
  c, the Coulomb constant and dimensionless ratios as examples; it does not
  give the full list. The proposal in #107 is a per-world constants set,
  populated from a scenario constants block, with real-physics defaults. Show
  each constant beside its default value and mark values that differ.
- Phase 1 is constants only. In phase 2, laws are chosen from a closed,
  built-in set of parameterized forms. #107 gives a force exponent other than
  2 and a dissipative rule as examples. Present the laws as a dropdown and
  show numeric fields only for the parameters of the selected law.
- This form has no field for expressions, formulas or uploaded code. A scenario
  script may set the same constants and choose the same built-in laws, and
  cannot define a new law. Plugins are permanently rejected, and a
  general-purpose game or level editor is out of scope (#107, #97). The form
  changes only the constants and built-in laws; it does not add, move or delete
  bodies.
- Proposed actions: **Start again with these**, **Put back**, and
  **Use real-physics defaults**. Applying builds and validates a new world and
  starts it paused at tick 0, after the same confirmation as loading another
  scenario. Edits before that change only a pending copy. Start goes back to step 0 of
  the run with the constants and laws that were applied. The source file is
  not overwritten.
- Current scenarios already set some constants with keys such as `g` and
  `coulomb`, both defaulting to 1.0. How these keys relate to the proposed
  constants block is not specified in #107.

### 12.2 Invariants

Show an invariant table for the pending configuration before applying it, and
with the active constants during the run. #107 derives the checked invariants
from the properties of the laws:

| Invariant | Shown as holding when | Otherwise |
|---|---|---|
| Linear momentum conservation | Pair forces are equal and opposite | **Does not apply**, with the law property that is missing |
| Angular momentum conservation | Forces are central | **Does not apply**, with the law property that is missing |
| Energy conservation | Forces are derived from a potential | **Does not apply**, with the law property that is missing |
| Energy balance | The law is dissipative | Shown only for dissipative laws |

Use the words **Holds**, **Does not apply** and **Energy balance check**, not
color alone. An invariant that does not apply is not shown as a failed check.
Determinism and the guardrails apply to every universe; say so under the
table. Also show any timestep or overflow stability limits that the library
recomputes from the active constants (#107). **Gap:** there is no library API
yet that lists invariants or recomputed limits for a custom universe. The GUI
must read these results from the library rather than derive physics itself.

### 12.3 Marking real-physics and custom runs

- Keep a text label visible whenever a run is loaded: **Real physics**, a word of
  its own for a science that is not physics (ADR 0021), or **Custom universe**. Put it beside the scene's name at the top, which remains
  when the drawers are closed or the window is small. Do not rely on color alone. Add the same
  label to each entry in Scenes.
- Add the label to the lab, a thing's numbers and plot titles, and to
  **Copy**.
- Add the label and the active constants to the run header in both the
  terminal app and the viewer, from one shared function in the run layer.
  Keep the existing report lines unchanged so the terminal and viewer parity
  checks still apply.
- **Gap:** the viewer has no user-facing screenshot or export feature.
  Any screenshot, plot or data export added later must carry the label. Draw
  it into the image itself, and include it with the active constants, units,
  fixed timestep and seed in a data export's header. The label cannot be
  turned off for an export.

### 12.4 Form validation and errors

- Constant and law-parameter fields keep the user's text while editing.
  Parse that text as `double` in the classic "C" locale, accepting plain
  decimal and scientific notation, and refuse empty text, trailing characters,
  NaN and infinity. Do not silently clamp or replace an invalid value.
- Check the pending configuration with the same library validation used for a
  scenario file, including the stability limits recomputed from the active
  constants. The GUI does not define its own physical ranges.
- Show each error as text directly under the field it concerns, and repeat
  all errors in a summary above **Start again with these**. Move focus to the first
  invalid field if the user tries to apply. Keep the entered values so the
  user can correct them.
- Disable **Start again with these** while the pending configuration is invalid.
  If applying fails, keep the current run unchanged.
- For a scenario file opened with an invalid constants block or law, show the
  file name, line and reason as in section 11. Refuse an unknown law by name;
  never fall back silently to another law.
- Valid ranges for each constant and law parameter are not given in #107.

### 12.5 Determinism

A custom universe is still a deterministic simulation (#107). Show the active
constants and laws together with the fixed timestep and seed in the
**Scene settings** and in **Copy run details**, using full-precision values when
copying. The same initial state, fixed timestep, update order, seed, constants
and laws must repeat the same run. With default constants, #107 requires
results bit-identical to the current code. A custom run that is paused or taken back
follows section 5. Changing a constant never alters a run in progress; it
starts a new run.

### 12.6 Units

#107 plans a constants block plus a units declaration. Per `docs/04`, a `.scn`
file has no units unless it says so, and a new scene is in SI. No unit
declaration exists yet.
Derive the form's unit labels with the same function as
section 6.1, from the universe's L, M, T and Q. For example, G has dimension
L^3 / (M T^2) (SI example: m^3 / (kg s^2)), c has dimension L / T (SI example:
m/s), and the Coulomb constant has dimension M L^3 / (Q^2 T^2) (SI example:
N m^2 / C^2). Dimensionless ratios are labeled **dimensionless**. The GUI does
not convert values if the units declaration changes, unless a later decision
defines conversion.

### 12.7 Open questions

1. Where do constants live, and what is the syntax of the constants block and
   units declaration in a scenario file? #107 is to decide this, and the format
   change goes to Brendan.
2. What is the complete list of constants, which domains use each one, and
   what are their real-physics defaults and valid ranges?
3. How do a constants block and the existing `g` and `coulomb` keys interact?
4. Which laws and parameters are in the built-in set, and what does the
   energy-balance check for dissipative laws measure?
5. What marks a run as custom: the presence of a constants block, any value
   that differs from the default, or a custom law? What is a run whose custom
   values are all equal to the defaults?
6. May the GUI edit constants and laws, or only display the active constants?
   #107 mentions showing them in the viewer and GUI.
7. Can the user save a custom universe to a scenario file? The run layer can
   write every scenario the format holds (`write_scenario()`, ADR 0018), so this
   waits for the constants block to be in the format.
8. Which unit systems can a scenario declare under #107, and what
   happens to a custom universe that omits the declaration? Per `docs/04`, a
   `.scn` file that says nothing has no units.

## 13. GUI toolkit (decided: Dear ImGui through rlImGui)

Brendan chose Dear ImGui through rlImGui on 2027-01-01. ADR 0017 records the
decision, its licences, how the dependency is pinned, and the consequences.
Both are in the build since part two.

The comparison the choice was made from is kept below as it was. Line counts are
approximate counts of source files retrieved for it; they are not binary sizes.
No toolkit was built with MalloySim for it.

| Option | License | MSVC support | Raylib integration | Dependency size |
|---|---|---|---|---|
| raygui | zlib/libpng | Plain C header that can be compiled as part of a C++ project; not verified here with MSVC | Designed for raylib; draws directly inside the existing raylib window and loop | One header, about 6,500 lines |
| Dear ImGui through rlImGui | Dear ImGui: MIT. rlImGui: zlib | C++; rlImGui's own build supports Visual Studio 2019 and later, and both can be added directly to CMake | rlImGui has a branch for raylib 6.0 with Dear ImGui 1.92.7; draws between raylib's BeginDrawing and EndDrawing | Dear ImGui core files about 48,000 lines, excluding its demo; rlImGui main source and header about 1,100 lines, plus additional backend files |
| RmlUi | MIT | C++; documents CMake builds and supports desktop platforms including Windows | Requires a render interface and input forwarding to raylib, plus markup and style files | Medium retained-mode library, with optional font and rendering dependencies; larger than the immediate-mode options |
| Qt 6 (Widgets) | LGPL v3, GPL or commercial, depending on module and chosen terms; linking statically adds obligations | Supported by Qt with MSVC | Qt owns its event loop and windows; would need to host or wrap the raylib view, or replace raylib windowing | Large framework with several modules, build tools and deployment files |
| wxWidgets | wxWindows Library Licence (LGPL with an exception permitting binary distribution) | Supported with MSVC | Native desktop toolkit with its own event loop; similar hosting problem as Qt | Large framework, many modules |

Further trade-offs:

- **raygui:** provides basic buttons, lists, tabs, scroll panels and text
  boxes. It has no automatic layout, and its own header lists that as a
  limitation. Tables, plots, keyboard focus order and screen reader support
  would need to be written by the project.
- **Dear ImGui through rlImGui:** provides tables, tabs, clipping for large
  lists, keyboard navigation and simple line plots. It adds two dependencies
  that must both be pinned. Its documentation states that accessibility
  features are not supported. Disable its default layout file, or point it
  away from the working directory, so the viewer does not write an
  `imgui.ini`.
- **RmlUi:** lays out interfaces with HTML-like markup and CSS-like styles,
  which separates layout from C++. That adds document assets and a custom
  rendering bridge.
- **Qt 6 and wxWidgets:** provide native dialogs, keyboard navigation and
  operating system accessibility support. Both conflict more with the current
  viewer, whose loop and window belong to raylib, and ADR 0012 rejected
  libraries that own the main loop for rendering.

### Universe builder requirements

The planned universe builder (section 12) needs labeled forms for constants,
selection of built-in laws, inline validation errors, tables of constants and
invariants, and lossless entry of `double` values. With every toolkit, the
entered text would still go through the same library validation; toolkit
input filters do not replace it.

| Option | Forms and layout | Text input and validation | Tables | Accessibility |
|---|---|---|---|---|
| raygui | No automatic layout. The project would position every label, field, unit and error, including lines added by errors or by changing a law. | Text boxes, dropdowns and combo boxes. `GuiValueBox` edits integers; `GuiValueBoxFloat` and `GuiSlider` use `float`, so constants should be entered as text and parsed by the project. No multiple-line word-wrapped text box. | No table control. Constants and invariants would be drawn as rows of labels or shown in a list view. | The project would build keyboard focus order and connect error messages to fields, and would need to provide any screen reader support. |
| Dear ImGui via rlImGui | Window-based layout and tables handle rows of fields well. Reflowing a form between narrow and wide layouts needs custom code. | `InputDouble`, `InputScalar` and `InputText`, with character filters such as `ImGuiInputTextFlags_CharsScientific` and custom filter callbacks. Inline errors and disabling Apply are written by the project. | Built-in tables with headers, scrolling and clipping suit the constants and invariant lists. | Keyboard navigation is available. Its documentation states that accessibility features are not supported. |
| RmlUi | Markup and CSS-like styles lay out forms and can show or hide law parameters and errors through data binding. The markup files and the raylib bridge must be maintained. | Input, select and textarea elements connect to C++ through data binding. The project would parse the text and pass it to library validation. | Tables can be composed from markup; a dedicated data-grid control is not a core feature. | Keyboard and text input must be forwarded from raylib to RmlUi. Screen reader support would need verification for this integration. |
| Qt 6 (Widgets) | `QFormLayout` and other layouts arrange labels, fields and errors and resize with the window. | `QLineEdit` with `QDoubleValidator`, and combo boxes for laws. The validator locale must be set consistently with the C locale, and library checks are still needed for stability limits. | `QTableView` and `QTableWidget` provide headers, selection and keyboard navigation. | Native keyboard navigation, labels associated with fields, and Windows UI Automation support. |
| wxWidgets | Sizers such as `wxFlexGridSizer` arrange labeled fields and adapt to resizing. Adding error lines requires recalculating the layout. | `wxTextCtrl`, `wxChoice` and `wxComboBox`; `wxFloatingPointValidator` checks numeric input. Locale behavior needs checking, and library validation is still required. | `wxListCtrl` and `wxGrid` provide tables. `wxListCtrl` suits the read-only invariant list. | Native keyboard navigation and support for Windows accessibility interfaces. |

The toolkit is confined to `malloy_viewer` and its interface tests, and fetched
as a pinned dependency only when `MALLOY_BUILD_VIEWER` is on.
`malloy_layering_tests` refuses its headers in every library. Review license
notices before distributing a binary, as noted for raylib in M41.

## 14. Summary of gaps

Parts one and two of #81 are in, and the first pieces of part three. "Closed" means it exists, is tested and is used by
the window.

| Gap | Needed for | Related | State |
|---|---|---|---|
| Launching without a file | First run | #81 | Closed: the start screen (`gui_start.cpp`, `scene/starts.hpp`) |
| Switching scenes in one window | Scenes | #81 | Closed: one session per scene (`program.cpp`) |
| Going back to an earlier step | Timeline | ADR 0022 | Closed: `scene::Timeline`, driven by the timeline over the bar |
| Changing the things and the settings of the running scene, Undo and Redo | World | ADR 0020, 0022 | Closed: every change goes through `scene::Timeline` |
| Moving, turning and throwing things with the mouse, and where a thrown one goes | World | ADR 0020, 0022 | Closed: `handles.hpp`, `scene::Forecast`, `hands.hpp` |
| Making things larger and smaller with the mouse, and hiding them | Build | ADR 0020, 0022 | Closed: `scene/sizes.hpp`, `handles.hpp`, `hands.hpp`; `Interface::hidden()` |
| Opening and saving scene files | Scenes | ADR 0022 | Closed: `scenes.hpp`, `save_scene()` |
| Cars on their road | World | ADR 0024 | Closed: `view3d/road.hpp`, `land`, `road_look` |
| Tanks, pipes and pumps | World | ADR 0026 | Closed: `view3d/water.hpp`, and bars of water and glass in `world_picture`. Open: the graphs that have no time along their foot, which are the pressure along the way and what a pump gives beside what the pipes ask, and scripts that make it |
| Adding things to the running scene | World | ADR 0020, 0022 | Closed: `scene/ready.hpp`, `shelf` |
| Template discovery, names and descriptions | Scenes | #81 | Closed: `list_templates()`, `title()`, `describe()`, `matches()` |
| Shipping templates with the viewer | Scenes | #81 | Closed for a build: copied beside the executable. The package of #82 holds the libraries only |
| Readout rows, number format and unit labels in one place | Everywhere | #81 | Closed: `quantities()`, `settings()`, `format_number()`, `unit_label()` |
| The values of a thing | Its drawer | #81 | Closed: `inspect()`, and by Id in a scene |
| Picking and selection outline in the render model | Selection | #81 | Closed: `pick()`, `outline()` |
| Plot history | Plot | #81 | Closed: `History`, recorded by every run in the window |
| Saying which quantities should stay the same | Readouts | #64, #107 | Open: the change since the start is shown without a verdict |
| Magnitudes of vectors, **Energy details**, full precision on hover | Readouts, optional | #81 | Open: not built |
| Chinese, Japanese and Korean in file names and descriptions | Everywhere | ADR 0023 | Open: a replacement mark is shown |
| Shared `# check` evaluator | Checks tab | #64 | Open: there is no tab until then |
| Detailed validation errors | Error messages | #71 | In the run layer: `LoadResult::reasons` has the line, the object and the reason. Open in the window: it shows "Invalid settings" or "Invalid state" |
| Detailed step errors | Error messages | #71 | Open: a failed step is "Invalid settings" or "Invalid state" |
| Making scenes from nothing, and scripts | Making scenarios in the app | ADR 0018, 0025 | Closed: the start screen, the shelf and the Script tab |
| Nodes of one's own, and a yes to a script in one | Nodes tab | ADR 0027 | Open: the library has both |
| A scenario file cannot declare units | Unit labels | #107 | Open: every label is in normalized base units. A scene has units (ADR 0016), and no screen shows one |
| Contact geometry and solver statistics | Contacts tab | #101, proposed ADR 0014 | Open |
| Validation of edited settings against the parser's limits | Settings | #81 | Closed: `limit_error()` and `with_settings()` |
| Reliable spring force values | Per-node spring force, deferred | #52 | Open |
| 3D template with a thermal wall | Demonstrating seed and wall heat | #70 | Open |
| Long Windows paths | Opening files | #62 | Open |
| Custom-universe constants, laws, invariants and mode marking | Universe builder | #107 | Open |

## 15. Verification

What CTest and CI check, with the details in `docs/05`:

- The viewer's report lines equal the terminal app's at 20, 60 and 144 frames
  per second. In the interface's own test the numbers it copies equal those of a plain
  loop, whatever was pressed during the run.
- Without a window: number formatting, unit labels, the full 64-bit seed,
  picking, the run controls against a plain loop for one template of each 3D
  type, a changed run against a plain loop that makes the same change, the layout at every window size, contrast, plot arithmetic, choosing
  a scene and the camera.
- The whole program but its window, with a scripted keyboard and mouse: every
  dialog, drawer and card, the tools and their handles, a load that is refused or declined with the run left as
  it was, numbers that are dragged, typed and refused, undo, redo and kept copies,
  selection after a failed step, keyboard-only use, and scaling.
- The pixel self-test checks the subjects as before, the full look, the bar, the drawer
  at the right and the selection outline.

**Checked by hand on Linux only,** under Xvfb with software OpenGL.

**Still to be checked by hand, on a Windows display.** The milestone is not
complete until this is done:

- display scaling at 100, 150 and 200 percent, and a window moved between
  displays with different scales;
- the Windows dialogs for opening and saving, their effect on a running simulation, and paths
  outside the ANSI code page in it;
- keyboard-only use, the focus mark, the clipboard, and contrast on a real
  screen.
