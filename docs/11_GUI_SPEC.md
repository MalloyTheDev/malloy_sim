# GUI over the 3D viewer

## Status

Design for issue #81, kept in step with what is built. Brendan authorized the
milestone on 2027-01-01 and chose the toolkit, Dear ImGui through rlImGui
(section 13, ADR 0017). The GUI runs alongside the "Correctness gate" milestone
but is not part of it. Its scope report is `docs/research/issue-81/SCOPE.md`.

Both parts of the work are in the repository, and `CHANGELOG.md` lists them:

- **Part one:** everything that needs no toolkit. That is loading, template
  discovery, readouts with units, the inspector's values, plot history, picking
  and outlines, and the run controls.
- **Part two:** the toolkit and the window. That is the picker, the panels, the
  dialogs, selection, the plots, and the keyboard and mouse controls below.

**The milestone is not complete.** The interface has been run by hand only on
Linux, on a virtual display with software OpenGL. Its checks on a Windows
display are still to do (section 15).

Not built:

- check evaluation (#64), contacts (section 8, #101) and the universe builder
  (section 12, #107);
- making scenarios in the window, with fields or with a script. The owner approved
  both on 2027-01-01. ADR 0018 and `docs/research/scenario-making/SCOPE.md` say
  what they are; the library part is in, the screens are not;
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
- Provide run, pause, single step, reset and playback speed controls while
  keeping the scenario's fixed timestep.
- Show every physical quantity with a clear label, a unit label derived from
  the world's unit convention, and, for vectors, the reference frame.
- Let the user select and inspect any body, particle, spring or ground plane
  with the mouse or the keyboard.
- Show #81's live diagnostics and plots, `# check` results, and scenario errors,
  as far as the libraries provide them.
- Keep the terminal app as the reference: the same scenario at the same tick
  gives the same state in both front ends.

### Non-goals

- Editing a run through the inspector, which stays read-only. Bodies are added,
  changed and deleted in a draft, and a draft starts a new run. Until the draft
  screen is built (ADR 0018), that is done in the file (section 4).
- A game engine or plugin framework. A script builds a scenario and does not
  control the interface or compute physics.
- Physics computed in UI code. The GUI is a client of the run layer
  (`malloy_scenario`) and the render model (`malloy_view3d`), per ADR 0012.
- Rendering 2D scenarios in the first version. The viewer draws the five 3D
  types; 2D scenarios remain available in the terminal app.
- Interpolated rendering between steps, and saving or restoring arbitrary states.
- Going back, and running past the scenario's `steps`, for a single scenario.
  They belong to the scene (ADR 0022): the library can, and no screen uses it yet. A
  run's current moment can be copied into a draft, which starts again at tick 0
  (ADR 0018; the library can, the window cannot yet).
- Converting values between unit systems.

### State ownership

**Nothing in the GUI writes simulation state except the run controls.** The run
controls are Play, Pause, Step, Reset, playback speed, **Apply and restart**, and
loading a scenario.
Play and Step advance the world only through whole calls to `step()`. Loading
and Reset build a world from a parsed `Scenario` through the run layer. Pause
and playback speed change only when steps happen. Camera movement, selection,
panel layout, plots, unit display and copying values never write to the world.
Edits of the settings change only a pending copy; the copy takes effect only
when the user applies it, which builds a new world (section 4). If the proposed
contact reporting of #101 is added, turning that read-only reporting on or off
must not change any computed physical result.

All stepping stays on one thread, between frames. Once the scene is built, and a
science needs more than a frame, that one thread may be a thread of its own
(ADR 0012).

## 2. What exists now

- `apps/viewer` (`malloy_viewer`) is the only target that uses raylib, Dear
  ImGui or rlImGui. CMake fetches all three, each pinned by SHA-256. It opens an
  OpenGL 3.3 window. `raylib.h`, `rlgl.h`, GLFW's header and `rlImGui.h` are
  included only by `apps/viewer/window.cpp`; the `gui*.cpp` files include Dear
  ImGui's.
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
| `program` | One scenario after another in one window; the switch over the types |
| `session.hpp` | One scenario with its concrete world: input to run controls and camera, and each frame |
| `run.hpp` | Run controls: play, pause, step, reset, speed, trails and plot samples |
| `shown.hpp` | When the values on show are read again (section 6.2) |
| `gui`, `gui_panels`, `gui_dialogs`, `gui_widgets` | The interface, with Dear ImGui. It is handed values and returns what the user asked for; it never sees a world |
| `layout`, `picker`, `plot`, `stage`, `palette.hpp` | Panel sizes, choosing a scenario, plot arithmetic, the camera, and colors. No toolkit, so they are tested without one |
| `world_picture`, `picture` | What the full look and the simple look draw, as plain data, from one frame |
| `window`, `world_look`, `file_dialog` | raylib, the full look's shaders (`world_shaders.hpp`), and the system's open dialog |

### Constraints from decisions

| ADR | Constraint on the GUI |
|---|---|
| 0001 | C++20, CMake, MSVC on Windows first. |
| 0002, 0012 | The GUI builds on the run layer and render model. Graphics stay in the viewer target. Reset rebuilds the whole world from the parsed scenario. |
| 0003, 0012 | Tests use CTest and the existing check macros. Dependencies are pinned; there is no package manager. |
| 0004, 0006 | No simulation base class, variant of worlds, registry or plugin system. Each front end dispatches with a plain switch over the scenario type. |
| 0005 | The first N-body demo uses normalized units. |
| 0007, 0009 | Rigid bodies store a unit quaternion and three principal moments. 2D scenarios remain supported by the project. |
| 0008 | Springs connect body centers and have their own force computation. |
| 0010 | Only particle worlds with thermal walls draw random numbers, from a seed. |
| 0011 | Contacts are solved per point. Warm-start records are not a full contact report. |
| 0013 | The GUI needed its own authorization, given on 2027-01-01. One scene will hold every science. |
| 0017 | The toolkit is Dear ImGui through rlImGui, in `malloy_viewer` only. |
| 0018 | Scenarios are made as drafts, which run only by being written and read back. A script only builds a draft. No draft edits a running world. |
| 0016 | A scene is in SI or has no units. Nothing is converted. |
| 0020, 0022 | A running world can be changed between steps, and a scene records the changes, goes back and undoes them. The GUI does not use either yet. |

## 3. Information architecture and layout

One main window holds everything:

1. **Scenario picker**: opened from the top bar; the first screen when the
   viewer starts without a file.
2. **Run bar**: a row with the scenario's name and what belongs to the program,
   and a row with the run controls, playback speed, time, step and run state.
3. **Left panel, Objects**: the list of bodies, and separate lists for springs
   and ground planes where the domain has them.
4. **Center, 3D view**: the scene, with a small fixed overlay for axis
   directions, the camera controls and the trails.
5. **Right panel, tabs**: **Inspector** and **Scenario** (description and
   settings). A **Checks** tab waits for #64, and is not shown until it has
   something to say.
6. **Bottom panel**: **Readouts** and, beside them, the **Plot**. They are two
   tabs in a window below 1200 logical pixels of width. A **Contacts** tab for
   rigid3d waits for #101 and is not shown until then.
7. **Status bar**: timestep, seed (particles3d), the unit convention and the frame
   rate.
8. **Help dialog**: how to start, keyboard shortcuts, mouse controls, units.

The layout is fixed. Panels can be hidden and the boundaries resized during a
session, but there are no detachable or dockable windows. Nothing of the layout
is saved when the viewer closes.

The **View** menu in the run bar shows and hides the three panels, restores
their standard sizes, sets the UI scale (section 10), and turns the single-key
shortcuts on and off (section 9). The boundaries are dragged with the mouse, or
moved by 16 logical pixels with the arrow keys when they have the focus.

### Wireframe at 1280 x 720 logical pixels

```text
+--------------------------------------------------------------------------------------+
| [Scenarios] [Open...]  Box stack   Rigid bodies   box_stack.scn        [View] [Help] |
| [> Play] [Step] [Reset]  Speed [-] 1x [+]  Time 0.004 T  ====----  Step 2 of 5000    |
+----------------+-------------------------------------------+-------------------------+
| Objects        |                                           | [Inspector] [Scenario]  |
| Bodies (3)     |                                           | Body 0           [Copy] |
| | Body 0  Box  |                 (scene)                   | at step 2    [ ] Follow |
|   Body 1  Box  |                                           | Position (world)      L |
|   Body 2  Box  |                                           | X 0.16  Y 0.08  Z 1.05  |
| Ground planes  |                              z            | Velocity (world)  L / T |
|   Plane 0      |                              |  y         | X ...   Y ...   Z ...   |
|                |                              | /          | Speed        ...  L / T |
|                | [Fit] [Look from]            |/           | Mass              0.6 M |
|                | [x] Auto-fit                 +---- x      | ...                     |
+----------------+-------------------------+-----------------+-------------------------+
| Readouts  at step 2               [Copy] | Plot [Total energy       v]    [Collapse] |
|                               Change (?) | M L^2 / T^2              Latest: 15.288 ... |
| Total energy       15.288    -2.8e-08 %  | 15.29 |                                   |
| Linear momentum    X ... Y ... Z ... ... | 15.28 |_______________________ Time (T)   |
+------------------------------------------+-------------------------------------------+
| Fixed timestep 0.002 T   Units: normalized   60 fps                                  |
+--------------------------------------------------------------------------------------+
```

At 100 percent, the left panel is 200 logical pixels wide, the right panel 372,
and the bottom panel 200 high. The 3D view takes the rest. Use the aspect ratio
of the 3D region for the camera, not that of the whole window.

### Scenario picker wireframe

```text
+---------------------------------------------------------------+
| Choose a scenario                                             |
| [Search by name or description ]  [ ] Show 2D scenarios       |
+-----------------------------+---------------------------------+
| Gravity                     | Bouncing sphere                 |
|   Inclined orbits           | bouncing_sphere.scn             |
| Particles                   |                                 |
|   Hard sphere gas           | Description from the file       |
|   Particle collision 3D     | ...                             |
| Rigid bodies                | ------------------------------- |
| | Bouncing sphere           | Kind      Rigid bodies, 3D      |
|   Box stack                 | Objects   1 body                |
| Springs                     | Length    ... steps, ... T      |
|   Spring tetrahedron        |                                 |
| Charges                     |                                 |
|   Magnetic helix            |                                 |
+-----------------------------+---------------------------------+
| [Open file...]                     [Cancel] [Load scenario]   |
+---------------------------------------------------------------+
```

### Smaller windows

- Below 1200 logical pixels of width, readouts and plot are two tabs.
- Below 1000, the left panel collapses into the right panel as an **Objects** tab.
- Below 600 logical pixels of height, the bottom panel starts as its tab strip.
  **Expand** opens it and **Collapse** closes it. The open panel takes its
  height from the 3D view and does not lie over it, so it never hides part of
  the scene. A window too low to open it in has no bottom panel.
- The run bar and status text wrap onto further lines rather than being cut
  off. The scenario's name is shortened before that, and its kind and file name
  are left out; the **Scenario** tab has them.
- The three parts of a vector stand under each other in a panel too narrow for
  them side by side.
- Panels scroll vertically when their content does not fit. The panels give way
  before the 3D view does: it keeps at least 240 x 160 logical pixels for as
  long as the window has them.
- The window cannot be made smaller than 480 x 360 logical pixels.

## 4. Scenario picker and loading

### Current mechanism

The repository has 33 plain-text templates in `scenarios/`: 15 are 3D and 18
are 2D. `load_scenario_file()` parses a file into a `Scenario`, refuses one
with no entities, and builds the world it declares to `validate()` it. The
`type` key selects one of ten types and defaults to `nbody`. The viewer then
refuses a 2D type and dispatches with a switch to the matching
`make_<type>_world()`. The same caps on file content, entities, steps and work
apply to every file.

`list_templates()` finds and describes the scenario files in a folder. The
build copies `scenarios/` to a `scenarios` folder beside the viewer, and the
picker reads that folder whatever the working directory is. Every build copies
it afresh, so a template that was renamed or removed does not stay behind.
The viewer has no install rule: the package (#82) holds the libraries only.

### Picker contents

- List `*.scn` files from the shipped templates directory, in file-name order,
  grouped by domain in the order gravity, particles, rigid bodies, springs,
  charges. Files that do not parse have no domain and come last.
- Show the file name as a person reads it: `title()` in the run layer makes
  "Box stack" of `box_stack.scn`. The details give the file name as well.
- Use the first comment paragraph of the file as a short description, without a
  leading `MalloySim scenario:`. The 3D templates say there, in plain words, what
  happens and what to watch. The details show it in full.
- Show the kind, the number of objects, the length in steps and in simulated
  time, and the seed of a particle scenario in the details, all from the parsed
  file. Search matches names, file names and descriptions.
- One entry is always chosen: the first on show until the user picks another.
  Enter in the search field loads it.
- Hide 2D templates by default. **Show 2D scenarios** lists them, marked "2D".
  **Load scenario** is disabled for them, with "2D: run with
  malloy_nbody_terminal" beside the buttons.
- A template that fails to parse stays in the list, under "Files with an error"
  and marked "Error", with its message in the details.
- List only the shipped templates automatically. Parse each one with the
  existing parser and its existing caps.

A parsed `Scenario` does not retain comments, because `#` starts a comment that
the parser ignores. `describe()` in the run layer reads the opening comment
instead: at most the first 64 KiB, with control characters turned into spaces.
Do not add a second copy of any physics or check parsing to the viewer.
Deriving descriptions from comments changes no file format.

### Load flow

1. The user selects a template, or chooses **Open file...** (**Open...** in the run bar). Opening a file
   uses the Windows common file dialog, filtered to `*.scn` with an "All files"
   option, and passes UTF-8 paths. On Linux, and if the Windows dialog cannot be
   shown, a text field asks for the path. Dropping one file onto the window does
   the same as opening it; dropping several is refused. A question or a refusal
   that follows pauses the run, and closes the help or the path field if one is
   open.
2. Call `load_scenario_file()`. It parses the file, refuses an empty scenario,
   and builds and validates a candidate world apart from the current run.
3. Refuse a 2D scenario that has parsed and is not empty with the existing
   explanation (`is_3d()` of the result's type), whether or not its world
   validates.
4. If any step fails, keep the current run exactly as it was. If the current
   run was paused to open the picker, it stays paused.
5. If the current run has advanced beyond tick 0 and could still go on, ask
   before replacing it: "Load Box stack and discard the current run at
   step N?" with **Load scenario** and **Cancel**. Cancel is the default focus.
   If the current run is at tick 0, finished or failed, replace it without
   asking.
6. On success, replace the session, clear trails and plots, clear the
   selection, fit the camera, reset playback speed to 1x, and hold at tick 0
   in **Ready** (paused) state. Move focus to **Play**.

**Switching types.** Each loaded scenario gets one session of its own concrete
world type. The switch over `ScenarioType` stands outside the sessions. When
`load_scenario_file()` succeeds and any confirmation is given, the current
session ends and hands the loaded `Scenario` back to that switch, which starts
a session of the new type in the same window. No object holds "a world of any
type": no variant and no base class (ADR 0006, rule 12).

Opening the picker pauses a running simulation so the user does not lose
track of the state. So does opening a file. Canceling leaves it paused.

**Reload file**, in the **Scenario** tab, loads the current file again through
the same steps, the question included.

### First run and command line

- With no argument, the interactive GUI opens on the picker.
- With a path, load that file into the same window. Preserve the current
  command-line behavior: the run starts immediately unless `--paused` is
  given. A scenario loaded later in the window waits for **Play**. Headless and
  self-test modes keep their existing arguments, output and exit codes.
- If the command-line file fails in interactive mode, show the error and the
  picker, and print the error on stderr. Headless and self-test modes need a
  path and still exit with an error.

### Settings

Issue #81 includes settings panels for a scenario's parameters before a run
and asks where the line is between a settings panel and an editor. Brendan
decided on 2027-01-01 that the settings are editable. The line is:

- The **Scenario** tab has a form with the settings of the whole scenario: `dt`,
  `steps`, `output_every`, `seed` (particles3d), and the uniform settings of
  that domain (section 7.3 has the list). The form is in the tab at all times,
  also during a run.
- Individual bodies, their initial positions and velocities, springs, ground
  planes and the number of entities are not editable in the GUI. The user edits
  the file in a text editor and chooses **Reload file**.
- Edits change a pending copy. They apply only through **Apply and restart**,
  which builds and validates a new world at tick 0 and leaves it paused. Like
  Reset it asks no question, and keeps the camera, the selection and the
  playback speed. **Reset** then starts the applied settings again.
- **Revert to file** puts the file's values back into the form. A run with
  applied changes keeps them until the reverted form is applied as well.
- The file on disk is not changed. The GUI writes no scenario file. Making,
  changing and saving scenarios in the app is approved and not built yet; ADR 0018
  and `docs/research/scenario-making/SCOPE.md` specify it. This form is then used
  for a draft's settings as well.
- A changed run reads **Modified from file** after the scenario's name in the run
  bar, and in **Copy run details**, which also lists each
  changed setting with the file's value. Settings changed back to the file's
  values are not a change.

**What the form shows.** One line says where the form stands: **As in the file**,
**Changed from the file**, or how many changes are not applied. Under the fields
of a setting is a line for the value they replace (**In this run:**) or, once
applied, the file's (**In the file:**). Both are words and not a color alone, and
the line is always there, so neither moves the fields below. The parts of a
vector stand side by side where their values fit, and a minimum beside its
maximum. The form starts with the full value, so a number that is not edited is
not rounded. Edits that are out of sight, because another tab is open, are named
in the run bar: **Settings not applied**.

**What is refused.** A number is read by the parser's rules: decimal, with an
optional sign and exponent. The changed scenario must meet every limit a file has
to meet (`limit_error()`, which the parser asks as well) before a world is
built. That includes changes that look harmless: a restitution above 0 doubles
the worst-case work of a contact. Then the world must validate. Every setting
that is refused is named with what it must be, in the form and under its field,
the first one gets the focus, and the current run is not touched. A limit is
given in the parser's words.

**Loading another scenario** asks first when settings were changed, applied or
not, even at tick 0: "Load {title} and discard the changed settings?" During a
run the question names both: "... and discard the current run at step {N} and the
changed settings?"

In a particles3d scenario every particle starts where the file put it, also in a
box of another size. A `lattice3` line is laid out when the file is read, so a
larger box leaves the gas where it was, and in a smaller one the first step puts
the particles that are outside back at the walls, where they can pile up. To tile
the new box, edit the file.

## 5. Run controls

`apps/viewer/run.hpp` implements the behavior in this table without a window.
The buttons and keys of the interface drive it.

| Control | Behavior |
|---|---|
| **Play** | Runs from the current tick by calling `step()` as the pacer requires. Disabled when the run is finished or failed, and when nothing is loaded. |
| **Pause** | The same button while the run plays. Stops advancing at the last completed step. Time spent paused is not made up later. |
| **Step** | Enabled only while Ready or Paused and before the end. Advances exactly one fixed step and remains paused. Holding the button or its key repeats. Disabled while running. |
| **Reset** | Rebuilds the world from the parsed (or applied) `Scenario`, not from `bodies()`, because warm-start impulses and the random stream are world state. Clears trails and plots, sets tick 0, and stays paused in **Ready**. Keeps the camera, the selection and the playback speed. |
| **Playback speed** | Multiplies the number of steps per wall-clock second. Range 1/64x to 64x by factors of 2. Labels read "1/4x", "1x", "4x"; at either end the button that goes further is disabled. Tooltip: "Changes playback only. The fixed timestep does not change." |

Reset leaves the run paused and keeps the view, so the user can repeat an
observation from the same place. Before part two, the R key played on after a
reset and restored the default view. A command-line `--stop-at` limit caps the
end tick of every scenario loaded in that window.

Use **Reset** everywhere in the GUI for this, never "restart".

### Timestep and status

The status bar always shows **Fixed timestep**, taken from
`Scenario::simulation.dt`. It is never changed by playback
speed. The run bar shows **Time**, the world's elapsed time (`tick_count * dt`),
with as many digits after the point as the timestep has; **Step** as completed
ticks of the end tick, with a bar where there is room; and the run state as a
word. When the run has ended it adds **Reset starts it again.**

When the simulation cannot keep up, the state reads **Running behind**, held for
0.5 s so that it can be read, with the reason in a tooltip. The physics is
still correct; only the wall-clock playback is slower.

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
  whether the run was modified from the file, with every setting that was.
- Help text: "The same binary, platform, initial state, fixed timestep, update
  order and seed repeat a run. Pausing, stepping and changing playback speed do
  not change the result at a given step. Identical results across different
  platforms are not guaranteed." (`docs/04`)
- Do not offer a randomize-seed action. The project uses no time-based seeds.

## 6. Live readouts

### 6.1 Units (dependency: #107)

A `.scn` file has no units unless it says so, and a new scene is in SI
(`docs/04_NUMERIC_AND_PHYSICS_CONVENTIONS.md`, ADR 0016; #96 is closed). No screen
shows a scene yet, and a scenario file has no way to declare units. That declaration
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
  handed. For a scenario those are none. No panel writes a
  unit symbol of its own.
- **Gap:** the scenario format has no unit declaration. Until the one planned under
  #107 lands, the status bar reads **Units: normalized**,
  and labels show the dimensional symbols (for example `L / T`). The help
  dialog, and a tooltip on that text, explain L, M, T and Q.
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
  from the current tick for the whole panel, and show that tick as
  **at step N**.
- **Immediate**: refresh at once on load, pause, single step, reset, selection
  change, finish and failure.
- Live readouts also use the immediate rule. Whenever the run is not running,
  nothing changes and no readout is recomputed unless the selection changes.
- **On load**: read when a scenario is loaded, applied or reset.
- The 3D view redraws every rendered frame from the latest completed step,
  without interpolation.
- `output_every` continues to control only the printed report lines. It does
  not control GUI refresh.

### 6.3 Run status

| Quantity | Dimension | SI example | Source | Update rate |
|---|---|---|---|---|
| Tick | count | count | World's `tick_count()`; end tick from `steps` and `--stop-at` | Every rendered frame |
| Time | T | s | World's `elapsed_time()` | Every rendered frame |
| Fixed timestep | T | s | `Scenario::simulation.dt` | On load |
| Playback speed | dimensionless | dimensionless | `Pacer::speed()` | On change |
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
| particles3d, rigid3d | Missed collisions | none | 3 (first: 0 and 1 in step 12) | `missed`, as text; the row is there only once a fast pair has passed through another (#90, `docs/04`) | Live |
| springs3d | Total energy | M L^2 / T^2 | J | `energy` (kinetic plus elastic; damping removes energy) | Live |
| springs3d | Kinetic energy | M L^2 / T^2 | J | `Spring3DReadout::kinetic` | Live |
| springs3d | Elastic energy | M L^2 / T^2 | J | `elastic` | Live |
| springs3d | Linear momentum (world) | M L / T | kg m/s | `momentum` | Live |
| charges3d | Total energy | M L^2 / T^2 | J | `Charge3DReadout::energy` (kinetic plus Coulomb and uniform electric potentials) | Live |
| charges3d | Linear momentum (world) | M L / T | kg m/s | `momentum` | Live |
| charges3d | Speed of charge 0 | L / T | m/s | `first_speed` | Live |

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
- Show a negative zero as `0`. Do not use thousands separators.
- Counts and seeds are exact decimal integers.
- Vectors: X, Y and Z side by side, each in a column of its own, with the unit at
  the end of the label's line. The minus sign has a place of its own, and every
  character of the font has the same width, so live values do not shift.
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

- The **Plot** shows one selected quantity against **Time**, marks where the run is,
  and states its latest value in words. Pointing at the plot shows the nearest sample; with the
  focus on it, Left, Right, Home and End move from sample to sample. Offer the
  energy values, components and magnitudes of linear and angular momentum,
  and, for particles3d, gas temperature, wall pressure and wall heat.
- The choice of the quantity names the vertical axis, with the unit under it; the
  time axis carries its name and unit.
- The plot fills the panel and is at least 70 logical pixels high.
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
- `History` in the run layer holds the samples, and the run controls record
  into it between steps. It is handed values and never sees a world, so it
  cannot call `step()` or alter one. Headless and self-test runs do not record.

### 6.7 Checks

Depends on #64. The **Checks** tab will list each `# check` line with its step,
quantity, expected value, actual value, tolerance and result (**Pending**,
**Pass**, **Fail**). The shared evaluator updates results at the ticks the
checks name, including ticks that fall between GUI refreshes, and Reset
returns all results to **Pending**. Until #64 lands there is no such tab: one that
can only say that it has nothing to show is in the way. Use only the shared evaluator's definitions; do not reimplement check
evaluation in the GUI.

## 7. Body inspector

### 7.1 Selection

- Single selection only. Store the selection as a kind (body or particle,
  spring, ground plane) and a zero-based index. Re-read the world through its
  accessor after every step. Never keep a pointer, iterator or span into a
  world vector across a step: a step invalidates them, and a failed step swaps
  buffers (docs/04, #99).
- Select from the **Objects** list with a click, or with the Up and Down arrow
  keys while the list has focus. The list and the 3D view stay synchronized.
- In the 3D view, a left click without dragging selects the nearest object
  under the pointer. A left drag still orbits. Treat movement of less than
  4 logical pixels between press and release as a click. A click on empty
  space clears the selection.

Clicking the ground selects a ground plane only when no body or spring is hit.
Rigid body axis segments, where they are drawn, select their body. Trails, walls and field arrows
are not selectable.

`pick()` and `outline()` in `malloy_view3d` (`pick.hpp`) implement this, using
the `source` and `role` of each primitive:

- Nearest means the nearest hit under the pointer, not the nearest center.
  Springs and rigid body axes have a target 8 pixels wide.
- Point masses, charges and spring nodes are drawn as balls (`point_sizes()`), or
  at a fixed screen size with **Points at true size**. They are picked as they are
  drawn, and have a target at least 12 logical pixels in diameter. So do a sphere
  or box that is only a speck, unless another object is under the pointer.
- Inside the disc of a node, a spring that ends there never covers the node.
- An object that the eye is inside, or whose front the near plane cuts away, is
  not picked there and has no outline from inside. The viewer draws nothing of
  it, and a click finds what shows through it.

The selected object gets a two-tone outline (light line with a dark edge) and
a text label such as **Body 3**. The list marks the selected row with a bar
at its start and bold text as well as a background change.

The object list draws only visible rows, because a scenario may contain up to
100,000 entities. Over a list of more than 12 objects stands **Find by number**. It
takes an index and shows only the objects that have it: body 3, spring 3 and plane 3, where the scenario has them. Enter selects the
first of them. Beside a name stand the few words that tell one object from the
next (`summary()` in the run layer): a rigid body's collision shape, the sign of
a charge, or the two ends of a spring.

Names are kind plus zero-based index, matching the indices in scenario files:
**Body 0**, **Particle 0**, **Charge 0**, **Spring 0**, **Node 0** (spring body),
**Plane 0**. **Gap:** entities have no names or persistent identifiers.

### 7.2 Fields

All inspector fields are read-only. On selection, show the values immediately.
`inspect()` in the run layer returns these rows from the world for a kind and
an index, and no rows when the world has no such object.

| Applies to | Quantity label | Dimension | SI example | Source | Update rate |
|---|---|---|---|---|---|
| All | Object | none | none | Selected kind and index | On selection |
| All bodies, particles, charges, nodes | Position (world) | L | m | `position` | Live |
| All bodies, particles, charges, nodes | Velocity (world) | L / T | m/s | `velocity` | Live |
| All bodies, particles, charges, nodes | Speed | L / T | m/s | `math::length(velocity)` | Live |
| All bodies, particles, charges, nodes | Mass | M | kg | `mass` | On load |
| particles3d | Radius | L | m | `Particle3D::radius`; 0 reads "0 (point particle)" | On load |
| charges3d | Charge | Q | C | `ChargedParticle3D::charge` | On load |
| charges3d | Sign of charge | none | none | Text: "positive", "negative" or "neutral" | On load |
| nbody3d, charges3d, springs3d nodes | Size | none | none | Text: "None (point mass)" or "None (point charge)" | On load |
| rigid3d | Orientation quaternion (W, X, Y, Z) | dimensionless | dimensionless | `RigidBody3D::orientation` | Live |
| rigid3d | Angular velocity (body frame) | rad / T | rad/s | `angular_velocity` | Live |
| rigid3d | Principal moments of inertia (body frame) | M L^2 | kg m^2 | `inertia`, about the center of mass | On load |
| rigid3d | Spin angular momentum (world) | M L^2 / T | kg m^2/s | `rigid::spin_angular_momentum()` | Live |
| rigid3d | Rotational kinetic energy | M L^2 / T^2 | J | `rigid::rotational_energy()` | Live |
| rigid3d sphere | Collision shape, radius | L | m | `radius` when the body collides as a sphere | On load |
| rigid3d box | Collision shape, half-extents (body frame) | L | m | `half_extents` when all three are positive | On load |
| rigid3d without collider | Collision shape | none | none | Text: "None. Drawn as a box with the same inertia." | On load |
| Spring | Endpoints | indices | indices | `Spring::a`, `Spring::b`; a button for each goes to that node | On load |
| Spring | Rest length | L | m | `rest_length` | On load |
| Spring | Current length | L | m | `math::distance()` between endpoint positions | Live |
| Spring | Extension | L | m | Current length less rest length, positive when stretched | Live |
| Spring | Stiffness | M / T^2 | N/m | `stiffness` | On load |
| Spring | Damping | M / T | N s/m | `damping` | On load |
| Ground plane | Normal (world) | dimensionless | dimensionless | `Rigid3DSettings::ground[i].normal` | On load |
| Ground plane | Plane offset | L | m | `Rigid3DSettings::ground[i].offset`; the plane is dot(normal, p) = offset | On load |

**Follow**, beside the name of a body, keeps the camera on it, from the same side
and as near as it was. It turns off auto-fit, which decides the same thing, and
ends with a refit, a pan, auto-fit, or when the body is no longer selected.

The orientation tooltip says that q and -q represent the same rotation.
Point-like objects explain that their drawn size is a display marker and not a
physical radius.

**Gaps:** per-body net force is not exposed consistently across domains. Do not
show spring forces in the first version: #52 reports that `forces()` is not
empty before the first step and can retain the forces of a rolled-back step.
N-body and charge worlds have `compute_accelerations()` and
`compute_electric_accelerations()`, but calling these pairwise computations on
every refresh is not required for this design.

### 7.3 Scenario settings

Show the settings of the loaded scenario in the **Scenario** tab, in the form of
section 4. `settings()` in the run layer lists them, and `with_settings()` reads
them back. The number of bodies, springs and ground planes is shown below the
form and is not a setting.

| Quantity label | Dimension | SI example | Source key | Update rate |
|---|---|---|---|---|
| Fixed timestep | T | s | `dt` | On load, and when applied |
| Steps, report interval | count | count | `steps`, `output_every` | On load, and when applied |
| Seed (particles3d) | count | count | `seed` | On load, and when applied |
| Gravitational constant | L^3 / (M T^2) | m^3 / (kg s^2) | `g` | On load, and when applied |
| Softening length | L | m | `softening` | On load, and when applied |
| Gravity (world) | L / T^2 | m/s^2 | `gravity3` | On load, and when applied |
| Applied force on every body (world) | M L / T^2 | N | `force` | On load, and when applied |
| Applied torque on every body (world) | M L^2 / T^2 | N m | `torque` | On load, and when applied |
| Restitution, friction coefficient | dimensionless | dimensionless | `restitution`, `friction` | On load, and when applied |
| Box (min_x to max_z) | L | m | `bounds3` | On load, and when applied |
| Wall temperature (k_B = 1) | M L^2 / T^2 | J | `wall_temperature`; 0 is an ordinary wall | On load, and when applied |
| Coulomb constant | M L^3 / (Q^2 T^2) | N m^2 / C^2 | `coulomb` | On load, and when applied |
| Electric field (world) | M L / (Q T^2) | V/m | `efield3` | On load, and when applied |
| Magnetic field (world) | M / (Q T) | T (tesla) | `bfield3` | On load, and when applied |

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
will record one.** Reset and loading build a new world, which has reporting
off and no report; reapply the user's reporting choice to the new world.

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
| N | Step | Only when paused. Repeat while held advances one step per repeat. |
| Right arrow | Step | Only when the 3D view has focus. In lists, tabs and the plot, arrows move within the control. |
| Home / End | First / last entry | In a list or the plot. |
| R | Reset | Leaves the run paused, and keeps the camera and the selection. |
| ] / [ | Double / halve playback speed | |
| F | Fit the camera to the current scene | |
| 1, 2, 3, 4 | Look from the top, the front, the side, or at an angle | The **Look from** menu. Auto-fit and Follow stay as they are. |
| A | Toggle auto-fit | |
| T | Toggle trails | Enabled for nbody3d and charges3d only, the types that leave trails. |
| Ctrl+O | Open file | Pauses the run. |
| Ctrl+T | Open scenario picker | Pauses the run. |
| F1 | Open help | The run goes on. |
| F6 / Shift+F6 | Move focus to the next / previous panel | |
| Tab / Shift+Tab | Move focus to the next / previous control | |
| Enter | Activate the focused control | In the picker's list and its search field, loads the chosen scenario. |
| Esc | Close the top dialog, menu or help; otherwise clear selection | It does not quit, as it did before part two. Quit with the window close button or Ctrl+Q. |
| Ctrl+Q | Quit | Works in a dialog and in a text field too, and does not ask. |
| Ctrl+= / Ctrl+- | Increase / decrease UI scale | |
| Ctrl+0 | Reset UI scale to 100 percent | |
| Left drag in 3D view | Orbit | |
| Left click in 3D view | Select or clear selection | |
| Right drag, or Shift + left drag | Pan; turns off auto-fit and Follow | |
| Wheel over 3D view | Zoom; turns off auto-fit | Wheel over a panel scrolls that panel only. |

When the 3D view has keyboard focus, the camera moves without a mouse:
Ctrl + Left/Right arrows orbit horizontally, Ctrl + Up/Down arrows orbit
vertically, Shift + arrows pan, and Page Up / Page Down zoom. The increments are
fixed: 5 degrees for orbit, 30 logical pixels for pan and one wheel step for
zoom.

Keyboard input captured by a panel never also moves the camera. Single-key
shortcuts are disabled while a text field has focus and while a modal dialog
is open, except the dialog's own keys. A checkbox in the help dialog and in the
**View** menu turns off single-key shortcuts entirely; every action remains
available through a visible control.

## 10. Accessibility

### Contrast

Target WCAG 2.2 level AA: at least 4.5:1 for normal text, 3:1 for large text,
and 3:1 for control boundaries, focus indicators and meaningful graphics.
The opaque palette (`apps/viewer/palette.hpp`; the pass color waits for #64):

| Use | Foreground | Background | Contrast |
|---|---|---|---|
| Primary text | #E6E8EE | #1B1F27 | 13.48:1 |
| Secondary text | #B8C0CC | #1B1F27 | 9.00:1 |
| Disabled text | #8A93A3 | #1B1F27 | 5.33:1 |
| Link or focus indicator | #8EC5FF | #1B1F27 | 9.11:1 |
| Primary button text | #FFFFFF | #1F5FAD | 6.37:1 |
| Control boundary | #8FA0B5 | #1B1F27 | 6.18:1 |
| Warning text | #FFD166 | #1B1F27 | 11.45:1 |
| Error text | #FF9E9E | #1B1F27 | 8.36:1 |
| Pass text | #8CE0A1 | #1B1F27 | 10.45:1 |

`malloy_viewer_tests` computes these ratios, and those of text, boundaries and
the focus mark on the hover, pressed and selected backgrounds. Add a new
background to that test before using it. Contrast on a real screen is part of
the manual list (section 15).

Never use color alone. Run states are words. Positive and negative charges,
which the viewer colors differently, are named in the inspector. Trails and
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
- Text is 16 logical pixels high, names and the time are 20, and labels, units and
  notes are 14 (`docs/12`, section 3).
- Interactive targets are at least 24 x 24 logical pixels, and buttons are 32
  high. Three are smaller: the panel boundaries are 8 pixels wide, the
  scrollbars 12, and the "(?)" notes one line of text high. The first two have
  another way, by keyboard or wheel.
- The scale has been tested by telling the program what the display reports, not
  on a display with one (section 15).
- The font is Dear ImGui's built-in one. Every character has the same width, so
  live values do not shift. It has Latin letters and no Greek, Cyrillic or CJK:
  such a character, in a file name or a description, shows as a replacement
  mark. The file still opens, and copied text is complete. It has superscript 2
  and 3 but not 4, so unit labels write powers with a caret.

### Keyboard navigation and assistive technology

- Every control and every sample of a plot is reachable by keyboard. Focus order
  follows reading order: top bar, objects, 3D view, right panel, bottom panel.
  The status bar has no controls.
- Show a focus indicator at least 2 logical pixels wide, distinct from the
  selection highlight. Focusing a control scrolls it into view.
- Arrow keys move between tabs, and from row to row of the numbers, which scrolls
  to each. They scroll the text of the help. Modal dialogs trap focus and return it to the
  control that opened them.
- A button that becomes disabled under the focus keeps it until the user moves on,
  so that Tab goes on from there.
- A disabled control remains understandable: its reason is available as
  visible text or when the control is focused, not only on mouse hover.
- Auto-fit camera movement can be turned off. Do not use flashing indicators.
- Screen readers are not supported. The toolkit does not expose its
  controls to Windows UI Automation (ADR 0017). Give every control a visible
  text label, keep every function reachable by keyboard, and make
  **Copy** and **Copy run details** available for text access.

## 11. States

| State | What the user sees | Available actions |
|---|---|---|
| Empty | The scenario picker opens over the window. The 3D view shows "No scenario loaded. Choose a scenario to begin." Run controls are disabled. | Choose a template, open a file, open help, quit. |
| No templates found | Picker text: "No scenario files were found in <path>. Open a scenario file instead." | Open file. |
| No search results | "No scenario matches "<search>"." | Clear search. |
| Loading | Nothing. A load is synchronous, so the window stands still until it ends. | None. |
| Empty file | Error: "The file defines nothing to simulate (no bodies, particles, charges or springs)." | Choose another file, dismiss. |
| Load error | An error area in the picker shows the file name and the parser's message as given, including its line number. The previous run is unchanged. Offers **Copy error**. | **Try again**, choose another file, **Dismiss**. |
| Unsupported 2D | "This is a 2D scenario (type <type>). The viewer draws 3D scenarios only. Run it with malloy_nbody_terminal." | Choose another file. |
| Invalid configuration | "<file>: invalid configuration", plus the returned category, **Invalid settings** or **Invalid state**. | Choose another file, try again. |
| Ready | Step 0, initial values, state **Ready**. Until the first run has been started the view says "Press Play, or Space, to start". | Play, Step, Reset, select, open another scenario. |
| Running | State **Running**. | Pause, change speed, Reset, select, open another scenario. |
| Paused | State **Paused**. The scene, inspector and readouts show the same step and stay still. | Play, Step, change speed, Reset, select. |
| Finished | State **Finished**, and "Reset starts it again." **Reset** is the primary button. The last frame and final values remain. | Reset, select, open another scenario. |
| Step failed | Persistent error: "Error: step N failed: <Invalid settings or Invalid state>. The view shows step N-1, the last one that succeeded. Reset starts again." | Reset, select, open another scenario. |
| No selection | Inspector text: "Click an object in the view, or choose one in the Objects list, to see its numbers." | Select. |
| No OpenGL | The window cannot open. Keep the existing stderr message and exit code. | None in the window. |

**Gap:** the picker does not yet show why a world refuses a file.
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
  The picker and the **Scenario** tab would offer **Universe**, a form that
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
- Proposed actions: **Apply and restart**, **Revert to loaded values**, and
  **Use real-physics defaults**. Applying builds and validates a new world and
  starts it paused at tick 0, after the same confirmation as loading another
  scenario. Edits before applying change only a pending copy. Reset rebuilds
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
  its own for a science that is not physics (ADR 0021), or **Custom universe**. Put it in the top bar, which remains when side panels
  are hidden or the window is small. Do not rely on color alone. Add the same
  label to each picker entry.
- Add the label to the readout panel, the inspector and plot titles, and to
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
  all errors in a summary above **Apply and restart**. Move focus to the first
  invalid field if the user tries to apply. Keep the entered values so the
  user can correct them.
- Disable **Apply and restart** while the pending configuration is invalid.
  If applying fails, keep the current run unchanged.
- For a scenario file opened with an invalid constants block or law, show the
  file name, line and reason as in section 11. Refuse an unknown law by name;
  never fall back silently to another law.
- Valid ranges for each constant and law parameter are not given in #107.

### 12.5 Determinism

A custom universe is still a deterministic simulation (#107). Show the active
constants and laws together with the fixed timestep and seed in the
**Scenario** tab and in **Copy run details**, using full-precision values when
copying. The same initial state, fixed timestep, update order, seed, constants
and laws must repeat the same run. With default constants, #107 requires
results bit-identical to the current code. A paused or reset custom run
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

Both parts of #81 are in. "Closed" means it exists, is tested and is used by
the window.

| Gap | Needed for | Related | State |
|---|---|---|---|
| Launching without a file | First run | #81 | Closed: the picker opens |
| Switching scenarios in one window | Picker | #81 | Closed: one session per scenario, started by one switch (`program.cpp`) |
| Template discovery, names and descriptions | Picker | #81 | Closed: `list_templates()`, `title()`, `describe()`, `matches()` |
| Shipping templates with the viewer | Picker | #81 | Closed for a build: copied beside the executable. The package of #82 holds the libraries only |
| Readout rows, number format and unit labels in one place | Every panel | #81 | Closed: `quantities()`, `settings()`, `format_number()`, `unit_label()` |
| Object values for the inspector | Inspector | #81 | Closed: `inspect()` and `summary()`, by kind and index |
| Picking and selection outline in the render model | Inspector | #81 | Closed: `pick()`, `outline()` |
| Plot history | Plot | #81 | Closed: `History`, recorded by every run in the window |
| Saying which quantities should stay the same | Readouts | #64, #107 | Open: the change since the start is shown without a verdict |
| Magnitudes of vectors, **Energy details**, full precision on hover | Readouts, optional | #81 | Open: not built |
| Characters outside Latin in file names and descriptions | Every panel | ADR 0017 | Open: a replacement mark is shown |
| Shared `# check` evaluator | Checks tab | #64 | Open: there is no tab until then |
| Detailed validation errors | Error messages | #71 | In the run layer: `LoadResult::reasons` has the line, the object and the reason. Open in the window: the picker shows "Invalid settings" or "Invalid state" |
| Detailed step errors | Error messages | #71 | Open: a failed step is "Invalid settings" or "Invalid state" |
| Making scenarios: the draft screen, and scripts | Making scenarios in the app | ADR 0018 | Open: the library part is in, and no screen uses it |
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
  per second, and, in the interface's own test, whatever is pressed during a
  run.
- Without a window: number formatting, unit labels, the full 64-bit seed,
  picking, the run controls against a plain loop for one template of each 3D
  type, the layout at every window size, contrast, plot arithmetic, the picker
  and the camera.
- The whole program but its window, with a scripted keyboard and mouse: every
  dialog, the panels, a load that is refused or declined with the run left as
  it was, selection after a failed step, keyboard-only use, and scaling.
- The pixel self-test checks the subjects as before, and then the panels and the
  selection outline.

**Checked by hand on Linux only,** under Xvfb with software OpenGL.

**Still to be checked by hand, on a Windows display.** The milestone is not
complete until this is done:

- display scaling at 100, 150 and 200 percent, and a window moved between
  displays with different scales;
- the Windows open dialog, its effect on a running simulation, and paths
  outside the ANSI code page in it;
- keyboard-only use, the focus mark, the clipboard, and contrast on a real
  screen.
