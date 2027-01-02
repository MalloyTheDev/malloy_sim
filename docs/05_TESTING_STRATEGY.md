# 05 - Testing Strategy

## Final decision

MalloySim uses:

```text
CTest + tiny custom CHECK macros
```

Decided for M1-M5 and still in force at M41: Catch2 and GoogleTest are not
added unless explicitly asked for (`CLAUDE.md` rule 9, ADR 0003).

## Why

- zero external dependency friction
- no FetchContent/network failures
- no package manager
- CTest is already available
- simple tests have stayed enough, through ten scenario types
- per-module test executables catch LINK-time dependency leaks

The link step alone has a limit: every module puts the whole `include/` tree on
its consumers' include path, so a header-only leak (using another module's
header without linking it) still compiles. Since issue #13,
`malloy_layering_tests` closes that gap for the libraries: it reads
`CMakeLists.txt` and every library's sources, and fails if a library includes
a module it does not link, if any physics domain links or includes another
(ADR 0006), or if `malloy_sim_core` depends on anything but `malloy_math`.
Since M41 it also places every library on a layer (math 0; time, sim_core,
collide, ascii and formula 1; the seven domains 2; scenario, view3d and model 3; scene and gltf 4;
nodes 5; script 6) and fails if one
links a library on its own layer or above, links anything but `malloy::`
targets, includes a graphics or other third-party header (Lua's in `malloy_script` and those of
tinygltf and Wuffs in `malloy_gltf` are the exceptions), has a quoted include (but for headers beside the
sources of `malloy_gltf`), or if a domain links or includes the run layer, the render model, the scene, the
nodes, the scripts or the models. Only `malloy_gltf` may link `malloy_model`. It does not check the test executables themselves.

## Test executable layout

All twenty-five exist and pass (one per module, the render model's
`malloy_view3d_tests` among them, plus `malloy_quat_tests` for the quaternion
half of `malloy_math`, `malloy_viewer_tests` and `malloy_viewer_gui_tests` for
the viewer's own code, and `malloy_layering_tests`, which checks the build graph
against the module boundaries). Twenty-two are in every build;
`malloy_viewer_gui_tests` is built only with the viewer, `malloy_script_tests` with the
viewer or with `MALLOY_BUILD_SCRIPT`, and `malloy_gltf_tests` with the viewer or with
`MALLOY_BUILD_GLTF`:

```text
malloy_view3d_tests
malloy_smoke_tests
malloy_math_tests
malloy_quat_tests
malloy_time_tests
malloy_sim_core_tests
malloy_nbody_tests
malloy_scenario_tests
malloy_scene_tests
malloy_formula_tests
malloy_nodes_tests
malloy_script_tests
malloy_ascii_tests
malloy_collide_tests
malloy_particles_tests
malloy_rigid_tests
malloy_springs_tests
malloy_charges_tests
malloy_cars_tests
malloy_pipes_tests
malloy_model_tests
malloy_gltf_tests
malloy_viewer_tests
malloy_layering_tests
malloy_viewer_gui_tests
```

Each domain's one executable covers both of its dimensions: the 3D worlds live
in their domain's library (ADR 0009), so their tests do too. A car on a road has no
dimensions to cover but one, and pipes have only heights.

Each test executable should return 0 on success, return nonzero on failure, print useful failure messages, and link only the module it tests.

Two of them test part of an app. `malloy_viewer_tests` builds the viewer's run,
layout, list of scenes, camera and plot arithmetic without raylib and without
the GUI's toolkit, so it runs in every build, with the viewer or without it.
`malloy_viewer_gui_tests` builds the whole viewer but its window. It needs Dear
ImGui, which is fetched only for the viewer, but no raylib, display or OpenGL.

`CMakeLists.txt` counts the executables before it reaches those that are not in every
build, so the count that `malloy_scenario_tests` holds the README and docs/00 to is
twenty-two, with or without them.

CTest also runs twenty-six app checks, registered after the executables are
counted (`CMakeLists.txt`). Each goes through `cmake/run_app_check.cmake`,
which requires the exit code AND the output (issue #65), since
`PASS_REGULAR_EXPRESSION` alone makes CTest ignore the exit code. The real
terminal app is run:
- on an empty file, a comment-only file, an empty `charges` and an empty
  `charges3d` scenario, each of which it must refuse with exit 1 and "defines
  nothing to simulate";
- on three shipped scene files, one of them with cars and one with water, whose changes it must make and whose
  checks must hold, on one with a science it does not have, which it must refuse by name, on one whose check
  fails and one with a change that is not taken, which must exit 1, and on one whose
  changes make it ask for too much work;
- on a file with a body its world refuses, whose line, number and reason it must
  print (issue #71);
- on a scenario whose path lies outside the ANSI code page, which it must open;
- on one shipped template of every scenario type, which must exit 0 and print
  its final report;
- on `applied_force.scn`, whose final energy pins the app's own `rigid3d` E
  column;
- on a pair too fast to collide, in each of the four types whose objects
  collide, which must exit 0 with its final report and a warning on stderr
  (issue #90).

Since M41 CTest also runs viewer checks, seventeen of them since #81 (registered
only when the viewer is built). They need no window: refusals with `--headless`
(no argument, an empty file, a 2D type, a parse error, an invalid
configuration, a scene file), an unknown option, a path outside the ANSI code page,
`--stop-at`, `--paused`, pacing by a synthetic clock, the templates and the scene files
beside the program, which must be the repository's byte for byte, and for one template of
each 3D type the viewer's `--headless` report lines, which must equal the
terminal app's byte for byte at 1/20, 1/60 and 1/144 s frames (the viewer never
changes the physics).

The pixel self-test (`--self-test`) needs OpenGL, so it runs on the Linux CI job
under Xvfb and Mesa. It checks that:

- the picture is not blank, every subject is drawn where the render model
  projects it, clear pixels are background, and the picture after going back
  to step 0 is the first one again;
- with the interface around the scene, the bar and the drawer at the right
  are drawn where the layout puts them, and the world shows beside them;
- the full look draws every subject where the render model has it;
- the selected object has its outline, which is not there with nothing selected.

The render model itself is unit tested in `malloy_view3d_tests` without any
graphics library.

One more test, `malloy_package_consumers` (#82), uses the libraries the way another
project would. `cmake/package_check.cmake` installs them into the build folder and
builds two projects against that copy with the same compiler and configuration:

- `tests/package` links each library on its own, with all its installed headers,
  and compares one answer with a value worked out by hand. It fails if a library
  brings another domain, hands on a compiler or linker flag, looks for headers
  outside the package, or if another minor version is accepted.
- `examples/inclined_orbits`, the example of docs/13, must reproduce the energies
  that `scenarios/inclined_orbits.scn` is checked against.

Then the installed folder is moved and the example is built and run again. No
installed file may name a folder of the build, and nothing of the apps may be
installed. A sanitizer build refuses to install, and there the test
`malloy_package_refuses_instrumented` takes this one's place.

That makes 69 CTest tests with the viewer built: 25 executables, twenty-six app
checks, seventeen viewer checks and the package's.

## What the fast-pair count (#90) is tested against

- **The rule** (`malloy_collide_tests`). Every answer is worked out by hand: the
  core at sqrt(3)/2 of the touching distance, half that distance per step, and
  the closest approach at either end of the step, each from both sides of the
  boundary. Pairs are turned and moved off the origin, and sizes run from 1e-60
  to 1e60. Some cases are built so that one axis, or the rounded corner of a box,
  decides alone.
- **The worlds** (`malloy_particles_tests`, `malloy_rigid_tests`). Pairs that
  pass, that collide and that graze; pairs the world never collides; a step that
  fails after a pass, which must restore the count; and the unchanged motion of a
  pair that passes.
- **The templates** (`malloy_scenario_tests`). Every shipped one must end with a
  count of 0, since a template shows correct physics.
- **The front ends.** The warning's text, the readout row that appears only once
  a pair was missed, and the report line, which must not change.

## What the warning for things too far out (#109) is tested against

- **Scenes that are wrong** (`malloy_scenario_tests`), each with what really happens in it
  measured beside the mark: two walkers at the distance of Neptune in six directions, by
  themselves, carried by the planet and in a fast ship; people on a moving Earth; a box that
  creeps and stands still; one thing alone; two that were made 7 m apart and stand on one
  spot. Each of the eleven worlds is walked in along each of its axes, and with the same
  scene at the middle nothing is said.
- **Scenes that are right.** Every shipped template from start to end, and started again at
  twenty of its moments, has no mark. So have the ordinary scenes that simpler rules were
  wrong about: weights at rest in empty space, a planet off the middle, atoms, two things on
  one spot, a slow thing beside a fast one, and a year of Sun, Earth and Moon.
- **The search for the nearest** gives what comparing with everything gives, for clouds at the
  edge of being marked.
- **The changes of a run** (`malloy_scene_tests`). What each does to the sum and the mark. The
  sums are among the bits that every test of undo, going back and replay compares.

## What the GUI (#81) is tested against

Nothing here needs a window, and each expected answer comes from something
other than the code under test:

- **Run controls** (`malloy_viewer_tests`). One template of each 3D type is
  stepped, played, paused, sped up, slowed down, sent back and ahead, and played to the
  end and past it. Each state compared is the one a plain loop with no viewer code
  reaches, bit for bit, and so are the plot's samples after going back. Separate tests
  cover the state `bodies()` does not show (the thermal walls' generator and the rigid
  warm start), a step that fails, `--stop-at`, a stall, and trails.
- **Changing a run** (`malloy_viewer_tests`, `test_changing`). A box gets another mass at a
  step, and the run after it is the one of a plain loop that replaces the body there. The
  same after undo, redo and opening a kept copy. The plot's samples are those of a run that
  never had the change, or always had it, whichever side of the change Undo and Redo were
  used from. A refused change leaves the run as it was.
- **A hand on a thing** (`malloy_viewer_tests`, `test_hands`). A drag from where a point of
  the world is seen to where another one is seen moves, turns, throws or sizes by what lies
  between them, makes one step of Undo, and nothing after Esc.
- **Larger and smaller** (`malloy_scene_tests`, `sizes_tests.cpp`). Of a box that is turned
  about a slanted axis, each of the six sides is pulled out and pushed in: the opposite side
  stays where it was to 1e-12, the other two widths and the mass to the last bit, and the
  moments of inertia are those of the new box. `malloy_viewer_gui_tests` (`hiding`) checks that
  a hidden thing is neither drawn nor clicked, and that no change is made.
- **The mark for what is too far out** (`malloy_viewer_gui_tests`, `too_far_out`). Somebody walks
  where Neptune is. The mark and its sentence are there, and go when the walker is put nearer
  and when the run is taken back. When there is a mark at all is tested in `malloy_scenario` and
  `malloy_scene`.
- **A hand on a car** (`malloy_viewer_tests`, `scene_tests.cpp`). The same on a slope, where
  the car must stay on its road.
- **Scene files in the window** (`scene_tests.cpp`). Each shipped one opens, and the run from
  it is the one that the library makes of the same file. What counts as not saved is asked
  after a change, undo, redo, a new start and a kept copy.
- **The road and its land** (`malloy_view3d_tests`, `scene_tests.cpp`). Each box stands with
  its floor where `RoadProfile` has the road, and the strips join. Every corner of the road
  that is drawn lies on the road of the run, no land and no tree lies on it, and the shapes
  are closed the right way round.
- **Water in tanks and pipes** (`malloy_view3d_tests`, `water_tests.cpp`). The walls, the water and
  the mouths are at the heights of the run, and the ground area is that of the tank. The marks in
  a pipe go as far in a step as the water does. A jet lands where a thing that leaves at the
  library's speed would. What is drawn can be picked and has an outline. A very long pipe, a
  tank that is all but dry and a scene far above height 0 are drawn without trouble. In the window
  (`malloy_viewer_gui_tests`, `tanks_and_pipes`, `a_house_with_water`, `beginning_with_water`,
  `water_that_is_stuck`): the numbers in mm, L/s and
  bar, what the tools do there, and things to add.
- **Ready-made things** (`malloy_scene_tests`, `ready_tests.cpp`). Every one goes into an empty
  scene, one in SI and a busy one, three ways, and one undo gives the same bits back. Then what
  each is for: a tower stands, a world keeps its distance for a year, a moon stays with its
  planet, a comet comes back to where its formula says, no particle overlaps another.
  `circular_velocity()` is held against the force that the world works out.
- **What a scene begins with** (`starts_tests.cpp`). Each begins, runs, is saved and is the same
  the next time. The planets are back where they were after the years that the almanacs print,
  the Moon after its month, and what a note says happens does happen.
- **Known answers** (`malloy_scene_tests`, `answers_tests.cpp`). The exact paths are held
  against a fourth order method with tiny steps, and the gas formulas against the ideal gas,
  the published equation of state and the integrals of the curve of speeds. Then the answers
  against runs: a tenth of the step size leaves a hundredth of the error, a gas stays
  within chance, and every scene that ships agrees with what is known about it.
  `malloy_viewer_tests` goes back and ahead over changes, and the answers are those of
  each stretch.
- **The start screen** (`malloy_viewer_gui_tests`, the scripts that begin with `beginning`). By
  mouse, and by keyboard in windows down to 320 by 200, with the questions it asks.
- **Build** (`malloy_viewer_gui_tests`, `building`). The list, the numbers under it, a change
  that is a way back to its step, and the same in small windows.
- **The shelf** (`malloy_viewer_gui_tests`, the scripts that begin with `adding`). By mouse and
  by keyboard over a window that counts the pictures it was asked for.
- **The Script tab** (`malloy_viewer_gui_tests`, `script_tab`, `writing_a_script` and the five
  after them). What a script made comes in, again at the same step and out again, or is
  refused and the run is as it was; errors, files and the questions before one is lost; keys
  that come at another time than they are meant for; a run that goes on while a script without
  an end is stopped, and a window that closes at once while one runs. The script to begin with is added to every scene that ships, and run.
- **The Nodes tab.** `malloy_viewer_tests` (`node_tests.cpp`) holds the desk: a graph to begin
  with for every science builds, what differs is named, an edit that is refused changes nothing,
  and Undo brings the text back without touching a world. It also has My nodes: two windows that
  write the same file, a file that cannot be read and is left alone, and a node from a file. `malloy_viewer_gui_tests`
  (nine scripts from `nodes_tab` to `narrow_nodes`) does
  it all in the window: numbers, wires, menus and building by the mouse, a field that is out of
  sight reached by the keyboard, a wrong unit that is marked and put right, the edge over the
  panel, two graphs in a scene with a script between them, another scene whose graph has the same
  number, and the line over the map at every width. Six more make nodes: from boxes, with the card,
  the inside and one that is made different; from a formula, with a wrong unit put right and Tab
  from field to field; kept in My nodes and found in another scene; and saved to a file that comes
  back where another version is.
- **Handles** (`malloy_view3d_tests`). The pointer's places come from `project()`, and the
  expected distance or angle from the points that were projected.
- **The way ahead** (`malloy_scene_tests`, `test_forecasts` and `test_moving_cars`). For each
  science, with a throw
  and without, every place is the one the run then reaches, bit for bit.
- **Picking and outlines** (`malloy_view3d_tests`). Picking casts a ray, so the
  tests never do: they use `project()` and triangles tested in screen space.
  Every 3D template is also picked from its default view.
- **Loading, template list, quantities, inspector and plot history**
  (`malloy_scenario_tests`, `front_end_tests.cpp`). Number formats are checked
  on both sides of each boundary and after rounding onto it, units against the
  tables in `docs/11`, and every shipped template must load and have a
  description.
- **Settings** (`malloy_scenario_tests`, `front_end_tests.cpp`). For each 3D type
  every setting is changed to what a second file says, and the run is then that
  file's, line for line. Refusals are checked one by one and together, and a
  change that crosses a limit gets the parser's own message for such a file.
- **The interface's own arithmetic** (`malloy_viewer_tests`,
  `interface_tests.cpp`).
  - Layout: the sizes in `docs/12` worked out by hand, and then many combinations of
    window size, scale, tab and open drawers. Nothing may overlap that should not, leave
    the window or be negative, and the world keeps its least size.
  - Contrast: the ratios of `docs/12` by the WCAG formula, and text, boundaries
    and the focus mark on every background they are drawn on.
  - Plots, choosing a scene, the camera, and when the values shown are read again.
- **The interface as a whole** (`malloy_viewer_gui_tests`, `gui_tests.cpp`). The
  program runs over a window made by the test. A script presses keys and moves
  the mouse, one thing a frame, and reads the text that was drawn; Dear ImGui's
  test hooks tell it where each control is. It covers:
  - the scenes, the bar, the timeline with mouse and keys, selection, names over the
    world, the lab with its known answers and its table as a file, the dialog for a file, the help, the question before a run is left,
    and a failed step;
  - numbers that are dragged and typed while the run plays, one that is refused, a field
    left by pressing another, a turn through 0, a name, Delete, Undo, Redo, the marks on
    the timeline, and kept copies;
  - the tools: a drag while the run plays, which holds time and goes on after, turning in
    steps, a throw and its path, Esc, the Tab key, a window that loses the mouse and a file
    dropped under a hand, and the tools in the menu of a small window;
  - saving: into a new file and the same one again, over another file, to a place that
    cannot be written to, before another scene is opened and before the program ends, with
    the dialog of the system and without one;
  - a road, its first car and the tools on it;
  - files dropped while a dialog is open or the run plays, the camera with the
    mouse, and reading a plot;
  - changing the settings: nothing happens before they are used, a refused
    edit leaves the run alone, putting them back, and a gas changed by typing whose
    numbers are those of a file with the same values;
  - the keyboard alone: every control is reached with Tab, the parts of the window with
    F6, and every row of numbers with the arrow keys; the focus stays useful when a
    drawer closes under it;
  - following an object with the camera, and the standard views;
  - small windows, and scaling with the scale the display reports;
  - a run during which 120 random things are pressed, whose numbers must be those of a
    plain loop;
  - that the toolkit reports no misuse, such as a font that is not taken back,
    or two controls with one name under the pointer;
  - that no `imgui.ini` or `imgui_log.txt` is written.

Not covered by any test, and checked by hand: how it looks and behaves on a real
display. That has been done on Linux with software OpenGL only. The list for
Windows (scaling, moving between displays, the file dialogs, keyboard-only use,
the clipboard, contrast) is in `docs/research/issue-81/SCOPE.md`, section 9, and
is still to be done. The M41 record of such checks is in `CHANGELOG.md` ([M41],
Verified after merge).

## What changing a running world (ADR 0020) is tested against

`tests/world_changes.hpp` holds what the worlds promise, and each domain's test executable
asks it of its own worlds. Pipes, whose world has two lists of things, ask the same in tests
of their own. States are compared bit for bit, with the
tick, the contact impulses, the random stream and the tallies.

- **A world built that way.** A change before the first step must give the world
  that had it from the start, over 50 steps, for every object in turn.
- **Refusals.** A world that refused something must run on as one that was never
  asked.
- **Springs and contacts.** What is left after a removal is compared with lists made
  by hand, and with the impulses from before.
- **Pushes.** At a point of a turned, spinning box, the momentum must change by J and
  the angular momentum by p x J. A stack pushed in every step must stand as it does
  under the same force as a setting.

## What making scenarios (ADR 0018) is tested against

All of it is in `malloy_scenario_tests`. Scenarios are compared number by number
and bit for bit, and -0 differs from 0.

- **The writer** (`draft_tests.cpp`). The parser is the judge, since a file is what
  it reads. Every shipped template comes back exactly, writes the same text a
  second time, and gives no warning. So do random scenarios of all ten types, and
  numbers at both ends of the range of a `double`. An orientation and a slanted
  plane's normal may differ by 1e-15, because the file holds them in another form.
  One file is compared with text written by hand. Nothing changes under a locale
  with a decimal comma.
- **Drafts.** What the add and copy functions make runs at once with no warning,
  for every kind of object, and adds no overlap to a random rigid or particle
  scenario. Removing a
  node is checked against a list written by hand. A grid of gas must equal the
  `lattice` line of a file and is refused in the parser's words.
- **A run as a scenario.** For one scenario of each 3D type: taking the moment
  leaves the run as an undisturbed one, bit for bit, and a world made from it
  starts where the run is. Four types must then continue exactly, a gas with
  thermal walls among them. The rigid one need not, since a scenario does not hold
  what the contact solver remembers.
- **Saving.** The file is read back. A name that is taken, a folder that is not
  there and a folder in the file's place are refused, and nothing half written is
  left.
- **Errors** (`problem_tests.cpp`, issue #71). Each value a file can get wrong has a
  file that is valid but for it, and the message is written by hand. Then bad
  values go into random scenarios of every type: the list must be empty exactly
  when `validate()` says Ok, and every refusal must be explained.
- **Warnings.** Starts on both sides of touching, worked out by hand, and for
  random spheres the same number as asking every pair.

## What a scene (ADR 0022) is tested against

All of it is in `malloy_scene_tests`, for all six sciences wherever it applies. States
are compared bit for bit.

- **A scene** (`scene_tests.cpp`). Every 3D template becomes a scene and comes back as
  the same draft, and its run gives the template's own. Every reason for a refusal has a
  scene that is right but for it, and the number, the field and the words are written by
  hand.
- **Changes** (`worlds_tests.cpp`). Every field of every kind of object and every
  setting is changed in a run: that one has the new value and the rest keep their bits. A
  refusal leaves the whole state as it was. 400 random changes to each science are
  followed by a check that each object is still the one it was.
- **Going back** (`timeline_tests.cpp`). The judge is a plain replay: a world built from
  the start, stepped, and handed the changes at their ticks. A run must give those
  states whatever order its ticks are visited in, however few copies may be kept, and
  when its record is run again. The same after undo, redo, and a new future.
- **The file** (`file_tests.cpp`). A file written by hand is compared with what it says,
  and more than 80 mistakes each have a file that is right but for it, with the words of
  the error written by hand. Runs of every science, and every 3D template, are written, read
  and run again to the same bits. 2,000 damaged files are refused or opened, and what is
  opened comes back as itself. A nudge of 1e-12 in one number is seen at the first print
  after it. Every scene in `scenes/` keeps to its checks.
- **Recipes** (`recipe_tests.cpp`). 60 runs of 150 random edits, builds, changes, rewinds,
  undos and redos are compared after each with a model that keeps every state whole. Texts
  of every shape come back from a file to the letter, a scene without recipes is written as
  it was before there were any, and every limit is met from both sides.
- **Cars** (`car_tests.cpp`). Every reason to refuse a car or a road, in words written by
  hand, and every field changed in a run. What the inspector and the readouts say is compared
  with sums done by hand, and a scene of cars gives the bits of the library run alone.
- **Cost.** How many copies are kept is counted by going back from copy to copy, and
  the newest changes must be undone without a step.

### The scripts

`malloy_script_tests` (`tests/script/script_tests.cpp`) compares what each word of a script
gives with values written by hand, and more than 60 mistakes with the words of their
errors. It tries to get past every limit: loops that never end, memory, long text, lists
with holes, deep brackets, functions that call themselves, and scripts that are slow to
read. It changes the country of the C library, where the system has others, and compares what
a script writes. A script is run with each of some 560 limits of memory, one a little higher
than the last, so that the refusal comes at every kind of place, and the sanitizer build
watches for leaks. 2,000 damaged scripts give an error or objects. Each script in `scripts/` is run at both ends of every parameter
and stepped with no overlap at its start, or says itself that its numbers do not go
together, and its planet must be back where it was after the time of one orbit. The
guide's examples are run from the guide.

## What an orbit as numbers is tested against

All of it is in `malloy_nbody_tests` (`tests/nbody/orbit_tests.cpp`).

- **Published examples** with their printed digits: Curtis, Vallado, the University of
  Colorado, the manual of a MathWorks toolbox and the program poliastro. An open path, one that
  runs backward, one over the poles and one in the xy plane are among them.
- **70-digit numbers** worked out apart from the library: Kepler's equation up to the last
  eccentricity below 1, a place near the far end of a path that is all but open, and the Moon
  by JPL's mean elements.
- **The planets' years**, from the library's own masses and distances, against how fast JPL has
  their longitudes grow.
- **200,000 random paths** of every kind, to a place and back, with the tolerance worked out
  from how many digits each number can keep.
- **The definition**: the energy, the axis and the vector to the nearest point, worked out from
  the place and the velocity alone.
- **Other parts of the library.** Moving along by the mean anomaly gives the place of
  `two_body_motion()`, and a world of two bodies comes to the same place, four times nearer
  with half the step.
- **Any bits.** 300,000 calls with numbers of any size, infinite ones and NaN among them, give
  finite numbers or nothing.

## What formulas (ADR 0027) are tested against

All of it is in `malloy_formula_tests`. No expected answer comes from the library.

- **Values** (`formula_tests.cpp`). Sums by hand for the order in which things bind. Then
  texts that were put together by chance, with the answers of Python's own reader in whole
  fractions, and functions worked out to 50 digits from their series. What is not a number
  has to show, whatever `min`, `clamp`, `if` or a power is put around it.
- **Slopes.** 26 formulas by the rules of school, to 25 digits, at a place where no two
  names have the same value. Every operator and function at 40 places against the difference
  of two values. Corners, walls such as `sqrt` at 0, and an angle between lengths of 1e200.
- **Units** (`mistake_tests.cpp`). Each named unit against its definition in the SI, and 4,000
  units read back from their own text.
- **Sentences.** More than 90 mistakes, each with the sentence and the place in the text
  written by hand, among them every limit at the last thing it takes and the first it does not.
- **Damaged texts.** 30,000 of them give a printable sentence about a place inside the text,
  or a formula whose value is the same with slopes and without. `malloy_formula_fuzzer` goes
  on from there.
- **Another country.** The same under a locale with a decimal comma, where the system has one.

## What nodes (ADR 0027) are tested against

All of it is in `malloy_nodes_tests`, but for the nodes made of scripts, which need Lua and are
in `malloy_script_tests`.

- **Known answers** (`known_tests.cpp`). Fifteen cases with numbers that were worked out with
  70-digit decimals: rings, grids, lines, a wheel that stands up, a ring of rings, orbits at
  their edges, the Moon from JPL's printed elements, and a moon of a moon. Things that turn and
  move already go through a ring too, which tells the order of two turns.
- **Chance.** Random nodes give the published numbers of SplitMix64, and 200 scattered balls are
  spread evenly within four standard deviations. One copy more moves no other.
- **Making one's own** (`nodes_tests.cpp`, `random_tests.cpp`). 700 rows of 12 edits of every
  sort. A refused one changes nothing, every graph comes back from its own text, and grouping
  or opening gives the same things under the same names, to the bit.
- **Building again** (`rebuild_tests.cpp`, `hands_tests.cpp`). In a run that goes on: what was pushed stays where it
  is, what a hand changed stays, and one undo gives back the bits from before. Beads in a chain
  change places, go and come in between, and last digits are changed as another computer would.
  1,200 random edits are each built into a run, which then has to hold what a fresh build gives,
  and nothing else. The world may refuse none of them but for a limit.
- **Hands and nodes in turns** (`hands_tests.cpp`). 2,400 random acts on a chain of beads: values,
  ends of springs and things taken out by hand, edits of the graph, and runs that begin anew.
  Each is followed by a build, which the world has to take and which has to leave what a hand
  did. Springs as stiff as the world takes them change their order 100 times.
- **Damaged texts.** 20,000 are refused and leave nothing, or are read and come back from their
  own text. `malloy_nodes_fuzzer` goes on from there.
- **Scripts** (`tests/script/node_tests.cpp`). One that is not allowed does not run, and one
  letter more is another script. Thirty uses of one script share its limits.
- **The guide.** The graph in `docs/17_NODES.md` is built, and its tables must name every node
  with its inputs and outputs. The scene that ships must hold what its nodes give.

## What a car on a road (ADR 0024) is tested against

All of it is in `malloy_cars_tests`. The known answers are written again in the tests
(`oracle.hpp`) and never taken from the library's own measures. Every tolerance on a run is
worked out before it, from the error law of the step, and the derivation stands beside it.

- **Closed forms** (`car_accuracy_tests.cpp`). Coasting, stopping on slopes, and speeding up
  at constant power, at three timesteps, where the error has to fall with the square of the
  timestep. The top speed on slopes and the speed a hill rolls a car to, both ways. Some of
  the cars have a road load whose middle part is below 0, as real lists do.
- **Energy.** What the drive puts in, less what the road load and the brakes take, is
  compared with the change of energy, to rounding. The pedals change all the time, the car
  stops and rolls back, and the road has joins.
- **Whole trips** over hills, with the push, the power, the grip and the speed limit all at
  work, against a driver with much smaller steps that the tests have for themselves. It is
  first checked against a closed form.
- **Single steps by hand** (`car_world_tests.cpp`), with a stop inside a step, a start, and a
  car that rolls back. A car holds on a slope just below its limit and not just above it.
  At rest on a join it leaves a crest and stays in a dip.
- **Changes and bad input.** The promises of ADR 0020, asked through
  `tests/world_changes.hpp`. Every value of a car and a road that can be wrong is refused, and
  a step that overflows is taken back, the tallies too.
- **The real cars** (`real_cars_tests.cpp`). The time that the US EPA prints for rolling from
  55 to 45 mph is compared with a run, for the eight cars and 44 more lines of its list, and
  has to agree within 0.2 per cent. Two of those lines fit only with another weight than the
  printed one, and the test says so. This checks that a row was read right, that the units
  are right and that the step adds up. It does not show that a car on a road coasts like
  that, since EPA most likely worked the time out from the same numbers.

**Not covered.** No test compares with a measured run of a car whose road load is known
independently, because no public one was found.

**The scene files** (`scenes/car_*.mscene`) are the templates that `CLAUDE.md` rule 16 asks
for. Five hold an answer from a formula or an integral worked out apart from the library:
coasting, braking, a hill and back, full throttle, and rolling back down a hill. The sixth
lets the eight real cars coast from 55 to 45 mph and checks each against its printed time.

## What tanks, pipes and pumps (ADR 0026) are tested against

All of it is in `malloy_pipes_tests`. The known answers are written again in the tests and
never taken from the library's own measures. Tolerances on everything that moves are worked
out from the error law of the step, and the derivation stands beside them. Those against
published measurements were set after the gap was seen: they keep a known gap where it is, and
prove nothing.

- **Motion, against closed forms.** A tank that empties through a hole, water swinging in a
  U-tube with and without losses, a surge tank without friction, flow that starts in a long
  pipe and in thick oil, and two tanks that level out. Each is asked at three timesteps. The
  worst error at dt 1/60 is 3.2e-4 of the size of the thing, for oil that starts within 0.17 s, and
  where nothing else is left it has to fall with the square of the timestep.
- **At rest, against sums by hand.** A venturi, slow flow in a thin pipe, three lakes, a pump
  and its pipe, pipes in a row and side by side, and two loops worked out by Hardy Cross's
  method.
- **Published numbers.** Princeton's measurements of a smooth pipe, Weisbach's gates, a pump of
  the USDA's handbook at eight flows, and the check values of the IAPWS for water. The
  friction formula is up to 2.2 per cent low in the pipe (4.1 at the largest Reynolds number), the
  valve 8 to 18 per cent low from 0.16 to 0.61 open, and the pump's shaft power up to 21 per cent
  high away from its best flow.
- **The books.** Random networks with shut valves, mouths that fall dry, spills, pumps and parts
  that are cut off, changed while they run, at timesteps from a nanosecond to thirty years.
  After every step water and energy have to add up to rounding, no loss may be below 0, what
  runs has to add up at every junction, and no tank may be drawn below a mouth.
- **Pressures of parts that are cut off.** Behind a check valve and a pump, and between two
  pumps, at five timesteps, and random networks that are left alone and have to come to what
  `steady()` says.
- **No way out.** Water is pressed into the junctions of small random networks, and the answer
  is compared with a test of every group of junctions.
- **Single steps by hand, changes and bad input.** The promises of ADR 0020, that a vessel which
  a pipe holds stays, every value that can be wrong, and a step that fails and is taken back.

**Done once, outside the repository,** with the same library as a trial. None of this is in
CTest:

- **Two outside programs.** scipy solved the same equations by itself and agreed within 3e-10 m
  of head in networks of 13 to 62 pipes at rest, and within 1.2e-8 m of level in one that moves, at dt
  1/60. EPANET 2.2 differed by up to 3.2 cm of head and 0.2 per cent of the largest flow. Both
  gaps come from two laws that EPANET has differently, a fit in place of Colebrook's equation and
  no speed lost where a pipe ends in a tank: with those two in scipy, it gives EPANET's
  heads to 1e-4 m.
- **A long search.** 2,073,521 steps of random networks. The water was off by 3.1e-13 at
  most and the energy by 5e-13, over what went through. 8 steps were refused although they may have
  had an answer, all of them longer than ten minutes.
- **142 deliberate defects,** put in one at a time. The tests caught all of them.

**Not covered.** A surge tank that was measured in a laboratory was met within 8 mm and 1.8 s
with nothing fitted, but its data states no terms, so it is not in the repository. No public
measurement was found of the pressures in a whole network, or of flow that starts in a full
pipe.

**The scene files** (`scenes/water_*.mscene`) are the templates that `CLAUDE.md` rule 16 asks
for. Each holds answers worked out apart from the library, by a formula, by halving or by the classical Runge-Kutta rule: a barrel that
runs out of a hole, two tanks that level out, a swing that dies away in a bent pipe, a pump
that fills a tower, a house on a town's mains, and a siphon. `tests/scene/pipe_tests.cpp` has
water as objects of a scene: what each field changes and refuses, `pour`, what goes with a
tank, what is read, and that a scene runs as the library does, bit for bit.

## What a model made by hand (ADR 0028) is tested against

All of it is in `malloy_model_tests`.

- **Known answers.** Shapes with a formula for their volume: pulled, inset, cut, rounded, mirrored,
  repeated and hollowed ones, and a wall of two materials. A cube under Smooth goes toward
  0.32755 of its volume. Thirteen shapes have their mass, center and whole turning inertia
  from numbers worked out without the library (`tests/model/known_answers.hpp`), within 1e-12,
  and they keep their volume from a billionth of a meter to a hundred million.
- **Exact signs.** Which side of a plane a point is on, against whole numbers and exact fractions,
  many of them cases where the plain sum gives the wrong side.
- **Refusals.** Every tool and modifier is asked for something it cannot do, and given numbers that
  are not finite, too large or not whole, kinds that there are not, and things that are gone or
  named twice. It has to say why, and the mesh has to be equal to what it was. Not reached by a
  test: most places that ask whether there is room for more faces, since a mesh at the limit
  takes too long here, and a few refusals for outlines that touch themselves in odd ways.
- **The rules of the mesh.** Random steps and modifiers, with every rule asked after each, and the
  same steps done again have to give the same mesh.
- **Trouble.** Models that are open, inside out, crossing themselves or inside each other give a reason
  and no mass, and shapes that only touch give no false alarm. For 9,000 pairs of slanted solids with
  their corners on whole numbers, where edges often meet edges exactly, whether they overlap is
  worked out in whole numbers, and both answers have to agree every time.
- **Walls that are changed.** After each modifier and cut, a wall of one material keeps its mass, and
  one of several has the right mass or none. The same when the inside is turned by itself.
- **Rounding.** Boxes that stand on each other in whole centimeters, models that are turned, and pieces
  a hundred million times smaller than the whole. None may raise a false alarm or hide a real one.
  Cubes of 1 cm that are 1,000 km apart keep their mass.
- **A whole model.** A cargo shuttle made by hand from its steps, half of it, then Mirror, Round edges
  and Hollow. It has to come out closed, with the mass that was found before, and to fall onto
  a floor in `Rigid3DWorld` as the closed form says.
- **153 deliberate defects,** put in one at a time. The tests caught 138. Eight of the others take
  away a second guard behind another one, and seven change no result. Not in CTest. More random use than
  CTest has is `malloy_model_tests <models> <seed>`.

The scope report (`docs/research/model/SCOPE.md`) has what the trial before the library measured. No
screen and no scene is tested, since neither uses the library yet.

## What a model from another program (ADR 0030) is tested against

All of it is in `malloy_gltf_tests`. Its files are put together byte by byte from the specification
(`tests/gltf/files.hpp`), and not with the code that reads them.

- **Known answers.** A box of 1 by 2 by 3 with its place, size, balance point and turning inertia worked
  out by hand, upright and then turned, stretched, moved and mirrored. Normals on a stretched shape, and
  a box that two bones hold. A shape that is mixed in, copies, hidden objects, and bones in a mirrored place.
- **Every way to store it.** Corners in 8, 16 and 32 bits or none, points and normals that take turns,
  small whole numbers, lists with changed places, strips and fans. Each gives the same triangles.
- **Looks.** Colors, pictures, names with odd characters, and a note for each thing that is left out.
- **Refusals.** Each has its exact words and leaves nothing behind: other kinds of file, a file cut at
  any byte, a second text, entries that are not what their list is of (one of these ended the program
  before), lists that point outside, objects inside themselves, points at no place, compressed points,
  and too many of anything, without taking the memory for it.
- **Mass.** Faces that point inward, holes, walls inside, a hollow box and two boxes in one place, each with
  its mass or its reason. A mass spread over the surface of a plate, a box and a tub, against
  formulas.
- **Pictures.** PNG files that another program packed, and damaged ones.
- **Files by chance.** 1,000 files with everything at once: objects in objects, turned over and slanted,
  numbers of every kind in every way, strips, bones, mixed-in shapes, copies, colors and places on
  a picture. What should come out is worked out in the test with matrices of its own.
- **Odd corners.** Lists that are too short, shares that don't add up to 1, numbers that are none, and
  each limit at its last allowed value and one past it. Small files that used to take minutes.
- **Damage.** 20,000 files with a few wrong bytes. Each is refused with a sentence or keeps every
  promise of the header. `malloy_gltf_fuzzer` goes on from there.

35 sample models of the Khronos Group were compared by hand with a second reader. They are not in the
repository (`docs/research/gltf/SCOPE.md`). No screen is tested, since none uses the library yet.

## What a model in a scene (ADR 0031) is tested against

It is in `malloy_scene_tests` (`model_tests.cpp`) but for the last point, and the new kind of body is in
`malloy_scenario_tests` too.

- **Rules.** Each rule of a model file and of what a body is drawn as, with its words: names that lead
  out of the folder or that Windows keeps, hashes, sizes, scales, parts out of order. 2,000
  random names give a name that can be used.
- **In a run.** An `Add` that is drawn as a model is undone, put back and gone back over, and the
  models stay. The run has the same bits with and without it. A record that names a model that is
  not there is refused, with its object.
- **The file.** There and back, unused models left out, a file without models unchanged, damaged
  lines with the words of the error, 1,500 damaged files, and the lines of the guide.
- **SHA-256.** The published answers of FIPS 180-4, and the lengths where the padding changes.
- **The files beside the scene.** Saved, opened, saved into another folder, and not written twice. A
  changed byte, a file cut short or too long, links, and a folder in its place are refused, and nothing
  is written over.
- **A thrown hammer.** Two boxes at a slant, so that neither the balance point nor the axes are those
  of the drawing. Its mass is worked out again in the test. Its 16 corners stand where they were
  drawn, within 1e-12, and after 1,000 steps of a throw with a spin they are within 1e-6 m of
  where the closed form of the fall and a Runge-Kutta turn of their own put them.
- **The kind of body.** A new mass keeps the proportion of the moments, new half-widths leave them alone, and
  a body in memory with moments of its own comes back with them, which it did not before.

- **From a file to a run** (`malloy_gltf_tests`, `in_a_scene_tests.cpp`, which has both libraries). A
  crate is read, weighed, put on a floor, saved with its file and opened again.

No test draws a model, since nothing does yet.

## What trying many (ADR 0032) is tested against

`tests/scene/try_many_tests.cpp`, and one test with nodes in `tests/nodes/rebuild_tests.cpp`.

- **Throws at 51 angles.** How far, how high, how long and how fast at the end, against the closed form of
  what the steps add up to. They may be off by what a straight line between two steps leaves out, g dt^2 / 8 of
  height, and no more. The farthest is the one at 45 degrees.
- **Braking from ten speeds,** with the scene that ships. The brakes are a change on the way. The distances
  are v x 1 s + v^2 / (2 x grip x g) within 1e-9 m.
- **Four timesteps of one orbit.** Each half brings the error down to a quarter.
- **The same when opened.** For every science, from the start and from later, with changes before and after:
  a result is bit for bit what the record of that run gives when it is opened, and does not depend on how many
  steps are asked for at once.
- **Everything that is offered.** Each number of each object and science is tried with the value that it
  has, and gives the run as it was.
- **What goes wrong.** Plans that are refused, values that a run refuses while the others go on, runs that never
  come to their end, steps that fail before and after the number is set, and changes that are not taken.

## Test helpers

Use `MALLOY_CHECK_TRUE`, `MALLOY_CHECK_FALSE`, `MALLOY_CHECK_EQ`,
`MALLOY_CHECK_NEAR`, and `MALLOY_CHECK_VEC2_NEAR` (all in `tests/test_check.hpp`).


## Prefer asymmetric configurations

A test whose setup is symmetric can pass against a wrong implementation, because
the symmetry cancels the error. This has already happened twice in this project,
both times found by mutation testing rather than by review:

- `distance(a, b)` was only ever tested with `b` at the origin, where `a - b`
  and `a + b` are identical. An implementation using the wrong operator passed.
- `approx_equal(Vec2)` had no case where x was the sole difference, so an
  implementation checking only y passed everything.

The same shape of mistake hides sign errors, swapped operands, reversed normals,
and reversed impulses. When writing a physics test, deliberately break symmetry:

- unequal masses, unequal radii, unequal extents;
- positions and velocities that are off-axis and off-origin;
- values distinct in every field, so a swapped pair changes the result;
- for anything rotational: an off-centre application point, a body whose origin
  is not its centre of mass, and a nonzero initial angular velocity.

A useful check on a new test is to ask what wrong implementation would still
pass it, and then either add a case that would not, or confirm by mutation.

## Mutation testing

Every milestone since M9 has been checked by mutation: a deliberate defect is put into the code
(a dropped term, a flipped sign, a swapped operand, a skipped validation), the
whole suite is run, and a test must fail. The defect is then reverted. Each
milestone's `CHANGELOG.md` entry lists its mutations and what caught them; M39
ran thirty-seven, all caught, three at compile time. M40 added an acceptance
block to the rigid tests, 167 criteria each with a tolerance derived from the
solver's documented constants, and checked it against 25 mutations of the
solver.

A mutation that survives is one of two things, and the entry says which. Either
it is a true equivalent (the program's behaviour cannot differ), or it is a
coverage gap, which is closed by a new assertion that is itself confirmed by
re-applying the mutation. The mutations are applied by hand or by a local
harness; no mutation tool is part of the repository, and nothing runs them
automatically.

## Scenario templates and `# check` lines

The shipped templates in `scenarios/` are a deliverable, and
`malloy_scenario_tests` treats them as one. For every template it requires:

- that it parses;
- a `# Expected` section, the documented result;
- at least one machine-checkable line of the form

  ```text
  # check step <n> <quantity> <value> tol <t>
  ```

  where `step 0` is the state before any step and the tolerance is ABSOLUTE and
  required (`CLAUDE.md`, Template library);

and then runs the world the template declares for its FULL length, evaluating
each check at the step it names. A step that fails validation fails the run, so
running to the end is also the NaN check. A check that names a quantity its
domain does not have FAILS rather than being skipped, and so does one that
names a step past the end of the run.

Since issue #63 a line that only LOOKS like a check fails too, rather than
being read as prose: `#check` with no space, any other case of `check`, a
negative step, and tokens after the tolerance are all reported as a malformed
check line. The accepted spelling is exactly `# check`. A line that claims
nothing stays prose, so `# checked against the closed form` and a typo such as
`# chekc` are still comments.

The same test executable guards the documents that state counts: the template,
scenario-type and test-executable counts in `README.md`, the test-executable count in
`docs/00_START_HERE.md`, the `M1-M<n>` milestone range in `CLAUDE.md`,
`README.md`, `docs/00`, `docs/07` and `docs/08` (checked against the newest
`CHANGELOG.md` entry), and the ADR range in `docs/00` and `docs/08` (checked
against the newest file in `docs/decisions/`).

Known limits of the harness:

- The checks run only for files in `scenarios/`, through a copy of the app's
  dispatch in the test; a user's own scenario's checks run nowhere
  ([#64](https://github.com/MalloyTheDev/malloy_sim/issues/64), a milestone
  candidate).

## Statistical checks (M38)

A gas is chaotic, but a run is deterministic (docs/04), so a check on a
statistical quantity returns the same number every time on the same binary and
platform. That makes it tempting to set the tolerance from the observed value.
Do not: a tolerance fitted to one run proves nothing about the physics.

Instead, every tolerance on a statistical quantity is DERIVED and the derivation
is written beside the check:

- three standard deviations of the quantity's own scatter, from its sampling
  distribution where one is known (binomial for a fraction, Beta for an energy
  share), or measured as the run-to-run spread when the timestep is perturbed
  slightly (which reshuffles every collision) for a time average like pressure;
- plus an explicit budget for model error when the comparison is with an
  approximate theory (a first-order wall correction, a finite step);
- and it must EXCLUDE the obvious wrong answer. Say what it excludes: the ideal
  gas pressure, the unrelaxed start, the starting energy ratio.

Exact quantities keep tight tolerances even in a statistical template: a
conserved temperature, or a statistic of the deterministic start.

Since M39 some quantities are random, drawn from a seeded generator. A
template states its seed, and its tolerances come from the spread measured
across many seeds (40 to 60 for the M39 templates), never from the one seed it
ships with. The generator itself is pinned by known answers rather than
statistics, at compile time and at run time, and the draw order by exact
comparison with the public samplers.

M39 also re-ran every statistical check on the real code across 1000 to 5000
seeds other than its own. Where a quantity turned out heavy-tailed, so that
three standard deviations passed fewer than 99.73 per cent of seeds, the
tolerance became the measured 99.73 per cent quantile instead. A shipped seed
should be typical; M39's are within 1.3 standard deviations of their ensembles
on every check.

A bound can replace a standard deviation when the error has one. The point
particle ideal-gas test computes its own tolerance from the run (whole bounces
counted, plus the clamp lag), and also asserts that tolerance is tight enough to
mean something.

## Fuzzing

Files are the untrusted input: the scenario file, the scene file, the nodes and formulas
that a scene file may hold in a recipe (ADR 0027), and models from other programs (ADR 0030). Besides the hostile-input battery
in `malloy_scenario_tests` (control bytes, non-finite and overflowing numbers,
enormous tokens and lines, the resource caps at their boundaries, all 256 byte
values through every place a token is echoed), five libFuzzer targets run the
parser, the whole app, the formulas, the nodes and the models under ASan and UBSan. They are built only with clang;
CI runs the parser fuzzer for 60 seconds, the app fuzzer for 180 seconds, and the formula,
node and model fuzzers for 60 seconds each on every push and pull request, and `docs/06` has the recipe for longer runs. A
separate CI job builds with `MALLOY_ENABLE_SANITIZERS=ON` and runs every CTest
test of the build without the viewer under ASan (with leak detection) and UBSan
(issue #100).

## When to migrate to Catch2

Only if explicitly asked (`CLAUDE.md` rule 9). The original trigger, test count,
diagnostics, parameterization or CI reporting becoming painful, has not been
reached.
