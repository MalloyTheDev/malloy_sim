# Scope report: the GUI over the 3D viewer (issue #81)

Written 2027-01-01 against `main` at `9f960d0`. `CLAUDE.md` and proposed ADR
0013, section 4, ask for this report before a milestone. That section is
written for numerical work; this is an application milestone, so the parts
about a continuous model and its discretization do not apply and are replaced by
what the GUI must not change.

Evidence is marked **run** (run locally), **read** (in this repository),
**reported** (in upstream documentation, not run), or **inferred**.

**State on 2027-01-01:** both parts are built. Section 3 records what part two
settled, and section 4 where it departs from the spec's first version. The
milestone is not complete: the Windows part of section 9 is still to be done by
hand.

## 1. Need and consumer

At `9f960d0` the viewer takes one file on the command line, has no run controls
but keys, shows one line of text without units, and can neither list the
templates nor say anything about a single body (**read**,
`apps/viewer/main.cpp`).

The consumer is a person running MalloySim who wants to pick a template, run
it, and read correct, labelled values without the command line. The owner
authorized the milestone on 2027-01-01 and chose the toolkit (ADR 0017). The
behavior is specified in `docs/11_GUI_SPEC.md`; this report says how it is
built and proved.

## 2. Scope

**Part one: everything that needs no toolkit.** It is not a GUI. The viewer
looks and behaves as before, apart from the changes in section 5.

- Loading and validating a file without touching the current run.
- Finding, describing and searching the scenario files of a folder.
- Readouts, parameters and single objects as labelled rows with units, and the
  two number formats: one to read, one to copy.
- Plot history.
- Picking, selection outlines and the axis marker.
- The run controls as a class without a window.

**Part two: the toolkit and the window.**

- Dear ImGui and rlImGui, pinned, in `malloy_viewer` only.
- The layout of spec section 3: picker, run bar, objects, inspector, scenario
  parameters, readouts, plots, status bar and help.
- Selection in the 3D view, and the outline drawn.
- The Windows open dialog, a path field on Linux, and templates copied beside
  the executable.
- One addition to the run layer, `summary()` in `inspect.hpp`: the few words
  beside an object's name in the list.
- Keyboard use, contrast and scaling (spec sections 9 and 10).

**Out of scope, with the reason:**

| Left out | Why |
|---|---|
| Editing bodies, springs and ground planes, and writing a scenario file | Spec section 4: they are edited in the file. The settings of a whole scenario are editable; the owner decided that after part two. Making scenarios in the app was approved later the same day and has its own report (`docs/research/scenario-making/SCOPE.md`). |
| Pass and Fail in the Checks tab | Needs the shared evaluator (#64). The tab says so. |
| Contacts tab and overlay | Needs contact reporting (#101, proposed ADR 0014). |
| Universe builder | Needs constants in the format (#107, ADR 0016). |
| Unit declarations | The same. Labels use normalized base units. |
| Line and entity in validation errors | Needs #71. |
| 2D drawing, an editor, backward steps, saved states | Non-goals in spec section 1. |

## 3. Evidence

| Fact | Where | Class |
|---|---|---|
| The five 3D worlds share only `step()`, `validate()`, and the overloads of the run layer and render model | `run.hpp`, `view3d.hpp`, ADR 0006 | read |
| The file format has ten types; 15 of 33 templates are 3D | `scenarios/` | run |
| A step swaps a world's buffers, and a failed step swaps them back | docs/04, #99 | read |
| `bodies()` is not the whole state: warm-start impulses and the random stream are not in it | ADRs 0010 and 0011 | read |
| The parser skips comments, so a description needs its own reader | `scenario.cpp` | read |
| One `readout()` computes every readout of a type together | `src/scenario/run.cpp` | read |
| `project()` is tested, and nothing turns a screen position back into an object | `tests/view3d` | read |
| No 3D template has a thermal wall (#70) | `scenarios/` | run |
| rlImGui's `RL60ImGui19207` branch is for raylib 6.0 and Dear ImGui 1.92.7 | its README and build script | reported |
| That branch, at the pinned commit, compiles unchanged with the pinned raylib and Dear ImGui: GCC 13 and clang 18 on Linux | part two's builds | run |
| The same sources and the viewer compile and link for Windows with MinGW-w64 GCC 13; the result was never started | part two's builds | run |
| The embedded font has 190 characters, all of one width: Latin letters, superscripts 1 to 3, no superscript 4, no Greek, Cyrillic or CJK | asked of Dear ImGui itself | run |
| Dear ImGui has no screen reader support | its documentation | reported |

**Settled by part two:** the rlImGui commit
(`3bc5731c4216bb8caa67fbea24aa85ce80d57ccb`) and both SHA-256 values, which are
in `CMakeLists.txt`; that GCC and clang compile the pair without changes; and
the embedded font's characters (unit labels keep the caret, `L^2`).

**Still unknown:** whether MSVC compiles the pair without changes, which the
Windows CI jobs answer once this is pushed; and how scaling looks on a real
display at 125 or 150 per cent.

## 4. Design

### Layers

The layers of ADR 0012 stay. What is new goes to the lowest one that can hold
it, so it is tested without a window and a third front end could reuse it.

| Part | Where | Why there |
|---|---|---|
| Load, validate, type and domain names | `malloy_scenario`, `load.hpp` | Needs every domain's world; no presentation |
| Template list and descriptions | `malloy_scenario`, `templates.hpp` | Reads the scenario format, beside the parser |
| Rows, units, number formats, copied text | `malloy_scenario`, `quantity.hpp` | One place for wording and units, shared by every panel |
| One object's values | `malloy_scenario`, `inspect.hpp` | Reads world types, which the viewer should not repeat |
| Plot samples | `malloy_scenario`, `history.hpp` | Values only; it never sees a world |
| Picking, outlines, axis marker | `malloy_view3d`, `pick.hpp` | Geometry, the inverse of `project()` |
| Play, pause, step, reset, speed | `apps/viewer/run.hpp` | Belongs to the viewer, but needs no window |
| Panel sizes, picker, plot arithmetic, camera, colors | `apps/viewer`: `layout`, `picker`, `plot`, `stage`, `palette.hpp` | The same |
| Panels and dialogs | `apps/viewer/gui*.cpp` | Need Dear ImGui, but no window: they are handed values and return what was asked for |
| The window, drawing | `apps/viewer/window.cpp` | The only file with raylib |

`malloy_scenario` and `malloy_view3d` do not know each other, so a picked
object and an inspected one have separate small types (`PickKind`,
`EntityKind`) and the viewer translates between them.

### State ownership

- `viewer::Run<World>` owns the world, the parsed scenario, the tick, the
  pacer, the trails and the plot history. Everyone else gets const references.
- The world advances only in `Run`, one whole `step()` at a time, on one
  thread, between frames.
- Reset builds the world again from the scenario, never from `bodies()`.
- A selection is a kind and an index. It is looked up again after every step.

### Switching scenarios

`load_scenario_file()` parses the file, refuses an empty one, builds the world
it declares, asks it to `validate()` and drops it. The run on screen is not
involved. Only a result that is `ok()` ends the current session.

Each scenario is run by one session of a concrete world type,
`Session<World>`. The switch over `ScenarioType` stands outside. When a session
ends with a new scenario in hand, that switch starts the next session in the
same window. The loop around them is in `program.cpp`. Nothing holds "one of
five worlds" (rule 12, ADR 0006).

The world is built twice per load. Loading is rare, and the caps bound it.

### Where this departs from the spec

Found while building, and corrected in `docs/11_GUI_SPEC.md`:

1. **Plots keep every readout from tick 0.** The spec recorded only the
   selected ones. One `readout()` computes them all, so that saved memory and
   no physics, and a quantity chosen later would have had no past.
2. **An object around the eye is not picked.** The viewer culls back faces, so
   it shows nothing of a body the eye is inside. Picking it would block every
   object seen through it.
3. **Switching uses sessions, as above.** The spec did not say how.
4. **Total energy is the first row for springs too,** as for the other types.

Part two added:

5. **The right panel is at least 372 wide in a narrow window.** It then has the
   **Objects** tab as well, and four tab names do not fit in 320.
6. **The open bottom panel takes its height from the 3D view** in a low window.
   The spec let it lie over the view, where it would hide part of the scene.
7. **The filter shows only the objects with that index,** and Enter selects the
   first. The spec had it jump to a row, but one index can name a body, a spring
   and a plane.
8. **A View menu** holds what had no place in the spec: which panels show, the
   UI scale and the single-key switch.
9. **The Contacts tab is not shown** until #101 gives it something to show.
10. **Tick and time in the status bar follow every frame,** not ten times a
    second. They are two numbers the run already has.
11. **Not built, all optional in the spec:** the magnitude beside a vector,
    **Energy details**, full precision on hover, and a loading message.

## 5. Guarantees and limits

**No numerical budget is needed.** No domain library, integrator, template or
file key changes, so no template number may change.

What must hold:

- **Same states.** Whatever is pressed, the state at a tick is the state a
  plain loop reaches, bit for bit, and the printed report lines are the same.
- **Same headless output.** The viewer's report lines equal the terminal
  app's at 20, 60 and 144 frames a second, as before.
- **A failed load costs nothing.** The caller keeps its run.
- **Bounded memory.** At most 4096 samples a run, 64 KiB read for a
  description, and the parser's caps.
- **No hidden order or locale.** A pick does not depend on list order, nor a
  printed number on the locale.

What a user of the viewer could see change in part one:

- The on-screen line shows time in the new format, the speed as `4x` instead
  of `x4`, and the state as a word such as "Paused" instead of "PAUSED". A run
  that has not started reads "Ready". Part two replaced that line with the
  panels.

And in part two, besides the interface itself:

- Without a file the viewer opens the picker. It was a usage error, and still is
  with `--headless` or `--self-test`.
- A file that fails to load opens the picker with the reason, and ends the
  program only in those two modes.
- Esc closes a dialog or clears the selection, and no longer quits. Ctrl+Q and
  the close button do.
- R leaves the run paused and keeps the camera and the selection. It played on,
  and restored the default view.

Limits:

- A click is tested against each object in turn. It happens once per click, not
  per frame.
- The plot of a very long run is as coarse as its sampling interval,
  `ceil(steps / 2048)` ticks.
- A world that refuses its bodies says "invalid state" and not which body.

## 6. Files, dependencies and licences

**Part one** adds five headers and five sources to `malloy_scenario`, one of
each to `malloy_view3d`, `apps/viewer/run.hpp`, and the tests in section 7.
`apps/viewer/main.cpp` loses its own copy of the stepping loop, type names and
file-name code. No public function is changed or removed. No dependency is
added.

**Part two** adds the interface in `apps/viewer`, `summary()` in the run layer,
two test files, and two dependencies, recorded in ADR 0017:

| Dependency | Version | Licence |
|---|---|---|
| Dear ImGui | 1.92.7 | MIT (its embedded vector font too) |
| rlImGui | commit `3bc5731c4216bb8caa67fbea24aa85ce80d57ccb` of `RL60ImGui19207` | zlib |

Both are fetched only with `MALLOY_BUILD_VIEWER`, by commit and SHA-256.

## 7. Test plan

Each expected answer comes from something other than the code under test.

| Subject | Oracle | Test |
|---|---|---|
| Number formats | Written by hand at zero, both range ends and after rounding; copied text read back to the same double | `malloy_scenario_tests` |
| Unit labels | The spec's tables | `malloy_scenario_tests` |
| Rows and inspector | Values set or given in the file, distinct in every field | `malloy_scenario_tests` |
| Loading | One file per refusal; all ten types refused for a zero timestep | `malloy_scenario_tests` |
| Template list | The shipped folder, and a folder made by the test | `malloy_scenario_tests` |
| Plot history | Samples that carry their own tick, through repeated thinning | `malloy_scenario_tests` |
| Picking | `project()`, and triangles tested in screen space, never a ray | `malloy_view3d_tests` |
| Outlines | Projected surface points, and sizes worked out by hand | `malloy_view3d_tests` |
| Run controls | A plain loop with no viewer code, compared bit for bit for one template of each 3D type | `malloy_viewer_tests` |
| Reset | The generator's state and the rigid warm start, which `bodies()` does not show | `malloy_viewer_tests` |
| Whole viewer | The terminal app's output, byte for byte | existing viewer checks |

`malloy_viewer_tests` is new and links no raylib, so it runs in every build,
the sanitizer job included. Part one ended with 16 test executables and 47 CTest
tests.

**Mutation checks.** Deliberate defects go into each new source: a dropped
aspect ratio, a swapped axis, a wrong tie break, a reset that keeps the old
world, a history that drops its first sample, a boundary moved by one. Each
must fail a test, or be shown to change nothing. `CHANGELOG.md` has the result.

**Part two** adds:

| Subject | Oracle | Test |
|---|---|---|
| Layout | Sizes worked out by hand, and at every window size that no two panels overlap and the view keeps its least size | `malloy_viewer_tests` |
| Contrast | The WCAG formula | `malloy_viewer_tests` |
| Plots, picker, camera, when values are read again | Written by hand; the picker on a folder made by the test, and on the shipped one | `malloy_viewer_tests` |
| The interface as a whole | The program run over a scripted keyboard and mouse; what it says is read from the text drawn. Its report lines against an untouched run's | `malloy_viewer_gui_tests` |
| No `imgui.ini` or `imgui_log.txt` | The working directory after those runs | `malloy_viewer_gui_tests` |
| Panels and selection outline | The layout's rectangles and `outline()`, against the pixels read back | `--self-test` |
| Templates beside the viewer | The repository's, byte for byte | `malloy_viewer_ships_templates` |
| The toolkit's headers in no library | The source files | `malloy_layering_tests` |

`malloy_viewer_gui_tests` needs the toolkit, so it is built only with the
viewer, and then there were 17 test executables and 49 CTest tests.

## 8. Decisions

**ADR 0017** records the toolkit. ADRs 0006, 0010, 0011 and 0012 are applied
and not changed. ADR 0013 stays proposed.

Rejected:

- **Building the window first.** Values, units and picking written inside
  panels can only be checked by a person.
- **A variant of worlds, or a world interface,** to switch scenarios. ADR 0006
  and ADR 0012 already refuse both.
- **A separate library for the run layer's new parts.** It would have one
  consumer and the same links as `malloy_scenario` (rule 11).
- **Picking by drawing object numbers into a hidden image.** It needs a
  graphics context, so no unit test could reach it.

## 9. Review gate

Before each part is committed: a clean build with warnings as errors, every
CTest test, the mutation results, and a review by someone who did not write
the change. Part one changes no number in any template; a difference in the
headless checks stops it. The milestone is complete only when part two is in,
the manual list is done, and its `CHANGELOG.md` entry exists.

**What cannot be tested on Linux,** and so needs the Windows CI job or a person
at a Windows display:

- the MSVC build, `/W4 /WX` and Control Flow Guard (CI compiles it and runs the
  interface's tests; the hosted runner has no OpenGL 3.3, so it draws nothing
  there);
- the Windows open dialog, its effect on a running simulation, and paths
  outside the ANSI code page in it;
- display scaling at 100, 150 and 200 per cent, and a window moved between
  displays with different scales;
- keyboard-only use, the focus mark, the clipboard, and contrast on a real
  screen.
