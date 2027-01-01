# ADR 0017 - The GUI Toolkit Is Dear ImGui, Through rlImGui, In The Viewer Only

## Status

Accepted. The owner authorized the GUI milestone (#81) and chose this toolkit
on 2027-01-01.

The toolkit is not in the build yet. The change that adds it records the exact
commits and SHA-256 values in `CMakeLists.txt`, as M41 did for raylib.

Numbers 0014 (#101), 0015 (#109) and 0016 (#107) are reserved by open issues
and have no file in this directory.

## Context

`docs/11_GUI_SPEC.md` needs lists of up to 100,000 rows, tables, tabs, text
fields, dialogs, plots and full keyboard use, in the window that
`malloy_viewer` already has. Constraints that were already decided:

- raylib owns the window, the input and the loop, and only the viewer may use
  a graphics library (ADR 0012, rule 2);
- dependencies are pinned by hash and there is no package manager (rule 8);
- everything a front end needs that is not presentation lives in libraries
  (rule 14), so the toolkit only lays out rows it is handed.

Section 13 of the spec compares five toolkits. It made no recommendation and
left the choice to the owner.

## Decision

**The GUI is built with Dear ImGui, drawn through rlImGui.**

**Where it lives.** Both are compiled into one third-party target that only
`malloy_viewer` links. No library links them or includes their headers. The
change that adds them also adds `imgui.h`, `imgui_internal.h`, `rlImGui.h` and
`imgui_impl_raylib.h` to the graphics-header check in `malloy_layering_tests`.
The run controls (`apps/viewer/run.hpp`) stay free of both, so
`malloy_viewer_tests` keeps building without them.

**How it is pinned.**

- Dear ImGui 1.92.7, commit `dac07199cfd761113d966eb8ad739254e10df2fe`.
- rlImGui's `Raylib_6_0` branch, its version for raylib 6.0 and that Dear ImGui.
  A branch moves, so it is pinned to one commit and never by its name.
- Both archives are fetched with `FetchContent` and checked against a SHA-256.
  A changed archive fails the configure step.
- Both are fetched only when `MALLOY_BUILD_VIEWER` is on. The tests, the
  terminal app, the fuzzers and library consumers (#82) download nothing.
- The two are upgraded together. The branch uses names that later Dear ImGui
  versions declare obsolete, so a newer one may not compile with it.

**How it is configured.**

- **No layout file.** The ini and log file names are set to null, so the viewer
  never writes `imgui.ini` or `imgui_log.txt` into the working directory.
- **One font, built in.** Only the vector font embedded in Dear ImGui is
  loaded. rlImGui's Font Awesome icons are compiled out. Dear ImGui parses
  fonts with stb_truetype, which is not written for hostile input, so the
  viewer never loads a font from a file, a scenario or the user.
- **Keyboard navigation on, gamepad off.**
- **The project's warning flags do not apply to it,** as for raylib: its
  headers are `SYSTEM`, and Control Flow Guard is added to its objects on MSVC.

**What it may do.** It draws, and it reports what the user pressed. Values,
units, number formats, picking and run states come from `malloy_scenario`,
`malloy_view3d` and `run.hpp`. Plots are drawn from `double` samples, not with
the toolkit's own line plot, which takes `float` values and has no axes.

**Licences.** Dear ImGui is MIT, and so is its embedded vector font. rlImGui is
zlib. The stb files inside Dear ImGui are public domain. All allow static
linking and binary distribution; the MIT notice must go with a binary. Notices
are reviewed before a binary is distributed, as noted for raylib in M41.

## Rejected alternatives

- **raygui.** The smallest dependency, one header made for raylib. It has no
  automatic layout and no tables, and its number boxes use `float`. Keyboard
  focus order, plots and large lists would be the project's to write.
- **RmlUi.** Layout in markup and styles, kept apart from C++. It needs a
  render and input bridge to raylib that the project would maintain, and ships
  asset files.
- **Qt 6 and wxWidgets.** The only options with native dialogs and real screen
  reader support. Each owns the event loop and the window, which raylib owns
  here (ADR 0012 rejected libraries that own the main loop). Both are large,
  and Qt's LGPL terms add duties for a static build.
- **Writing the widgets on raylib.** Text editing, focus, clipping and
  scrolling are solved problems with many edge cases, and not physics.
- **Dear ImGui without rlImGui.** The project would write the raylib input and
  drawing bridge that rlImGui already is, about 1,100 lines.
- **A package manager,** to get both. It breaks rule 8 for two archives.

## Consequences

- **Screen readers are not supported.** Dear ImGui's own documentation says
  accessibility features are not supported, and it exposes nothing to Windows
  UI Automation. What the GUI offers instead:
  - every function by keyboard, with a visible focus mark;
  - a visible text label on every control, and no meaning by color alone;
  - **Copy values** and **Copy run details**, which put labelled plain text on
    the clipboard (`copy_text()` and `run_details()` in the run layer);
  - the terminal app, which prints its report lines as plain text and runs
    every scenario.
- **Two more pinned dependencies,** and a larger viewer configure. Configuring
  without the viewer is unchanged.
- **A security fix upstream is an upgrade by hand:** new commits, new hashes
  and a full test run.
- **The interface redraws every frame.** Its state is plain data in the viewer,
  so nothing in it can hold a pointer into a world across a step.
- **The look is the toolkit's, not Windows'.** The open dialog is to be the
  system's own, in a source file that includes no raylib header.
- **Replacing the toolkit** would touch the viewer's panels and nothing under
  `include/` or `src/`.
- **CI checks it where it checks the viewer now:** compiled on Windows and
  Linux, drawn only on Linux. Display scaling, the Windows dialog and keyboard
  use are checked by hand.
