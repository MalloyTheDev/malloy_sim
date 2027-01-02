# Scope report: making scenarios in the app

Written 2027-01-01 against `main` at `ab29218`. `CLAUDE.md` and proposed ADR
0013, section 4, ask for this report before a milestone. Like the one for the GUI
(`docs/research/issue-81/SCOPE.md`) it is for application work: no physics
changes, so the parts about a continuous model and its discretization do not
apply, and what must not change takes their place.

Evidence is marked **run** (run locally), **read** (in this repository),
**reported** (in upstream documentation, not run), or **inferred**.

**State on 2027-01-01:** part one, the library, is in the repository. Nothing
in the viewer or the terminal app uses a draft yet. Since 2027-01-02 a scene is made in the
window on the start screen and with the shelf, and scripts run in its Script tab
(`docs/11`, sections 4, 7.5 and 7.7). Section 9 has the details.

## 1. Need and consumer

At `ab29218` a scenario is made in a text editor. The viewer can change the
settings of a whole scenario, but not a body, and nothing in the project can
write a scenario file (**read**, `docs/11_GUI_SPEC.md`, section 4). A file that a
world refuses is reported as "invalid state", with no body, line or reason (issue
#71).

There are two consumers:

- a person who wants to add a box or change a mass without leaving the
  simulation, in fields they can edit;
- an advanced user who wants thirty boxes in a ring, and would sooner write a
  loop than thirty lines.

Front ends and tests come third: the same functions let a program write a
scenario file and learn why one is refused.

The owner approved the design on 2027-01-01: editable fields and Save first,
then scripts in Lua 5.5.1, the `.scn` format unchanged, and new wording where the
documents ruled out an editor and scripting. ADR 0018 records the decision.

## 2. Scope

**Part one: the library.** No window and no new dependency, in
`malloy_scenario`.

- A writer: any scenario of the ten types as the text of a `.scn` file.
- Drafts: the values of a scenario file as plain data that can be added to,
  changed, copied and removed from, with undo. (Since the scene, the undo is the
  scene's: `docs/research/scene/SCOPE.md`.)
- Where a draft can start: blank, from a scenario, or from a 3D run as it is now.
- Errors that name the object and the reason, and for a file the line (#71).
- Warnings about starts that a 3D world accepts but that are probably mistakes.

**Part two: the draft screen** in the viewer, for the five 3D types. Opening a
draft pauses the run and keeps it loaded. Running a draft starts a new run at
tick 0. Saving writes a `.scn` file, never over a shipped template.

**Part three: scripts.** (Amended by ADR 0025: a script makes objects for a scene.) A Lua
script builds a draft and nothing else. It is
saved as its own `.lua` file, and the scenario it makes can be saved as a `.scn`.
It can offer some of its values as fields, for people who do not read scripts. Lua
goes into a library of its own.

**Out of scope, with the reason:**

| Left out | Why |
|---|---|
| Changing a simulation while it runs | The owner approved it later on 2027-01-01, as work of its own. The worlds had no calls for it at `ab29218`. It has its own scope report (`docs/research/live-changes/SCOPE.md`) and ADR 0020. |
| A screen for 2D scenarios | The viewer draws 3D only (ADR 0012). The writer, drafts and errors cover both dimensions. |
| Immovable 3D bodies | #74. A draft holds what the format can hold. |
| Constants and laws | #107. Once the format has them, a draft and a script can set them. The laws stay a built-in list. |
| Dragging objects in the 3D view | The fields come first. It can follow part two, and in a draft only. |
| Editing a template's `# check` lines | They state the results of one scenario. A changed one would not keep to them, so a draft leaves them out. |

## 3. Evidence

| Fact | Where | Class |
|---|---|---|
| All 33 shipped templates, written and read back, have every value bit for bit, and a second write gives the same text | `malloy_scenario_tests` | run |
| 1,000,000 random orientations, written as an axis and an angle and read back, change by at most 4.44e-16 in a component | the writer's conversion | run |
| A run continued from its midpoint, kept in memory, is bit-identical for 14 of the 15 3D templates and for a gas with thermal walls | trial | run |
| In the fifteenth, `box_stack`, no value differs by more than 1.7e-6 over the next 2,500 steps | trial | run |
| That difference is the warm start: the contact solver's impulses from the last step are world state, and a scenario has no place for them | ADR 0011, `warm_contacts()` | read |
| `validate()` accepts two overlapping boxes, a box under a ground plane and a particle outside its walls | trial | run |
| 100,000 bodies are 12.9 MB of text, written in about 0.14 s and parsed in about 0.23 s | trial | run |
| At `ab29218` a world takes its bodies when it is built and then only lets them be read | the worlds' headers, docs/04 | read |
| The parser already caps steps, entities, planes, contact points, work, reports and line length, and `limit_error()` asks the same of a scenario in memory | `scenario.hpp`, `scenario.cpp` | read |
| Each object type has its own `is_valid()`, which `validate()` asks | the domains' headers | read |
| Lua 5.4.6: a hook on the instruction count stops an endless loop, and a cap on memory stops growth | trial | run |
| Lua 5.4.6: a script can catch that stop with `pcall` and carry on | trial | run |
| Lua 5.4.6: `table.move` and pattern searches ignore the hook | trial | run |
| Lua 5.4.6: the order of `pairs` and the random numbers differ between runs | trial | run |
| Lua is C under the MIT license, and 5.4 gets no more releases | lua.org | reported |

The trials were repeated with Lua 5.5.1 on GCC before part three was built, 42 scripts that
try to get past a limit. With all of its standard library 5.5.1 is no safer: `pcall`,
`xpcall`, a finalizer, pattern searches and `table.move` each got past. With what
`malloy_script` leaves in, all 42 end, the longest at its limit of 5 s. A review then found
four more ways, which ADR 0025 and the tests have.

## 4. How it is built

```text
fields, or a script
  -> Draft                  the values of a scenario file
  -> write_draft()          text
  -> parse_scenario()       the parser and its limits
  -> problems()             the world's own validate()
  -> Scenario -> run        as for any file
```

A draft is never stepped and never turned into a world directly. `check()` does
the whole path and returns the text that Save writes, the problems, the warnings
and, when there are no problems, the scenario to run.

**Why a draft is file lines and not a world.** A world holds what a run needs,
not what a person typed: unit quaternions, a box's computed inertia, normals of
length 1. It also refuses a bad value, while a half-typed draft has to be allowed
to hold one. So each object of a draft is its kind and the numbers of its line,
in the order of the file format.

**Why there is no second set of limits.** What can run is decided by the parser
and by `validate()`, as for a file. `problems()` only finds words for a refusal:
it asks the domain's own `is_valid()` about one value at a time, put into an
object that is otherwise valid. A rule changed in a domain is changed there too.
A refusal it cannot explain is still reported, as the category.

| Part | Where |
|---|---|
| Kinds of object and their fields, drafts, where one starts, undo, `check()` | `draft.hpp`, `draft.cpp` |
| The writer, the opening comment, file names, saving | `draft.hpp`, `write.cpp` |
| `problems()`, `warnings()` | `problems.hpp`, `problems.cpp` |
| The line of each object, `SourceLines` | the parser, `scenario.hpp` |
| Settings of the whole scenario as fields | `settings.hpp`, from #81, reused |

**Written as.** Settings are written in full, a wall's temperature only when it
has one. Every number is the shortest decimal that reads back as the same double.
A `lattice` line comes back as its particles. Of a file's comments only the name
and the notes at its top are kept.

**Warnings never stop a run.** Contact deeper than a millionth of the smaller
body's size is overlap, since that is the depth at which the contact solver starts
to push. Shallower contact is touching.

## 5. What must not change

**No numerical budget is needed.** No domain library, integrator, solver or
template changes, so no template number may change.

- **The file format.** No key is added, removed or read differently. A saved
  scenario runs in the terminal app and opens in a text editor.
- **The output** of both front ends for every file that loads. A refused file
  still fails, with exit code 1. The terminal app adds the reasons under the line
  it printed before.
- **The steps.** `validate()` and `step()` still return a status and nothing
  else. Finding the words happens only after a refusal.
- **A run.** Making, changing or checking a draft does not touch a world. Taking
  a run's present state only reads it.
- **The templates.** Save never writes over one.

## 6. Risks

| Risk | How it is handled |
|---|---|
| A 3D orientation is a quaternion in a world and an axis and an angle in a file | The writer looks for the pair that gives the same quaternion bit for bit, plainest first. Where it finds none the difference is a few units in the last place (section 3). A slanted plane's normal is treated the same way. |
| What the contact solver remembers is not in a scenario | A draft taken from a run is described as a new start, never as an exact continuation. Resting bodies go on very nearly as they would have. |
| A draft of 100,000 objects | Writing and parsing one takes about 0.4 s, so the screen must not do it for every key pressed. Undo keeps at most 200 steps and a million objects in all. At most 100 problems and 100 warnings are listed. |
| Looking for overlaps among many bodies | Bodies are sorted along the axis they are most spread out on, and only near ones are compared. It is slow when most of them share the same stretch of that axis, and it stops at 100 warnings. |
| A name or a note that breaks the file | Each line of it is written as a comment, without control characters, cut before the parser's line limit, and never so that it reads as a `# check` line. |
| A save that fails halfway | The text goes to a temporary file in the same folder, which then takes the name. An existing file is replaced only when that was asked for. |
| A library that writes files | `save_text()` is the only function that does. It writes where its caller says, and neither the parser nor a world calls it. |
| A hostile or endless script (part three) | Opening a script only shows it. Building one runs it under an instruction limit and a memory cap. `pcall`, `table.move` and pattern searches are left out because of section 3. A script has no access to files, the network or other programs and cannot load code. What it makes is checked as a file is. |
| A script that builds something else each time (part three) | The order of `pairs` is fixed, the random seed is fixed, and calls that show a memory address are removed. |

## 7. Files, dependencies and licences

**Part one** adds `draft.hpp`, `problems.hpp` and three sources to
`malloy_scenario`. The parser's result gains the line of each object, and
`LoadResult` the reasons a world refuses a file. The terminal app prints those
reasons, at most ten; the viewer does not show them yet. No other function changes
what it does. No dependency is added.

**Part two** adds to `apps/viewer` only. Values, checks and changes stay in the
run layer (`CLAUDE.md` rule 14).

**Part three** adds one dependency, Lua 5.5.1 (MIT), pinned by SHA-256 as the
others are, in a library of its own that no domain and not `malloy_scenario`
links. Its notice goes with any binary that contains it.

**ADRs.** ADR 0018 records the decision. ADRs 0006, 0010, 0011, 0012 and 0017
are applied and not changed. The alternatives rejected are in ADR 0018.

## 8. Tests and acceptance

Each expected answer comes from something other than the code under test.

| Subject | Oracle |
|---|---|
| The writer | The parser, which was there first: every template, random scenarios of all ten types and numbers at both ends of the range come back bit for bit |
| Rotations and slanted planes | The quaternion or the normal before and after, within 1e-15 |
| A draft from a run | The same world stepped on without the draft |
| Errors | `validate()`: a list is empty exactly when it says Ok. The wording is written by hand |
| Warnings | Starts worked out by hand, on both sides of touching, and a count over every pair. No shipped template gives one |
| Changes to a draft | Lists written by hand: springs after a node is removed, the order of the file |
| Undo | The drafts as they were |
| Saving | The file read back, a name already taken, and a folder that does not exist |
| Output | The app checks, and one for a file whose refused body must be named |
| A draft leaves a run alone (part two) | An untouched run, bit for bit |
| Every script limit, `pcall` included (part three) | Scripts that try to pass it |

Deliberate defects go into each new source. Each must fail a test, or be shown to
change nothing. `CHANGELOG.md` has the result.

**Review gate,** for each part: a clean build with warnings as errors, every
CTest test, the mutation results, and a review by someone who did not write the
change. A changed template number or report line stops it.

Part two is accepted when a person can make a scenario of each 3D type, save it,
and run the saved file in the terminal app, without a text editor. Part three is
accepted when the limits of section 6 hold on Lua 5.5.1 with MSVC, GCC and clang.

## 9. State

| Part | State |
|---|---|
| 1. Writer, drafts, undo, named errors, warnings | In the repository. No screen uses it. |
| 2. The draft screen | Not built. The window makes a scene by adding to a new one and saves a scene file. |
| 3. Scripts | In the library `malloy_script`, for a scene and not a draft (ADR 0025), and in the Script tab of the window. |
| Changing a running simulation | Approved after this report: `docs/research/live-changes/SCOPE.md`. |

Until part two lands, a body is changed by editing the file and choosing
**Reload file** (`docs/11_GUI_SPEC.md`, section 4).
