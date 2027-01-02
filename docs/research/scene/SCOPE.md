# Scope report: one scene

Written 2027-01-01 against `main` at `a3df09e`, and brought up to `2c883c1`. `CLAUDE.md` and ADR 0013, section 4,
ask for this report before a milestone. It is step 2 of the order of work in `docs/07`.
No integrator, solver, force or tolerance changes, so the parts about a continuous
model do not apply; what must not change takes their place.

Evidence is marked **run** (run locally), **read** (in this repository), **reported**
or **inferred**.

## 1. Need and consumer

The owner described the app on 2027-01-01 as one running world that people build in,
with a world view and a lab view of the same thing, for every science. The worlds can
be changed while they run (ADR 0020), and nothing yet records a change, names an object
for longer than an index lasts, or goes back.

- **The screens** of the app select an object, change it, undo that, and show its name.
- **Scripts, importers and nodes** make objects, and their changes have to end up in
  the same list as those made by hand.
- **The next sciences** need one set of units, and one place where a change is made.

## 2. Scope

The step comes in parts, each reviewed and put on `main` by itself.

**Part A: a scene with one science.** A new library, `malloy_scene`: objects and the
science with lasting numbers and names, units (ADR 0016), one list of changes, going
back, and one undo. It works for the five 3D types. `DraftHistory` is removed, since
this undo replaces it.

**Part B: the scene file.** A scene, its names and the changes of its run, saved and
opened again. The terminal app runs such a file, with its checks.

**Out of scope, with the reason:**

| Left out | Why |
|---|---|
| Several sciences in one scene, and links | The second science is the car (step 4). What a file and a change need for it is settled in ADR 0022. |
| Materials | `docs/07` names them in step 2. A material sets the friction and bounce of one object, and `malloy_rigid` has one of each for the whole world. They need that first, with its own scope report. |
| Where an object came from: a script, a recipe or an import | There is none yet. It comes with the scripts, as a part of a change that they fill in. |
| 2D scenes | The app shows 3D (ADR 0009, ADR 0012). The 2D types stay `.scn` files. |
| Several places in one scene, each with its own origin | One place and one clock for now (ADR 0013). An Id does not say which world an object is in, so nothing here stands in the way. |
| Screens | They are built over this library. |
| A steady force on one body | Step 8 (`CLAUDE.md` rule 5). |

**Does a new science get a `.scn` type?** No, only a place in the scene file. ADR 0022
has the reasons. Its template is a scene file, which the terminal app runs.

## 3. Evidence

| Fact | Where | Class |
|---|---|---|
| A copy of a world steps on to the same bits, so a kept copy is a place to go back to | every world is a value type with no shared state; the run tests | read, run |
| The same changes at the same ticks give the same run | ADR 0020 and its tests | read |
| A trial with five sciences, 8 objects and 6 changes repeated 800 steps to the last bit, and undid each change | a trial outside the repository | reported |
| Setting a value back is not undoing it | follows from any force that depends on the state | inferred |
| The Coulomb constant that CODATA gives, 8.9875517862e9, is 1 / (4 pi e0) with its e0 | worked out in double precision: 8.98755178617e9 | run |

## 4. How it is built

Five files, each over the one before:

| File | What is in it |
|---|---|
| `scene.hpp` | `Scene`, `Science`, `Thing`, names, where a scene starts, `problems()` and `warnings()`, constants |
| `change.hpp` | The six changes, as plain data |
| `worlds.hpp` | `Worlds`: the concrete world, which Id sits where, `step()`, `apply()`, reading an object |
| `timeline.hpp` | `Timeline`: the record, going back, groups, undo and redo |
| `file.hpp` | The scene file: writing, reading with limits, prints, and checks |

**One judge.** A scene is checked by turning it into a draft, writing that as scenario
text, and giving it to the parser and the world, as ADR 0018 does. A change to one
object is read by the parser's own code for a line of a file (`read_object()`), then
checked against the limits on the work of a step, then handed to the world.

**Setting one field keeps the others to the bit.** Writing a body as text and reading it
back can move the last place of an orientation. So the new object is read twice, from
the values before and after, and only what differs between the two is taken over.

**A turn is set whole.** A world holds a turn as a quaternion. That has no axis while the
body is not turned, and -0.1 about one axis is 0.1 about the opposite one. An angle set
by itself would turn the other way each time it passed zero. So the change `"turn"` takes
the axis and the angle together, and either alone is refused.

**The shape of a body is remembered.** A box and a body with typed moments of inertia
are the same to a world. `Worlds` keeps which it was, so that a new mass computes the
moments of the first and leaves those of the second.

**The file is the record, as text.** One statement is one line, and the lines of an
object hold the values of its line in a scenario file. The settings are read through
`with_settings()`, by the rules the boxes of a screen go by. A file is opened before it
is saved, so nothing is saved that could not be opened. `docs/14_SCENE_FILE.md` has
the format, and what was left out of it.

**Prints instead of a promise.** The same program repeats a run to the last bit, and no
other one is promised to (docs/04). So a file holds up to 16 numbers of 64 bits, each
worked out from where everything is and how it moves at one step, and a run that comes to
another one says so.

**What is kept for going back:** at most 64 copies at even distances, whose spacing
doubles as a run grows, and at most 16 at the newest changes, each within 256 MB. Two of
the first and four of the second are kept however large a run is.

## 5. What must not change

- Every state, report line and template result, bit for bit.
- What the parser accepts and refuses, and the `.scn` format.
- The domain libraries and the package `malloy`.
- A run through a `Timeline` with no changes gives what the bare world gives.

## 6. Risks

| Risk | How it is handled |
|---|---|
| A second way to alter a run | `Timeline` hands out its worlds for reading only, and `Worlds::apply()` is the one function that alters one. |
| A scene that is accepted and a change that is refused for the same thing, or the other way round | Random changes are made both ways and compared. |
| Going back gives something else than the first time | Random runs are compared with a plain replay, every number, after every act. |
| An Id given twice | The highest one given is in the scene and never goes down, and every problem of that kind is refused by name. |
| A long drag fills the list | Values set at one tick take the place of the one before. |
| Memory | The limits above, in bytes, and the size of a copy is tested against what it holds. |

## 7. Tests and acceptance

`malloy_scene_tests` asks the same of all five sciences wherever it can:

- a scene made from each 3D template runs to the same bits as the template, and comes
  back as the same draft;
- every field of every kind of object, and every setting, is changed in a run, and only
  that changes;
- a refusal leaves every bit, and names the object, the field and the reason;
- after hundreds of random changes the objects are still the ones they were;
- a run with every kind of change gives the same states after going to any tick in any
  order, with little or much kept, and when its record is run again;
- undo, redo, groups, drags, names, and a new future after going back.

Accepted when these pass with MSVC, GCC and clang, under the sanitizers and with the
checked standard library, the mutations in `CHANGELOG.md` are caught or shown to change
nothing, and somebody who did not write the change has reviewed it.

## 8. State

| Part | State |
|---|---|
| A. A scene with one science | In the repository. The viewer runs on it. |
| B. The scene file | In the repository. The terminal app runs scene files. |
