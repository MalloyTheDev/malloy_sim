# ADR 0018 - Scenarios Are Made As Drafts, And Run Only As Files

## Status

Accepted. The owner approved this design on 2027-01-01: editable fields with
Save first, then Lua scripts, the `.scn` format unchanged, and new wording in
the documents that had ruled out an editor and scripting.

The library part is in the build: the writer, drafts, named errors and warnings. The scripts are in the library `malloy_script` (ADR 0025). The draft screen is not built. The scope report is
`docs/research/scenario-making/SCOPE.md`.

**Changing a simulation while it runs is not part of this decision.** It was
proposed as a third step. The owner approved it later the same day, and it has a
scope report and a record of its own (ADR 0020).

**Amended on 2027-01-01,** when the owner approved the scene (ADR 0013, section 3),
in three places, each marked below: the file format, undo, and who may change a
world.

## Context

People should be able to make a scenario inside the app: most of them in fields
they can edit, advanced users with a script. Until now a scenario could only be
written in a text editor, and the repository could not write one at all.

Constraints that were already decided:

- a scenario file is the one untrusted input, and the parser holds its limits
  (`scenario.hpp`);
- semantic rules live in one place, each world's `validate()` (docs/04);
- each domain has its own concrete world, with no base class and no variant of
  worlds (ADR 0006);
- what a front end needs that is not presentation lives in libraries
  (`CLAUDE.md` rule 14);
- a world's bodies are not its whole state: the contact solver's impulses and the
  random stream belong to it too (ADRs 0010 and 0011).

`validate()` answers with a category. For a person fixing a scenario, "invalid
state" is not enough (#71).

## Decision

**A draft is the values of a scenario file.** It has the type, the settings of
the whole scenario, a name, notes, and for each object its kind and the numbers of
its line. It is plain data. It is not a world, and nothing steps it.

**A draft runs only by being written and read back.** It is written as scenario
text, that text goes through `parse_scenario()`, and the world is asked to
`validate()`. So what runs is what Save writes, and a draft meets the limits a
file meets, in the same code.

**Where it lives.** The writer, drafts, problems and warnings are in
`malloy_scenario`, as plain functions with a switch over the type. They need no
window. A front end shows the fields and passes on what was typed. (Amended: drafts
had an undo of their own here. A draft is changed as a scene, and the scene has the one
undo, ADR 0022.)

**The format is unchanged.** (Amended: a scene has a file of its own, ADR 0022. A `.scn`
file stays what it is, the start of one science.) A saved scenario is an ordinary `.scn` file. A draft
taken from a run has that moment's positions, velocities, orientations and
spins, and the random stream carried on, and it starts again at tick 0. What the
contact solver remembers is not in it, and it is never called an exact
continuation.

**Errors and warnings.** `problems()` names the object and the value. It holds no
limits: it asks the domain's own `is_valid()` about one value at a time.
`warnings()` lists starts that a 3D world accepts but that are probably mistakes,
such as overlapping boxes, and never stops a run.

**Scripts only build a draft.** (Amended by ADR 0025: a script makes objects for a scene,
and leaves its settings alone.) A script sets values and places objects. It is
never called during a step, defines no force or law, and does not control the
interface. Its result is checked as any draft is.

- The language is Lua 5.5.1, under the MIT license, pinned by SHA-256.
- It goes into a library of its own. No domain links it, and neither does
  `malloy_scenario`, so a project that uses the physics does not get Lua with it.
- A script is saved as its own `.lua` file, beside the scenario and never inside
  it.
- It runs only when the user asks, with limits on instructions and memory,
  and with no access to files, the network or other programs.

**No world is edited by a draft.** (Amended: this said that no world is edited at
all.) A world is changed only through its own calls, between two steps (ADR 0020).
In the app only the scene makes those calls, from its list of changes (ADR 0022). The
viewer hands its changes to the scene, and reads worlds only between steps (ADR 0012).

## Rejected alternatives

- **Editing a `Scenario` struct.** It holds what the parser made: a unit
  quaternion where a person typed an axis and an angle, a computed inertia where
  they typed a box. Every edit would have to be turned back, and the struct can
  hold things no file can, so what ran could differ from what was saved.
- **Editing a world.** It would need new calls on ten worlds, each with rules for
  remembered contact impulses, springs and order. A run would then repeat only if
  the same changes came at the same ticks. That is the third step, and not
  approved. (Approved later the same day, ADR 0020.)
- **A second validator for drafts.** Two sets of limits drift apart. The one that
  decides has to be the one a file meets.
- **A save-state format,** with time, tallies and contact impulses, to continue a
  run exactly. It would be a second file format, tied to the solver's internals,
  for bodies in contact that continue very nearly the same without it.
- **Loops and formulas in `.scn`.** The format would become a language that this
  project has to design, test and document for good, and every reader of a
  scenario file would have to run it.
- **Luau.** The strong second choice, built for untrusted code. It is a larger C++
  dependency, and scripts that only build a start need less.
- **Python.** A full interpreter would have to ship with the app, and it is hard
  to lock down.
- **C++ compiled on the spot.** It needs a compiler on every user's computer, and
  someone else's code could do anything to that computer.

## Consequences

- **The documents say something new.** A general-purpose editor, plugins and
  scripts that compute physics stay rejected. Making scenarios in the app is part
  of the simulator. `README.md`, `CLAUDE.md`, docs/08, docs/09 and docs/11 have
  the new wording.
- **The writer must follow the format.** A new key needs a reader and a writer,
  and a template that uses it fails the round-trip test until it has both.
- **Some text is lost.** A file that is opened as a draft and saved keeps the name
  and the notes at its top, but no other comments, no `# check` lines, and not
  its `lattice` line, which becomes its particles.
- **Rotations can change in the last places.** A file holds an axis and an angle
  and a world holds a quaternion. In 1,000,000 random orientations no component
  changed by more than 4.44e-16.
- **Every check costs a write and a parse.** For 100,000 bodies that is about 0.4
  s, so a screen checks when the user pauses or leaves a field, not for every key.
- **The libraries can now write a file.** `save_text()` is the only function that
  does, at the path it is given.
- **One more dependency when scripts land,** with its notice in any binary that
  contains it. The physics libraries and the build without scripts do not change.
- **A failed step still reports a category.** `step()` is unchanged, and naming
  what went wrong in the middle of a run is not part of this.
