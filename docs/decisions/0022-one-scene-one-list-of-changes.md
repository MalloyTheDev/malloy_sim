# ADR 0022 - One Scene, One List Of Changes, One Undo

## Status

Accepted. The owner approved one scene for every science on 2027-01-01 (ADR 0013,
section 3), with the design this record writes down.

What is built is a scene that holds **one** science, one of the five 3D types, and its
file (`docs/14_SCENE_FILE.md`). Several sciences at once, links between them and
materials are not built. Cars (ADR 0024) and water in pipes (ADR 0026) have joined the five. Scripts are in `malloy_script` (ADR 0025). The scope report is `docs/research/scene/SCOPE.md`.

## Context

ADR 0020 gave every world calls to add, remove, replace and push things between
steps, and left three things to whoever makes the calls: a name for an object that
outlasts an index, a record of the changes, and the way back. Without one place for
them each screen, script and importer would keep its own, and there would be several
undos that do not know of each other.

ADR 0018 had given drafts an undo of their own. That was the first of those.

## Decision

**A scene is plain data.** It has a name, notes, units (ADR 0016), a science with its
settings, and a list of objects. An object is its kind and the values of its line in a
scenario file, as in a draft, with a number and a name. Nothing in a scene steps.

**Every object and every science has a lasting number, an Id.** They are given in
order and never used again, also after an undo. The highest one given is part of the
scene. A selection, a trail, a name, a change and the ends of a spring all hold Ids.
Only `Worlds` knows which index an Id has at the moment. An Id is at most 2^53 - 1, so
that it fits a `double` exactly.

**`Worlds` is a struct of concrete worlds** with a step written by hand. It has no base
class, no registry and no list that worlds join by themselves (ADR 0006). One of the
five is there for now.

**There is one way to change a run.** A change is one of six plain values (seven by now, see the note at the end): add, remove,
set a field, set a name, set a setting, push. `Worlds::apply()` is the only function
that alters a run. It judges what it is handed as a scenario file is judged: by the
parser, its limits, and the world (ADR 0018). A refused change leaves every bit as it
was and names the object, the field and the reason.

**A run is its start and the list of its changes,** each with the tick it was made at.
Running that record gives the same states to the last bit, on the same program and
platform (docs/04). `Timeline` holds the record, and nothing else changes a run.

**Going back is computing again,** from the start or from a copy kept on the way.
Nothing runs backward. Copies are kept at even distances, within a limit in bytes, and
at the ticks of the newest changes, so undoing a recent change takes no steps.

**Undo and rewind are two things.** Undo takes the last group of changes out of the
list and goes to the moment before it. Rewind moves the clock and leaves the list
alone. A change made after going back starts a new future: the later changes are
dropped. Undoing a name moves no clock, since a name alters no number.

**Changes made together are undone together,** and a group is taken whole or not at
all. Changes in a row to the same field are one group, so a drag is one step back, and
at one tick it is one entry in the list.

**`malloy_scene` is above every domain and the scenario layer.** It links them, no
library links it but those that fill a scene (ADR 0025, ADR 0027), and it knows no window. It is not in the package `malloy` (ADR 0019).

**A new science gets a place in the scene file, and no `.scn` type.** A `.scn` file
stays the start of one of the ten scenario types there are. A science that comes after
the scene, such as the car on a road, has its template (`CLAUDE.md` rule 16) in the
scene file's format. The terminal app runs scene files with their checks, so the project
stays terminal first (ADR 0002).

### What the scene file has to hold

These are settled here, because files and lists of changes outlive the code that wrote
them:

- each science is written with its own Id and name, so a file can hold several, and two
  of one kind. A changed setting already names the science by its Id;
- a science may take several steps of its own in one step of the scene, or one in
  several. Both are whole numbers, and a science that says nothing takes one in one;
- an object need not have a place in space. A spring has none now;
- a science, a kind of object, a setting or a key that the program does not know is
  refused by its name. It is never skipped, so an older version cannot save a file
  without what it did not understand. That is also what lets a later version add to a
  science what packs need (ADR 0021): its trust label, the credits of its numbers, the
  unit its time is shown in, and what it counts.

## Alternatives rejected

| Alternative | Why not |
|---|---|
| Undo by keeping the scene as it was before each change | The run would jump back to its start, or would need a saved state for every change. Contact impulses and random streams are not in a scene. |
| Running backward | The solvers lose what they used, and a contact has no inverse. |
| Undoing a change where it stands, by its opposite | A planet whose mass was wrong for ten seconds is somewhere else. Setting the mass back does not put it where it would have been. |
| Names as the lasting reference | Two objects can have the same name, and people change them. |
| An undo for each screen | The same object is shown by several. |
| A `Timeline` template over any world | A scene is the one thing that is recorded. Rule 11. |
| A `.scn` type for every new science | Two formats to extend for each, and a `.scn` file can hold neither names nor changes nor a second science. |

## Consequences

- `DraftHistory` is gone. The objects and the settings of a draft are edited as a scene
  at tick 0, and their undo is the scene's. Drafts stay for what they do: writing,
  reading back and checking.
- The name, notes and units of a scene, its timestep and its seed are not changes, so
  the undo does not cover them. A new timestep, seed or units means a new run, as elapsed
  time is the tick times `dt` (ADR 0020). A name and notes change no number, and are the
  file's to hold.
- A far undo in a long run takes as long as the steps from the nearest copy.
  `undo_near()` and `redo_near()` give a front end the way there, one step at a time.
- A record made on one platform can go another way on a second one. A change that is
  then refused is reported by `refused()` and skipped, and the run goes on.
- "Make this the new start" continues very nearly and not exactly, for the reasons in
  ADR 0018: contacts are found anew, and time and tallies start at 0.
- A scene costs nothing per step that could be measured beside the bare world.
- A second science needs a second world in `Worlds`, a line in its step, and a list in
  place of `Scene::science`. Changes and their records stay as they are. (2027-01-02: cars
  on a road are a sixth kind of science that a scene can hold, still one at a time. The list
  is not built.)

## Note, 2027-01-02 (tanks, pipes and pumps)

Water in pipes (ADR 0026) is a seventh kind of science, and brought three things:

- **A seventh change, `pour`:** so much water into a tank, or out of it. It is the push of a science
  without momentum, and like a push it is counted by the books. A new depth is a `set`, as it
  was. Two pours in a row stay two.
- **An end that is 0:** the open air, where the end of a pipe can be. No Id is 0. The ends of a spring
  still have to be objects.
- **An object whose place is for the picture alone.** A tank has a height and no place in its
  world, so its `px py` is kept beside the world. Setting it is a change like any other, and no
  number of the run depends on it.

`Worlds::lifting()` lists the changes that lift a tank with the open ends of its pipes, and
`Worlds::stuck()` says at which junction a step failed.

## Addition, 2027-01-02: recipes

People will build things with node graphs, and a graph has to be kept with what it built. So
a scene holds recipes. A recipe is a kind, a name and a text that `malloy_scene` does not look
into, and an object says which recipe built it and under what name. A library above works out
the changes that a text comes to. They go through `Timeline::change()` like any others, in one
group with an eighth change, `Build`, which alters no world and records the text that was
built from. The recipe can be removed, and its objects and their origins stay.

A recipe as it is being edited is a drawing and not an event of the run. So going back leaves
it alone, and an edit made after going back drops no later change. A build is an event, at a
tick. Both are undone in one order, the one they were made in, since a person has one Undo.
Edits are kept within 64 MB, the oldest are forgotten first, and the file has only the text
as it stands. The texts of a scene and its builds have a limit together, which the timeline
holds to as well, so that a run that could be made can be saved.

## Note of 2027-01-02: changes to a model do not follow the clock

The owner approved models made by hand that day (ADR 0028), with one exception to the rules
above. A hand step on a model and a changed modifier are on the same list and the same undo, and
they alter no number of the run. So going back in time does not hide them, and a change made
after going back does not drop them. They are kept in the order they were made, and undoing one
moves no clock.

Only **Use in world** follows the clock. It is a change with a tick, it names the mesh by a hash
of its content, and it goes through `Rigid3DWorld::replace`. When it is dropped, the older shape
is back in the run and the model keeps its newest one. None of this is built in the scene yet.
