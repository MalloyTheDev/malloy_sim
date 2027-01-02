# ADR 0028 - Models Are Made By Hand, And Weighed While They Are Made

## Status

Accepted. The owner approved the design on 2027-01-02. It is step 7b of the order of work
(`docs/07_POST_M5_ROADMAP.md`, ADR 0013), right after step 7.

What is built is the library, `malloy_model`, with its tests. **Not built:** the Model tab or
any other screen, the scene's part (the change, the saved mesh, the recipe), the nodes, and the
tools listed under "Later" in the scope report. The scope report is
`docs/research/model/SCOPE.md`.

## Context

The owner asked for a place in the app where a person makes a model by hand and puts modifiers
on it. The worlds so far hold balls and boxes. A ship, a tool or a car body has another
shape, and how it turns and falls depends on where its mass is.

The repository can already work out mass, balance point and turning inertia of a closed
triangle mesh (`rigid::SolidMesh`, M27). It had no way to make such a mesh, and that function
does not look for faces that go through each other. It gives a mass for those too, and the mass
is wrong.

Two rules stood in the way. ADR 0022 drops every later change when somebody goes back in a
run and changes something, and that would delete modeling. And `CLAUDE.md` rules out an editor
for anything that a scene file cannot hold.

## Decision

**A tab between Build and Nodes.** In it a person shapes points, edges and faces by hand,
stacks modifiers on the shape, sees its real mass the whole time, and puts it in the running
world with **Use in world**. Each modifier is also a node. The stack and the chain of nodes are
two pictures of one stored thing, the recipe.

**The library knows shapes and nothing else.** `malloy_model` links `malloy_math` and
`malloy_rigid`, which has the mass properties. It has no world and no step, and it is not a
domain (ADR 0006). It knows no scene, window or file. It is not in the package `malloy` (ADR 0019).

**A mesh is points, edges and faces with lasting numbers.** A face has any number of corners. An
edge has one face on each side, or is open. An edge with three faces cannot be made. A number is
never used again, and everything is walked in the order of the numbers. So the same steps on
the same start give the same mesh, on the same program and platform.

**A hand tool is a small record with typed numbers,** such as "pull faces 12 and 13 out by
0.200". A drag is one record, written when the mouse is let go.

**A step that is refused changes nothing.** It gives one sentence that says why.

**An old step can get another size, and only a size.** It is refused when a step then makes
other points, edges or faces than before, because later steps name them.

**A modifier follows a rule or a mark, and never a number.** The five are Mirror, Round edges,
Hollow, Repeat and Smooth. Each makes a new mesh from the one before it, and the mesh made by
hand stays as it is. Marks sit on edges and faces and go along when one is split. To work by hand
on what a modifier made, the stack is frozen up to there.

**The mass is known, or it is not.** It is not known while the surface is open, goes through
itself, is inside out, or has a piece inside another piece. Then the reason is shown and no
number, and never the last good one. Whoever weighs hands in the densities. When one that is
needed is missing or bad, the mass is not known either.

**A solid has one material. A hollow shape can have one for each face.** Paint on the face of a
solid is its look and weighs nothing. Hollow gives the wall a thickness, and each face then
owns the piece of wall behind it.

**The mass is that of the flat faces that are shown.** It is not the mass of the round thing that
they stand for, and the app says how far apart the two are.

### Time, and the one undo

ADR 0022 stands, with one exception for models.

**A model change is a hand step or a changed modifier.** It goes on the scene's one list of
changes and its one undo, as everything else does. But it alters no number of the run. So:

- going back in time does not hide it, and a change made after going back does not drop it;
- model changes are kept in the order they were made;
- undoing one moves no clock.

**Only Use in world follows the clock.** It is a change with a tick. It names the mesh by a hash
of its content and goes through `Rigid3DWorld::replace`. When it is dropped, by going back and
starting a new future, the older shape is back in the run. The model keeps its newest shape.

### What has to be stored

Settled here, because files outlive the code that wrote them. The form of the file is settled
with the tab.

- **The mesh made by hand is the truth,** with its numbers and marks. The steps are its history.
  The same steps may give another mesh on another computer, and a later version of a tool may
  number faces another way, so that "pull faces 12 and 13" would pull the wrong ones with no
  error.
- **Each modifier with the version of its rule.**
- **At each Use in world,** the mass, the balance point, the turning inertia and a hash of the
  result. So a run can be repeated, and a result that comes out otherwise is noticed.
- **Triangles are not stored.** They are worked out again, by one fixed rule for how a face is
  split.

### What the app may edit

`CLAUDE.md` says that MalloySim will never be a general-purpose editor, and that the app makes
only what a scene file can hold. **That now includes the models a scene holds.** Sculpting,
rigging, unwrapping and painting textures, and cleaning up scans stay outside. Models that need
them are made elsewhere and imported.

### Cutting one shape with another

The owner approved **Manifold** (Apache 2.0, about 28,000 lines) for it, kept to one exact
version. It comes with step 14. Nothing of it is in the repository now, and adding it gets its
own scope report. It accepts a mesh whose faces go through each other and then gives a wrong
volume, so our own check has to come first.

## Alternatives rejected

| Alternative | Why not |
|---|---|
| A second list of changes and an undo for the tab | ADR 0022: several undos do not know of each other. |
| Model changes that follow the clock, like all others | Going back three seconds to look at something, and then pushing a box, would delete all the modeling done since then. |
| Storing only the steps | The result may differ on another computer, and a new version of one tool would break old files without an error. |
| A whole copy of the mesh for each undo | 2.8 GB for 1,000 small moves on 18,688 faces. The same moves as steps take 34 kB. |
| Modifiers that name faces by number | The numbers change when the base does, and the rounding moves to another edge. |
| Showing the last good mass while the surface is open | A person would take it for the mass of what is on the screen. |
| Triangles alone in place of faces with many corners | A ring cut has nothing to follow, and a flat wall becomes many faces to pick. |
| The mesher of the shape nodes for cutting holes | A 120 mm hole in a bar came out 0.011 % off with a million triangles. Manifold was 0.0011 % off with 1,040, and kept the edges sharp. |
| A table of materials in the library | Whoever weighs has the materials. In the app that is the scene. |
| Waiting for step 14 | Modeling by hand needs neither shape nodes nor a cutter. |

## Consequences

Numbers are from the trial that came before the library (the scope report, section 9).

- **The mass can follow a drag, but not in every picture.** Checking and weighing a shuttle of
  4,268 faces took 131 ms.
- **A wall is not equally thick everywhere.** At corners where many faces meet no single inner
  point is at the right distance from all. With a 4 mm wall, 91 % of the inside was within a
  tenth, and the rest ran from 2.3 to 7.1 mm. The library measures the real wall, and a screen
  has to show it.
- **Flat-sided shapes weigh less than round ones.** A cylinder with 32 sides is 0.64 % light, with
  64 sides 0.16 %.
- **Smooth takes mass away.** A cube goes to about a third of its volume.
- **The order of modifiers matters.** Hollow before Round edges is refused on the shuttle, because
  the rim of the wall is too short.
- **A model touches as one box until step 12,** because that is what a body can hold. The box of the
  shuttle was 73.4 m3 around a shape of 12.3 m3. The app has to draw that box.
- **Step 14 waits for step 7b.** Its shape nodes read the same mesh.
- **The list of changes gets a second kind of order.** Model changes are in the order they were
  made, and the others also have a tick. The scene's part has to settle how a file holds both.

## Related

- ADR 0006: a library that is not a domain adds no world and no base class.
- ADR 0007: mass properties are made once, and the body stores three moments and a turn.
- ADR 0020: how a running world is changed, `replace` among them.
- ADR 0022: one list of changes and one undo. It has a note on this record.
