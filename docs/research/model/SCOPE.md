# Scope report: models made by hand (step 7b)

Written 2027-01-02 against `main` at `99daeae`, as ADR 0013, section 4, asks before any code. The
owner approved it the same day, with ADR 0028.

**Where it stands.** The library of section 3 is in, with its tests. Only `malloy_gltf` uses it yet,
to weigh models from other programs (ADR 0030). The
Model tab, the scene's part and the nodes are **not built**. The tab comes after step 7. The library
needs nothing from step 7, so it came first.

Evidence is marked **run** (measured), **read** (in this repository or in a source that was
opened), **worked out** (on paper), **guess**, or **inferred**.

The design was first tried outside the repository, against `af18fd9`. Numbers marked **run** are
from that trial, with GCC 13 on Linux, and not from the library. Where the library differs, its
headers and its tests are the word.

## 1. Need and consumer

The owner asked on 2027-01-01 for "a model area to make handcrafted models like blender", with
modifiers. That sentence is where the wish comes from. Nothing was taken from that program, and
its source was not opened. The consumers are:

- **A person in the app** who shapes a ship, a tool or a car body, sees what it weighs while
  shaping, and drops it into a running world.
- **The shape nodes of step 14,** which read and give the same kind of mesh.
- **Imported models,** which arrive as loose triangles and need faces that a hand can work with.

What an ordinary modeling program does not have to give is a mass that can be believed. That is the
point here. A box of 5 by 2 by 1.2 m is 32,400 kg of solid aluminum and 396 kg with a 4 mm wall
(**worked out**).

## 2. Scope

**In the library, built now**

- A mesh that can be edited, with lasting numbers.
- The hand tools, as small records.
- Five modifiers: Mirror, Round edges, Hollow, Repeat, Smooth.
- Triangles of a mesh, what is wrong with it, what it weighs, and how even its wall is.
- Loose faces into a mesh, and flat triangles merged into faces.

**In step 7b, not built:** the Model tab, the modifiers as nodes, and the scene's part (sections
7 and 8).

**Later, not built**

| Left out | When, or why |
|---|---|
| Freeze: turn the stack up to a modifier into a mesh for the hand | With the tab. The library has what it needs |
| Knife, sliding an edge, folds that are half sharp, rounding edges by different widths | Not tried yet. None is needed for the first tab |
| Cutting one shape with another | Step 14, with Manifold (section 5) |
| Simplify | Step 14 |
| Make one solid: a closed surface around a broken model | Step 14. It needs the mesher of the shape nodes |
| Touching as anything but one box | Step 12 |

**Out of scope**

| Left out | Why |
|---|---|
| Sculpting, rigging, unwrapping and painting textures, cleaning up scans | ADR 0028. Such models are made elsewhere and imported |
| An undo or a history class in the library | The scene has the one list of changes (ADR 0022) |
| A table of materials | Whoever weighs hands in the densities |
| Density that changes inside a part | Nobody asked for it. See the patents in section 6 |
| A new outside library | The library is our own code from papers |

## 3. The library

Namespace `malloy::model`. It links `malloy_math` and `malloy_rigid`, and only `malloy_gltf` links it. The
headers are the word on the interface. This is the outline.

| Header | Holds |
|---|---|
| `mesh.hpp` | `Id`, `Point`, `Half`, `Face`, `Mark` with `RoundMark`, `Mesh`, `Box` and `bounds()` |
| `steps.hpp` | `Tool`, `Step`, `tool_name()`, `apply()`, `replay()` with `Replayed`, `check_new_size()` |
| `modifiers.hpp` | `Rule`, `Modifier`, `Made`, `apply()`, `evaluate()` |
| `check.hpp` | `Triangles`, `triangulate()`, `Steps`, `Tree`, `Trouble`, `look_for_trouble()`, `Weight`, `weigh()`, `Wall`, `wall_of()` |
| `tidy.hpp` | `Loose`, `to_loose()`, `Tidied`, `tidy()`, `merge_flat()` |
| `model.hpp` | includes them all |

**The mesh.** An edge is two half-edges that run in opposite directions, each on the face to its
left. So an edge knows both of its faces, and a walk around a point takes a few steps. A face has any
number of corners. Lists only grow while a mesh is edited, so a number is never used again. An edge
has one face on a side at most, and a face that would break that is refused.

**The steps.** A `Step` is a tool, the points, edges or faces it is for, and its numbers. `apply()`
gives back an empty text when it is done. Otherwise it gives one sentence, and the mesh has not
changed. The tools start a box, a cylinder or a ball; move, turn and size; pull out, inset, cut a
ring, cut at a plane, round an edge; join, bridge, delete and fill; paint a face and mark an edge;
and set the distance between two parallel faces. `replay()` does a list of them again from a start.
`check_new_size()` says whether an old step can have other numbers. It can, when every step then
still makes the same points, edges and faces in the same places of the lists.

**The modifiers.** `evaluate()` takes the mesh made by hand and a list, and does the first one
first, without those that are switched off. When one fails, the later ones do not run, and the problem
names it. The mesh is then a good one, but an earlier one, so `ok()` is asked before it is used.

| Modifier | What it does | What to know |
|---|---|---|
| Mirror | Cuts at a plane, keeps one side, drops what lies on the plane and joins the two halves | No wall is left inside. Points on the plane are at exactly 0. Refused where the halves would meet only along an edge |
| Round edges | Gives edges a strip that follows a circle, by angle or by mark | Refused where it does not fit |
| Hollow | Gives the shape a wall, inward | The wall is not equally thick everywhere. Refused where two walls have no room. An open edge gets a rim, so a tub stays a tub. Put it last: a wall of several materials that a later modifier changes has no known mass |
| Repeat | Copies in a row | Each copy is a piece of its own |
| Smooth | Rounds the whole shape | Takes mass away, and every round changes it |

Round edges goes before Hollow. Then the outside and the inside are rounded together and the wall
stays even there (**worked out**).

**Limits.** A step, a modifier and an import are refused when they would go past 4 million faces or 12
million edges, with what was deleted counted too, since its numbers stay taken. A typed number is at
most 1e9. Single tools have limits of their own, which the headers name.

**Small and large models.** What counts as on a plane is a billionth of the model's own size, so a shape
is made the same way at a billionth of a meter and at a hundred million. A wall thinner than a
millionth of the model is refused, since the check could not tell it from the surface.

**The check.** `look_for_trouble()` lists open edges, pairs of faces that go through each other,
faces that are inside out, pieces inside other pieces (also where their sides lie in one plane),
faces that go through themselves, walls hidden inside, pieces too fine to be asked about, and faces that are far from flat. `weigh()`
takes that list, the densities and the main material. The mass is known when there are no open edges,
no crossings, no face through itself, nothing inside out, no piece inside another and none too fine. It is not known either
when a density that is needed is missing or bad. Then `Weight` gives the reason. Two boxes that only
touch are fine, also when rounding pushes them into each other: what crosses by less than a million
millionth of its size is taken as touching, and then asked about from both sides. Each piece is judged
by its own size, so a far one hides nothing about the others.

**How a face is split.** A face with four corners or more need not be flat, and where it is folded
changes the volume. Pulling one corner of a 1 by 1 m face by 10 mm makes a difference of 1.7
liters between the two folds (**worked out**). So there is one fixed rule, and drawing, weighing and
touching use the same triangles. A turned model keeps its folds. In 2 of 11,919 random models,
both hollow, the mass still moved, by 2 parts in 100,000 at most (**run**, in the library).

**Mass by material.** A solid is of its main material. Behind each face of a hollow shape is a block of
wall with that face's material. The blocks share their sides, cut along the same diagonals, so they
leave no gap. They fill the wall exactly unless a part of one is turned over, as when the inside is
turned by itself. Where such parts could change the mass by more than a thousandth, or the blocks don't
add up to the whole, it is not known.
Each is a `rigid::SolidMesh`, and `rigid::combine()` adds them up.

**Tidying.** A file gives triangles that share no points. `tidy()` joins points at the same place,
drops faces without an area, and turns faces so that neighbors agree. It takes each piece for a
solid, so a file with a hollow inside of its own is read without the turning. Where three or more
faces meet at an edge, they get points of their own. `merge_flat()` makes one face of triangles that lie in one
plane.

## 4. Methods and papers

The code is our own work from these. No code was copied or ported, and no GPL source was opened.
Each method names its paper in a comment.

| Subject | Source | What is used |
|---|---|---|
| Edges that know their faces | Baumgart, "A Polyhedron Representation for Computer Vision", 1975, https://www.cs.jhu.edu/~misha/Fall25/Readings/Baumgart75.pdf ; Botsch, Steinberg, Bischoff and Kobbelt, "OpenMesh", 2002, https://cg.cs.tu-dortmund.de/publications/2002-openmesh.pdf ; Mantyla, "An Introduction to Solid Modeling", 1988, chapter 10 (a book, not opened for this report) | The half-edge, for faces with any number of corners |
| A model as a list of small steps | Mantyla, "An inversion algorithm for geometric models", https://history.siggraph.org/?p=106342 (abstract) | Any closed model can be made by such steps |
| Numbers that break | Capoyleas, Chen and Hoffmann, 1996, https://www.cs.purdue.edu/cgvlab/www/resources/papers/Capoyleas-Computer_aided_design-1996-Generic_naming_in_generative.pdf ; Lequette, 1997, https://link.springer.com/content/pdf/10.1007/978-0-387-35187-2_34.pdf | Why modifiers follow rules and marks, and why only sizes of old steps can change |
| Smooth | Catmull and Clark, Computer-Aided Design 10(6), 1978, https://people.eecs.berkeley.edu/~sequin/CS284/PAPERS/CatmullClark_SDSurf_old.pdf | The rule for new points |
| Edges that stay sharp | DeRose, Kass and Truong, SIGGRAPH 1998. That paper was not opened. The rule was read in the OpenSubdiv documentation, https://github.com/PixarAnimationStudios/OpenSubdiv/blob/v3_8_0/documentation/subdivision_surfaces.rst | The sharp rule on marked edges |
| Volume under Smooth | Hakenberg and Reif, "On the Volume of Sets Bounded by Refinable Functions", 2014, https://www.mathematik.tu-darmstadt.de/media/mathematik/forschung/preprint/preprints/2695.pdf | A number to test against |
| Walls | Liu and Wang, "On Vertex Offsets of Polyhedral Surfaces", https://www.microsoft.com/en-us/research/?p=344375 (abstract) ; Cao and others, 2024, https://arxiv.org/html/2412.15564v1 | An even wall is often impossible. The methods that guarantee one take minutes to hours |
| Mass of a closed mesh | Mirtich, Journal of Graphics Tools 1(2), 1996, https://people.eecs.berkeley.edu/~jfc/mirtich/massProps.html | In `malloy_rigid` since M27 |
| Faces that go through each other | Devillers and Guigue, INRIA RR-4488, 2002, https://core.ac.uk/download/50452667.pdf ; Moller, "A Fast Triangle-Triangle Intersection Test", 1997, https://cs277.stanford.edu/resources/papers/Moller1997b.pdf | Decide by signs, and not by a distance picked by hand |
| Exact signs | Shewchuk, "Adaptive Precision Floating-Point Arithmetic and Fast Robust Geometric Predicates", Discrete and Computational Geometry 18, 1997, pp. 305-363, https://www.cs.cmu.edu/~quake/robust.html | Plain numbers first, and exact ones when the result is smaller than its own rounding |
| Inside and outside | Jacobson, Kavan and Sorkine-Hornung, 2013, https://users.cs.utah.edu/~ladislav/jacobson13robust/jacobson13robust.pdf | How often a surface goes round a point: 1 inside, 0 outside, 2 where a shape overlaps itself |
| Closing a hole | Liepa, 2003, https://diglib.eg.org/items/bd5c3658-4de6-4336-a7bd-0baf4f5618ac/full (abstract) | Only its first part: one face with many corners |

**The bound of the plain sum** (worked out for this library, and checked with exact fractions). With
e = 2^-53, a difference, a product and a sum are each off by at most e of what comes out. Following
`az (bx cy - cx by) + bz (cx ay - ax cy) + cz (ax by - bx ay)` in this order, the sum is off by at
most (7 + 53 e) e times the same sum with every term made positive, and the next double above that is
(7 + 56 e) e. A larger result has the right sign. Any other is worked out again in full, from sums of
doubles that lose nothing. That is exact for coordinates that are 0 or from 1e-70 to 1e70 in size, and
a model has none above 1e9. The paper of 1997 could not be opened for this report. The shorter one of
1996 was.

## 5. The cutter that is approved for step 14

Manifold, https://github.com/elalish/manifold , Apache 2.0, about 28,000 lines, tried at 4.0.0. The
owner approved it on 2027-01-02. It is not in the repository.

| Tried | Result |
|---|---|
| A 120 mm hole in a 400 by 300 by 50 mm bar, 256 sides | 0.0011 % off in volume, edges kept sharp, 1,040 triangles, 2 ms (**run**) |
| The same with the mesher of the shape nodes, 256 cells | 0.011 % off, edges off by up to 0.7 mm, 1,003,696 triangles, 1.2 s (**run**) |
| An open mesh | Refused (**run**) |
| A mesh whose faces go through each other | Accepted without an error, with a volume that is wrong (**run**) |

So `look_for_trouble()` has to come before it. Its results changed between versions (**read**), so it is
kept to one exact version, as raylib is.

## 6. Patents

This is not legal advice. The status is the one that Google Patents shows, which it calls an
assumption.

- **Edges that stay partly sharp:** US6222553 and US6037949, listed as expired in 2017, and US6760022,
  listed as expired in 2022.
- **Active:** US11373369 covers a beveled mesh made for a flat outline from its straight skeleton, as
  for beveled letters. Round edges works on edges of a solid and does no such thing. Do not build
  beveled text from an outline that way.
- **Not checked, so taken as active:** US10783708, mass of a body whose density varies inside, by
  splitting tetrahedra. One density for each material is something else. Look again before density
  may vary inside a part.
- Nobody searched for patents on cutting, hollowing or mirroring. The papers that were read name none.

## 7. In the scene (not built)

ADR 0028 settles the rules. In short:

- **A model change** (a hand step, a changed modifier) is on the one list of changes and the one undo.
  Going back in time does not hide or drop it, and undoing one moves no clock.
- **Use in world** is a change with a tick. It names the mesh by a hash of its content and goes
  through `Rigid3DWorld::replace`. Dropped, it gives the run its older shape back, and the model
  keeps its newest one.
- **Stored:** the mesh made by hand, its steps as history, each modifier with its version, and at each
  Use in world the mass, the balance point, the turning inertia and a hash of the result.
- **A new balance point moves the body's place,** because a body's place is its balance point. Use in world
  has to put it so that a corner nobody touched stays where it is and keeps its speed.
- **A step takes about 40 bytes** in the trial's own form: 45 steps were 1.7 kB, and one whole copy
  26 kB (**run**). Copies in memory every so many steps keep an undo short.

## 8. On the screen (not built)

- A tab between Build and Nodes: tools at the left, the shape in the middle, its numbers and its
  stack of modifiers at the right. The world goes on behind it.
- **Always in sight:** closed or not, the mass or why it is not known, the balance point, and the
  numbers of points and faces.
- A size can be typed after the drag, and it changes that same step.
- A model has no scale of its own. Size changes the points, in meters.
- Smooth shows how much mass it takes away. Hollow shows the thinnest and the thickest wall.
- A cylinder says how much lighter it is than a round one.
- Trouble is marked on the shape, with a button that goes to the place.
- The box that the body touches with is drawn until step 12.

## 9. What the trial measured

All of this is **run**, in the trial and not in the library. The library was then run beside the trial
on 2,400 random models: every mesh was the same to the last bit, and no model changed between a
known and an unknown mass.

**Known answers.** Pulled, tapered, inset, cut, flattened, rounded, mirrored, repeated and hollowed shapes
with a formula for their volume, two materials in one wall among them: within 1e-10 of the
formula or closer. A cube under Smooth goes to 0.32764 of its volume after 6 rounds, on its way
to 0.32755. It keeps 0.438 after one and 0.351 after two.

**Flat sides against round.**

| Shape | Lighter than round |
|---|---|
| Cylinder, 32 sides | 0.64 % |
| Cylinder, 64 sides | 0.16 % |
| Ball, 32 | 1.6 % |

**A cargo shuttle,** half of it made with 45 recorded steps and the other half by Mirror:

| | |
|---|---|
| Faces made by hand | 146 |
| After Mirror, Round edges (30 mm) and Hollow (4 mm) | 4,268, closed |
| Mass | 577.6 kg: 524.3 aluminum, 32.8 steel, 20.5 glass |
| The same as a solid | 33,223 kg |
| Making the stack again after a change | 1.8 ms |
| The full check and weighing | 131 ms |
| Wall | 91 % of the inside within a tenth of 4 mm, the rest from 2.3 to 7.1 mm |

Hollow is refused on it at 20 mm and above. Hollow before Round edges is refused too. A wing as sharp
as a knife at 4 mm is refused, or its mass is not known.

**In a world.** The shuttle was dropped, tilted, from 3.2 m. Until it touched at 0.585 s it was within
2.4 mm of g t^2 / 2, which comes from the step of 1/1,200 s. Tumbling for 10 s agreed with Euler's
equations solved another way to 3e-6 of 3 rad/s. Swapping the shape after 400 steps kept an
untouched corner's place and speed to 1e-12. Shaping alone left the world's bytes the same.

**It touches as one box** of 8.52 by 6.24 by 1.38 m, 73.4 m3 around a shape of 12.3 m3. That box sticks
out 1.8 m at the back. At rest the front of the skids stands 31 mm above the floor.

**Undo.** 1,000 small moves on 18,688 faces: 34 kB as steps, 2.8 GB as whole copies. With a copy every 64
steps, 44 MB is kept and an undo takes 0.2 ms.

**Loose triangles.** The shuttle as 584 triangles: 1,752 points became 287, and 321 faces were left, with the
same mass. About one million triangles: 3.4 s and 107 MB to make them editable, 32 ms for one pull,
2.6 s for the full check.

**Random use.** 2,400 models from three seeds: 32,116 steps done and 16,329 refused, 3,296 modifiers done and
1,487 refused, and 2,400 damaged models. Every rule of the mesh held after each step, a refused step
changed no byte, and the same steps gave the same bytes again.

**Deliberate defects.** 64 were put in, one at a time, and 61 were caught. Of the three left, each took
away a second guard behind another one.

**What an independent review found,** each fixed with a test: two boxes that overlap by a corner read as
known in 2 of 60,000 cases, and in 0 of 20,000 after it; a small piece in a large model could be
missed; a wall thicker than half the shape gave a false hollow; paint on a solid changed its mass; a
new size for an old step could send later steps to other faces.

**What three reviews of the library found,** each fixed with a test. Masses read as known that were not
right: shapes whose edges meet edges exactly; shapes in one plane in a model of more than 20,000
triangles; the walls of a hollow model that was changed afterwards, or whose inside was turned by
itself, or whose rim was cut and raised; an overlap in pieces that are small beside the whole
model; small pieces kilometers apart; and a bent face through itself. Also: a cut named by a far
point, a cut through a tunnel, and false alarms from rounding, in 149 of 2,100 boxes that stand on
each other. Afterwards 240,000 random models were asked about with whole numbers, and none was known
by mistake (**run**).

**Not measured:** a file made by another program, any screen, Windows, and whether two kinds of computer
give the same bytes.

## 10. What it cannot be trusted for

| Number | Good for | Not for |
|---|---|---|
| Mass | the flat faces shown, with the densities given | the round shape they stand for, what is inside a hull, or the air in it |
| Wall thickness | flat parts and gentle corners | tight corners. Read the real thinnest and thickest |
| A known mass | that the surface is closed and covers each place once, down to overlaps a ten millionth of a piece deep | thinner overlaps than that, and that the model looks like the real thing |
| The same steps, the same bytes | one program on one platform | another computer or a later version. The mesh is what counts |
| Contact | one box around it, until step 12 | skids, wings, holes |
| Strength | nothing | anything. No part of this asks whether a wall would hold |

## 11. Acceptance: the library

1. Every shape with a formula agrees with it, with a tolerance worked out before the run.
2. Every tool and every modifier has a test that it does its job, and tests of the ways it is refused.
   docs/05 names the few that no test reaches.
3. A refused step leaves the mesh equal to what it was, by every field.
4. The same steps give the same mesh, and `replay()` gives what `apply()` gave.
5. Every rule of the mesh holds after each of many random steps and modifiers.
6. Every kind of trouble has a model that is right but for it, and `weigh()` then gives a reason and no
   mass. Shapes that only touch give no false alarm.
7. The blocks of a hollow wall add up to the whole wall, with any mix of materials.
8. A density that is needed and is missing, not finite or not above 0 means that the mass is not known.
9. The shuttle is made from its steps, closed and with the mass that the trial found.
10. Deliberate defects are put in one at a time, and each is caught or explained.
11. All three compilers and the sanitizers, Windows among them, where exact signs cannot use 128-bit
    numbers.
12. `malloy_layering_tests` knows the library: it links `malloy_math` and `malloy_rigid`, and nothing links it.

## 12. Acceptance: the scene's part

1. Shaping leaves every bit of a running world as it was.
2. Going back in time and making a change keeps all model changes, and drops later uses in the world.
3. Undoing a model change moves no clock. Undoing Use in world goes to the moment before it.
4. A dropped Use in world gives the run its older shape. The model keeps its newest.
5. Use in world keeps the place and speed of a corner that was not touched.
6. Use in world is refused, with the reason, while the mass is not known.
7. A saved scene opens with the same mesh, the same numbers and the same run. A mesh file that is
   missing, damaged or has another hash is refused by name.
8. A modifier of a version that the program does not know is refused and not guessed.
9. Undo with a hundred thousand faces stays within a limit in bytes.
10. A file holds its limits: points, faces and steps, as every file here does.

## 13. Acceptance: the tab

1. Every tool works by mouse and by keyboard, and every size can be typed.
2. A drag is one step back.
3. The mass follows a drag, and while it is being worked out the number says so.
4. While the mass is not known the panel says why and shows no number. Each trouble can be gone to.
5. Hollow shows the real thinnest and thickest wall, and Smooth the mass it took.
6. The stack and the chain of nodes show the same modifiers, and a change in one shows in the other.
7. The box that touches is drawn.
8. A model with 10,000 faces can be shaped without a wait that is felt. How long that is gets a number
   before it is built.
9. A person who has never modeled makes a shape with a hole in its end and puts it in a world, with the
   user guide alone.

## 14. Files

- **New with the library:** `include/malloy/model/`, `src/model/`, `tests/model/`, this report and ADR 0028.
- **Changed with it:** `CMakeLists.txt`, `tests/layering/`, and the documents that count test executables
  and list libraries.
- **Rules with new words:** ADR 0022 (a note), `CLAUDE.md` (what it will never be), docs/03, docs/04,
  docs/05, docs/07, docs/08 and docs/09.
- **Dependencies:** none. **The package** `malloy` does not change.

## 15. Open

- **The form of the saved mesh and of the recipe.** Settled with the tab. Whether the mesh is in the scene
  file or in a file beside it is part of that.
- **How a file holds two orders:** model changes as they were made, and the others by their tick.
- **Freeze** has its rule, one undo, and no code.
- **Snapping** is a design only.
- **Steps per drag.** The mass took 131 ms on the shuttle. Whether the full check can be done for the
  changed part alone has not been tried.
- **False alarms far from the middle.** Turned boxes that touch, 100 km out, had no known mass in 67 of
  3,267 cases (**run**). A piece thinner than a ten millionth of its length is called inside out, not
  too fine. Both err on the safe side.
- **Very many edges at one point.** The check takes time with the square of their number: 7 s for 4,000
  (**run**). It has to be quicker, or refused, before files come in.
- **A wall with another thickness for some faces,** such as a window. Nobody has asked for it.
- **Versions of the rules.** ADR 0028 stores each modifier with the version of its rule. The library
  gives no such number yet. It comes with the scene's part.

## Sources

The papers are in section 4, the patents in section 6. They were opened on 2027-01-01, most of them as
a summary of the page, so nothing is quoted from them here. Where only an abstract was read, the
table says so.
