# ADR 0030 - Models From Other Programs Come In As glTF

## Status

Accepted. The owner approved importing glTF at step 7, and the two outside libraries for it, on
2027-01-02 (`docs/07_POST_M5_ROADMAP.md`, ADR 0013).

What is built is the library, `malloy_gltf`, with its tests and a fuzzer. A scene can hold such a
model since ADR 0031. **Not built:** every screen. The app cannot open a model yet. The scope report is `docs/research/gltf/SCOPE.md`.

## Context

A person who wants a detailed ship or car has it from another program, or from the internet.
ADR 0028 leaves sculpting and scans to such programs. So models have to come in, and two things
make that harder than reading a picture of them.

The file is a stranger's. It says how long its lists are and where they begin, and a wrong
number there makes a careless reader write past its memory. And a model that looks right says
little about what it weighs. Most are skins with open edges, and a number from such a shape
would be wrong without a sign of it.

## Decision

**glTF 2.0, in its one-file form (`.glb`), comes first.** It is open, and its specification is
public. It is in meters, so nobody has to guess a unit from the file alone. It carries
materials, pictures and parts with names, and common modeling programs write it. A `.gltf`
file with others beside it is refused, with a sentence that says what to export.

### What is believed of a file

**Nothing, before it is checked.** Our own code looks at the outside first: how large the file is,
that it is a `.glb` of version 2, that its blocks fit in it, that there is one text and one block
of numbers at most, and how long the text is. Only then does the outside reader see it. Afterwards
our code asks about every number, list and range again, whatever the reader has asked already.

**No other file is ever opened.** A file that names one for its points is refused. One that
names a picture elsewhere opens without that picture, and says so.

**A refusal is a sentence or two for the person who picked the file,** and leaves no model. What was
left out of a model that did open is said in the same way, a sentence each.

**There are limits, and they are asked about before memory is taken.** They are constants in
`gltf.hpp`: 256 MB for the file, 2 million triangles, 10,000 parts, 10,000 looks, 1,000 pictures
and 4,096 pixels for the side of one. A mesh that is in the model ten times counts ten times. More
are inside the library: 16 MB for the text, 384 MB for the lists that the reader makes from it,
100,000 objects, 64 lists for the points of one piece, 16 bones that hold one point, 64 shapes
mixed into one piece, 5 million pieces, shapes and lists in all parts together, and a thousand
million numbers read for bones and shapes. Without these a file of 220 kB held the reader for two
minutes. With them the slowest one we could make takes about four seconds.

**The outside reader gets memory that begins as zeros.** tinygltf 3.1.0 passes over an entry of
a list that is not what it should be, counts it, and then follows what stands in the place it left.
With memory that was used before, a file of 64 bytes ended the program. Its own branch no longer
counts such entries, and no release has that yet. The tests have these files.

### What a model is here

**Meters, with z up.** In the file y is up. It is turned once, while it is read. When the size of a
model is unlikely in meters, `ask_about_size()` has a question for the person, and nothing is
changed without an answer.

**A part is an object of the file, with its name.** It has the triangles of its mesh where they
stand in the whole model. An object that the file puts in many places is a part in each. What the
file hides is left out.

**A model is taken as the file stands.** A figure is in the pose that its bones give it, and
shapes that the file mixes in count by how much of each there is. Movements, and other shapes that
it can change into, are left out, and a note says so.

**What a surface looks like says nothing about what it weighs.** Color, shine and pictures are a
`Look`. Bumps, glass and how strongly a light shines are left out. Where the file has a picture
for the glow or the metal, which is not read, that number is 0, since the number alone would make
the whole surface glow or look like bare metal. No mass and no material of a scene comes from one.

### What it weighs

**The mass comes from the shape only when the surface is closed,** by the same check as for a
model made by hand (`malloy_model`, ADR 0028). Otherwise there is a sentence with the reason and
no number. Faces that point inward are turned first where that helps, and a note says so.

**For all others the person types the mass.** The balance point and the turning inertia are then
worked out as if that mass were spread evenly over the surface. That is a guess, and a screen has
to call it one: in a real car the engine is not in the paint.

### The outside code

**tinygltf 3.1.0** (MIT) reads the file, and **Wuffs 0.3.6** (Apache 2.0 or MIT) reads its
pictures. tinygltf carries pieces of fast_float (Apache 2.0, MIT or Boost) and of dragonbox
(Apache 2.0 with LLVM exceptions, or Boost). Both are fetched at one exact version, checked by
SHA-256 and compiled inside `malloy_gltf` alone. No header shows them, and `malloy_layering_tests`
holds that. `MALLOY_BUILD_GLTF` is OFF, so that a plain build fetches nothing. The viewer's build
has the library in any case. The library is not in the package `malloy` (ADR 0019).

**Only PNG is read for now.** The stable version of Wuffs has no JPEG. JPEG waits for one that
has it. Until then such a surface has its plain color, and a note says so.

**Reading will happen off the window's thread** when the viewer gets it. The owner approved one
thread that reads models and builds shapes. It hands over a finished model and never touches a run.
`docs/09` allows no thread but the one that steps a run, and gets this one with the code
that uses it. The library itself starts no thread.

## Alternatives rejected

| Alternative | Why not |
|---|---|
| OBJ or STL first | Neither says its unit. STL has no looks and no named parts, and OBJ keeps its materials in another file |
| The `.gltf` form as well | It needs other files to be opened, by names that a stranger wrote. One file is enough to begin with |
| cgltf | It had open security holes when it was looked at on 2027-01-01 |
| fastgltf | It is the fallback if tinygltf has to go. Nothing outside the library would change |
| The loader inside raylib | It keeps the numbers of points in 16 bits, checks little, and would tie models to the window |
| stb_image for the pictures | It reads JPEG too, but it says itself that it is for people who can avoid problematic pictures. Wuffs is written in a language that proves each read and write to be in bounds |
| A reader of our own | It would be much code that others already keep up to date. What guards us, the checks before and after it, is our own |
| Showing a mass for an open surface | A person would believe it (ADR 0028) |
| Filling the holes of an open model | It makes up a shape. Step 14 has a way to make one solid, chosen by a person |
| A standard density for what looks like metal | A look is paint. A wooden toy can be chrome |

## Consequences

**35 sample models of the Khronos Group were compared with a second reader,** written from the
specification alone: parts, triangles, box, surface and volume agree in all of them. They are
not in the repository. The tests do the same with 1,000 files that they put together by chance.

Measured on ten of them, with GCC 13 on Linux:

- **Opening is fast.** Each of the ten opened in 0.02 s or less.
- **Half of them miss their color picture.** Five of the ten have it as a JPEG. This is the
  first thing a person will notice.
- **Most models have no mass of their own.** Of the 15 parts that were weighed, five had one from their
  shape. So typing the mass is the usual way, and the screen for it has to be good.
- **Weighing takes longer than opening.** The slowest part, with 46,198 points, took 0.44 s. That is too
  long for the window's thread.
- **A check can be refused for its length.** Where the library expects more than 50 million pairs
  of faces in the same place, it says at once that the mass can't be worked out. That is a guess from
  a few faces, so the check also counts what it looks at and gives up after about 40 seconds. A ball of
  two million triangles takes 27 seconds and passes.
- **Two more libraries** in the viewer's build. A binary that contains them has to carry their
  notices. The viewer fetches and builds them and links neither, so its About box does not name
  them yet.

**Not measured:** any screen, and Windows.

**Not settled here:** how a saved scene holds a model. That comes with the scene's part, since files
outlive the code that wrote them. (ADR 0031 settles it.)

## Related

- ADR 0006: a library that is not a domain adds no world and no base class.
- ADR 0013: the order of work and who approves a new library.
- ADR 0019: what the package holds.
- ADR 0027: names these two libraries as approved for step 7.
- ADR 0028: the check and the mass come from `malloy_model`, and loose faces become a mesh there.
