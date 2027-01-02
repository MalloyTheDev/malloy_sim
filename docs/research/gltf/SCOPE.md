# Scope report: models from other programs (step 7)

Written 2027-01-02 against `main` at `4e23ecb`, as ADR 0013, section 4, asks. The owner approved
importing glTF and both outside libraries the same day. ADR 0030 has the decisions.

**Where it stands.** The library of section 3 is in, with its tests and a fuzzer. Nothing uses it yet.
The scene's part and every screen are **not built**, so the app cannot open a model.

Evidence is marked **run** (measured), **read** (in a source that was opened) or **worked out** (on
paper).

## 1. Need and consumer

The owner asked on 2027-01-01 that people can bring in models, because detailed ships and cars will not
be made here. The consumers are:

- **A person in the app** who drops a `.glb` into a running world and sees it there.
- **The Model tab** (step 7b), which gets its faces as something a hand can work with.
- **Shapes that collide** (step 12). Until then an imported model touches as one box.

## 2. Scope

**In the library, built now**

- Reading a `.glb` of glTF 2.0: parts, places, triangles in all three orders, normals, colors, looks and
  pictures, in every way the specification has to store their numbers.
- Figures held by bones, in the pose of the file, and shapes that the file mixes in.
- Objects that are in many places, and objects that are hidden.
- Pictures that are moved, sized or turned on a surface.
- A question about a size that is unlikely in meters, and a new size.
- The mass from a closed shape, or the reason why there is none.
- A typed mass spread over the surface.
- Unpacking PNG.

**In step 7, not built**

| Left out | What it needs |
|---|---|
| A model in a scene and in its file | Its own decision on the form of the file. ADR 0030 leaves it open |
| Drawing it, with its looks and pictures | `malloy_view3d` and the viewer |
| Opening it in the window, on a thread of its own | The viewer, and the line on threads in `docs/09` |
| A simpler shape for the physics beside the detailed one | The scene's part. Until step 12 that is one box |

**Out of scope**

| Left out | Why |
|---|---|
| Other kinds of file | glTF first. Nobody asked for another one by name |
| `.gltf` with files beside it | No other file is ever opened |
| Compressed points (Draco, meshopt) | One more outside library each. The sentence says to export without |
| Movements, and other shapes that a model can change into | A thing of the world moves by the physics |
| Cameras and lamps of the file | The world has its own |
| Writing glTF | Nobody asked for it |

**Does this meet `CLAUDE.md` rule 16?** It is no domain: it has no world and takes no step. It is held
to the rule in spirit: known answers, bad input, and properties that hold for every file.

## 3. The library

Namespace `malloy::gltf`. It links `malloy_model`, `malloy_rigid` and `malloy_math`, and no library
links it. `gltf.hpp` is its one header, and the word on the interface. This is the outline.

| Name | What it does |
|---|---|
| `read()` | From the bytes of a file to a `Model`, or a sentence. Notes say what was left out |
| `Model`, `Part`, `Look`, `Picture` | Parts with their triangles, how they look, and their pictures, still packed |
| `ask_about_size()`, `resize()` | The question about the size, and the new size |
| `loose()` | The faces of some parts, for `model::tidy()` |
| `solid()` | A part, or some as one body, as a mesh with shared points, and what is wrong with it |
| `spread_over_surface()` | Balance point and turning inertia for a mass that somebody typed |
| `unpack()` | A PNG to its pixels, or a sentence |

Behind it are tinygltf 3.1.0 and Wuffs 0.3.6, each in a source file of its own. `src/gltf/file.cpp` is what
goes before and after the outside reader, `numbers.hpp` takes numbers out of the file, `places.cpp` finds
where each point is, and `read.cpp` puts the model together.

## 4. Sources

| Subject | Source | What is used |
|---|---|---|
| The format | Khronos Group, glTF 2.0 specification, https://registry.khronos.org/glTF/specs/2.0/glTF-2.0.html | All numbers and names, the order of corners, sparse lists, bones, and what a missing normal means |
| The reader | https://github.com/syoyo/tinygltf , 3.1.0, MIT | Text and structure of the file. It opens no file and unpacks no picture |
| The pictures | https://github.com/google/wuffs-mirror-release-c , 0.3.6, Apache 2.0 or MIT | PNG |
| The mass | `docs/research/model/SCOPE.md` | The check and the weighing |

## 5. Acceptance

- **Known answers:** boxes with a place, size, balance point and inertia worked out by hand, turned, moved,
  stretched and mirrored, and a box held by two bones.
- **Every way to store the same box** gives the same triangles.
- **Files by chance:** 1,000 of them, with everything at once, against matrices worked out in the test.
- **Refusals:** each has its exact words and leaves nothing. A file cut at any byte is refused.
- **Damage:** 20,000 files with a few wrong bytes. Each is refused, or keeps every promise of the header.
- **Fuzzing:** `malloy_gltf_fuzzer` under ASan and UBSan, in CI and every night.
- **The libraries stay inside:** `malloy_layering_tests`.
- It passes with MSVC, GCC and clang and under the sanitizers, and somebody who did not write it has
  reviewed it.

Compared with a second reader that was written from the specification alone, on 35 sample models of the
Khronos Group (**run**): parts, triangles, box, surface and volume agree in all of them.

On ten of these, with GCC 13 (**run**): all opened, in 0.02 s or less
each. Five have a JPEG as their color picture. Of 15 parts that were weighed, five had a mass from
their shape. The slowest, with 46,198 points, took 0.44 s. Those models are not in the repository.

**Not measured:** any screen, and Windows.

## 6. Open points

1. **Pictures other than PNG.** JPEG is the one that matters. It waits for a stable Wuffs that has it.
   WebP and KTX2 are not planned.
2. **What a picture does past its edge.** A file can ask that it repeats, is mirrored or stops. The library
   does not hand that on yet, so whoever draws would have to guess.
3. **Pictures for glow, metal, roughness and bumps.** They are left out, with a note. Without them a
   helmet of steel looks like paint.
4. **Models whose closed pieces overlap a lot.** Checking them takes time with each pair of faces that are
   in the same place. Above an estimate of 50 million pairs the check is not made, and the mass is not known.
5. **Two equal names in one object of the text.** The specification says that the last one counts, and
   tinygltf takes the first. No program writes such a file, and both readings keep every promise.
