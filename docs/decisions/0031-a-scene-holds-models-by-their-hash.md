# ADR 0031 - A Scene Holds Models By Their Hash

## Status

Accepted. This is part of step 7 of the order of work, which the owner approved on 2027-01-02
(`docs/07_POST_M5_ROADMAP.md`, ADR 0013). It settles what ADR 0030 left open: how a saved scene
holds a model.

What is built is the library part, in `malloy_scene`: models in a scene, in its file and in a
folder beside it, a body that is made from one, and the kind of body that it needs. **Nothing is
drawn yet.** No window picks a file or shows a model, and a body of one is drawn as the box that it
touches with.

## Context

`malloy_gltf` reads a model from another program and says what it weighs, or spreads a mass that a
person typed. A body in the world needs more than that. Its moments of inertia are those of the
model, and what it touches with is a simple shape. A scene file has to say which model it is,
years later and on another computer, and a model can have hundreds of megabytes.

There was no kind of body for it. The engine keeps the moments and the half-widths of a body
apart, but a draft knew only boxes, whose moments are worked out from their size. A body with a
box and moments of its own came out of `make_draft()` as a box, and its moments were lost.

## Decision

### A kind of body: a shape

`ObjectKind::Shape3`, `rigid_shape3d` in a file and "Model" for people, has a mass, three principal
moments and the half-widths of a box. It is a kind of its own, and not an option of a box, so that
no box can have moments that are not its own by accident.

**A new mass keeps the shape.** The moments grow in the same proportion, as they do for the same
shape from a heavier material. New half-widths change what it touches with and nothing else. The
moments can be set, by the rule that there was: none is larger than the other two together.

**It is not pulled larger by hand.** Its picture would stay as it was. So `size_of()` has no size for
it, and its box is set as a value.

### It touches as one box around its balance point

The box lies along the principal axes and is just large enough to hold every point of the model.
It is the one collider that the engine has for such a body until step 12, and it is centered
where the engine turns the body. What that does has to be known:

- a lopsided model has a box that reaches past it on the light side, so it can stand off the floor,
  or touch a wall that it does not seem to reach;
- the principal axes need not be those of the drawing, so a model can lean when it comes to rest;
- a hollow is not there: nothing can be put into a cup.

The inspector says that it touches as one box.

### A scene keeps which file it is, and not what is in it

A `ModelFile` has a number from the same row as every other, a name, the name of the file, its
SHA-256, its size in bytes, a scale and a credit. An object says what it is drawn as: the model,
some of its parts or all of them, the point of the model that is at the body's place, and the turn
of the body's axes in it. That is given with the object and never changes, as where it came
from does. No number of a run depends on it, so a scene runs without the files.

**The file is copied beside the scene,** into the folder `models`. A path to where it was picked from
would be broken on the next computer, and would tell others about this one. So the scene and its
folder are moved together.

**The hash says which file it is.** A name can be given to another file, and a program can save over
one. With the hash a wrong file is noticed and not used. It also finds that two things are drawn
from one file, and it is the name that ADR 0022 has for a mesh made by hand.

**A name leads nowhere else.** A scene file is a stranger's. The name of a file is a name and no
path, one that Windows and Linux both take, and no link is followed in place of the folder or the
file. A file that is there with other contents is never written over.

### Keeping a model is no change of the run

`Timeline::keep_model()` adds one, or finds the one that is there. It is on no list, going back leaves
it alone, and no undo takes it out. A model that lies ready is no event in the world. What is
drawn as it is: that is an `Add`, with a tick, and it is undone as any other. If undo took the
model as well, redo would need it back. One that nothing is drawn as does no harm, and is left
out when the scene is saved.

## Alternatives rejected

| Alternative | Why not |
|---|---|
| The model inside the scene file | The file is text that a person can read and a program can compare. A model is neither |
| One file that holds the scene and its models, such as a zip | It needs another library, and the scene file would no longer be text. It can be added for sending a scene |
| A path to the file where it was | Broken on the next computer, and a stranger's scene could name any file |
| Only the name, without a hash | A file that was changed or swapped would be used without a word |
| The number of the model in a field of the object | It would be a value of the world, and a change of it a change of the run |
| A box with its moments typed, under the old word | An older file or program would take it for an ordinary box |
| A box around the middle of the model | The engine turns a body about its collider's middle. Until step 12 that is the balance point |
| Keeping a model as a change with an undo | It alters nothing in the world, and would put an empty step on the one list |

## Consequences

- A new word in the scene file, `model`, one on the line of an object, `shown`, and a new kind of
  body, also in scenario files. Files from before read and write as they did. An older version
  refuses a file that has one of these.
- Saving looks at every file that is there and works out its hash, so that a damaged one is found.
  That reads all of them.
- The names in two scenes that share a folder do not collide, since a name carries the start of the
  hash.
- `malloy_scene` does not know `malloy_gltf`, and the layering test holds that. Whoever has both
  hands the mass and the points to `make_body()`. The limits that both have are compared by a test.
- SHA-256 moved from `malloy_nodes` to `malloy_scene`, so that there is one.

**Not built:** drawing a model in the window, picking a file, "Make it editable", and models made by
hand in a scene (ADR 0028). The window does not copy the files either: "Save as a new file" into
another folder leaves `models` behind, until it calls `save_models()` before it saves the scene. Their mesh will be a second kind of source in the same list: a `model`
line whose kind is not `glb`.

## Related

- ADR 0018: the parser and the world judge a value.
- ADR 0022: one scene, one list of changes, one undo, and the format that refuses what it does not
  know.
- ADR 0028: models made by hand, and why their steps do not follow the clock either.
- ADR 0030: the reader of the files, and what a model weighs.
