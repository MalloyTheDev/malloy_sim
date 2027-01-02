# Scope report: nodes, the library part

Written 2027-01-02 against `main` at `99daeae`. `CLAUDE.md` and ADR 0013, section 4, ask for
this report before a milestone. It is the library part of step 7 in the order of work
(`docs/07`). No integrator, solver, force or tolerance changes, so the parts about a
continuous model do not apply; what must not change takes their place.

Evidence is marked **run** (run locally), **read** (in this repository), **reported**
or **inferred**.

## 1. Need and consumer

The owner asked on 2027-01-01 for models that are put together with nodes as a part of the
simulation, and that evening for nodes that people make themselves. The design was
approved on 2027-01-02 (ADR 0027).

- **The app** will show a graph in a panel and build from it. That needs a library under it
  that reads a graph, says what is wrong with it and works out what it gives.
- **Scripts** wait for the same thing: running one again without losing what was changed by
  hand needs a scene that knows what made what (ADR 0025, Consequences).
- **Typed forces** (step 8) need the formulas, with their slopes.

## 2. Scope

| Part | What it is | Where |
|---|---|---|
| A. Formulas | One typed line, checked once: units, sentences for mistakes, a value and its slopes | `malloy_formula` |
| B. Orbits | From the numbers an orbit is written down with to a place and a speed, and back | `malloy_nbody`, `orbit.hpp` |
| C. Recipes | A scene keeps graphs as text, and each object says which one built it. Edits and builds share the one undo. The scene file holds them | `malloy_scene` |
| D. Nodes | Reading and writing a graph, working it out, comparing two of them, and building the difference | `malloy_nodes` |
| E. Own nodes | Groups, typed formulas and scripts as nodes that a person made, kept in the graph | `malloy_nodes`, with the scripts run by `malloy_script` |

**Out of scope, with the reason:**

| Left out | Why |
|---|---|
| The node panel | In `malloy_viewer` since 2027-01-02, with imgui-node-editor: a graph is shown, changed and built. Making a node of one's own in it comes next |
| Importing models | A library of its own, `malloy_gltf` (ADR 0030, `docs/research/gltf/SCOPE.md`). Its place in a scene and on a screen comes after the panel |
| Trying many: one run many times with one thing different | The end of step 7. The library part is in `malloy_scene` since 2027-01-02 (ADR 0032). Its panel and the watch nodes are not built |
| Live nodes, and a typed formula as a force | Step 8, with the force on one body |
| Nodes for shapes, materials and textures | Step 14 |
| An ocean node | Step 10, with the ocean |
| A screen for passing nodes on | With the panel, where somebody can say yes to a script. The library writes and reads them |

**Does this meet `CLAUDE.md` rule 16?** It is no domain: it has no world and takes no step.
It is held to the rule in spirit: bad input, known answers, and properties that hold for
every graph.

## 3. Evidence

| Fact | Where | Class |
|---|---|---|
| A formula can be checked once and then worked out with its slopes without memory of its own, except for very long ones | A trial outside the repository; `tests/formula` | run |
| A formula with a good value can have a slope that is infinite or not a number: `sqrt(y)` at 0 | `tests/formula`, `test_slopes_at_corners` | run |
| Two minutes of libFuzzer, 1.9 million texts, with ASan and UBSan, found nothing in the formulas | `fuzz/formula_fuzzer.cpp` | run |
| Two minutes of libFuzzer on the text of nodes, 547,000 texts, with ASan and UBSan, found nothing | `fuzz/nodes_fuzzer.cpp` | run |
| People can make nodes of all three sorts while a kind of node stays a value of an enum | `tests/nodes` | run |
| Every object keeps its name when the nodes around it are put into a group or taken out | `tests/nodes/random_tests.cpp` | run |
| A change is judged by the parser and the world, and refused with a reason | ADR 0020, ADR 0022 | read |

## 4. How it is built

**From the bottom up.** `malloy_formula` knows numbers and units and nothing of a scene.
`malloy_scene` keeps a recipe as text and does not look into it. `malloy_nodes` reads that
text, and hands the scene plain changes. So the scene can be tested with texts that are no
graphs, and the nodes can be tested without a window.

**A formula is three files:** units, reading, and working out. Reading goes from left to
right, with one function for each strength of binding, and puts out a list of operations
in the order they are worked out. What is the same for all values is worked out while
reading. Each message points at a part of the text, in bytes, so a screen can mark it.

**A build is a comparison.** What the nodes gave the last time, which the changes of the run
tell, is held against what the text of now gives. What only the first has is removed, what only
the second has is added, and what both have is changed where the two differ. All of it is one
group with a `Build` change, so one undo takes it back. The world looks at each change by itself,
so what leaves goes first and what is new comes last.

**Who may do what:**

| | may |
|---|---|
| A graph | give objects of the scene's science, with names from their cause |
| A formula | use the numbers it is handed |
| A script in a node | what any script may (ADR 0025), once it is allowed |
| The scene | keep a recipe, and say which objects came from it |

## 5. What must not change

- Every state, report line and template result, bit for bit.
- What the parser accepts and refuses, and the `.scn` format.
- A scene file without a recipe: the same bytes as before.
- The rules of undo, going back and refusal for changes that are there already.
- The package `malloy`, but for what part B adds to `orbit.hpp`.

## 6. Risks

| Risk | How it is handled |
|---|---|
| A text from a stranger crashes the program or keeps it busy | Limits on length, depth and operations in a formula, limits on text in a scene, everything counted before it is made, and a fuzz target for formulas and one for nodes |
| A file runs a script when it is opened | Opening works nothing out. A script in a node is off until its fingerprint is allowed |
| A number with a hidden fault goes into an object | The world judges what was built. A value that is not a number shows and is not hidden by `min` or `if` |
| A slope that is not finite is used as if it were | The header says so where the slopes are asked for. Whoever uses one checks it |
| A build undoes what somebody did by hand | Only what the nodes give otherwise than before is changed, and of that nothing that somebody set by hand |
| An older version drops what a newer one wrote | A node it does not know is kept letter for letter, and a word in the scene file that it does not know is refused |
| A program sets a country where a decimal has a comma | No part reads or writes a number through the locale, and a test changes it |
| Nodes grow into an engine | No base class, no plugins, and nothing of a graph in a step |

## 7. Files, dependencies and licenses

Two libraries are new, `malloy_formula` and `malloy_nodes`, each with one test executable.
Both stay out of the package for now: their interfaces have no user yet beyond this
repository. `malloy_layering_tests` has a layer for each: formulas beside the support
libraries, nodes between the scene and the scripts. No dependency is added.

ADR 0027 records the decisions. ADR 0006, 0018, 0020, 0021, 0022 and 0025 are applied.
ADR 0022 has an addition on recipes.

## 8. Tests and acceptance

Each expected answer comes from something other than the code under test.

| Subject | What it is held against |
|---|---|
| The value of a formula | Sums by hand, texts made by chance and worked out by Python in whole fractions, and functions worked out to 50 digits from their series |
| Its slopes | The rules of school worked out to 25 digits, and the difference of two values at 40 places for each operator |
| Its units | The definitions of the SI, and every unit read back from its text |
| Its sentences | Written by hand, with the place they point at. Damaged texts must give a sentence and a place inside the text |
| Orbits | Published worked examples, the periods of the real planets, and a run of a world |
| Recipes | A plain model of edits, changes and undo written for the test, over random acts |
| Nodes | Small graphs whose objects were worked out apart from the library |

Deliberate defects go into each new source. Each must fail a test, or be shown to change
nothing. `CHANGELOG.md` has the result.

Accepted when these pass with MSVC, GCC and clang and under the sanitizers, and when somebody
who did not write a part has reviewed it.

## 9. What comes after

1. **The panel**: graphs in the app, with imgui-node-editor, over this library.
2. **Importing models**: glTF, a detailed version to look at and a simpler one for the
   physics. The library that reads them is in (ADR 0030).
3. **Trying many**: one run many times with one thing different, in the background.

Step 8 then brings typed forces and rules, and step 14 the nodes for shapes.
