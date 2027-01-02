# ADR 0027 - Nodes Build Things, And Formulas Are Checked

## Status

Accepted. The owner approved it on 2027-01-02, with the order it is built in
(`docs/07_POST_M5_ROADMAP.md`, step 7).

What is built is the library part: `malloy_formula`, recipes in `malloy_scene`, and
`malloy_nodes` with the nodes that build. Since the same day the Nodes tab of the viewer shows,
changes and builds a graph. The scope report is `docs/research/nodes/SCOPE.md`.

## Context

A script makes things for a scene (ADR 0025), and most people will not write one. They
can join boxes with wires, and see at each box what it gives. Three things were missing.
A scene did not know what had made an object, so making it again meant undoing the first
time and losing what was changed by hand since. A number in a box could not be worked out
from another one. And a list of ready-made boxes is never long enough, so people need to
make their own.

ADR 0018 refused formulas in scenario files and ADR 0021 refused them in packs, both to
keep those files plain data. This record says where a formula may be, and why there.

## Decision

**A node makes things, as a script does, and never computes physics in a step.** Three
kinds are planned:

| Kind | What it does | State |
|---|---|---|
| Build | Gives objects when somebody presses "Build it again" | This step |
| Live | Is the picture of something that is in the scene already, such as a motor, a force or a rule | With the things themselves, from step 8 on |
| Watch | Reads finished steps, for a graph or a comparison | With the panel and "try many" |

What a build node gives is checked by the world and added as changes, like anything else
(ADR 0022).

**A kind of node is a value of an enum, with a case written by hand.** There is no base
class for nodes and no list that they join by themselves (`CLAUDE.md` rule 12). Nobody
can add a kind from outside the program.

**A node that a person made is one more value, `Mine`.** It points to plain data that is
kept in the same text: a group of nodes, typed formulas, or the text of a script. So a
scene works on another computer with nothing else beside it.

**What this version does not know is kept and not run.** A node whose kind it does not
know is `Grey`. Its line is kept letter for letter, so an older version does not drop what
a newer one wrote, and it builds nothing. This differs from the scene file around it,
where an unknown word is refused (ADR 0022), because there is no run that could go another
way: what was built is in the file as plain objects.

**A graph is a recipe in the scene.** The scene keeps its text and does not look into it.
Two things are kept apart:

- **The text as it is being edited** is somebody's drawing. Going back in the run leaves it
  alone.
- **A build** is an event of the run, with a tick and one place in the undo, like any
  other change.

**An object is named by its cause,** and not by its place in a list: which node made it, and
which copy it is. That name does not move when something else in the graph is added or
taken away. Nodes that are put into a group, or taken out of one, keep the names they had,
and the text holds those. Two objects with one name are refused, and then nothing is built.

**Building again changes only what differs.** What the nodes gave the last time is read from the
changes of the run, and what the text gives now is held against it. What was there when the run
began has moved since, so that is worked out again from the text it was built from. Where that
cannot be done, as with a script that may not run here, its values stay and are counted. What
somebody changed by hand stays, also where the graph now gives that value another number,
and an object that somebody took out stays out. The count of those is handed back, so that
a screen can say it. The other way round a build would undo work without a word.

**A formula is one typed line that is checked before it is used** (`malloy_formula`). It has
numbers, names, operators, a few functions and one choice. It has no loops, no memory and
no randomness, and the work it takes has a limit. Units are worked out from those of its
names, and meters plus seconds is an error with a sentence. It can also say how fast its
value changes with each name, which a typed force will need.

**A scene file may hold a formula, inside a recipe and nowhere else.** This is new. The
refusals in ADR 0018 for `.scn` files and in ADR 0021 for packs stay. The reason for those
was that a file should be plain data that says what will run. It holds here too: a graph is
not worked out when a file is opened, only when somebody builds. The run comes from the
objects and the changes, which are in the file as numbers.

**A script inside a node that came from someone else stays off** until the person allows it.
What is allowed is the fingerprint of that definition (SHA-256), so one that was changed
has to be allowed again. Opening a file runs nothing. The limits of ADR 0025 hold for every
script.

**Where the libraries stand.** `malloy_formula` is on `malloy_math` alone. `malloy_nodes` is on
`malloy_scene`, `malloy_scenario`, `malloy_formula`, `malloy_nbody`, `malloy_particles` (for its
random numbers) and `malloy_math`, and has no Lua: whoever builds hands it what runs a script. `malloy_script` is above both and may use `malloy_nodes`. Neither new library is in the
package `malloy` (ADR 0019).

### Approved with it, and not in this change

- **A typed formula as a force** is approved for step 8, together with rules of the kind
  "when this happens, do that". How a force is read in a step, and what it does to the
  energy, is for the record of that step.
- **Third-party code for step 7:** imgui-node-editor (MIT) for the node panel, in
  `malloy_viewer` alone (ADR 0017), and tinygltf (MIT) and Wuffs (Apache 2.0 or MIT) for
  reading models and their pictures. None is added by this change. Each comes pinned and
  with its notice, as the others did. The first is in since 2027-01-02, at commit
  `27bcacec350a37db43e3afb8d37223237912577c` of its develop branch, since its last release
  does not build with the Dear ImGui that the viewer has.

## Alternatives rejected

| Alternative | Why not |
|---|---|
| Plugins: nodes as code that other people load | Rejected for good (`CLAUDE.md`). Code from a stranger would run with all that the program may do. A group, a formula or a script covers what people asked for |
| A node language of our own | Lua is here already (ADR 0025). A second language would need its own guide, errors and limits |
| Keeping only what was built, and not the graph | Then a ring of 12 cannot become one of 20, and a shared scene does not show how it was made |
| Keeping what was changed by hand by the names of objects | People change names, and two objects can have the same one. The cause does not change |
| A second undo for the graph | Somebody who presses Ctrl+Z means the last thing they did, wherever that was. There is one undo (ADR 0022) |
| Running scripts when a file is opened | Opening a file must be safe. What the scripts made is in the file already |
| Handing a typed formula to Lua | It would have no units and no slopes, and a number box would be one more way to run code |
| A formula as the text it is, worked out with every use | Its mistakes would come up in the middle of a build. Checked once, they come up where it is typed |

## Consequences

- A scene file with a recipe is not read by versions before this one. They refuse the word by
  its name, as ADR 0022 wants.
- A graph can give other last digits on another system, where `sin` or `^` rounds in
  another way (docs/04). What was built does not move, since it is kept as numbers. Building
  again takes two numbers for the same when they agree to one part in 10^12, and a place or a
  speed also when they agree to one part in 10^15 of the largest in the graph. So a rounding
  alone changes nothing, and with something at 4.5e12 m a move of 4 mm is not seen.
- The rule that a new kind needs a case by hand holds for the built-in ones. Each comes with
  its tests, and a graph written for an older kind has to give the old result or say why
  not.
- `CLAUDE.md` still rules out a plugin framework and a scripting framework. Nodes are
  neither: they fill a scene, and a scene can do without them.
