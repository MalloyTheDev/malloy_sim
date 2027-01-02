# 17 - Nodes

Nodes make objects for a scene, like a script does (`docs/16_SCRIPTS.md`), and there is
nothing to write. Each node does one thing: a box, a ring of copies, a sum. Wires take
what one gives to the next, and **Put in scene** at the end says what the whole graph
builds. Press build again after a change and the scene follows, also while it runs.

Nodes only make things. They compute no physics, and a scene can do without them
(ADR 0027).

**Where it stands.** The library reads, builds, edits and shares graphs, and the **Nodes** tab
of the window shows them as boxes and wires. There you can also make a node of your own, from
boxes or from a typed formula. One that is made of a script still comes from a program or from
the text of a graph. `scenes/satellites_from_nodes.mscene` has a formula in it: three satellites
that stand still in the sky, at a distance that it works out.

## In the window

![The Nodes tab: twelve stones in a ring round a stack of boxes, over the nodes that made them](images/nodes.png)

1. Open a scene, or begin a new one, and choose **Nodes** at the top. The world is above, and the
   nodes go under it. Drag the edge between them to give either more room.
2. **Begin with an example** fits the science of the scene. For solid things it is a ring of
   twelve stones. Each box does one thing.
3. Press **Build**. The things are in the scene, as one change that **Undo** takes back.
4. Change a number in a box: drag it, or click it and type. Over the map it now says what is
   different and not used yet. **Build it again** brings the scene to that.

| To | Do this |
|---|---|
| Add a node | Press **Node**, or right-click an empty place |
| Join two | Pull from a dot to another one. A wire that does not fit says why before you let go |
| Add one that is joined at once | Pull a wire to an empty place and choose from what fits |
| Take a wire away, or move it | Pull its end off the box it goes into, and let go in an empty place or on another input. Where several come in, click the wire and press Delete |
| Use one number in two places | Add a **Number** and pull a wire from it to each |
| Name, copy or take out a box | The three dots on it, or a right click |
| Move the map | Drag with the right button. The wheel comes closer or goes back |
| See all of it | **Show all**, or F |
| Put the boxes in order | **Tidy** |

It can be done without a mouse too. Tab goes from field to field, and the map follows. On the
name of what comes in by a wire, Enter lists what can come in, and the menu of a box has that
list for each of its inputs. Delete and Ctrl+D are about the box that the keyboard is in. Only
putting one box somewhere else needs the mouse. **Tidy** puts all of them in order.

What is wrong is said at once, in red, and the box it is in gets a red edge. Nothing is built
until it is right, and the scene stays as it is. A scene can have several graphs: the button
with the name of the graph opens another one.

A node that needs a yes to its script builds nothing in the window yet.

## A first graph

Twelve stones that stand in a circle. A box goes into a ring, and the ring into the scene:

```text
malloy_nodes 1
graph
  last 4
  node 1 Box 1 "Stone" 0 0 set 1 0.2 set 2 0.6 set 3 1
  node 2 Ring 1 "Ring" 220 0 set 2 12
  node 3 Number 1 "How wide" 0 160 is "m" set 1 2.5
  node 4 Put 1 "Put in scene" 440 0
  link 1:8 2:1
  link 3:2 2:3
  link 2:4 4:1
end
```

The number 2.5 m stands in a node of its own, so a second ring could use the same one.

## The nodes

What stands in brackets is what an input has when nobody typed a number and no wire goes in.

**Numbers**, for every scene:

| Node | What it does | Inputs | Gives |
|---|---|---|---|
| **Number** | A number with a unit | Value (0) | Value |
| **Math** | Add, Subtract, Multiply, Divide, The larger, The smaller | A (0), B (0) | Result |
| **Random number** | One between two others. The same seed gives the same one every time | Seed (1), Lowest (0), Highest (1) | Number |

**Things**, each in the scenes of its science:

| Node | Science | Inputs | Gives |
|---|---|---|---|
| **Planet or star** | Gravity | Mass (1 kg), X, Y, Z (0 m), Speed along x, Speed along y, Speed along z (0 m/s) | World, Mass |
| **Orbit** | Gravity | What, Round what, Half the long way (1 m), How far from round (0), Tilt (degrees) (0), Turn of the tilt (degrees) (0), Nearest point (degrees) (0), Where it starts (degrees) (0) | In orbit |
| **Ball** | Rigid bodies | Radius (0.5 m), Mass (1 kg), X, Y, Bottom at (0 m) | Ball |
| **Box** | Rigid bodies | Width, Depth, Height (1 m), Mass (1 kg), X, Y, Bottom at (0 m) | Box |
| **Ground** | Rigid bodies | Height (0 m), Slope (degrees) (0) | Ground |
| **Particle** | Particles | Mass (1 kg), Radius (0.1 m), X, Y, Z (0 m), Speed along x, Speed along y, Speed along z (0 m/s) | Particle |
| **Charge** | Charges | Mass (1 kg), Charge (1 C), X, Y, Z (0 m), Speed along x, Speed along y, Speed along z (0 m/s) | Charge |
| **Bead** | Springs | Mass (1 kg), X, Y, Z (0 m), Speed along x, Speed along y, Speed along z (0 m/s) | Bead |
| **Springs between neighbors** | Springs | Beads, Stiffness (100 N/m), Damping (0 N s/m), Length (0 is as it stands) (0 m) | Joined |

**What is done with things**, whatever they are:

| Node | What it does | Inputs | Gives |
|---|---|---|---|
| **Ring** | Copies in a circle, the first along x, each turned along or not | What, How many (12), Radius (3 m) | Ring |
| **Grid** | Copies in rows, with the middle where the one was | What, How many along x (3), How many along y (3), How many along z (1), Apart along x, Apart along y, Apart along z (1 m) | Grid |
| **Line** | Copies one step after another. Each can be turned a little more, about its own middle | What, How many (5), Step along x (1 m), Step along y, Step along z (0 m), Turn for each (degrees) (0) | Line |
| **Scatter** | Copies at places by chance in a box. One copy more leaves the others where they are | What, How many (20), Seed (1), From x, From y (-5 m), To x, To y (5 m), From z, To z (0 m) | Scattered |
| **Pick some** | Lets some of the things through, by chance | What, Share (0.5), Seed (1) | Picked |
| **Move and turn** | Turns everything together about the middle of the scene, about z, x or y, and then moves it | What, X, Y, Z (0 m), Turn (degrees) (0) | Moved |
| **Give speed** | Adds to how fast everything goes, and to its spin | What, Speed along x, Speed along y, Speed along z (0 m/s), Spin about its x (rad/s), Spin about its y (rad/s), Spin about its z (rad/s) (0 1/s) | Sped up |
| **Put in scene** | Says what the graph builds | What | |

A road and its cars have no nodes of their own. A script makes those, and of this last table
only **Pick some** and **Put in scene** are for them. Tanks and pipes have none yet.

**A planet or star can be a real one.** Its menu has the Sun, the planets and the Moon,
and then the mass is theirs until somebody types another. It needs a scene in kilograms and
meters.

**An orbit** is that of two bodies alone, with the gravity of the scene. Where it starts is an
angle from the nearest point, or with **By time** the share of the time once round, which is
what lists call the mean anomaly. What goes round can be gone round itself: a planet, its
moon, and a moon of that.

**An input for things takes any number of wires,** and the things come in the order of the
wires. An input for a number takes one.

**Units are checked** in a scene that has them. A length does not go into a count, and the
message says which input of which node. In a scene without units only the numbers are.

## Nodes of your own

There are three ways to make one. Each is data in the scene, so a scene that uses it works on
another computer with nothing else beside it.

**From nodes.** Choose some and put them into one. Wires that crossed the edge become its
inputs and outputs, and what was typed there is what they start with. Nothing in the scene
changes by that, to the last digit, and no object becomes another one. Open it up and the
nodes are back.

**From formulas.** One typed line for each output, such as

```text
(G * M * T^2 / (4 * pi^2))^(1/3)
```

Each word in it is an input with a unit. It is checked when it is typed: a formula that should
give meters and gives seconds says so. What can stand in one is in
`include/malloy/formula/formula.hpp`.

**From a script.** Each `param()` of the script is an input, and what it makes comes out.

### In the window

![The card of a node: its formula, what it gives, and what can change in it](images/own_node.png)

1. Drag over some boxes to choose them, and press **Make my node**. They become one box, and its
   card opens. **Put in scene** stays outside.
2. Give it a name, and a line that says what it does.
3. **Let more of it change** lists the numbers inside. Press one, and it can be set from outside.
   Each has its unit, what it starts at, and the lowest and highest it may be.

For a formula press **Node** and choose **A formula that you type**. Type it in the card. A new word
in it becomes something that can change, and what the formula gives stands under it in green, or
why it does not work in red. In a scene with units give each word its unit, and the result too.

| To | Do this |
|---|---|
| Look inside | Double-click the title of a node that is made of nodes, or **Look inside** in its menu |
| Go out again | The arrow at the left, or Esc |
| Let one more wire in or out | Inside, pull it from or to **Another one** in the box **In** or **Out** |
| See the card again | **Its name and what can change** in its menu, or its name over the map when you are inside |
| Change one and not the others | **Make this one different** in its menu |
| Have the boxes back | **Put what is inside in its place** in its menu |
| Have it in every scene | **Keep in My nodes** on the card. It is then in the list under **Node** |
| Send it to somebody | **Save to a file** on the card. They open the file (`.mnode`), or drop it on the window |

**My nodes** is one file on your computer: `my_nodes.txt` in the folder `MalloySim` of your
application data on Windows, and in `~/.local/share/malloysim` on Linux. A scene never needs it,
because it has a copy of each node that it uses. When the two are not the same, the card says so and
neither changes by itself: **Put this one there**, or **Use that one here**.

### What holds for all of them

A node of your own can be used as often as you like, inside other ones too, and changing it
changes all of them. **Make this one different** makes a copy for one use.

- **An input that is taken away** keeps what hung on it. Those wires and numbers are listed,
  they do nothing, and they are back when the input is.
- **Another unit for an input** makes it a new one, so that nothing that was typed in meters
  is ever read as seconds.

### Passing one on

A node can be written to a file with all that it uses inside, and read into another scene or
into a list of one's own. When a node of the same origin is there already and the two are
not the same, nothing happens before you choose: keep both, or use the new one. What differs
is listed.

**A script that somebody else wrote does not run** until you allow it on your computer. What
you allow is that text and no other: one letter more, and it asks again. Opening a file never
runs anything.

## Building again

Building again holds what the graph gives now against what it gave the last time, and changes
only what is different. What it gave is known from the run, so a setting of the scene that changed
since then, such as the gravity an orbit needs, counts as well.

- A stone that was pushed over and should now weigh 3 kg lies where it is, and weighs 3 kg.
- Where the graph gives another **place**, the thing goes there.
- One copy more is one more thing. One less takes that one out, with the springs on it.
- **What you changed by hand is stronger than the graph.** A mass, a place or a name that you
  gave a thing stays, also when the graph gives it another one. A thing that you took out stays
  out. How many of these there were is said. Undo of your own change gives the graph its say
  again. This goes value by value: a ball that you made larger by hand keeps that size, and its
  middle still goes where the graph puts it, which can be too low.
- An end of a spring that you moved stays where you put it. When the bead there goes, the graph
  has that end again, and the spring keeps its other values. When you or another graph take that
  bead out, the spring goes along, and comes back as the graph makes it.
- **What goes takes along what you did to it.** When a copy comes back later, it is as the graph
  makes it. Only that you took something out is remembered.
- A scene can begin anew with what is there now. Places, speeds and turns that you gave things
  by hand count as the way things moved from then on, so the graph sets them once it gives
  others. What you took out is remembered only if the last build had it. And a setting that you
  changed between the last build and the new beginning, such as the gravity, no longer counts as
  a change.
- A build is one step for Undo. Editing the graph is a step of its own, and going back in time
  leaves the graph alone.

Things are known again by what made them. `2#3:1` is copy 3 that node 2 made of what node 1
made, and `7/12` is from node 12 inside node 7. A spring is called after the
bead it begins at. Another name, another place on the map or another order changes none of that,
and neither does putting nodes into one of your own.

## Limits

| | |
|---|---|
| With everything opened up | 20,000 nodes and 100,000 wires |
| Nodes in one graph | 2,000, and 10,000 wires |
| Things made on the way | 20,000 |
| Copies in one direction | 10,000 |
| Nodes inside nodes | 16 deep |
| Nodes of your own in one graph | 1,000, with 64 inputs and outputs each |
| Formulas of one build together | 20,000,000 operations |
| Scripts of one build together | 50,000,000 instructions and 5 s |
| The text | 4 MB, 10,000 letters in a line, and 64,000 in a script |

Everything is counted before it is made. When something is wrong, nothing is built and the
message says at which node. The scene has limits of its own besides, such as how stiff a spring
can be for the length of a step. It then refuses the whole build and says why. Large builds take a while to
go in: a chain of 3,000 beads takes about half a second, and one of 6,000 about three.

The same graph gives the same things every time. On another system the last digit of a turn
may differ. What was built is in the scene file as numbers, so a file is the same everywhere.

## The text

A scene keeps a graph as the text of a recipe (`docs/14_SCENE_FILE.md`). There is one way to
write each thing, so a graph that did not change is not written in another way.

| Line | |
|---|---|
| `malloy_nodes 1` | Comes first |
| `definition ID nodes 1` | A node of somebody's own, with a number for good of 32 digits. `formulas` or `script` in place of `nodes` |
| `  name "..."`, `about`, `by` | What it is called, what it does and who made it |
| `  in N number "word" "label" unit "m" start 1 from 0 to 5` | An input. `above 0` leaves the 0 itself out, and `whole` before `unit` is for a count. With `things` in place of `number` the line ends after the label. `out` is an output, and `gone` in front is for one that was taken away |
| `  formula N "..."` | What output N is |
| `  \|...` | A line of its script |
| `end` | Ends a definition, and at the end the text |
| `graph` | The graph that builds |
| `  last N` | The highest number that a node ever had |
| `  node N KIND 1 "name" X Y` | A node and its place on the map. `is "..."` is what its menu says, the unit of a Number, or the number of a definition. `set INPUT VALUE` is what somebody typed, in the order of the inputs. `as WAY` is what its things are called after, where that is not its own number |
| `  inner WAY WAY` | The same for a node inside the one above it |
| `  link N:OUT N:IN` | A wire. Node 0 is the edge: the inputs and outputs of the definition |

A node or a definition that this version does not know is kept letter for letter and builds
nothing. The rest works.

## In a program

```cpp
#include <malloy/nodes/change.hpp>
#include <malloy/nodes/rebuild.hpp>
#include <malloy/nodes/text.hpp>

nodes::Document graph;
int stone = 0, ring = 0, put = 0;
nodes::add_node(graph, "", nodes::Kind::Box, "", &stone);
nodes::add_node(graph, "", nodes::Kind::Ring, "", &ring);
nodes::add_node(graph, "", nodes::Kind::Put, "", &put);
nodes::make_link(graph, "", {stone, 8, ring, 1}); // from, its output, to, its input
nodes::make_link(graph, "", {ring, 4, put, 1});

// `run` is a scene::Timeline.
const scene::Id recipe = run.new_id();
run.set_recipe({recipe, "nodes", "Stones", nodes::write(graph), {}});
const nodes::BuiltInto built = nodes::build_into(run, recipe);
```

Every call says what was wrong, or nothing, and one that is refused has changed nothing. The
numbers of the inputs and outputs are in `nodes::info(kind).ports` and never change.
Nodes with a script need `script::for_nodes()` (`include/malloy/script/for_nodes.hpp`), since
this library has no Lua.
