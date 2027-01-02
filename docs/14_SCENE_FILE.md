# 14 - The Scene File

A scene file holds a scene, the names of what is in it, and every change that was made
while it ran (ADR 0022). Its name ends in `.mscene`. The window opens, changes and saves one
(docs/15), and the terminal app runs one, with its checks:

```powershell
out/build/windows-msvc-debug/Debug/malloy_nbody_terminal.exe scenes/orbit_transfer.mscene
```

A `.scn` file stays what it is: the start of one science, without names or changes. It
opens as a scene, and a scene can be written as one (`to_draft()`), which leaves out what
a `.scn` file has no room for.

## What it looks like

```text
malloy_scene 1
name "From one orbit to a wider one"
note "A planet circles a star."
units none
last_id 3

science 3 nbody3d "Gravity"
setting 3 dt 0.001
setting 3 steps 11785
setting 3 g 1

object 1 in 3 body3 "Star" 1 0 0 0 0 0 0
object 2 in 3 body3 "Planet" 1e-06 1 0 0 0 1 0

change 1571 1 push 2 -1.5470053837925152e-07 0 0
change 7342 2 push 2 1.2975651199692164e-07 0 0
change 7342 2 name 2 "Planet, arrived"

stood_at 11785
print 1024 4182645864848052741
check 11785 2 position_x 2 tol 0.005
```

One statement is one line. Its words are divided by spaces or tabs. Text stands in
quotes, with `\"` for a quote and `\\` for a backslash. A number is decimal, with a point.
No statement holds another control character than a tab, and a name holds none, so that a
name in a terminal is only a name. An empty line, and a line that starts with `#`, say nothing. They are not kept when the
file is saved again, so what should stay belongs in a `note`.

## The statements

`name`, `units`, `last_id`, `stood_at` and `science` stand once in a file, and a setting,
what a recipe built and the print of a step once each. An object stands above what is said
of it.

| Statement | What it says |
|---|---|
| `malloy_scene 1` | Comes first. The number is the format's. |
| `name "..."` | The name of the scene. |
| `note "..."` | One line of its notes. |
| `units SI` or `units none` | What the numbers are in (ADR 0016). Without it, none. |
| `last_id N` | The highest number ever given to an object, a science, a recipe or a model, those that are gone included. Without it, the highest in the file. |
| `science ID TYPE "name"` | A science: `nbody3d`, `particles3d`, `rigid3d`, `springs3d`, `charges3d`, `cars` or `pipes`. It stands above its settings and its objects. |
| `setting ID NAME values` | A setting of the science with that number. One that is not written has the value it has in a `.scn` file that does not write it. For cars and pipes the gravity is then 9.80665, and pipes hold water at 20 degrees C. |
| `recipe ID KIND "name"` | Something that builds objects. Its text is the `text` lines below it. |
| `text "..."` | One line of the text of the `recipe`, `built` or `change ... build` above it. |
| `built ID same` or `built ID` | What a recipe had built when the run began: its text as it is above, or the `text` lines below. Without it, nothing. |
| `model ID glb "name" "file" HASH BYTES SCALE "credit"` | A model from a file that lies beside this one. It stands above what is drawn as it. |
| `object ID in SCIENCE KIND "name" values` | An object. `from RECIPE "item"` after the values says what built it, and `shown MODEL ...` after that what it is drawn as. |
| `change STEP GROUP ...` | A change that is made on arrival at that step. |
| `stood_at STEP` | Where the run was when it was saved. |
| `print STEP NUMBER` | What the run was like on arrival there. |
| `check STEP [ID] QUANTITY VALUE tol T` | What the run is claimed to give. |

**Numbers of objects, sciences, recipes and models.** Each has one of its own, from 1 up to 2^53 - 1. They
are never used again. The ends of a spring, `a` and `b`, are the numbers of its two
objects, and so are `from` and `to` of a pipe, where 0 is the open air. In a rigid science a plane is an object as well, and with cars a stretch of road is.

**The values of an object** are those of its line in a `.scn` file, all of them, in this
order. No `.scn` file has a car, a stretch, or anything of a network of pipes: what their values mean is
below.

| Kind | Values |
|---|---|
| `body3` | mass, px py pz, vx vy vz |
| `particle3` | mass, radius, px py pz, vx vy vz |
| `charge3` | mass, q, px py pz, vx vy vz |
| `spring_body3` | mass, px py pz, vx vy vz |
| `spring` | a, b, rest_length, stiffness, damping |
| `plane3` | nx ny nz, offset |
| `rigid_box3d` | mass, hx hy hz, px py pz, axisx axisy axisz, angle, vx vy vz, wx wy wz |
| `rigid_shape3d` | mass, Ix Iy Iz, hx hy hz, px py pz, axisx axisy axisz, angle, vx vy vz, wx wy wz |
| `rigid_sphere3d` | mass, radius, px py pz, axisx axisy axisz, angle, vx vy vz, wx wy wz |
| `rigid_body3d` | mass, Ix Iy Iz, radius, px py pz, axisx axisy axisz, angle, vx vy vz, wx wy wz |
| `car` | mass, turning_mass, drag_constant, drag_linear, drag_square, drive_force, power, speed_limit, grip, throttle, brake, position, velocity |
| `stretch` | length, grade |
| `tank` | area, height, level, elevation, inflow, px py |
| `junction` | elevation, inflow, px py |
| `lake` | elevation, px py |
| `pipe` | length, diameter, from, from_height, to, to_height, roughness, wall_friction, loss, opening, jet_diameter, one_way, pump_head, pump_flow, pump_exponent, pump_speed, pump_efficiency, pump_best_flow, flow |

**A body of any shape** is a `rigid_shape3d`: its mass, its three principal moments of inertia, and
the half-widths of the one box that it touches other things with. That box is around its balance
point and along its principal axes, and says nothing about its mass. A box of one material is a
`rigid_box3d`, whose moments are worked out. When a change sets the mass of a shape, its moments
grow in the same proportion. Its half-widths change nothing else.

**Cars on a road** (ADR 0024). The settings are `dt`, `steps`, `output_every` and `gravity`.

- **The road** is the stretches, one after the other in the order of the file, from position
  0. It is level before the first and after the last, and with none at all. A grade is rise
  over run: 0.06 climbs 6 %. A scene holds at most 10,000 of them. A new one goes to the end,
  and when one is removed or its length changes, each car keeps its distance along the road.
- **A car** is its mass and the mass that its turning parts add, the three parts of its road
  load (`drag_constant` + `drag_linear` v + `drag_square` v^2), the most push and the most
  power at the road, the speed where the drive stops pushing (0 is none), its grip in g, its
  two pedals from 0 to 1, and its place and speed along the road.
- **Cars pass through each other.** They do not see what else is there.

**Water in tanks, pipes and pumps** (ADR 0026). The settings are `dt`, `steps`, `output_every`,
`gravity`, and of the liquid `density`, `viscosity`, `vapor_pressure` and `air_pressure`, which
both count from a vacuum and serve only to warn. In SI all is in meters, cubic meters per second,
pascals and kilograms.

- **A tank** has a ground area, the height of its rim and the depth of its water, both from its
  floor, the height of that floor, and what flows in from outside (below 0 it is taken out). A
  **junction** is where pipes meet, and holds no water. A **lake** keeps its surface where it is. A
  town's mains is a lake about 10.2 m up for each bar.
- **The place** `px py` is for the picture alone. The water knows only heights.
- **A pipe** is its length and its inside width, its two ends, the height of the bumps of its
  wall, how many times the friction law counts (0 is a hole in a thin wall), the K of its bends,
  the open share of its valve from 0 to 1, the width of the jet where it leaves (0 is as wide as the pipe), 1
  for a check valve, and six values of a pump: the most lift, the most flow, the exponent of its curve,
  its speed from 0, its best efficiency, and the flow where that is. A `pump_head` of 0 is no
  pump. The last is the flow at this moment.
- **The height of an end** counts from the floor in a tank, is 0 at a junction, and counts from
  height 0 in a lake and in the open air. So the open end of a tap does not move with its tank
  (`Worlds::lifting()` gives the changes that move both). Of a lake that is raised it moves the
  mouths in it, so that they stay as deep.
- **A scene holds** at most 10,000 pipes, and as many things that they join.

**Recipes.** A recipe is a text from which objects are built, such as a graph of nodes. Its
kind is one word of 1 to 32 lower-case letters, and says who reads the text. The file does
not: this program keeps a text it cannot read as it is.

```text
recipe 9 nodes "Domino ring"
text "node 1 number 0 0"
text ""
text "node 2 ring 120 0"
built 9 same
object 3 in 1 rigid_box3d "Domino 1" 1 0.1 0.02 0.2 2 0 0.2 0 0 1 0 0 0 0 0 0 0 from 9 "7/12"
change 400 1 build 9
text "node 1 number 0 0"
change 400 1 remove 3
```

- **The lines** of a text stand one under the other, each in a `text` of its own. An empty
  line is `text ""`. The text is these lines with a line end between each two, so one that
  ends with a line end has `text ""` as its last, and an empty text has no lines. Empty lines
  and comments of the file may stand between them.
- **The text of a recipe** is as it was last edited. Edits are no part of the run and are not
  listed. What was built is: a `build` among the changes says from which text, and the
  objects that it came to are added, removed and set by the changes of its group.
- **`same`** is the text of the recipe as it stands in this file.
- **`from`** has the number of the recipe, and the name that the object has in it. The recipe
  can be gone, and so can that of a `build`, which then has its own lines.

**Models from files** (ADR 0031). A solid body can be drawn as a model that was made in another
program. The file of it is in the folder `models` beside the scene file, so the two are moved and
sent together. Nothing of this alters a number of the run, and the terminal app runs such a scene
without the files.

```text
model 4 glb "Space ship" "Space ship-3f2a9c01.glb" 3f2a9c015d7e6b48a1c09f3352e8d4170b6ac92f8e1d5a7340bc26f9e17d08a4 52340 0.01 "Ann Example, CC BY 4.0"
object 5 in 1 rigid_shape3d "Ship" 1200 900 2600 3100 4.1 1.5 1.2 0 0 1.2 0 0 1 0 0 0 0 0 0 0 shown 4 at 0.3 0 0.9 axes 1 0 0 0 parts 0 2 5
```

- **`glb`** is the kind of model, and the only one there is.
- **The name of the file** is a name and no path. It ends in `.glb`, has at most 200 bytes, and is
  one that Windows and Linux both take: none of `/ \ : * ? " < > |` and no control character, and
  not `CON`, `NUL`, `COM1` or another name that Windows keeps for itself. Two models have one
  file only when the contents are the same.
- **The hash** is the SHA-256 of the file, as 64 digits from 0 to 9 and a to f, and after it
  comes how many bytes the file has, at most 268,435,456. A file that is not this one is not used.
- **The scale** is how many times as large as in the file the model is taken, above 0.
- **The credit** says who made it and under what license, on one line of at most 2,000 bytes. It can
  be empty.
- **`shown`** has the number of the model. `at x y z` is the point of the scaled model that is at the
  body's place, which is where it balances. `axes w x y z` is the turn of the body's own axes in the
  model, as a quaternion of length 1. `parts` lists the objects of the file that are drawn, counted
  from 0 and going up, each below 10,000. Without it all of them are. A point m of the scaled model
  stands at p + T(A^-1(m - at)), where p and T are the place and the turn of the body at that moment, and
  A is the turn of the axes.
- **Only** a `rigid_shape3d`, a `rigid_box3d` or a `rigid_sphere3d` can have it. It is given with the
  object, in an `object` line or an `add`, and no change sets it.
- **A model that nothing is drawn as,** at the start or in an `add`, is left out when the scene is
  saved.

**The changes** of one step are made in their order. Those with the same group number are
undone together. Group numbers never go down along the file, and neither do the steps.

| Change | What it does |
|---|---|
| `add ID in SCIENCE KIND "name" values` | Adds an object, with `from` and `shown` as above. |
| `remove ID` | Removes one. A spring or a pipe goes before the objects it joins. |
| `set ID FIELD values` | Sets one value, by the first of its names above: `mass`, `px`. A turn is `turn` with four values, the axis and the angle. |
| `name ID "..."` | Names an object or the science. |
| `setting ID NAME values` | Changes a setting. Not `dt`, `steps`, `output_every` or the seed. |
| `build RECIPE same` or `build RECIPE` | From here on the objects of the recipe are those that this text gives: its own, or the `text` lines below. It moves nothing by itself. |
| `push ID x y z` | An impulse. `at x y z` after it says where a rigid body is hit. A car takes only the x, along its road, and y and z must be 0. |
| `pour ID VOLUME` | A bucket of water into a tank, or out of it below 0. It is counted as water from outside. |

## Checks

A `check` names one number that the app shows, at one step, and how far off it may be. The
number is a row of the readouts, or with an object's number a row of the inspector. Its
name is the label in small letters with `_` between the words, without what stands in
brackets, and with the axis at the end: `total_energy`, `linear_momentum_x`,
`angular_momentum_z`, `position_x`, `speed`. A label that has the name of an object in it,
such as the speed of the first charge, changes with that name. The row of the object
itself does not.

The terminal app runs a file for the steps its science asks for. It prints every change
and every check, and exits with 1 when a check fails, a change is not taken, or a step
fails. It says how many changes the run did not come to, and when
something was too far out to be calculated well (ADR 0029). That is a warning, and the
number `lost_to_rounding` of an object can be checked as any other.

A scene that ships with the project has at least one check, and a note that starts
`# Expected` and says where its figures come from, as a template does (`CLAUDE.md`,
Template library). `malloy_scene_tests` runs each of them.

## Prints

A print is 64 bits worked out from where everything is and how it moves. Saving writes at
most 16 of them, spread over the run. When the file is run again and a print differs, the
program names that step: there, or since the print before it, this stopped being the run
that was saved. That happens when
another version computes something in another way, or another computer rounds
differently (docs/04 promises neither). The run is as good as before. It is not the
same one.

## What is refused

A file comes from outside. So it is read with limits: 65,536 characters in a line, 101,000
objects, 1,000 recipes, 1,000 models, 1,000,000 changes, 10,000 each of lines of notes, prints and checks,
and 1e10 for the changes times the objects, since each change copies all of them. A line of
a text has at most 32,000 bytes, a text 4,194,304, and the recipes and what they built
67,108,864 together, where each `same` counts as the whole text. A text is UTF-8 without
control characters other than tabs. The limits of a scenario file hold as well, such as
100,000 reports. The parser of scenario files and the worlds judge the values, as they do
for a change in a run (ADR 0018). An error names its line, or what it is about when it is
about the whole file. A value that only the run can judge, such as a mass a change sets, is
judged when the run comes to it.

**Saving writes the file anew.** Its comments, the lines that begin with `#`, and the order
of its lines are not kept. Notes, checks and everything else in it are.

The terminal app allows a scene the work it allows a scenario file, 1e11 units, with the
changes and the checks counted (issue #25).

**Nothing unknown is skipped.** A science, a kind of object or of model, a setting, a change or a word
that this version does not have is refused by its name. So an older version never opens a
newer file, drops what it does not understand, and saves it without.

## What is left for later

- **Several sciences in one file.** Every line says which science it is for, so that two
  of one kind can stand in a file. This version runs one in a scene, and refuses a
  second.
- **Slow and fast sciences.** One may take several steps of its own in one step of the
  scene, or one in several. Both will be whole numbers, and a science that says nothing
  takes one in one.
- **The trust label, credits, the unit time is shown in, and what is counted** (ADR 0021)
  come with the sciences that need them.
- **A picture of the state,** to open a long run at once. Going to the step where it stood
  means computing it again. A picture would be tied to what each world remembers inside.
- **Which version of the program wrote the file.** The number of the format says what a
  program must know to read it, and the prints say whether the run is the same. A version
  number would invite guessing from it.
- **Models made by hand** (ADR 0028). Each will be a second kind of `model`, with its shape in the
  scene file itself.
- **Which script made an object.** What a script made that was run by itself is in the file
  as changes, in one group, and the script is not.
