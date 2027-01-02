# 16 - Scripts

A script is a text file in the language Lua that makes objects for a scene (ADR 0025). It
is for what would take too long by hand: a ring of 200 stones, a solar system, a gas. It
can offer some of its numbers in boxes, so that someone else can change them without
reading it.

A script only makes objects. It does not set the gravity, run the scene or compute any
physics. What it made is added as one change, which one undo takes back.

`scripts/` has four to start from: a ring of dominoes, planets on circular orbits, a chain
of beads, and a gas.

## In the window

Open a scene and choose the **Script** tab. It has a short script that fits the scene to begin
with, and **Examples** has the four of `scripts/`.

![The Script tab: a ring of 24 dominoes round a stack of boxes, beside the script that made it](images/script.png)

- The script runs by itself when you stop typing, beside the window. Under the text it says how
  many things it makes, or which line is wrong. Nothing is in the scene yet.
- **Add to the scene** puts them in, at the step where the scene stands. Undo takes them out.
- **Make it again** is there while that was the last change, and the scene is not before it. Change a number in its box, or
  the text, and it puts the new things in place of the old ones.
- **Save script** writes the text to a `.lua` file. A scene file keeps what was made, and not
  the script.

## As a node

A script can also be a node in a graph (`docs/17_NODES.md`). Each `param()` is then an input that
other nodes can feed, and what the script makes goes out along a wire. One that came from
somebody else does not run before you allow it.

## In a program

Two calls do the same:

```cpp
const script::Result made = script::run_script(text, run.now());
const script::Added added = script::add_to(run, made.made);
```

## A first script

```lua
-- A ring of boxes, each turned to face the middle.
local count = param("Boxes", 12, 3, 30)

for i = 1, count do
  local angle = 360 * i / count
  box {
    name = "box " .. i,
    mass = 1,
    size = {0.2, 0.6, 1},
    at = {3 * math.cos(math.rad(angle)), 3 * math.sin(math.rad(angle)), 0.5},
    angle = angle,
  }
end
```

`--` starts a comment. `local` gives a value a name. `..` joins text. `for i = 1, count do`
repeats what stands before its `end`.

## What can be made

Which ones there are depends on the science of the scene. Nothing can be made for water in tanks
and pipes yet.

| Science | Object | Values it needs | Values that can be left out |
|---|---|---|---|
| `nbody3d` | `body` | mass | at, velocity |
| `particles3d` | `particle` | mass, radius | at, velocity |
| `rigid3d` | `box` | mass, size | at, axis, angle, velocity, spin |
| `rigid3d` | `ball` | mass, radius | at, axis, angle, velocity, spin |
| `rigid3d` | `body` | mass, inertia | radius, at, axis, angle, velocity, spin |
| `rigid3d` | `plane` | normal | offset |
| `springs3d` | `bead` | mass | at, velocity |
| `springs3d` | `spring` | a, b, stiffness | length, damping |
| `charges3d` | `charge` | mass, charge | at, velocity |
| `cars` | `stretch` | length | grade |
| `cars` | `car` | mass | turning_mass, drag_constant, drag_linear, drag_square, drive_force, power, speed_limit, grip, throttle, brake, at, velocity |

- **What is left out** is 0. An `axis` is `{0, 0, 1}`, a `grip` is 1, and a spring is as
  long as its ends are apart.
- **Places and directions** are three numbers in braces, `{x, y, z}`. For a car `at` and
  `velocity` are one number each, along its road, and the stretches make that road one after
  the other (`docs/14_SCENE_FILE.md`, which says what each value means). A new stretch goes to the
  end of the road. A car that already stands there keeps its distance, so its height can
  change.
- **A car drives** when it has a `drive_force`, a `power` and a `throttle` above 0. A
  `speed_limit` of 0 is no limit.
- **`size`** is the whole width, depth and height of a box. A scene file and the
  libraries keep half of each.
- **`angle`** is in degrees, about `axis`. `spin` is in radians for a unit of time, about
  the object's own axes, as the inspector shows it.
- **`inertia`** is the three principal moments of inertia of a body whose shape is not
  known. With a `radius` it also collides, as a ball.
- **`name`** is optional. Two objects of one script cannot have the same.
- **Units** are those of the scene.

What a call gives can be kept and read: `local b = box{...}`, then `b.at[3]` or `b.mass`. A
spring takes two of them: `spring{a = first, b = second, stiffness = 100}`. An object is not
changed after it is made, and `b.at` is a copy of its place, as `scene.gravity` is of that of
the scene.

## Numbers that others can change

`param("Boxes", 12, 3, 30)` offers a number called Boxes that starts at 12 and can be from
3 to 30. The last two can be left out. If all of them are whole numbers, so is the value.
Write `3.0` for one that need not be.

## What else there is

| | |
|---|---|
| `scene` | What the script is for, to read: `scene.science`, `scene.units`, `scene.dt`, and the settings of its science by their names in a file, such as `scene.g`, `scene.gravity[3]` or `scene.bounds.min_x`. With cars `scene.gravity` is one number |
| `random(7)` | A stream of random numbers: `local r = random(7)`, then `r()` from 0 to 1, or `r(low, high)`. The same number gives the same stream on every computer |
| `print(...)` | Shows a line, for finding out what a script does |
| `error("text")`, `assert(value, "text")` | Stop with a reason |
| `type`, `tostring`, `ipairs` | As in Lua |
| `pairs` | As in Lua, and always in the order of the keys: numbers from the smallest, then names, with capitals before small letters |
| `math` | abs, acos, asin, atan, ceil, cos, deg, exp, floor, fmod, huge, log, max, min, pi, rad, sin, sqrt, tan, tointeger |
| `table` | `concat(list, between)`, insert, remove, `unpack(list)` (200 values at most) |
| `string` | format, without `%a`, `%p` and `%q` |

Three things surprise people who know other languages. Lists count from 1. `3 / 2` is 1.5
and `3 // 2` is 1. `for x = 0, 0.3, 0.1` stops at 0.2, because 0.1 is not exact, so count in
whole numbers and divide.

The word `global`, new in Lua 5.5, is of no use here. Give values a name with `local`.

## What is left out, and why

A script comes from outside, and it may have a mistake. So it has no way to files, the
network, other programs or the rest of this one, and it always comes to an end:

| Limit | |
|---|---|
| Instructions | 50,000,000, which take about 0.2 s |
| Time | 5 s, reading the script included |
| Memory | 64 MB for what the script keeps, 64 KB for one piece of text, and 1,000,000 values in a list that a function goes through |
| Printing | 200 lines of 1000 letters |
| Numbers to change | 100 |
| The script itself | 256 KB |
| Objects | 10,000 |

Functions of Lua that could get round one of these, or give another result each time, are
not there: `pcall`, `coroutine`, `setmetatable`, `load`, `string.rep`, the searches in text,
`table.sort`, `table.move` and `math.random`. Asking for one says so.

The scene has limits of its own, those of a scenario file. A scene of boxes alone holds
about 700, since each can touch every other.

A script gives the same objects every time. On another system the last digit of a `sin` or
a `^` may differ.

An error says the line and what is wrong: `line 12: box: there is no 'sise', did you mean
'size'?`. When the memory or the time runs out it may say near which line, or none. What the world refuses
about one object, such as a negative mass, is said with the
line of that object, and what it refuses about all of them together has no line. Then
nothing is added.
