# ADR 0025 - Scripts Fill A Scene

## Status

Accepted. The owner approved scripts in Lua 5.5.1 on 2027-01-01 (ADR 0018), and one scene
for every science later that day (ADR 0013, section 3). This record says how the two meet.

What is built is the library `malloy_script`, four scripts, and the Script tab of the window
(`docs/11`, section 7.7).
The scope report is `docs/research/scenario-making/SCOPE.md`, part three.

## Context

ADR 0018 had a script build a draft: the whole start of one scenario, with its type, its
timestep and its gravity. Since then the scene has become what people make (ADR 0022). A
scene has its settings already, can hold what was made by hand, and may be running. A
script that made a whole scenario would throw all of that away.

## Decision

**A script makes objects and nothing else.** It gets the scene to read, and what it makes
is added to the run as one change, in one group. So it is undone in one go, saved in the
scene file like any other change, and works in a scene that is running. It sets no
timestep, units, gravity or run length. It computes no physics and is never called in a
step (`CLAUDE.md`, What this is NOT).

**Objects carry names and not places in a list.** `bead{...}` gives back something a spring
can hold. A script can name an object, and two of one script cannot have the same name, so
that a later version can tell which is which when a script is run again.

**People write what they can measure.** A box has its whole `size`, and an `angle` is in
degrees. The files and the libraries keep half widths and radians.

**Lua is in one library and shows in no header.** `malloy_script` is above the scene, and no
library links it. Lua is fetched by its tag and checked by its SHA-256, and is compiled from
one file, as C++, so that an error in it runs destructors. Input, output, packages, the
system, coroutines and debugging are not in the program. `MALLOY_BUILD_SCRIPT` is OFF, so a
plain build fetches nothing, and the viewer's build has it. It is not in the package
`malloy` (ADR 0019).

**A script always comes to an end and always gives the same.**

- It is stopped after a number of instructions, and by the clock, for what can take long
  within one. The clock is looked at while the script is read, too: reading a long chain of
  `or` takes time that grows with the square of its length. The clock can only refuse, so it
  changes no result.
- Lua gets its memory from a function that says no past a limit, and when the time is over:
  close to the limit, each new table can set off a search through all of them for what can
  go. One piece of text has a limit as well, since a single instruction can copy or compare
  it.
- Whatever can catch the stop, run while the count is off, or work for long uncounted is
  left out. In trials with Lua 5.5.1, `pcall`, `xpcall`, finalizers (`__gc`), pattern
  searches, `string.rep` and `table.move` did one of these, and `table.sort` gave equal
  items in another order each time. Coroutines and metatables go as well, as no script needs
  them to place objects.
- The functions that go through a list or a table are our own. Lua takes a list with holes
  for one of almost any length, and one `table.insert` of Lua's would then go on for years.
- `pairs` goes by the order of the keys, and refuses those that have none. Lua's own order
  depends on addresses, also on those of keys that are gone. So did what `#` gives for a list
  with holes, and that search is our own as well.
- No text shows an address. Text is compared by its bytes, and a number is written the same
  way in every country and on every system. Random numbers come from a stream that the script
  starts with a number, by a generator that the C++ standard fixes. What is left is the last
  digit of a `sin` or a `^`, which another system may round in another way (docs/04).

**The world is the judge,** as for any other change. What it refuses about an object is said
with the line of the script that made it, and then nothing is added.

## Rejected alternatives

| Alternative | Why not |
|---|---|
| A script that makes a whole scenario, as ADR 0018 had it | It could not add to a scene, and a scene has the settings already |
| Calling a script during a step | The rule against scripts that compute physics. It would also end the promise that a record gives the same run |
| Lua as C | An error would jump over the destructors of the functions that call it |
| All of Lua's standard library, with limits around it | The trials above got past the limits in several ways |
| Keeping the script in the scene file | A file that runs code when it is opened. A scene keeps what was made |

## Consequences

- One more dependency (MIT), in the viewer's build and in the library, with its notice in
  any binary that contains it.
- Running a script again after changing a number means undoing the first time. To keep what
  was changed by hand in between, a scene has to know which script made what. That comes
  with the nodes (step 7), which need the same.
- Orbits, rings and grids as ready-made helpers are not there. The formula of an orbit is
  physics and belongs in `malloy_nbody` first.
