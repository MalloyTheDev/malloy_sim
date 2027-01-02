# ADR 0032 - One Scene Is Tried Many Times In Runs Of Their Own

## Status

Accepted. This is the end of step 7 of the order of work, which the owner approved on 2027-01-02
(`docs/07_POST_M5_ROADMAP.md`, ADR 0013). With it came a change of a rule: until then one thread did
all the stepping, and now a second run may be worked out on another thread beside the one that
somebody watches.

What is built is the library part, in `malloy_scene` (`try_many.hpp`). **No window asks for it
yet**, and nothing draws the results.

## Context

Which angle throws farthest? How much longer does a car need to stop from twice the speed? Is the
timestep small enough? Each is one scene that is run again and again with one number changed, and
the answer is a graph of what came of it. By hand it takes a rewind, a typed number and a note on paper
for every point.

The engine has what it takes. A run is a start and a list of changes, and gives the same numbers
each time (ADR 0022). A copy of the worlds is a whole state that steps on by itself. What was missing is
a way to say what to change, when a run is over and what to read then, and a rule for who may step it.

## Decision

### Every run is a copy of its own

`ManyRuns` is given a record, which is the start and the changes of a run, and a `Plan`. It makes each
run from a copy and never holds the run that somebody watches, so nothing it does can touch that.

**The changes of the run are made in each of them.** A driver who brakes at step 100 brakes at step
100 from every speed. If the run sets the number again by itself later on, all runs have the same
value from there on. `set_again()` tells, so that a screen can say so before it starts.

**What comes before is worked out once.** The number is set at a step that the plan names, after what
the run changes there. Until then the runs are the same.

**Each can be opened.** `record_of()` gives the record of one of them, and that run is the same to
the last bit. So a point of the graph is a run that somebody can look at, and the number that was
tried is one step of its undo.

### One number, or a list of changes

A `Vary` names a number: a value of an object, a setting, the angle or the speed of a throw. A throw
is there because it is three numbers of a velocity and one idea. Angles are in degrees, as people
type them. `can_vary()` lists what there is, with names and units.

**The timestep and the seed can be tried as well.** They belong to the start and no change can set
them, so each of those runs begins anew. With another timestep a run takes as many steps as
come nearest to the same time. That is how somebody sees whether a result settles. It is refused
when the run has changes on the way: they stand at numbers of steps, and would come at
another time.

Where one number is not enough, the plan takes the changes of each run as they are. That is how an
input of a node is tried: `malloy_nodes` works out what another value comes to.

### When a run is over, and what is read

A run ends after a number of steps, or when a number comes to a value: the ball is down again,
the car stands. The moment is found on the straight line between two steps. Where the number goes
smoothly through the value, how far off that is falls with the square of the timestep, and the results do
not jump from one step to the next. A car that stands has come to 0 somewhere in its last step
and stays there, so its time is right to one step, and its place exactly. What a change of the
run does at a step ends the run at that step. A number has to come from the other side, so a ball that begins on the ground does not end its run
there. A run that never comes to its end has no result, and says so. To give the last number
instead would put a wrong point on the graph.

What is read has the names that the checks of a scene file use. It is the value at the end, or the
largest or the smallest on the way.

### A run that fails stays in the table

A mass below 0 is refused by the same judges as everywhere (ADR 0018). That run says why and the
others go on. A run in which a thing went too far out for its numbers is done and carries the
warning of ADR 0029.

### The library starts no thread

`go_on(steps)` does a piece of the work and comes back, and what is finished can be read in
between. Whoever has a thread to spare calls it there. The window will have one such thread, hand
over copies of the results, and stop it when somebody asks. How the work is cut up changes no
result, which a test holds.

The rule is now: **one thread steps a run.** Another thread may step other whole runs, made from
copies, and may read files, run scripts and build shapes. It gets a copy and hands back a finished
thing. No two threads ever touch one run, so no world needs a lock and none has one.

## Alternatives rejected

| Alternative | Why not |
|---|---|
| Several runs at once, one on each core | The results would be the same, and the computer would be busy with them while somebody watches the run. One thread is enough to begin with, and nothing here stands in the way of more |
| The library starts the thread | Each front end has its own way to wait and to stop. A library without threads can be tested without them |
| A function that is asked for the change and for the result | It could do anything, and could not be shown, compared or saved. A plan is plain data |
| Going back in the run that is watched and changing it there | The one on the screen would stand still, and its later changes would be lost |
| Ending at the first step past the value | The result would jump by what a step moves, which hides small differences |
| The value of the last step for a run that did not come to its end | It looks like a result and is none |
| Leaving out the later changes of the run | It would be another scene than the one that is asked about |

## Consequences

- At most 1,000 runs, 20 results each, and 10^12 steps for all of them. How many steps it will be
  at most is known before the first one.
- A number that is read at every step costs time: an end, a largest or a smallest takes 1
  to 4 microseconds more a step in a small scene, and up to 15 with water in pipes, which can be longer than the step. A value at the end costs nothing.
- Every result is as good as the run: a timestep that is too large is too large in all of them.
- A solid thing that lands is not at the height of the floor to the last digit. It goes into the floor by
  some of what it moves in a step, is pushed out again and comes to rest about 5e-7 m under it. So the
  smallest height reads how far it went in, and an end should be a little above the floor.
- A plan is not saved. It is no part of the scene, and the lab view keeps its layout in no file yet.

**Not built:** the window's part, which are the panel, the graph and the thread, and the nodes that
watch a run (ADR 0027).

## Related

- ADR 0012: the screen reads finished copies, and one thread steps the run.
- ADR 0018: the parser and the world judge a value.
- ADR 0022: a run is a start and its changes.
- ADR 0027: nodes, and the ones that watch.
- ADR 0029: a world says when something is too far out.
