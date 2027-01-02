# Scope report: tanks, pipes and pumps (step 5, everyday pressure)

Written 2027-01-01 and 02 against `main` at `42d6fc4`, as ADR 0013, section 4, asks before any
code. The owner approved it on 2027-01-02, with ADR 0026.

**Where it stands.** The library of section 5 is in, with its tests and its place in the
package. So are its place in a scene and six scene files (sections 11 and 12), which the terminal
app runs. Its screens (sections 6 and 7) are not built.

**Since it was written** cars are in a scene (ADR 0024), so a science without a `.scn` type has
a worked example to follow. Scripts can fill a scene (ADR 0025), and the lab shows what theory
says beside what a run measures.

Evidence is marked **run** (computed), **read** (in this repository or in a source that was
opened), **worked out** (on paper), **guess**, or **inferred**.

The library was first written and tested as a trial outside the repository. Numbers marked
**run** were computed with that trial, by GCC 13 and Clang 18, which printed the same tables of
results.

## 1. Need and consumer

The owner asked for water science that is not only planets: pressure and what goes with it, in a
world that is changed while it runs, with numbers a researcher can use and a library a game can
link. The consumers are:

- **A person in the app** who puts up a tank, drills a hole, joins a pipe, turns a valve or a
  pump, and reads pressure, flow, power and where the energy went.
- **A game or another program** that wants plumbing that behaves: levels, flows, pressures, jets.
- **Later steps here.** Boats need pressure at depth (step 9), and the kettle and the power plant
  need feed water and pumps (11, 13).

## 2. Scope

**In this step**

- One library, `malloy_pipes`: open tanks, junctions, lakes (also a town's mains), and one kind of
  pipe. A hole, a tap, a nozzle, a valve, a check valve and a pump are values of a pipe.
- Water that has weight and has to be set moving, so it swings and takes time to start.
- Calls to change all of it while it runs (ADR 0020).
- Functions that need no run: pressure at depth, the push on a wall and where it acts, stress in a
  pipe wall, how high suction can lift, and water's density, viscosity and boiling pressure by
  temperature.

**Out of scope, with the reason**

| Left out | Why |
|---|---|
| The bang when a valve is slammed (water hammer) | It travels at up to 1.5 km/s and needs a pipe cut into cells. It is the natural next piece. Here the size of the bang is given as a warning |
| Air in pipes, half-full pipes, a siphon that breaks | Needs a moving front of water in each pipe |
| Sealed tanks with gas, tanks with leaning walls | Small additions later. Each needs its own energy term to keep the books exact |
| Waves, swirl, splashes in a tank | Steps 10 and 18. Here the surface is flat |
| Things that float | Step 9 |
| Heat in the water | Step 6. The library already counts what heat will need |
| Two liquids | The density is one number for the whole world |
| The press, the spinning bucket, air trapped in a tube | One-line formulas with no flow. They can be lab cards later |

## 3. The model

SI units. H is the energy of the water as a height, in m: height + pressure/(density g) + v^2/2g.

**Vessels**

| Kind | Fields | Rule |
|---|---|---|
| Tank | `area`, `height`, `level`, `elevation` (its floor), `inflow` | area dL/dt = what flows in, less what flows out. Over the rim it spills |
| Junction | `elevation`, `inflow` | what flows in flows out |
| Lake | `elevation` (its surface) | stays where it is |

They are called vessels and not nodes, since a node is a word of the node graphs (step 7).
`inflow` below 0 is taken out, and only while there is water, or at a junction pressure: in full
from 0.1 m of head on, and less below.

**Pipe**, from one end to the other. An end is a vessel or the open air, and has a mouth at a
height.

```text
length/(g bore) dQ/dt = H_from - H_to + pump - [ f L/D + loss + K(valve) + leaving ] v|v| / 2g
```

| Part | Law | Source |
|---|---|---|
| Friction f | 64/Re up to Re 2,000. Colebrook from 4,000. Between them a cubic that meets both with their slopes | textbook; Colebrook 1939; the cubic is ours |
| Way out | the speed is lost where a pipe ends in water, and goes with the jet into the air | textbook |
| Hole | into the air: no loss, and a jet narrower than the hole, D sqrt(Cd), Cd 0.61. Into water: the loss that makes the same flow, both ways, 1/Cd^2 - 1 | Lienhard 1984, **read**; the second **worked out** |
| Valve | K = (1/(o Cc) - 1)^2, Cc = 0.63 + 0.37 o^3, o the share of the area that is open | after Weisbach. The formula for Cc was not found at a source |
| Pump | lift = head (s^2 - s^(2-n) (Q/Qmax)^n), s its speed. Nothing jumps as it slows to a stop | the affinity laws, **read** (USDA). Driven faster than it lifts, or standing still, it is in the way like a bend, and with a curve from a nameplate its shaft goes on as at its last lift. Both are guesses. Against a shut valve it takes power all the same |
| Pump efficiency | a parabola round its best flow | **run** against the USDA pump |

**Mouths.** Water enters a mouth only while the surface is above it. A mouth above the surface
pours. A tank that runs down to a mouth stays there, and the pipe gets what flows in: it is
"starved". Nothing comes in from the open air.

What the model assumes and what that costs: section 8.

## 4. The step

All flows and levels are solved together, once for each step. There is **no largest step**. The
formulas are in docs/04, How pipes step.

For each pipe the step uses a flow between its start and its end, x = Q0 + w (Q1 - Q0), and the
same for each level. With w = 1/2 this is the implicit midpoint. Where a pipe is much quicker than
dt that would ring, so w moves towards 1, just far enough that it does not. All pipes that hang
together through junctions share one w, and it is 1 for the one step after a valve was shut, a tap
was turned or a pipe was joined on. A demand that is moved a little in every step keeps it at 1 for
as long as it moves, and so does one that is only partly met. The pipes of a tank that is small for
the step share the tank's. Without that, what runs at a junction would never add up again, and the
pressure there would flicker for ever. The first review found that.

| Promise | Why it holds |
|---|---|
| Second order while dt can follow the water | w is exactly 1/2 then. **Run:** the order is 2.00. **Not so** where a small hole, or a short pipe with a big loss, sits at a junction: it is quick, and it makes all that hangs on the junction less exact. Section 8 has the size of it |
| No water is lost, at any dt, to rounding | the same x dt leaves one end and enters the other |
| The energy books close to rounding, at any dt | each pipe's line times x dt adds up over the network. What the size of the step costs is (w - 1/2) times a square. It is never below 0 and is **booked on a line of its own** |
| Flows add up at every junction after every step, and no pipe draws a tank below its mouth | the choice of w. **Run:** asked after every step of 2 million random steps |
| One answer for the flows and levels | more pressure at one place never lowers it at another (an M-function, Rheinboldt 1970) |
| One answer for the pressures | not by nature: where nothing runs and a valve cuts a part off, many would do. See below |
| A run repeats to the last bit | with the same program on the same system: one fixed order, nothing random |
| The same with another compiler or computer | **no.** Friction needs log10 and powers, and those differ. GCC and Clang already refuse different steps of a day |

**Parts that are cut off.** Shut the tap behind a pump or a check valve, and any pressure above the
pump's keeps the valve shut. The part then gets the least that does so, as a real valve leaves it.
With only a limit from above, as ahead of a check valve, or under an open tap that nothing reaches,
it gets the most that lets nothing out. A closed ring has no limit at all: its pressure is
`unknown`, and no number may be shown. The second review found the pressure of the jolt standing
there for ever. Now it is right from the next step on, at five values of dt (**run**), and in 1,500
random networks left alone it is the one that `steady()` gives (**run**).

**How it is solved.** Newton on the heads with a sparse matrix. If that stalls, one vessel at a
time by halving, then Newton again. If even that fails, the step is taken in two halves, with the
same books. In 2 million steps of random networks, made to be awkward and changed while they run,
this found the answer every time at steps of up to ten minutes, and refused 8 longer ones that may
have had an answer (**run**, GCC). In a shorter search Clang's build refused two, one of them
of 23 hours. That is a search and not a proof.

**When there is no answer.** More water is put into junctions than can leave them. This is decided
before solving, as a largest-flow problem (Ford and Fulkerson 1956), and agreed with a test of every
group of junctions in 4,000 small networks (**run**). The step fails at once, nothing changes, and
`trapped_junction()` names a place.

## 5. The library

Nothing derived from anything (ADR 0006). It links `malloy::math`, `malloy::sim_core` and
`malloy::time` only, and was about 3,200 lines with the headers when it came in. The headers are
the word on the interface. This is its outline:

```cpp
namespace malloy::pipes

struct Vessel;  struct Pipe;  struct End;       // section 3, and their is_valid()
struct VesselTally;  struct PipeTally;          // volumes and energies since it joined
struct PipeSettings;                            // gravity, density, viscosity, vapor and air pressure
Pipe hole(from, to, diameter, discharge);       // drill() in the wall of a tank, and fit_pump()
                                                // from one point or three

class PipeWorld
{
    PipeWorld(SimulationSettings, PipeSettings, std::vector<Vessel>, std::vector<Pipe>);
    validate(), step();
    add_vessel, remove_vessel, replace_vessel, add_pipe, remove_pipe, replace_pipe,
    set_pipe_settings;
    set_opening, set_pump_speed, set_inflow;    // one value, and the rest as it is now
    pour(vessel, volume);                       // the push of this science: a bucket of water
    std::optional<Reading> reading() const;     // heads, pressures, flows, losses, over the next step
    std::optional<Reading> steady() const;      // where it would settle with the levels held
    std::optional<std::size_t> trapped_junction() const;
    vessels(), pipes(), their tallies, heads(), settings, tick_count(), elapsed_time();
};

water_at(celsius), pressure_at_depth, wall_push, hoop_stress, suction_limit, friction_factor,
pump_lift, pump_power, valve_loss, jet_speed, jet_force, hammer_pressure, stored_volume,
potential_energy, kinetic_energy
```

How it keeps ADR 0020:

- A refused call changes nothing, and a failed step puts everything back.
- New things go last. Removing a vessel renumbers the ends of the pipes.
- `replace` keeps the tally. But a pipe's flow and a tank's level sit in the same structs, so
  replacing with a copy that was kept from before sets them back. For a valve, a pump and a demand
  there are calls that change one value.
- **The height of an end in the air is from the world's zero**, and that of an end in a tank from its
  floor. Who moves a tank moves the open ends of its holes and taps too, or a hole gives another
  flow. A scene has to do it as one group.
- **A vessel that a pipe holds is not removed.** ADR 0020 lets springs go with their body. Here the
  pipe holds moving water and a tally, so the caller takes it away first.
- `heads()`, where the next search begins, are part of the state: copied and put back with the rest.

**Cost** for one step at dt 1/60, one thread, GCC Release (**run**):

| | Running | Something changed in every step |
|---|---:|---:|
| 1 pipe | 0.003 ms | 0.003 |
| 14 pipes, a house or a small works | 0.03 | 0.02 |
| 86 pipes | 0.15 | 0.13, longest 4 |
| 926 pipes in rings | 1.4 | 1.7, longest 28 |
| 9,942 pipes in rings | 40 | 35, longest 61 |
| 10,000 pipes, streets that end | 6 | 5, longest 11 |

The same runs took 3 to 6 times as long while the computer was busy with other work.

So up to about 1,000 pipes run live. A whole town of 10,000 in rings does not. `reading()` costs as
much as a step, so it is for once in each drawn frame and not once for each label. Now and then a
small network is hard to solve: at dt 1 or 10 s single steps of 5 to 11 pipes took 20 to 90 ms, and
two took 300 and 490. At dt 1/60 none of 510,000 passed 20 ms (**run**).

## 6. World view

None of this is drawn. Most of the numbers and words below are in the inspector's rows (`inspect()`).

| Thing | Looks like | Beside it | Live |
|---|---|---|---|
| Tank | cut open or clear, water up to its level | depth; pressure at the floor | fill, pour, drill, make higher, move |
| Lake, mains | a flat sheet, or a gauge | "Mains, 4.0 bar" | raise or lower |
| Pipe | a tube, with marks that run at the water's speed | flow, L/s | width, length, bends |
| Valve | a wheel on the pipe | "40 % of the area open" | a slider |
| Pump | a round housing and a motor | power it takes, W, also against a shut valve | speed, 0 is off |
| Tap, hole, nozzle | the end of a pipe and its jet | flow | open and shut |

The numbers for the panel of each, all from the library:

| Panel | Rows |
|---|---|
| Tank | water depth, filled from outside or taken out, water in it, pressure at the floor, push on one wall and where it acts, what ran over |
| Pipe | length, inside width, wall roughness and bends (marked as guesses), flow, speed, Reynolds number, pressure at each end, lost to friction, and the bang if a valve slammed shut |
| Pump | speed, most lift, most flow, efficiency (a guess unless measured), its lift now, power into the water and power taken, pressure at its inlet against boiling |
| Tap or hole | open share, flow, speed and push of the jet |

- The jet is drawn from the speed the library gives. Water that has left is gone from the run.
- Pipes can be colored by pressure, with the numbers beside them.
- A new pipe puts its mouth under the water by itself. A mouth above it draws nothing, which is easy
  to do by mistake.
- On screen the units are L/s, bar or kPa, mm and degrees C. The run is in SI.

**What the screen has to say**

| When | Words |
|---|---|
| Pressure below boiling | "Real water would tear here. Do not trust the numbers of this pipe." |
| A demand that is not met | "Nobody gets water here", from `inflow` in the reading |
| A closed ring (`unknown`) | "No pressure is set here. Join a tank or a mains." No number |
| A valve is shut at once | "A real pipe would bang: up to + 57 bar." (3.9 m/s in the house's supply pipe, all taps shut together, in a stiff pipe. Plastic gives far less. **Worked out**) |
| A step with a jolt (`jolted` in the reading): a valve shut, a tap turned, a hole or a pipe added, a mouth fallen dry | no pressure for that one step: it depends on dt and means nothing. `boils` is never set by it |
| Starved | "Not enough water reaches this pipe." |
| A failed step | "Water is pushed into Junction 3 and cannot get out." |
| The step's own loss is over a few percent | "The step is too long to follow this." Water stopped by a shut valve has a line of its own, since no shorter step would save it |
| A scene with a network, a wall or a pipe stress | "Not for designing a real water supply, a dam or a pressure vessel." |

**The approved drawings.** This library can fill the blue pipes and the three feed pumps of the
drawing of a power plant, without their temperatures. The start screen shows "Tanks, pipes and
pumps" as planned. Waves and things that float come with steps 9 and 10.

`malloy_view3d` needs an upright and a slanted cylinder, a clear or cut-open tank, and picking on a
pipe. It needs no water surface: the water is flat.

## 7. Lab view

None of this is built either.

| Graph | Lines |
|---|---|
| Level and flow over time | the run, the known answer dashed, and the gap on its own scale |
| Pressure along the way | the height of the pipe, and the pressure above it. It has distance and not time along its foot |
| Pump and pipes | what the pump gives and what the pipes ask. They cross where it runs |
| Where the energy went | in: pumps, inflow. Out: friction, bends, falling, jets, spill. In less out |

| Test | Compared with | What a gap means |
|---|---|---|
| A tank empties | the square root law | the error of the step |
| Water swings in a U-tube | its period, for a small swing | the error of the step |
| Slow flow in a thin pipe | Hagen and Poiseuille | the error of the sums |
| A long pipe starts | v tanh(t/tau) | the error of the step |
| Smooth pipe | Princeton's measurements | the friction formula. It does not go away with a smaller step, and the table has to say so |
| Surge tank | measured levels, if their terms allow | the whole model |

There are two books, side by side: **water** in m3 and **energy** in J. "Lost by the step itself" has
its own line and is never hidden in friction. One switch says whether pressures are above the air or
count it.

## 8. What it cannot be trusted for

| Number | Good for | Not for |
|---|---|---|
| Pressure of still water, push on a wall | as exact as the density | deep sea: 2.5 % low at the deepest floor |
| Emptying a tank | the shape of the curve, and comparing holes | the time of a real one. Sharp holes have coefficients of 0.595 to 0.72, and real holes of all kinds 0.57 to 0.84 (**read**). In the one lab that measured a hole's coefficient and its emptying time, the tank emptied 13 to 17 % faster than the coefficient says, and nobody settled why |
| Friction in a smooth pipe | 0.6 to 2.2 % low from Re 3e4 to 1e7 (**run** against Princeton) | |
| Friction in a rough pipe | comparing pipes | no measured check was found. Roughness is a guess from a list |
| Re 2,000 to 4,000 | | anything: real pipes differ there |
| A valve | the trend. For a round gate 8 to 18 % low from 0.16 to 0.61 open, for a square one up to 14 % high when nearly shut (**run** against Weisbach's table) | above 0.61: too low by a third at 0.74 and by half at 0.86, and only a fifth of the real one at 0.95 (0.013 for 0.07). Little is lost there, so the flow is off by much less wherever the pipe is long |
| A pump with three points of its curve typed in | lift within 1 % everywhere, power within 2 % around its best flow (**run**, one pump) | its power elsewhere: 12 % high at a fifth of the best flow and at the far end, 21 % at no flow. Close to where it lifts no more the power falls to 0, which no real pump does |
| A pump from its name plate alone | a rough idea: 14 % high at no flow for that pump | |
| A swing in a network with a small leak, or a demand that is partly met or always moving | that it swings, and how fast | how long it goes on. The U-tube of section 11 with a 1 mm hole at its lowest point: 77 mm are left after 12 s at dt 1/60 where it should be 115, and 113 at dt 1/1000 (**run**). "Lost by the step" says so: 41 % of all losses |
| Steps of hours | levels that change over days | a fast thing inside them. A film of 1/1000 of what a step brings stays over a rim or a mouth |
| How fast flow starts | wide pipes, after a turbulent start | thick liquids: a smooth start takes 0.72 of its real time |
| Peaks when a valve shuts | | never. There are no pressure waves |
| The energy books | that the sums lose nothing | that the pipes are right. A wrong friction balances just as well. And at a starved mouth the heat is whatever is left over, so there the books only show that it is never below 0 |

**Trust labels** (ADR 0021)

| Scene | Label |
|---|---|
| Still water, the push on a wall | Exact law |
| Slow flow in a long thin pipe | Exact law |
| One smooth pipe | can earn "Good if inputs are measured", from the Princeton data |
| Tank and hole; surge tank | "Right shape, rough numbers" at first. The surge tank can earn the better label when its data may ship |
| U-tube, pump, house, tower, network, siphon | Right shape, rough numbers |

EPANET agreeing does not raise a label. It is another program with the same equations, and not the
world.

## 9. Data and terms

| Data | For | Terms | In the repository |
|---|---|---|---|
| IAPWS SR6-08: density, viscosity | `water_at` | may be published, with credit (**read**) | yes |
| Vapor pressure, Wagner and Pruss 1993 | `water_at` | a published formula, cited | yes |
| EPANET's tables of roughness and fittings | the lists in the app | public domain (**read**, EPA) | may be, with credit. They come with the screens |
| EPANET's example network Net1 | a check from outside | comes with the program. That the same terms hold is **inferred** | no need to |
| A pump's measured curve, USDA handbook | test, example pump | US government work, no notice seen (**inferred** public domain) | yes, "example pump, USDA handbook" |
| Weisbach's gates, Britannica 1911 | test | public domain | yes |
| Princeton Superpipe, 5 rows | test | journal paper, no data licence | single numbers in a test, cited |
| Surge tank, University of KwaZulu-Natal | the best measured check | **none stated** | **no**, only what the comparison gave. See section 16 |
| Other tank and jet data | looked at | unclear or weak | no |

All of it was read as text taken out of the pages, and not compared with the originals by eye. That
is still to be done before a version is published. No GPL source was opened. This is not legal
advice.

## 10. Checks, and how close they came

Tolerances for everything that moves were worked out from the step's error law. Those against
published measurements (Princeton, the valve, the pump, EPANET's flows) were set after the gap was
seen: they keep a known gap where it is and prove nothing. Known answers are written again in the
tests and never taken from the library. All **run**, with the trial.

| Check | Known answer | Error at dt 1/60, over the size of the thing |
|---|---|---|
| A tank empties through a hole | square root law | 2.0e-7 |
| Water swings in a U-tube | closed form | 1.9e-4, and 1.6e-7 once the step's known lag is counted |
| Surge tank without friction: top, half a period | closed form | 2.7e-8, 9.3e-7 |
| A long pipe starts | tanh | 5.1e-6 |
| Thick oil starts within 0.17 s | 1 - exp | 3.2e-4 |
| Two tanks level out, slow and fast flow | closed forms | 2.0e-8, 4.8e-7 |
| Venturi, three lakes, pump and pipe, in a row, side by side, two loops | by hand, Hardy Cross | 2e-11 or better |
| Two tanks, a lake, a junction, a pump and four pipes for 2 minutes | scipy, its own solver | 1.2e-8 m |
| Networks of 13 to 62 pipes at rest | scipy, same equations | 3e-10 m |
| The same | EPANET 2.2 | up to 3.2 cm of head and 0.2 % of the largest flow |
| 2 million random steps, dt from a nanosecond to thirty years, changed while they run | the books | water 3.1e-13 at worst, energy 5e-13, over what went through |
| A tap is shut behind a check valve or a pump, two pumps against each other, at five values of dt | the height that keeps the valve shut | 1e-6 m or better, from the next step on |
| A tap is shut, a demand turned, a pipe joined on, at four values of dt | the pressure where it settles | settled, no flicker |
| `water_at` | IAPWS check values | every printed digit |

The EPANET gap has two causes. EPANET uses a fit in place of Colebrook's equation (up to 3.1 %
apart), and it loses no speed where a pipe ends in a tank. With those two put into scipy it gives
EPANET's heads to 1e-4 m.

**Against the world**

| Check | Result |
|---|---|
| Surge tank of a laboratory, 10.4 m of 45 mm pipe. Nothing fitted, started at its first top | the next five tops and bottoms within 8 mm and 1.8 s. The measured times are whole seconds. Ours dies away too slowly: its last swing is about 30 % too large |
| The same, from the closing of the valve | **not usable:** the start and the closing time are not given, and the first top comes out about 30 % too high |
| Princeton's smooth pipe, 5 points | 0.6 to 4.1 % low |
| A network with measured pressures; a full pipe that starts | **no public data was found.** Both rest on other programs and formulas |

**Deliberate defects.** 142 were put into the library one at a time: signs, forgotten terms, misread
digits, wrong weights, books that leave something out. The tests catch all 142.

**In the repository.** `malloy_pipes_tests` holds the tests above that need no outside program.
scipy, EPANET, the long search, the defects, the surge tank and the timing were done once with the
trial and are not in CTest.

**Budget** at dt 1/60: 2e-4 of a level or a flow for what takes two seconds or longer, in a network
without a leak or a moving demand (section 8). The data is at least fifty times less certain.

## 11. In a scene file

Built, as ADR 0022 and `docs/14_SCENE_FILE.md` have it: a place in the scene file and no `.scn` type,
and the templates are scene files, `scenes/water_*.mscene`. docs/14 is what holds. This is its form:

```text
science 9 pipes "Water"
setting 9 dt 0.1
setting 9 gravity 9.80665
setting 9 steps 36000
setting 9 density 998.2071
setting 9 viscosity 0.0010016
setting 9 vapor_pressure 2339
setting 9 air_pressure 101325

object 1 in 9 tank "Rain barrel" <area> <height> <level> <elevation> <inflow> <x> <y>
object 2 in 9 junction "Meter"   <elevation> <inflow> <x> <y>
object 3 in 9 lake "Mains"       <elevation> <x> <y>
object 4 in 9 pipe "Tap" <length> <diameter> <from> <from_height> <to> <to_height> <roughness> ...
change 8800 1 set 4 opening 0.4
check 8779 1 water_depth 0.22501 tol 5e-6
change 9000 1 pour 1 0.01
```

- The tank's line starts with `area` and the pipe's with `length`, since a minus there is wrong.
  An `elevation` below 0 is right.
- An end is an Id, as for a spring. **0 is the open air.** No object ever has the number 0.
- `pour` is a seventh kind of change, beside `push`.
- Removing a tank takes its pipes with it in one group, pipes first.
- A tank has a height but no place on the ground: x and y are for the drawing, and the scene keeps
  them beside the world. The library needs only heights.
- The liquid is three settings, each with a name of its own, as every setting of a scene has one
  name and one kind of number. The approved report had them on one line.
- A pipe that goes over a wall gets a junction at its top. Otherwise nothing would notice that the
  water tears there.

**Time.** Draining takes hours and swinging takes seconds. At dt 0.1 a small works runs at
"1 minute a second" in 0.02 s of each second (**worked out** from 14 pipes). Beside crates at dt
0.001 it should step once in 100 steps of the scene.

**Templates.** Each has numbers from the library, at dt 1/60, next to an answer worked out without
it (**run**).

| Template | Check | Library | Known |
|---|---|---:|---:|
| Rain barrel with a hole | level at half its time | 0.22496 m | 0.22496 |
| Two tanks level out | first tank after 60 s | 1.71527 m | 1.71527 |
| U-tube, 100 mm wide with 2 m of water, pulled 0.2 m out of level | swing left after 12 s | 114.731 mm | 114.823 |
| Pump fills a tower | level after 5 min | 0.945271 m | 0.945271 |
| House on a main of 4 bar | shower, with the garden tap open | 15.9553 L/min | 15.9553 |
| Siphon | flow; pressure at its top | 0.661453 L/s; -24.87 kPa | 0.661453; -24.87 |

## 12. What the scene has to give

In the order of need. **Numbers 1 to 4, 6 and 7 are in,** but for a pump that is dropped into a pipe. A
scene holds one science at a time, and this is the seventh kind.

1. **Object kinds and settings for this science.** Cars have shown the way, without a `.scn` type.
2. **Ends that may be 0**, the open air, and a pipe with about twenty values.
3. **`pour`** as a change.
4. **Removing a tank lists its pipes first**, as one group. Dropping a pump into a pipe splits it: a
   junction, a second pipe and a changed first one, all or none. Both halves get the flow that the
   pipe had, or the water is stopped and started again in one step. Moving a tank moves the open
   ends of its holes and taps, as one group too.
5. **A science that steps once in N** steps of the scene.
6. **A failed step that names an object**, from `trapped_junction()`.
7. **Objects without a place**, and a height that is a value of the object.
8. **Books that say what they count**, m3 beside J, with a line for "changed by hand".
9. **Water temperature on the screen only:** a person types 20, `water_at` is called once, and the
   numbers are saved.
10. **The trust label and the credits** of a science (ADR 0021).

The others, and scripts that make pipes, can follow.

## 13. What later steps can share

| | Pipes | Circuits (15) | Kettle, factory, plant (11, 13) |
|---|---|---|---|
| The sparse matrix, the search for parts that are cut off | yes | **the same** | a plant can be stores joined by machines, which needs no network solver |
| The energy rule: level difference times flow adds up to 0 over a network | yes | the same | the same |
| The step with its weights | yes | the same: a tank is a capacitor, moving water is a coil | partly |
| The law of a part, mouths, spill, starving | yes | no | no |
| Heat carried along by the flow | no | no | yes: it comes from upstream only, another kind of matrix |

Beams do not fit: their matrix has both signs, and this solver is not enough for them.

**Nothing is taken out now.** ADR 0013 waits for a second real user, and that is probably circuits.
Until then the solver is a private header that holds no water table. What is free today is in: each
pipe counts the volume that passed and the heat it made, so a heat science can carry warmth without
losing any.

## 14. Files

- **New with the library:** `include/malloy/pipes/`, `src/pipes/`, `tests/pipes/`, this report and
  ADR 0026.
- **Changed with it:** `CMakeLists.txt` (library, test, package), `tests/package/`,
  `tests/layering/` (the layer AND the separate list `domains`, which would fail silently), and the
  documents that count libraries, worlds and tests.
- **Dated notes:** ADR 0006, 0009, 0013, 0019 and 0020 (a held vessel is refused).
- **Three private headers** sit in `include/malloy/pipes/detail/`, which is not installed. The
  approved report put them beside the sources and would have had the layering test learn to allow
  that. The `detail/` folder does the same with no new rule.
- **With the scene part:** `scenes/`, `tests/scene/`, the places of vessels and pipes in
  `malloy_scenario` (the run layer) and `malloy_scene`, `docs/14`, and a dated note in ADR 0022
  (`pour`, and an end that is 0).
- **Dependencies:** none. EPANET and scipy were used outside the repository, as checks.
  **Licences:** the code is our own work from papers and textbook equations. No code was copied or
  ported.

The public interface becomes part of the `malloy` package, so later changes to it raise the
minor version (ADR 0019).

## 15. Decisions and what was rejected

ADR 0026 says it: one library with one kind of pipe, full pipes and water that does not give way,
an implicit step that works at any dt and books what it loses itself, a solver that stays private, a
held vessel that is not removed, and no promise of the same run on two computers.

| Rejected | Why |
|---|---|
| A tank's level by itself, each pipe by its formula, step by step | Plain junctions cannot be done, and a small tank on a wide pipe needs a tiny dt |
| No inertia, as EPANET does it | No U-tube, no surge tank, no start. And a network at rest comes out the same either way |
| Always the late weight (backward Euler) | A U-tube at dt 1/60 would lose about 15 % of its swing in each swing (**worked out**) |
| Always the midpoint | A short pipe flips between too much and too little for ever |
| A weight for each pipe by itself (the first version) | Pressure at a junction flickers for ever after any tap is turned |
| Cutting the step where a tank runs dry | Inflow and outflow then fight at the mouth and the step is cut without end |
| A class for each of pump, valve, hole | Laws that differ in one term, and as many lists to renumber |
| An own logarithm, to be the same on every computer | Possible later without a change to the interface. Not worth it while docs/04 promises it for nothing |
| Taking pipes away together with their tank, inside the library | Water and tallies would vanish without a word. A scene can do it openly |

## 16. Building it, and what is open

1. The library, its tests and the package. **In.**
2. Its place in the scene and the scene file, with the six templates. **In.**
3. The world view and the lab view.

Each part is reviewed by somebody who did not write it, before it is pushed. Done means: the
checks of section 10 pass again on the repository's own code, every template runs with its `check`
lines, and the defects are caught again.

**Open**

- **Surge tank data.** It is the only measured motion, and no terms are stated. It stays out of
  the repository until the university has been asked.
- **The data against its originals,** by eye (section 9).
- MSVC was not tried with the trial.
- There is no proof that the solver always ends well. The evidence is the random search.
- Large towns in rings need a better order of elimination. Nobody needs one yet.

## Sources

Opened on 2027-01-01, except for those marked "known", which are cited from knowledge of them.

- Smooth pipe: McKeon and others 2004, https://scispace.com/pdf/friction-factors-for-smooth-pipe-flow-4ujoy32gzd.pdf
- EPANET 2.2: https://epanet-manual.readthedocs.io/en/latest/analysis_algorithms.html , https://epanet-manual.readthedocs.io/en/latest/3_network_model.html , https://epa.gov/water-research/epanet
- Holes: Lienhard and Lienhard 1984, https://engines.egr.uh.edu/sites/engines/files/talks/VelocityCoefficients.pdf ; US Bureau of Reclamation, Water Measurement Manual, https://www.usbr.gov/tsc/techreferences/mands/wmm/chap02_08.html
- Holes and emptying times: https://peer.asee.org/draining-a-tank-through-multiple-orifices-an-improved-lab-experiment-in-fluid-mechanics.pdf
- Where smooth flow ends: Avila and others 2011, https://homepages.warwick.ac.uk/staff/D.Barkley/Research/Papers/Science2011Avila.pdf
- Bends and fittings: https://lin-web.clarkson.edu/projects/subramanian/ch330/notes/Minor%20Losses.pdf
- Pumps: USDA NRCS, National Engineering Handbook 623, chapter 8, https://www.wcc.nrcs.usda.gov/ftpref/wntsc/waterMgt/irrigation/NEH15/ch8.pdf
- Gates: Encyclopaedia Britannica 1911, Hydraulics, https://en.wikisource.org/wiki/Page:EB1911_-_Volume_14.djvu/77
- Water: IAPWS SR6-08, https://iapws.org/technical-guidance/release/LiquidWater.download ; Wagner and Pruss 1993, https://srd.nist.gov/jpcrdreprint/1.555926.pdf
- Siphon: Boatwright and others 2015, https://pmc.ncbi.nlm.nih.gov/articles/PMC4667279/
- Surge tank, University of KwaZulu-Natal, in a thesis of 2013: https://api.mountainscholar.org/server/api/core/bitstreams/b0531d37-d9ed-4991-a364-d1afb89384c9/content
- Known: Colebrook 1939; Haaland 1983; Ford and Fulkerson 1956; Rheinboldt 1970; Grassmann,
  Taksar and Heyman 1985; Todini and Pilati 1988; Hairer, Lubich and Wanner 2006.
