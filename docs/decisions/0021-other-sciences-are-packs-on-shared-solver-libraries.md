# ADR 0021 - Other Sciences Are Packs On Shared Solver Libraries

## Status

Accepted. On 2027-01-01 the owner gave the project its aim, every science on a list
of 655 names, and approved four choices the same day: where life, medical and social
sciences live, when the rates library is built, five further libraries as a direction,
and trust labels.

None of this is built. This record replaces the lines of ADR 0013 on sibling
projects, and adds to its order of work. It starts no work: each library and each
pack still needs its own scope report before code.

## Context

Until now a new kind of science here has mostly meant a library of its own: about 2,000
lines of C++ or more with its tests, and changes in about 30 other files. That cost is
right for moving bodies. It cannot reach hundreds of sciences.

The owner's list was sorted by the kind of math each science needs first:

- 484 of the 655 can run, at least in part, on 15 kinds of solver. Some are here
  already.
- 133 become a tool, a page, a source of data, or the math underneath.
- 38 have no honest simulation yet.

Amounts that change each other over time (an outbreak, a reaction, a pond, a dose, a
country's savings) are the main math of 151 of them, the largest group. A trial
outside this repository ran 24 textbook models of that kind on one small solver, each
written as a text file of 5 to 30 lines, and each matched its known answer. The same
trial found shapes it could not write: a repeating heartbeat, a crop limited by
whichever runs short, a delay, an acid in balance, and a sum under a division.

ADR 0013 put population and agent models in sibling repositories. The app could show
those only through plugins, which are rejected.

## Decision

### 1. A science whose math is already here is a pack

- **A solver library** is a domain library as ADR 0006 and `CLAUDE.md` rule 16 have
  it: concrete world, settings, tests, and no knowledge of any other. It is named for
  a kind of math, such as rates, when many sciences share it.
- **A pack** is one science as a small folder of text files that a solver library
  runs. It holds the model, its units, a known answer, a trust label, credits for
  every outside number, and a scene to start from.
- **A pack holds no code,** and that includes formulas: ADR 0018 refused formulas in
  `.scn` files for the same reason. A rate shape that is missing is added to the library
  in C++, with tests, and every pack can then use it. A base class, plugins and a
  scripting framework stay rejected, and no script computes physics or any other
  science.
- **A pack is done** when it has a model its library accepts, a known answer written
  before the run, a test that fails when the model is broken, a trust label and its
  credits.
- Life, medical and social sciences live in this repository in this way.

The format of a model file, where packs are kept, and which layer reads them belong to
the scope report of the rates library.

**The test of this choice.** The first three packs are a heartbeat, a crop, and an
outbreak with births and deaths. They were picked because they are hard. If they need
more than one new rate shape each, packs are weaker than they look: this decision goes
back to the owner, and large sciences return to being written in C++.

### 2. Rates comes right after heat

The rates library is step 6b of the order in `docs/07_POST_M5_ROADMAP.md`. No other step
changes its number. The reactions of step 15 become packs on it.

### 3. Six steps follow the physics, as a direction

Life, bodies and climate as packs (19), then five solver libraries: chance (20), agents
(21), queues and events (22), best choice and control (23), and symbols and logic (24).
None needs the heavy math of step 18, so any of them can move up. No library is written
before the first science that needs it (rules 10 and 11). Quantum, in step 18, is the
last of the physics steps and no longer the last step of all.

### 4. Every scene carries a trust label

"The equations were solved right" and "the real world does this" are two questions
(ADR 0013, section 4: verification is not validation). So a scene shows its error and
one of four labels:

| Label | Meaning |
|---|---|
| **Exact law** | A known law. The only error is from the step size and rounding, and it is shown |
| **Good if inputs are measured** | As good as the numbers typed in. It has to be earned by matching real data. Until then the scene shows "Right shape, rough numbers" |
| **Right shape, rough numbers** | Shows how it behaves. The amounts are not to be relied on |
| **Teaches an idea** | Shows one idea and predicts nothing |

In a scene of several sciences each has its own label, and a value made from several
shows the weakest label among them.

Medical and forensic scenes always show this line. It cannot be switched off, and it
stays in exports:

> For learning only. This is not medical advice and not evidence. Do not use it to
> diagnose, treat or dose anyone, or to decide what happened in a real case.

Proposed beside it: scenes about buildings, slopes and safety say that they are not for
a real design.

### 5. What stays out

These limits only keep things out. They were on the map the owner read, and were not
one of the four choices.

- **Weapons, germs and poisons.** Nothing on how to make, improve, aim or spread one.
  Nuclear scenes stop at decay, shielding and power plants. Disease scenes stop at how
  an outbreak moves through people, animals or crops, what slows it, and how a body
  fights it. Poison scenes stop at how a body clears something or builds it up. Scenes
  with smoke use plain smoke or a harmless tracer.
- **Military science,** except history and supply lines, as reading only.
- **Real people.** No model of whether a real person is ill, guilty or dangerous, or
  how they will vote.

## Alternatives rejected

| Alternative | Why not |
|---|---|
| A library for each science | Many near copies of the same solver, and build time that grows with each one. |
| A sibling repository for each field | The app could not show them without plugins, which are rejected, and every new version here could break them. |

## Consequences

- **The road is longer.** Tides, the kettle and the power plant wait one step more.
- **Breadth gets cheap, and depth does not.** Hundreds of thin first scenes could hide
  the deep ones, and all of them need looking after. So a few packs are finished
  before more are started, and the label says how far each can be trusted.
- **The file format can grow into a language.** That is the weak spot of packs, and
  the reason a pack holds no code.
- **Each science still needs a little C++,** outside its pack, for the test of its
  known answer: 4 to 40 lines in the trial.
- **The shared check reader (#64) comes first.** Without it no scene can show its error.
- **The random generator** moves to `malloy_math` when a second library needs it (ADR
  0010).
- **For the scene's own record** (ADR 0013, section 3): several sciences of one kind, a
  science that steps rarely beside one that steps often, counts that say what they
  count, and an object with no place in space.
- **Some scenes will say openly that they predict nothing.**
