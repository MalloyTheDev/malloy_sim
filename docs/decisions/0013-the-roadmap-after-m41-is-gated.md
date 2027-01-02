# ADR 0013 - The Roadmap After M41 Is Gated: Publication, Correctness, Library

## Status

**Accepted** by the owner on 2027-01-01, with changes. It was proposed on
2026-10-12. What changed on acceptance is marked with that date below:

- links between domains may live in this repository, in one library,
  `malloy_scene` (sections 3 and 7). This record used to ban that, so it is a
  reversal, for that library only;
- a car on a straight road and everyday pressure come before continuum heat;
- units are triggered;
- joints and motors follow imported shapes that collide;
- quantum is the last of the physics, as a library in this repository;
- the owner approved one order of work (section 8).

**Amended later the same day by ADR 0021:** population and agent models are packs in
this repository and no longer sibling projects. The order of work gains step 6b and,
as a direction only, steps 19 to 24. The lines it changes are marked with its number.

Apart from those changes, the gates, the classification, and the evidence each
piece of work needs are as they were proposed. This record does not authorize by itself:

- a release or a tag;
- an extraction;
- a new third-party dependency;
- the start of a milestone or fix without its scope report.

**M41 is merged** (pull request #87, merge commit `2910de8`, 2026-10-12), so
its description of M41 as merged holds.

**The package name and the version policy** (section 6) were decided on 2027-01-01,
when the owner approved the plan for #82 (ADR 0019). The open items under
"Consequences" are still open.

**Note, 2027-01-01:** the first new science, a car on a straight road, has its scope report
(`docs/research/car/SCOPE.md`) and the owner's approval (ADR 0024). Its library is in. Its
scene files and screens are not.

**Note, 2027-01-02:** the second, everyday pressure, has its scope report
(`docs/research/everyday-pressure/SCOPE.md`) and the owner's approval (ADR 0026). Its library
is in. Its place in a scene and its screens are not. Cars have both since then.

## Context

M41 finished the first rendering milestone. The next question is no longer
"what can be added" but "in what order, and what belongs here". Three inputs
bear on it:

1. **An expansion audit and three research reports,** reconciled against the
   repository on 2026-10-12. The reports covered foundations, disciplines, and
   platform and consumers. Together they proposed:
   - about ten foundation libraries;
   - a dozen new sciences;
   - packaging, language bindings and coupling.
2. **A master research specification** (revision 2), which states the
   mathematics each proposal would need.
3. **Measurements on the local M41 build** (`35bdde6`, whose code is the
   merged `main`'s), run on 2026-10-12:
   - **Rigid 3D rotation.** Free rotation can gain energy without bound,
     because the angular update is forward Euler: +16.6% over 1000 s at dt
     1e-3, and a step failure at 627.6 s at dt 1/60.
   - **Springs.** The spring timestep check is per spring, so a network it
     accepts can diverge silently.
   - **Fast pairs** pass through each other between steps.

The pressures to resist are the ones the rules already name:

- building foundations before anything consumes them (rules 10 and 11);
- an engine kernel or a coupling runtime (rule 12, ADR 0006; one library was
  approved later, section 3);
- numbering work before it starts;
- publishing a versioned library whose validation and template numbers are
  about to change.

## Decision

### 1. Three gates, in order

| Gate | Passes when |
|---|---|
| **Publication** | M41 is reviewed; its Linux CI job has run green on a branch and pull request; the owner approves the merge. Manual input and HiDPI checks stay explicitly open until done. **Passed for M41 on 2026-10-12:** CI was green on pull request #87 and again on `main` after the owner merged it (`2910de8`), and the manual input and HiDPI checks were done (`CHANGELOG.md`, [M41], Verified after merge). |
| **Correctness** | Each measured defect requires a separately reviewed fix, regression tests and scientific documentation. Implemented items include 3D rotation (#88, PR #91, `dcef752`), spring network validation (#89), template and harness checks (#67 and #63) and the box and sphere contact point (#57). The precession fixture is corrected (#94). The mass builders normalize accepted frames (#105) and 3D bodies enforce the principal moment inequalities (#86). Fast-pair tunneling (#90) was decided by the owner on 2027-01-01: the limit is documented and the passes are counted and reported, with no result changed (docs/04). |
| **Library** | #82 meets the acceptance criteria in section 5, including the minimal external consumer test: a separate CMake project that installs the packages, finds them with `find_package`, links only `malloy::nbody`, and reproduces a verified N-body test case directly through the installed public API, without the scenario dispatcher or the repository source tree. |

**Beside the order of work (section 8),** these are scheduled by dependency:

- **A real application integration.** One of the owner's own projects
  consumes the installed packages and reports what they lack. This is distinct
  from the library gate's minimal consumer test.
- **The shared spatial index,** a design candidate for #79 and #85 (section 3).
- **Small extensions of existing domains,** each when a demonstrated dependency
  or consumer requires it.

New domains follow the order of section 8, each after its own scope report.

**The GUI (#81) is not scheduled by this ADR.** It is an application milestone
that needs its own authorization.

### 2. Roadmap status is not authorization

This ADR records priority and classification, not approval. Every milestone,
fix or extraction still needs:

- its own scope report (section 4);
- planning by the project lead, without per-milestone owner approval;
- its own acceptance after it is done.

| Capability | Roadmap status |
|---|---|
| A car on a straight road, everyday pressure | The first two new sciences (2027-01-01) |
| Continuum heat | Third, after a car on a straight road and everyday pressure. Each still needs its own scope report (2027-01-01) |
| Spatial index | Shared-design candidate for #79 and #85 |
| Existing-domain extensions (#74, orbital elements, the piston #75) | Candidates, scheduled by demonstrated dependency or consumer |
| Joints and motors | They follow imported shapes that collide. The consumers are cranes, robots and trailers (2027-01-01) |
| Waves | Later candidate |
| SPH | Deferred until neighbour-search needs are established |
| FEM | Deferred; rotational objectivity must be validated for finite-rotation use |
| GUI (#81) | Independently authorized application milestone |
| Units | Triggered. The scene, materials and every new domain need them (ADR 0016) (2027-01-01) |
| Numerics, linear algebra, fields, statistics, random streams | Not candidates until a consumer triggers them |
| Population and agent models (ecology, epidemiology, planetary systems) | In this repository as packs on the shared solver libraries, each with its own check and trust label (ADR 0021) |
| Quantum | Last of the physics, as its own library here, after an isolated prototype (rule 7) (2027-01-01) |

### 3. Every capability is classified before it is scheduled

**Foundation:** reusable mathematics, numerics, spatial, or testing and
validation support, with no physics of its own.

- **The rule:** a foundation library is extracted only when a second real
  consumer demonstrates the need. Until then the code lives inside its first
  consumer (rules 10 and 11, ADR 0008, ADR 0010).
- **The spatial index.** #79 and #85 are two PLANNED consumers, not two
  implemented ones. A shared implementation is justified when both
  demonstrate compatible requirements in their scope reports. The extraction
  trigger has not been met yet.
- **Shared testing and validation infrastructure:** #64, one `# check`
  evaluator for the scenario tests and the front ends. It is not a scientific
  application.
- **Triggered on 2027-01-01:** units (ADR 0016).
- **Waiting for a trigger:** numerics, linear algebra, fields, statistics and
  random streams.
- **Waiting for a first science:** signals, optimization and graphs. Optimization has
  a direction since ADR 0021 (step 23).

**Scientific domain:** an independent library with its own world, settings,
validation, invariants and templates (rule 16), or an extension or
measurement of an existing domain (the M12 and M38 pattern).

- **Existing-domain extension candidates:** #74, orbital elements, the piston
  (#75) and joints, which follow imported shapes that collide.
- **A car on a straight road, then everyday pressure:** the first two new sciences
  (2027-01-01). Each scope report says what it is checked against.
- **Continuum heat, the third new science** since 2027-01-01. It was preferred as
  the first because its scheme has an exact discrete reference.
  - Under forward-time centred-space differencing, a discrete sine mode of
    wavenumber k is multiplied every step by
    G(k) = 1 - 4 r sin^2(k dx / 2), with r = alpha dt / dx^2.
  - That checks the implemented recurrence exactly, to rounding. It is not an
    exact reproduction of continuous diffusion, which needs its own
    convergence study.
- **Waves, a later candidate.** For the standard centred one-dimensional scheme
  at Courant number 1, a consistently initialized wave travelling one way on
  a periodic (or effectively unbounded) grid is reproduced exactly: it shifts
  one cell per step. Boundaries and other initial conditions need their own
  tests.
- **SPH:** deferred until neighbour-search needs are established.
- **FEM:** deferred. A future FEM proposal must show rotational objectivity
  (no stress under a rigid rotation) within its stated validity regime, and
  validate it wherever finite rotations are in scope.

**Pack** (ADR 0021): one science as text files that a solver library already here runs.
Ecology, epidemiology, economics, planetary generators and other population or agent
models come in this way. Each has a known-answer check, a trust label and credits, and
needs its own scope report. This record used to call them potential sibling projects.

**Application or integration:** a consumer of the libraries.

- **In this repository:** the viewer, the GUI and packaging.
- **Separate repositories:** language bindings.
- **The scene** (2027-01-01; ADR 0022 says what is built). Links between domains live in
  one optional library, `malloy_scene`, above every domain.
  - Its step is one function, written by hand, that names each world and each
    link.
  - A link is a plain function with its own test and its own line in the ledger.
    It gets a scope report that states its timing, what it conserves and its
    limits.
  - No domain knows it is linked.
  - A general engine, where worlds or links register themselves, stays rejected
    (ADR 0006).
  - Until then, reading each domain's accumulated heat, work or impulse tallies
    is diagnostics only. The domain APIs do not yet have every call that a
    conservative link needs.
- **Quantum** is the last of the physics, as its own library here, after an isolated
  prototype (rule 7) (2027-01-01).

### 4. Evidence before code, and verification after it

**Before implementation:** a scope report, reviewed before any code. It covers:

- the need, the named consumer, and what is excluded;
- the evidence: commit, paths, equations and unknowns, each with its
  evidence class (run locally, reported, derived, inferred);
- the continuous model and its discretization, with signs, units and frames;
- the predicted guarantees and limits: stability, accuracy, edge cases and
  invariants;
- the files, APIs, dependencies and licences affected;
- the test plan, with an exact or analytic oracle and a mutation or
  frozen-system check;
- a numerical budget;
- its ADR impact, and the alternatives rejected;
- the review gate.

**After implementation, before acceptance:** a verification record. It covers:

- the exact commands and their results;
- the mutation outcomes;
- every changed template number, with its reason;
- the limitations found.

**Throughout:**

- A reported number is not adopted until it is reproduced.
- Verification is not validation.
- Statistical tolerances are derived, never fitted (`docs/05`).

**The numerical claims this ADR relies on, by evidence class:**

- **Proved** (derivations, under their stated assumptions):
  - forward Euler on the torque-free Euler equations never decreases |L|:
    |L_{n+1}|^2 - |L_n|^2 = h^2 |L_n x w_n|^2 >= 0;
  - the two undamped spring-network bounds are sufficient upper estimates of
    the local maximum stiffness eigenvalue;
  - a splitting of the free rigid body into exact sub-flows conserves the
    world-frame angular momentum in exact arithmetic.
- **Measured** (local runs, 2026-10-12, on the cases tested only):
  - +16.6% energy over 1000 s at dt 1e-3, and a step failure at 627.6 s at dt
    1/60, for a free asymmetric top;
  - a spring network accepted by the per-spring check that diverges while
    every step reports Ok;
  - two particles on a collision course passing through each other in one
    step;
  - the splitting's energy error staying bounded and second order, and the
    body-frame midpoint moving the world-frame angular momentum.
- **Unverified proposals at the time of the M41 measurements:**
  - a stability condition for damped spring networks;
  - the choice of rotation integrator;
  - the tunneling policy;
  - the package name and the linkage and version policy.

### 5. The library gate's acceptance criteria (#82)

These criteria are recorded here so that the gate depends on no document
outside the repository. #82's scope report may tighten them, not loosen them.

1. **Target isolation.** The link closure of `malloy::nbody` contains no
   other domain, no scenario layer, no raylib and no viewer code.
2. **Relocatable headers.** Include paths are given as build-tree and install
   paths; no source or build path appears in the installed usage
   requirements.
3. **Versioned discovery.** A package configuration file, a version file and
   exported targets, with the supported compilers and C++ version stated.
4. **A clean consumer.** A separate project builds against the installed
   prefix only: no `add_subdirectory` and no source-tree headers. It links
   only `malloy::nbody`. It constructs and steps an N-body world through the
   installed public API, and reproduces a verified N-body test case with its
   reference results. It does not depend on the scenario dispatcher, which
   criterion 1 excludes, or on the repository source tree.
5. **Relocation.** After the installed prefix is moved, the consumer still
   configures, builds and runs.
6. **Offline by default.** Configuring and consuming a library never
   downloads raylib and never needs an OpenGL context.
7. **Library linkage policy.** The installed package implements the
   owner-approved static/shared linkage policy, with correct transitive
   dependencies in Debug and Release. Static-only distribution was the initial
   recommendation, and is approved (ADR 0019).
8. **Compiler flags.** Consumers on MSVC, GCC and Clang do not inherit the
   project's warnings-as-errors or hardening flags, and the floating-point
   contraction policy for inlined headers is documented.
9. **Documentation and tests.** Install instructions, licence notices, a
   consumer example and version-bump rules exist, and Debug and Release
   consumer tests run in ordinary CI.

### 6. Names, numbers and versions

**No milestone number is assigned before the work starts** (docs/07, Tracks 2
to 4).

**The CMake package name was the owner's to decide, and is `malloy`** (ADR 0019).
It was recommended, because it matches:

- the `malloy::` namespace;
- the `<malloy/...>` include root;
- the tested packaging prototype.

`MalloySim` was the alternative. There is exactly one name, with no alias.

**The version policy was a separate decision,** and the owner took the
recommendation (ADR 0019):

- pre-1.0 (0.x) versions;
- static libraries only at first;
- compiler flags kept private;
- consumer compatibility tests.

### 7. What this ADR does not change

ADR 0006 stands: every physics domain stays its own library with its own
concrete world, settings and tests, selected by the scenario `type` key with a
plain switch. Nothing here adds a simulation base class, an engine kernel, a
scheduler or a speculative foundation library (rules 10 to 13), and no milestone
number is chosen. `malloy_scene` (section 3) steps several concrete worlds in one
function and is not a base for anything.

### 8. The order of work (2027-01-01)

The owner approved one order of 18 steps, and later that day added step 6b and, as a
direction only, steps 19 to 24 (ADR 0021). `docs/07_POST_M5_ROADMAP.md`, "The order of
work", is its only copy. The gates above still hold, every step needs a scope report
before code, and a milestone still gets its number only when it starts.

On 2027-01-02 the owner added step 7b, models made by hand (ADR 0028), right after step 7.
Step 14 waits for it.

The correctness gate was still open on that day, for two pieces of work: the limit
and the warning for fast pairs (#90), and the start of gravity and charges (#19).
Both are in since (`CHANGELOG.md`). The first release waits for the owner.

## Rejected alternatives

- **Foundation libraries first** (the audit's catalog of about ten). It would
  create empty or single-consumer libraries, which rules 10 and 11 forbid.
- **Packaging (#82) before correctness.** The rotation and inertia fixes
  changed template results, and the spring and inertia checks changed which
  inputs are accepted. The fast-pair contract (#90) still needed a decision
  before publishing a versioned API. On 2027-01-01 the owner approved building the
  package beside the open #90, with the first version held until it is decided
  (ADR 0019).
- **A general coupled-domain engine,** where worlds or links register themselves.
  That is rule 12 and ADR 0006. This entry used to reject any runtime that couples
  domains, and called couplers example applications. On 2027-01-01 the owner
  approved one: `malloy_scene`, whose step is one function written by hand
  (section 3).
- **A sibling repository for each field** (ADR 0021). The app could not show them
  without plugins, which are rejected. This entry used to reject ecology and planetary
  systems inside this repository, and the owner reversed that on 2027-01-01.
- **A numbered multi-milestone plan.** Numbers written ahead have collided with
  what shipped four times (docs/07).

## Consequences

**Template checks.** The rotation fix updated the late-step rotation checks.
The inertia fix (#86) updated the gyroscope and its energy checks. The spring
check can refuse previously accepted inputs. Both shipped spring templates
retain their numbers. Record each change and its reason in `CHANGELOG.md`
and recheck terminal and viewer parity.

**#82 starts later** than the audit proposed, and on a stabler API.

**docs/07 carries the gates and the classification** so that a reader sees the
order without reading the research.

**Follow-up to the original measurements**

- **Spring network stability.** The [combined bound and discrete energy
  proof](../04_NUMERIC_AND_PHYSICS_CONVENTIONS.md#spring-network-timesteps)
  cover fixed, symmetric positive semidefinite stiffness and damping (#89).
  Changing geometry and negative stiffness remain outside that guarantee.
- **Rotation.** The implemented update splits free rotation about the
  median principal moment (#88). The measurements above describe the
  earlier M41 implementation.
- **The tunneling policy** is the scope report's. If a warning-only envelope
  is chosen, the limitation is stated wherever the domain is documented. It was
  chosen on 2027-01-01 (#90), and docs/04 states it.
