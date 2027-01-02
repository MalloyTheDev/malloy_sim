# Proposed ADR 0015(c) supplement: position precision failure and diagnostics (#109)

**Status:** PROPOSED; scoped for owner review, not accepted and not implemented. This is a supplement for question (c), not a replacement for any uncommitted ADR 0015 draft. No public API, scenario-format or repository changes are authorized by this draft.

**Evidence baseline:** MalloyTheDev/malloy_sim, 9f960d0f1bf35ae5a0ecbb7d32e060576c52fb50, with a cross-check at 19d68c48434af048c4fad3d3678cf03a32b1744a. Issue #109 superseding comments: https://github.com/MalloyTheDev/malloy_sim/issues/109#issuecomment-8239727256 (maximum, not RMS); https://github.com/MalloyTheDev/malloy_sim/issues/109#issuecomment-8239849263 (Euclidean norms, per-coordinate ULP); https://github.com/MalloyTheDev/malloy_sim/issues/109#issuecomment-8239860296 (runner/direct-world split, scope and diagnostic approval).

**Read `SCOPE.md` first** (2027-01-02). It takes this on to worlds that are changed while they
run, and proposes another rule, and a warning in place of a stop.

## What has changed on main since (2027-01-02)

The text below was written at 9f960d0, and the two result files beside it are from
there. It is still a proposal. Nothing in it has been approved or built. Read it with
these six points, found when the probes were run again on main with #106 and #108 in:

1. **Gravity and charges now move twice a step,** half before the kick and half after
   (#19). Each half is rounded. So at the proposed limit one step can be off by 2^-10
   of `V * dt`, and not by the 2^-11 that Decision A gives. Measured over 200,000 single
   steps of a free body inside the limit: at most 9.74e-4 in gravity, and 4.87e-4 in
   particles, which still move once. To keep 2^-11 in those four worlds, their test
   has to use `V * dt / 2`. Their limit in the example with V = 1 and dt = 0.001 is then
   2^32 and not 2^33, so the crossing witness and the gates that start just below 2^33
   need other numbers for gravity.
2. **The survey still has no trip.** All 33 templates complete, and the largest share of
   the limit is unchanged. Four rows differ, in the largest coordinate only
   (`cyclotron`, `magnetic_helix`, `three_body_triangle`, `two_body`), which is the
   more exact step. In the regression log the origin controls of gravity read
   0.99999999999994527 in place of 1.0000000000000007.
3. **A world can be changed while it runs** (ADR 0020), and a scene records the changes
   and goes back over them (ADR 0022). `V` is taken once, at load. A body that is added,
   pushed or replaced later can make it far too small or too large, and a world that
   starts at rest and is pushed has no guard at all, unless the fallback gave it a `V`.
   The proposal has no rule for this. Whatever the rule is, going back and running again
   has to give the same `V`.
4. **The run of a scene has no last step.** Its `steps` setting only tells the terminal
   app where to stop, and the worlds of a scene are built with 0. There the fallback
   `max |a| * steps * dt` gives 0, which turns the guard off.
5. **`malloy_scene` builds and steps worlds too.** The text names the scenario library and
   the front ends as the only ones that would set up the guard and read its reason.
6. **ADR 0016 is now "A scene has units".** Where the text leaves a velocity scale per
   template to ADR 0016, read issue #107. ADR 0015 itself still has no file. The
   libraries are now one package (#82, ADR 0019), and docs/13 says which version number
   a change raises. Refusing runs that were accepted before is such a change.

Points 1, 3, 4 and 5 have to be settled before the decision at the end of Decision C is
taken.

## Context and evidence

The engine stores absolute coordinates in binary64. Even if velocity, momentum and kinetic energy remain finite and unchanged, adding a sufficiently small displacement to an absolute position can produce no displacement or the wrong displacement. The issue is not a lack of floating-point range; it is insufficient spacing resolution at the chosen coordinate and timestep. docs/04_NUMERIC_AND_PHYSICS_CONVENTIONS.md, "Coordinate magnitude budget", currently documents but does not validate this.

The read-only probe reproduced this independently on the pinned main HEAD. Four worlds (N-body and particles, 2D and 3D), mirrored positive and negative motion, |v|=1, dt=0.001, 1000 steps: a body at ±1e17 remained bit-identical for every step while kinetic energy and momentum stayed conserved. Starting at the origin gives displacement ±1.0000000000000007. The reference guard below identifies the large-coordinate cases and passes origin controls.

A crossing witness at x=nextafter(2^33, 0)=8589934591.999999 starts inside the guard. One baseline step advances x to 8589934592.0009995, beyond the guard, and increments tick to 1. Reversal detects the same across the negative boundary. A thermal-wall witness simultaneously crosses this threshold and consumes particle random numbers and wall heat/impulse; a failed patched step must not retain any of those effects.

The investigation surveyed all 33 shipped scenarios and 194,500 total steps at both base commits, calling public concrete world functions to advance each and observing integrated positions before the first step and after every step. All 33 completed. Seven use the acceleration fallback; gyroscope.scn alone has V=0 (no translational motion or acceleration), and no template trips the proposed guard. The highest fraction of the guard limit is 2.2737367544323206e-8, intermediate_axis.scn. The survey CSVs are byte identical across these baselines (SHA-256 5fd282d4c4fb7ecab4125488b7306f297940a4c64285e202c0f86c1905f025e0). This is a read-only baseline measurement, not proof of a patched binary preserving terminal output.

## Decision A: numerical envelope, not a claim of per-body relative accuracy

For a run, V is computed once and never recomputed: maximum initial Euclidean speed of movable bodies. V is not RMS or maximum component. If a scenario-runner world has no initial translational speed, use maximum initial Euclidean acceleration multiplied by steps*dt. When this is also zero, the guard is disabled for that run; report this once. A directly constructed world lacks a step horizon, so its fallback does not run and V=0 disables the guard intentionally.

For every integrated movable coordinate x_i, define ulp(x_i) = nextafter(|x_i|,+infinity)-|x_i| (spacing toward increasing magnitude, including at a power of two). At load validation and after the candidate step, reject if:

    2^10 * ulp(|x_i|) > V * dt

Equality passes. Skip inverse-mass-zero or otherwise immovable geometry. For future rigid integration, inspect the translated center of mass in 2D, not the body-origin displacement polluted by angle rotation, and center of mass in 3D. The runner evaluates V from actual domain acceleration, not inferred from a difference between rounded positions.

Under IEEE-754 nearest rounding and finite representable intended additions, spacing bounds the local rounding error by at most half a ULP in the relevant binade. The chosen threshold bounds that error relative to the characteristic displacement V*dt at the inspected state by approximately 1/2048 = 0.048828125%. It does not bound errors relative to a slower body's own displacement, nor bound integration error, accumulated global error, contact resolution error, frame subtraction cancellation, or any intermediate state before contact projection. It is a conservative policy at sampled states, not precision recovery. A stable step crossing into a larger binade can be refused.

Counterexample measured on HEAD: a G=0 two-body world has one body starting at 0 with v=1 and a second body at x=1e6 with v=1e-9, dt=0.001. The global V=1 envelope passes the slow body, yet its displacement after 1000 steps is zero rather than 1e-9. This is inherent in the agreed scenario-wide policy, not a defect in the predicate. Document it explicitly. Likewise, direct-construction V=0 and a nonzero acceleration never enables the guard, as specified; a runner's acceleration fallback handles that case. No claim should be made that every unresolvable motion is prevented.

Arithmetic: preserve finite and subnormal spacing; do not use |x|*epsilon as an exact ULP proxy, do not assume long double is wider on MSVC, and do not silently turn an overflowing product into an infinite permissive scale. Compare positive products by normalized exponent and significand, or use equivalent explicitly overflow-/underflow-safe arithmetic. Perform existing validity checks first; any nonfinite computed acceleration during fallback is a normal invalid run, not a guard-off case. A mathematically unrepresentable reference speed is a diagnosable invalid scale, not an all-passing envelope. The probe uses long double only as an independent GCC/Linux reference for the exercised finite magnitudes.

Example: V=1 and dt=0.001, ulp limit = 9.765625e-7; the last passing binary64 binade ends immediately before 2^33 (~8.59e9). The next binade has spacing 1.9073486328125e-6 and fails. The old 1e12 guideline is not the selected contract.

## Decision B: state and failure semantics

The guard is mandatory when a valid V>0 exists. It is never a runtime toggle or GUI setting. There is no scenario keyword, command-line flag or user-supplied k in this change. An optional per-template velocity scale remains ADR 0016 work.

The existing return types in include/malloy/sim_core/sim_core.hpp remain unchanged. Do not widen StepStatus or StepResult, add callbacks, throw exceptions for ordinary validation failure, or add a generic simulation base. A load-time invalid coordinate returns the existing InvalidState semantic rejection and reports its reason before the first step. A post-step candidate violation returns InvalidState and the world's existing rollback contract applies. The guard evaluates before step_->advance(), after normal state/tally checks; it must not publish a failed candidate. Preserve exactly the complete pre-attempt state, including bodies, velocities, tick, seed/RNG, wall heat/impulses, and, in later rigid work, warm contacts and successful step reports.

The scalar characteristic V is immutable configuration derived once. It is not recomputed across steps, is copied/moved/assigned with its world, and is not included in mutable rollback snapshots. Diagnostic metadata about the most recent failed attempt may change on failure, but is not physical state, not an invariant tally and never influences future physics.

## Decision C: diagnostic delivery and lifetime (recommended owner decision)

Keep the guard independent of any optional contact reporting (#101/ADR 0014). A user may choose contact reporting, but may not turn this safety guard off. Recording a single fixed-size precision fault requires no allocation-heavy reporting mode; prepare a small internal record for first-failure details, maintained only on the diagnostic path. No direct logging from a physics library; no global or thread-local "last error" and no callback/observer inside step(). This keeps concurrent independent worlds isolated.

Return the existing status to direct public consumers. Do not add a public accessor in this slice. A runner may render a structured internal fault into printable plain text. Proposed fields: guard-off or coordinate-unresolved reason, attempted tick (0 = load), body/particle index, coordinate enum X/Y/Z, abs(x), ULP, V, dt, k, and reference-speed source (initial velocity or acceleration fallback). Select the first violating coordinate deterministically by ascending body/particle index and X, Y, Z order. Never echo untrusted text. Use scientific/default formatting; do not round these values to zero.

- Load validation remains observational. Existing validate() is const and is not required to mutate a last-error slot; a private shared check can return a diagnostic value, and the runner can read that reason through internal access.
- step() clears/overwrites the attempt diagnostic at the next attempted step. On failure it retains the first failure witness, clearly tagged with attempted tick, not the restored world's current tick. On success no stale failure remains. Copy the record for retention; no borrowed internal pointer/reference. Reset or rebuilding from a scenario starts a new run. Assignment updates characteristic configuration and clears failure metadata unless its copy semantics are specifically approved. No reporter obtains mutable physical state.
- Scenario runner obtains V where it can know steps*dt; direct-world construction derives only initial speed. Candidate failure stores diagnostic AFTER rollback. Existing generic status/error behavior stays unchanged for failures unrelated to this guard.
- The one-time guard-off notice is runner-only metadata, not an extra stdout report line. Preserve established terminal report bytes. Prefer stderr/status UI. If the currently pinned checksum includes stderr as well, the owner must approve an exception or diagnostic presentation policy before code lands. Direct library callers retain the current StepResult contract and cannot be expected to receive a printed notice from a physics library. For them document V=0 explicitly.

### Access boundary and implementation seam

At HEAD src/scenario/run.cpp has concrete make_nbody_world(), make_nbody3d_world(), make_particle_world(), make_particle3d_world() factories forwarding public constructor arguments unchanged. include/malloy/scenario/run.hpp states these factories construct but do not validate; the actual step dispatch is in the front ends. There is not currently an existing public or private configuration channel from the runner into a constructed world's precision envelope. The proposed internal bridge is an explicit design decision, not a claim about shipped code.

Recommended route: a domain-owned nonpublic config/report access bridge (friend detail access in concrete domain-owned classes; implementation in source-only internal header, not installed). The scenario library and local front ends are the only outside consumers of the internal header, via PRIVATE build include paths. The public signatures, settings/factories and sim_core layout do not change; no domain depends on scenario or another domain. The bridge passes V once, reads fault metadata by value, and can be used only for internal testing/runner setup. Keep it narrow and local; do not invent shared solver or engine scaffolding. If adding friend access even privately is unacceptable or ABI must stay unchanged, stop and ask the owner to choose a supported API. A new nonpublic world member does change its in-memory layout, which must be reviewed before publishing packages under #82.

Alternative considered: return a richer StepResult. Rejected for this slice because it changes the public generic vocabulary under ADR 0004 and the issue's no-public-change contract. Alternative: log from each domain. Rejected because it makes libraries write process output and cannot format context. Alternative: perform checks only in the app. Rejected because direct worlds bypass it and rollback cannot be guaranteed after step commits. Alternative: compensate or rebase coordinates. Deferred; changes physical representation and APIs.

**Owner decision requested:** approve this internal-reporting bridge and fixed diagnostic lifetime (and stdout/stderr policy), or select a domain-specific public diagnostic accessor for a separate ADR. The actual implementation waits for this approval; this proposal does not claim the decision is accepted.

## Bounded implementation and acceptance

First slice only: nbody and particles (2D and 3D). Likely touch:

- src/nbody/nbody.cpp, src/nbody/nbody3d.cpp
- src/particles/particles.cpp, src/particles/particles3d.cpp
- include/malloy/nbody/nbody_world.hpp, nbody3d_world.hpp; include/malloy/particles/particle_world.hpp, particle3d_world.hpp (private state/access only, after design approval)
- src/scenario/run.cpp and source-only internal diagnostic bridge; apps/nbody_terminal/main.cpp and apps/viewer only as necessary to show the diagnostic; CMake PRIVATE include/test wiring.
- tests/nbody/nbody_world_tests.cpp, tests/particles/particle_world_tests.cpp, tests/scenario/scenario_tests.cpp, or the eventual regression test executable held by the issue author. Reconcile with maintainer's locally held malloy_large_coordinate_motion_tests instead of blindly duplicating.
- docs/04_NUMERIC_AND_PHYSICS_CONVENTIONS.md and CHANGELOG.md.

Later rigid slice after #106 and #92: src/rigid/rigid.cpp, src/rigid/rigid3d.cpp and their private state, including resting stack, bouncing sphere, and far immovable plane cases. Springs and charges hooks must be explicitly planned before claiming that the guard is enforced in all ten worlds. Their inclusion in the baseline survey is not evidence of enforcement. Coordinate rebasing, new scenario keys, public reporting APIs and future custom-universe constants are excluded.

Verification gates before acceptance:

| Test | Required result |
|---|---|
| Large coordinates ±1e17, both dimensions, both first-slice domains | Load refused as InvalidState at tick 0; targeted candidate never advances; clear internal/runner fault names the coordinate. |
| Origin controls, dt=0.001, v=±1, 1000 steps | Exact baseline state/outputs, displacement within 1e-9. |
| Strict equality (2^10*ULP=V*dt) and neighboring binades | Equality passes; first larger spacing fails; mirrored sign same; X/Y/Z all tested, axis mutation must fail. |
| Runtime crossing from nextafter(2^33, 0) toward larger abs(x), dt=0.001 | First candidate rejected, tick unchanged and body position/velocity bit-identical to before attempt, witness retains candidate coordinate and attempted tick. Repeat for negative x and all component axes. |
| Thermal-wall candidate and guard failure in same step (2D/3D) | Full body state, tick, wall impulse/heat and RNG bit-identical to pre-attempt state; baseline probe intentionally demonstrates these side effects otherwise occur. |
| Scenario V fallback for initially resting bodies; direct-world V=0 | Runner derives max |a|*steps*dt; direct guard off explicitly; no existing key/constructor additions. |
| Mixed-scale slow-body example | Demonstrates policy limitation and confirms docs; do not relabel characteristic-scale threshold as per-body accuracy. |
| Invalid/overflowing/subnormal values | Existing numeric validity gates preserved; guard comparisons robust; no arbitrary pass due to product rounding zero/inf or incorrect ULP. |
| 33 existing templates and 194,500 steps, across all affected domains | Baseline survey recorded; current affected stdout/report hashes byte-identical to HEAD; no newly refused templates; explicit approved handling of guard-off note. |
| Orbit at apocentre; first slice | No trip when fixed positive scenario reference V remains adequate; no local-velocity threshold or per-step recalculation. |
| Rigid no-trip controls, later slice | Settling sphere, resting stack, far immovable plane; full rigid rollback state under failure. |
| Mutation/frozen-system check | Disable guard, skip each coordinate, use current rather than fixed V, fail to restore tick/RNG/tallies: corresponding tests reject the mutation. |
| Layering, MSVC Debug/Release, Linux clang/GCC, ASan/UBSan + fuzz smoke | Existing CI and exact-repeat/hash baselines green; record actual command output. |

## Reproduction artifacts

- docs/research/issue-109/precision_survey.cpp and precision_survey_head.csv: observer over all ten real concrete domains, no production edits.
- docs/research/issue-109/precision_regression.cpp and precision_regression_head.log: baseline defect and independent predicate checks, not patched regression acceptance.
- Original audit command, expressed with the archived probe paths (baseline was a blob-verified scratch copy, not a repository directory): `g++ -std=c++20 -O2 -Wall -Wextra -Wpedantic -Werror -ffp-contract=off -Ibaseline/include docs/research/issue-109/precision_survey.cpp baseline/.build/libmalloy.a -o docs/research/issue-109/precision_survey_head; docs/research/issue-109/precision_survey_head baseline/scenarios`
- Corresponding regression probe: substitute precision_regression.cpp and precision_regression_head. No production code was edited in this investigation.

The 19d68c4 snapshot was compiled independently with GCC 14.2.0; an existing -Wmaybe-uninitialized warning in mat3.hpp's eigen_symmetric, inlined from mass_properties3d.cpp, required demoting only that warning for this historical survey. HEAD probe compilation is strict, against the shared pinned static library; its results here are observer/probe results and do not substitute for future patched CTest or CI execution.

From the repository root on the pinned HEAD, recreate both observations without a CMake build using:

```sh
mkdir -p /tmp/malloy-109-audit
for probe in precision_survey precision_regression; do
  g++ -std=c++20 -O2 -Wall -Wextra -Wpedantic -Werror \
    -Wno-error=maybe-uninitialized -ffp-contract=off -Iinclude \
    "docs/research/issue-109/$probe.cpp" src/*/*.cpp \
    -o "/tmp/malloy-109-audit/$probe" || exit 1
done
/tmp/malloy-109-audit/precision_survey scenarios
/tmp/malloy-109-audit/precision_regression
```

The defect probe is expected to pass on the **unfixed baseline**. It is not registered as a passing production regression test.
