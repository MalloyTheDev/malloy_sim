# Scope report: the libraries as a package (issue #82)

Written 2027-01-01 against `main` at `8de7bc2`. The owner approved the plan that day.
ADR 0013, section 5, lists what has to be proved; this report says what is built for
each point and how it was checked. ADR 0019 records the decisions.

Evidence is marked **run** (run locally), **read** (in this repository),
**reported** (in a vendor's documentation, not run), or **inferred**.

## 1. Need and consumer

The libraries are meant to be the base of other science projects and of games, and
could only be built inside this tree (**read**, #82). The owner asked on 2027-01-01
how to use each science in other programs. The first consumer is
`examples/inclined_orbits`, a separate project in this repository. One of the
owner's own projects comes after it (ADR 0013, real application integration).

ADR 0013 puts this work after its correctness gate, where #90 was still open. The
owner approved doing both now and holding the first version until #90 is decided.

## 2. Scope

- Install and export rules for nine libraries.
- The build's own flags kept out of the package.
- An example project, and a strict test project, both built from an installed copy.
- The same in CI, with a new GCC job for Debug and Release.
- A guide, version rules, and the documents that said there are no install rules.

**Out of scope, with the reason:**

| Left out | Why |
|---|---|
| A release, a tag or a download | The owner's own yes, and after #90 |
| Shared libraries | ADR 0019 |
| The scenario layer, the ASCII view, the render model | They serve the apps; they can be added without breaking anyone |
| Installing the viewer or its templates | An application's installer is a different thing from a library package |
| Changing bodies while a world runs | Its own work, approved separately (ADR 0018, Status) |
| Engine bindings, vcpkg, Conan | They need this package first |

No solver, result, file format or command line changes.

## 3. What was found first

| Fact | Where | Class |
|---|---|---|
| Every library links `malloy_project_options` PUBLIC, which carries `/guard:cf` and `/CETCOMPAT` on MSVC and the sanitizer flags when those are on | `CMakeLists.txt` | read |
| CMake exports the PRIVATE link to `malloy_project_warnings` of a static library as `$<LINK_ONLY:>` | an exported file | run |
| The layering test accepts only `malloy::` names in a library's link list | `tests/layering` | read |
| `malloy/springs/detail/` is included by library sources and by no public header | `include/`, `src/` | read |
| The libraries have no global state that changes | a search of `src/` and `include/` | read |
| MSVC does not fuse multiply and add under `/fp:precise` from Visual Studio 2022 on; earlier versions may | Microsoft Learn, `/fp` | reported |
| MSVC puts a static library's debug information in a file of its own, and the linker warns (LNK4099) when it is missing | Microsoft's linker documentation | reported |

## 4. The nine criteria

| ADR 0013, section 5 | What does it | How it is checked |
|---|---|---|
| 1. Target isolation | the links as they were | `tests/package` walks each target's links and compares them with a list |
| 2. Relocatable headers | `$<BUILD_INTERFACE:>` and `$<INSTALL_INTERFACE:>` | no installed `.cmake` or `.hpp` file names the source or build folder |
| 3. Versioned discovery | `malloyConfig.cmake`, its version file, exported targets; docs/13 states compilers and C++20 | the minor versions on either side are refused, this one is found |
| 4. A clean consumer | `examples/inclined_orbits`, which links `malloy::nbody` only | its energies are those of `scenarios/inclined_orbits.scn` at steps 0 and 12000, within 1e-12 and 1e-11 |
| 5. Relocation | the same | the folder is moved, to a path with a space in it, and the example configures, builds and runs again |
| 6. Offline by default | the viewer stays an option that is off | the test passes with no network (**run**, in a network namespace of its own) |
| 7. Linkage policy | static (ADR 0019), a name suffix for Debug | Debug and Release in one folder; the GCC job checks which library each of four configurations takes |
| 8. Compiler flags | `$<BUILD_INTERFACE:>` around them | `tests/package` fails on any compile option, definition or link option; docs/13 covers contraction |
| 9. Documentation and tests | docs/13, the licence installed, version rules | CTest's `malloy_package_consumers` in the MSVC Debug, MSVC Release, GCC Debug, GCC Release and Clang Release builds |

Each library is also linked alone, with all its installed headers included, and gives
one answer that can be worked out by hand.

## 5. Proof that the test can fail

Each of these was put in on purpose, one at a time, and the test failed with a message
that names it (**run**): the warning flags outside `$<BUILD_INTERFACE:>`; nbody linked
to collide; a header path into the build tree; the `detail` headers installed; a public header left
out; the
version file accepting any newer version. Without a change it passes.

## 6. Risks

- **Windows was not available locally.** CI checks the Visual Studio generator, and
  that the debug information is installed. That the linker finds it on a computer
  without the build folder is not checked anywhere.
- **Two targets that say nothing.** `malloy::project_options` and
  `malloy::project_warnings` exist in the package because the libraries link them.
  docs/13 says they are not part of the API.
- **A consumer's floating-point flags reach the header code.** They cannot be
  prevented without handing flags on. docs/13 says what to set.

## 7. Done when

Steps 1 to 6 of the approved plan are on `main` and every CI job passes, Windows
included. Step 7, the first version, is the owner's.
