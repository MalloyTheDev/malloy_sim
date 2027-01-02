# ADR 0019 - The Libraries Are One CMake Package Named malloy

## Status

Accepted. The owner approved the packaging plan for #82 on 2027-01-01, with the
name, the version policy, static libraries and the nine libraries below.
**Publishing a version is not part of this decision.** A release or a tag waits for
the owner's own word.

Note, 2027-01-01: there are ten since a car on a road was added, `malloy::cars` (ADR
0024). Where this record says nine, it means the first ones.

Note, 2027-01-02: there are eleven since tanks, pipes and pumps were added, `malloy::pipes`
(ADR 0026).

The scope report is `docs/research/issue-82/SCOPE.md`, and the guide for people who
use the package is `docs/13_USING_THE_LIBRARIES.md`.

## Context

The domain libraries are meant to be the base of other projects, and could only be
built inside this tree. ADR 0013, section 5, lists what a package has to prove.
Three things were left open there: its name, static or shared libraries, and the
version policy.

Two facts about the build decide most of the rest:

- every library links `malloy_project_options` PUBLIC, and on MSVC that carries the
  hardening flags (#37), so an export as it stood would have handed them to every
  project that links a library;
- CMake exports a static library's PRIVATE links as well, as link-only ones, so
  `malloy_project_warnings` is named by the package too.

## Decision

**One package, `malloy`.** It matches the `malloy::` targets and the `<malloy/...>`
headers. There is no second name.

**Nine libraries:** math, time, sim_core, collide, nbody, particles, rigid, springs
and charges. Scenario files, the ASCII view and the render model serve this
project's apps and stay behind. Adding one later breaks nobody; taking one away
would.

**Static libraries only.** A shared C++ library on Windows needs every public name
marked for export, and a promise about binary compatibility that a 0.x API cannot
keep.

**Versions are 0.x, and the minor number names the API.** A request for 0.1 accepts
any 0.1 patch and no 0.2. docs/13 says what raises each number. A change to the
numbers that a correct run gives counts as a change to the API, because people who
use a simulator rely on them.

**The build's flags stay in the build.** They are inside `$<BUILD_INTERFACE:>`, so
each library links what it did, the layering test still reads plain names, and the
exported targets carry the header folder and C++20 only.

**Debug libraries have their own names** (a `d` at the end), and the package maps
`RelWithDebInfo` and `MinSizeRel` programs to the optimized libraries. Both builds
fit in one folder, and MSVC refuses to link the wrong ones.

**An instrumented build refuses to install.** Its libraries work only in a program
built with the same sanitizers, and nothing in the package could say so.

**The package is proved from outside.** A CTest test installs it, builds two
projects against that copy, moves it and builds again. It runs in every ordinary
build, so on MSVC, GCC and Clang.

## Alternatives considered

- **The name `MalloySim`.** It would differ from the targets and the headers.
- **A package for each library.** Nine version files and nine finds, for libraries
  that are built, tested and versioned together.
- **Linking the flags with `$<BUILD_INTERFACE:malloy::project_warnings>`.** It keeps
  two helper targets out of the package, and every library's link list would hold
  generator expressions that the layering test has to read.
- **Exporting the flags.** A project that links a physics library should not find
  that warnings have become errors in its own code.
- **A package manager recipe** (vcpkg, Conan). It needs a released version, and rule
  8 keeps package managers out until a milestone needs one. These install rules are
  what such a recipe would call.

## Consequences

- The public headers of the nine libraries are an API. A change that breaks code
  which uses them raises the minor version and is explained in `CHANGELOG.md`.
- A header under `detail/` is not installed. A public header that included one would
  fail the package test.
- A new domain library is added to `malloy_package_libraries`, with what it rests on in
  `tests/package/CMakeLists.txt` and one small use in `use_library.cpp`. The package
  test fails until all three are there.
- Engine bindings (Godot, Unity) can be built on the package. None is started.

## Related

- ADR 0006: one library for each domain.
- ADR 0013: the library gate and its nine criteria.
- `docs/06`: the build, and how the package is tested.
