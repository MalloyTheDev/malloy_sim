# 06 - CMake and VS Code Workflow

## Required tools

System:

- Visual Studio Build Tools 2026 or Visual Studio Community 2026
- Workload: Desktop development with C++
- Git for Windows

VS Code extensions:

- CMake Tools
- C/C++

Optional, only for the fuzz targets: LLVM (`clang++` with libFuzzer and the
sanitizers) and Ninja.

## CMake strategy

Use CMake 3.21+ for the project itself, and 3.28+ when the viewer is built
(`MALLOY_BUILD_VIEWER`; configure refuses an older CMake). The shipped presets additionally
require CMake 4.2+, because the `Visual Studio 18 2026` generator was added in
4.2; on an older CMake, configure without a preset or add a
`CMakeUserPresets.json` naming a generator your version has.

What the build uses, all in force at M41:

- one root `CMakeLists.txt` for the whole build, with no nested CMake files. The two
  others, in `examples/inclined_orbits` and `tests/package`, are separate projects
  that use the installed package;
- `CMakePresets.json`, with `windows-msvc-debug` and `windows-msvc-release`
  configure, build and test presets;
- out-of-source build prevention (an in-source configure is a fatal error);
- `target_compile_features(... cxx_std_20)` on `malloy_project_options`;
- `CMAKE_EXPORT_COMPILE_COMMANDS ON`;
- on MSVC, `/W4 /WX /permissive- /fp:precise` on `malloy_project_warnings`;
- on GCC and Clang, `-Wall -Wextra -Wpedantic -Werror -ffp-contract=off`
  (warnings are errors there too since issue #66);
- six options: `MALLOY_BUILD_APPS` and `MALLOY_BUILD_TESTS` (both ON),
  `MALLOY_BUILD_FUZZERS` (OFF; see Fuzzing below), `MALLOY_BUILD_VIEWER`
  (OFF in `CMakeLists.txt`, ON in both presets; M41), `MALLOY_BUILD_SCRIPT` (OFF;
  the script library; ADR 0025) and `MALLOY_BUILD_GLTF` (OFF; the library that reads
  models from other programs; ADR 0030). The viewer's build has the last two in any case. The viewer and
  the fuzzers cannot be on in the same build directory.

With `MALLOY_BUILD_VIEWER` on, the configure step fetches seven archives with
`FetchContent`, each checked against a pinned SHA-256. `MALLOY_BUILD_SCRIPT` alone fetches
Lua, and `MALLOY_BUILD_GLTF` alone the last two:

- **raylib 6.0,** from its release archive, declared SYSTEM and
  EXCLUDE_FROM_ALL, so its warnings never reach `/W4 /WX`, and built static,
  without audio and with Control Flow Guard;
- **Dear ImGui 1.92.7 and rlImGui,** at one commit (#81, ADR 0017). Neither has
  a `CMakeLists.txt`, so this project's own lists their sources in one target,
  `viewer_toolkit`, with SYSTEM headers, none of the project's warning flags,
  and Control Flow Guard on MSVC. The two are upgraded together;
- **imgui-node-editor,** at one commit of its develop branch (ADR 0027), in the same target.
  Its last release does not know this version of Dear ImGui;
- **Lua 5.5.1,** from the archive of its tag. `src/script/lua_unit.cpp` includes the parts
  that are used and is compiled as C++, without the project's warning flags.
- **tinygltf 3.1.0 and Wuffs 0.3.6,** from the archives of their tags (ADR 0030). Each is
  compiled as C++ from one source file in `src/gltf`, without the project's warning flags.
  Of Wuffs only the parts that a PNG needs are built. The viewer builds them and does not link
  them yet.

The interface's font is not fetched. Inter, in three weights, is in `apps/viewer/fonts`
with its license, and `embed_fonts.cmake` writes it into a source file when the viewer is
built (ADR 0023). The viewer opens no font file when it runs.

To build offline, point `FETCHCONTENT_SOURCE_DIR_RAYLIB`,
`FETCHCONTENT_SOURCE_DIR_IMGUI`, `FETCHCONTENT_SOURCE_DIR_RLIMGUI`,
`FETCHCONTENT_SOURCE_DIR_NODE_EDITOR`, `FETCHCONTENT_SOURCE_DIR_LUA`,
`FETCHCONTENT_SOURCE_DIR_TINYGLTF` and `FETCHCONTENT_SOURCE_DIR_WUFFS` at verified copies.

Every build with the viewer also copies `scenarios/` to a `scenarios` folder
beside `malloy_viewer`, which its **Scenes** drawer lists. Edit the templates in the
repository, never the copies: the next build replaces them.

Avoid package managers, complex CMake functions, source
globbing, and dependency fetching until a milestone needs them. Rendering
(M41, ADR 0012) brought the first graphics dependency, raylib 6.0, and the GUI
(#81, ADR 0017) Dear ImGui, rlImGui and imgui-node-editor, all fetched and pinned by
SHA-256 for the viewer only.

## The package

`cmake --install` puts eleven libraries under a prefix, with their headers, the
licence and what `find_package(malloy)` reads
([#82](https://github.com/MalloyTheDev/malloy_sim/issues/82)).
`docs/13_USING_THE_LIBRARIES.md` is the guide to installing and using it, and ADR
0019 records why it is as it is. When you work on the build:

- **Flags for this build only** go inside `$<BUILD_INTERFACE:>` on
  `malloy_project_options` or `malloy_project_warnings`. Anything outside it reaches
  every project that links a library.
- **A new library for the package** gets `${malloy_include_dirs}` as its include
  directory, a place in `malloy_package_libraries`, and its two entries in
  `tests/package`: what it rests on, and one small use. The package test fails until
  they are there.
- **A header that is not part of the API** goes in the library's `detail/` folder,
  which is not installed.
- **Third-party code** never goes into a packaged library. raylib and Dear ImGui are
  built for the viewer, and Lua, tinygltf and Wuffs for two libraries that are not in the
  package.
- **The version** is the `VERSION` of `project()`. docs/13 says when each number goes
  up.

To check the package alone after a build:
`ctest --preset windows-msvc-debug -R malloy_package`.

## Build commands

```powershell
cmake --preset windows-msvc-debug
cmake --build --preset windows-msvc-debug
ctest --preset windows-msvc-debug
```

The same three commands with `windows-msvc-release` give the optimized build.
CTest runs 69 tests: the 25 test executables (22 without the viewer), seventeen
checks of the viewer (refusals, flags, the files beside it, and the headless
report lines against the terminal app's at three frame rates), plus twenty-six
checks that run the
terminal app itself and require both its exit code and its output (four inputs
it must refuse, one whose refused body it must name, one scenario path outside the ANSI code page that it must open,
one shipped template of every scenario type, the force template's energy
column, the warning about fast pairs, and six scene files: two that run and keep to
their checks, an unknown science, a check that fails, a change that is not taken, and one
that asks for too much work), plus one that uses the installed
libraries from other projects. The app checks, that one, and everything that is built only with the viewer, are
registered after the test-executable count is taken, so they do not change it
(`docs/05`).

CI (`.github/workflows/ci.yml`, issue #66) runs these commands on every push
and pull request to `main`: the Debug and Release presets with every CTest test
on the `windows-2025-vs2026` runner; a Linux clang 21 build of everything,
the viewer included, with every CTest test and the viewer's pixel self-test
under Xvfb and Mesa on `ubuntu-26.04`; a Linux GCC 15 build without the viewer, in
Debug and Release, with every CTest test of each and both installed into one folder
that the example then uses (issue #82); a Linux clang 21 build with
`MALLOY_ENABLE_SANITIZERS=ON`, the tests and the terminal app on and the viewer
off, running every CTest test of that build under ASan (with leak detection) and
UBSan on `ubuntu-26.04` (issue #100); and a libFuzzer run on `ubuntu-26.04` of
60 seconds for the parser, 180 seconds for the app and 60 seconds each for the formulas, the
nodes and the models, under ASan and UBSan. The GCC, sanitizer and fuzz builds turn `MALLOY_BUILD_GLTF` on. It has read-only permissions,
needs no secrets, and pins every action to a commit SHA. Branch protection on
`main` is not set.

## MSVC hardening

Issue #37. Every MSVC target gets these in every configuration:

- `/guard:cf` at compile and link (Control Flow Guard) and `/CETCOMPAT` at
  link (CET shadow-stack compatible), on `malloy_project_options`, which every
  library links PUBLIC, so every object file and executable is covered.
- `/WX` beside `/W4`, on `malloy_project_warnings`. The tree builds
  warning-free, so a new warning fails the build instead of accumulating.

Neither mitigation changes a result: all shipped templates produce
byte-identical output with and without them, at the same speed.

Two further hardenings were measured and are deliberately off, because the
Release pair loop is what the simulator spends its time on. Release build,
100 disks for 40000 steps (compute bound), median of 5 runs:

| Build | Time | Cost |
|---|---|---|
| none of the four | 581 ms | |
| `/guard:cf` + `/CETCOMPAT` (shipped) | 577 ms | 0% |
| `_MSVC_STL_HARDENING=1` | 699 ms | +20% |
| `/sdl` | 822 ms | +41% |
| all four | 964 ms | +66% |

- `_MSVC_STL_HARDENING=1` turns a standard-library precondition violation
  (`front()` of an empty vector, an index past the end) into a fail-fast.
  Debug builds already make the same checks through iterator debugging, in
  every test run; the parser bounds its input, and CI runs the fuzz targets
  below under ASan and UBSan on every push.
- `/sdl` would add only runtime checks: every warning it promotes (C4146,
  C4996 and the rest) is already an error under `/W4 /WX`.

To turn either on for one build, without editing anything:

```powershell
cmake --preset windows-msvc-release --fresh "-DCMAKE_CXX_FLAGS_INIT=/D_MSVC_STL_HARDENING=1"
cmake --preset windows-msvc-release --fresh "-DCMAKE_CXX_FLAGS_INIT=/sdl"
```

To turn one on permanently, add the define or the flag to the `if(MSVC)`
hardening block at the top of `CMakeLists.txt`; its comment gives the line.

To see the mitigations in a built executable (LLVM's `llvm-readobj`):

```powershell
llvm-readobj --file-headers --coff-load-config --coff-debug-directory out/build/windows-msvc-release/Release/malloy_nbody_terminal.exe
```

Look for `IMAGE_DLL_CHARACTERISTICS_GUARD_CF`, a nonzero
`GuardCFFunctionCount`, `CF_FUNCTION_TABLE_PRESENT`, and
`IMAGE_DLL_CHARACTERISTICS_EX_CET_COMPAT` (the CET bit is in the debug
directory, not the file header).

## Unicode paths

Issue #33. The terminal app embeds `apps/nbody_terminal/nbody_terminal.manifest`,
which makes UTF-8 the process code page, so a scenario path outside the system
code page (Greek, CJK, emoji) opens. CMake merges it into the linker's own
manifest because it is listed among the app's sources. It takes effect on
Windows 10 1903 and later; older systems ignore it and keep the system code
page. The app prints the path in its run title as UTF-8, so a console whose
output code page is not 65001 shows non-ASCII characters there garbled; the
run itself is unaffected. The viewer has the same manifest
(`apps/viewer/viewer.manifest`). The `malloy_app_opens_unicode_path` test runs the app
on such a path.

## Sanitizers

Issue #100. `MALLOY_ENABLE_SANITIZERS` (off by default) builds every target with
AddressSanitizer and UndefinedBehaviorSanitizer, without the fuzzers:

```text
cmake -S . -B out/sanitizers -G Ninja -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_COMPILER=clang++ -DMALLOY_ENABLE_SANITIZERS=ON -DMALLOY_BUILD_VIEWER=OFF
cmake --build out/sanitizers
ASAN_OPTIONS=halt_on_error=1:abort_on_error=1:detect_leaks=1 UBSAN_OPTIONS=halt_on_error=1:print_stacktrace=1 ctest --test-dir out/sanitizers --output-on-failure --no-tests=error
```

It needs GCC or the GNU-style clang++ driver; MSVC and clang-cl stop at
configure time. CI runs it with the viewer off. The fuzz build uses the same
sanitizer flags and adds coverage instrumentation.

## Fuzzing

Files are the untrusted input, so five libFuzzer targets in `fuzz/` exercise what reads
them (issues #27 and #30, ADR 0027, ADR 0030):

- `malloy_parse_scenario_fuzzer` (`fuzz/parse_scenario_fuzzer.cpp`) parses each
  input and requires either a clean parse with no negative step or report count,
  or a non-empty error in printable ASCII.
- `malloy_app_fuzzer` (`fuzz/app_fuzzer.cpp`) compiles
  `apps/nbody_terminal/main.cpp` into itself, answers its one file read from the
  input in memory, and runs the whole app: refusals, dispatch, validation,
  stepping, diagnostics and ASCII frames. Each run is cut to its first steps
  (1e4 pair tests, 32 reports) and a scenario with more than 64 entities is
  skipped, so every input finishes in milliseconds. It requires a return of 0 or
  1, a message on stderr for every 1, and only printable ASCII on stderr. An input
  that starts as a scene file (`docs/14_SCENE_FILE.md`) is written and read back,
  which must give the same text, and run for 32 steps at most. Names in it are
  UTF-8, so there the rule is no control character, on stdout as well.
- `malloy_formula_fuzzer` (`fuzz/formula_fuzzer.cpp`) reads each input as a typed formula,
  with units and without, and as a unit. It requires a short printable sentence about a
  place inside the text, or a formula that gives the same value with slopes and without.
  It needs no seeds: `fuzz/formula.dict` has the words.
- `malloy_nodes_fuzzer` (`fuzz/nodes_fuzzer.cpp`) reads each input as the text of nodes and as a
  node that somebody passed on. It requires a reason in one line with nothing left behind, or a
  text that comes back as itself. What is read is built for three sciences, with at most 300
  things, each finite and with a name of its own. Its seeds are in `fuzz/nodes`.
- `malloy_gltf_fuzzer` (`fuzz/gltf_fuzzer.cpp`), built only with `MALLOY_BUILD_GLTF=ON`, reads each
  input as a model from another program. The first byte says how: as a whole `.glb`, as a
  picture, or as the text and the block of numbers of a model, which it puts into a `.glb` that is
  right from outside. It requires one line of reason with nothing left behind, or a model that keeps
  every promise of `gltf.hpp`, its pictures and its mass among them. A model of more than 3,000
  triangles is not weighed. Its seeds are in `fuzz/gltf`, small files made with
  `tests/gltf/files.hpp`, and `fuzz/gltf.dict` has the words.

How they are built (`CMakeLists.txt`, the `MALLOY_BUILD_FUZZERS` block):

- The option is OFF by default and the MSVC presets never set it.
- It needs `clang++`, the GNU-style driver. Configuring it with MSVC or
  `clang-cl` stops with an error.
- It instruments EVERY target, not only the five harnesses, because libFuzzer
  steers by coverage counters compiled into the code and the sanitizers see
  only code built with them: `-g -O1 -fno-omit-frame-pointer
  -fsanitize=address,undefined -fsanitize=fuzzer-no-link -fno-sanitize-recover=undefined`
  on `malloy_project_options`. Only the five fuzzers link libFuzzer itself
  (`-fsanitize=fuzzer`). UBSan does not recover, so undefined behaviour stops
  the run with a reproducer.
- On Windows (clang++ targeting the MSVC ABI) every target uses the static
  release CRT and the MSVC STL's ASan container annotations are off, which
  libFuzzer's prebuilt runtime requires. The cost: ASan cannot see a read past
  `size()` but inside the capacity.
- The fuzzers are not registered with CTest, so `ctest` never runs them and the
  test count is unchanged.

The recipe, from the header of `fuzz/parse_scenario_fuzzer.cpp` (the first
command is one line):

```text
cmake -S . -B out/fuzz -G Ninja -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_COMPILER=clang++ -DMALLOY_BUILD_FUZZERS=ON -DMALLOY_BUILD_GLTF=ON -DMALLOY_BUILD_TESTS=OFF -DMALLOY_BUILD_APPS=OFF
cmake --build out/fuzz
cmake -E make_directory out/fuzz/parse_corpus out/fuzz/app_corpus out/fuzz/formula_corpus out/fuzz/nodes_corpus out/fuzz/gltf_corpus
out/fuzz/malloy_parse_scenario_fuzzer out/fuzz/parse_corpus scenarios -max_total_time=60 -artifact_prefix=out/fuzz/
out/fuzz/malloy_app_fuzzer out/fuzz/app_corpus scenarios scenes fuzz/app -max_total_time=60 -timeout=10 -artifact_prefix=out/fuzz/
out/fuzz/malloy_formula_fuzzer out/fuzz/formula_corpus -dict=fuzz/formula.dict -max_total_time=60 -timeout=10 -artifact_prefix=out/fuzz/
out/fuzz/malloy_nodes_fuzzer out/fuzz/nodes_corpus fuzz/nodes -dict=fuzz/nodes.dict -max_total_time=60 -timeout=10 -artifact_prefix=out/fuzz/
out/fuzz/malloy_gltf_fuzzer out/fuzz/gltf_corpus fuzz/gltf -dict=fuzz/gltf.dict -max_total_time=60 -timeout=10 -artifact_prefix=out/fuzz/
```

- The FIRST directory is the corpus libFuzzer writes into; the ones after it
  only seed it. Never put `scenarios` first, or the fuzzer writes into the
  shipped templates.
- On Windows, configure and build from a shell with the LLVM `bin` folder and
  Ninja on `PATH`, and before running a fuzzer also put ASan's runtime folder,
  `<clang resource dir>\lib\windows`, on `PATH`.
- A finding is written as `out/fuzz/crash-<hash>`. Replay it by passing its
  path instead of the corpus directories, with `UBSAN_OPTIONS=print_stacktrace=1`
  set to see where undefined behaviour happened.

CI runs the parser fuzzer for 60 seconds, the app fuzzer for 180 seconds and the formula,
node and model fuzzers for 60 seconds each on every push and pull request to `main`. `.github/workflows/nightly-fuzz.yml`
runs each fuzzer for 30 minutes once a night at 06:17 UTC, and can also be
started manually. A fuzzer binary left in
`out/fuzz` from an earlier build does not cover parsing added since, so rebuild
from the current tree before a local run. The parser fuzzer asserts every
documented resource cap on a successful parse (issue #66), computing the work
budget through the parser's own `step_work`, as the app fuzzer does (issue
[#84](https://github.com/MalloyTheDev/malloy_sim/issues/84), fixed in M40).

## VS Code workflow

1. Open the repository root.
2. CMake Tools should detect `CMakePresets.json`.
3. Select `windows-msvc-debug`.
4. Configure.
5. Build.
6. Run CTest.
7. Run the terminal target, `malloy_nbody_terminal`. With no argument it runs
   the built-in scenarios; with one positional path it runs that scenario file
   (there are no flags and no CLI parser).

## Build directory

The presets use:

```text
out/build/windows-msvc-debug     (app: Debug/malloy_nbody_terminal.exe)
out/build/windows-msvc-release   (app: Release/malloy_nbody_terminal.exe)
```

The fuzz recipe above uses `out/fuzz`. All of `out/` is ignored by git.

Do not commit personal `.vscode` configuration or `CMakeUserPresets.json`.
