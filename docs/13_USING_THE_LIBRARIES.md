# 13 - Using The Libraries In Another Project

Each of MalloySim's science libraries can be used on its own in another CMake
project: a game, a tool or another simulation. You install the package once, and
then name the library you want.

`examples/inclined_orbits` is a complete project that does this. CTest builds it
from an installed copy on every push, with MSVC, GCC and Clang.

## What you need

- CMake 3.21 or later and a C++20 compiler. It is built and tested with MSVC
  (Visual Studio 2026), GCC 15 and Clang 21.
- The same compiler for the package and for your project, and on Windows the same
  runtime library (`/MD` or `/MT`). C++ libraries do not mix across compilers.
- Nothing else. Nothing is downloaded, and no library needs a window or a graphics
  card.

## Install the package

From a copy of this repository:

```powershell
cmake -S . -B out/package -DMALLOY_BUILD_APPS=OFF -DMALLOY_BUILD_TESTS=OFF -DCMAKE_BUILD_TYPE=Release
cmake --build out/package --config Release
cmake --install out/package --config Release --prefix C:/libs/malloy
```

`C:/libs/malloy` is a folder of your choice, such as `$HOME/libs/malloy` on Linux.
It can be moved afterwards. Use the same one wherever it appears below.

**Debug builds.** On Windows a Debug program needs Debug libraries. Build and
install once more with `Debug` in place of `Release`, in another build folder such
as `out/package-debug` and with the same prefix. Both fit in one folder, because
the Debug libraries have a `d` at the end of their names, and CMake takes the right
one. A `RelWithDebInfo` or `MinSizeRel` program takes the Release libraries.

**Plugins and shared libraries.** To link a library into a `.so` or `.dylib`, such
as an engine extension, add `-DCMAKE_POSITION_INDEPENDENT_CODE=ON` to the first
command.

## Use a library

```cmake
cmake_minimum_required(VERSION 3.21)
project(MyGame LANGUAGES CXX)

find_package(malloy 0.1 CONFIG REQUIRED)

add_executable(my_game main.cpp)
target_link_libraries(my_game PRIVATE malloy::nbody)
```

Tell CMake where the package is when you configure:

```powershell
cmake -S . -B build -DCMAKE_PREFIX_PATH=C:/libs/malloy -DCMAKE_BUILD_TYPE=Release
cmake --build build --config Release
```

To try it with the example, run these two commands in a copy of
`examples/inclined_orbits`. With Visual Studio the program is
`build/Release/inclined_orbits.exe`, and with Ninja or Make
`build/inclined_orbits`. It prints `matches the verified result`.

| Link | Include | For |
|---|---|---|
| `malloy::nbody` | `<malloy/nbody/nbody.hpp>` | gravity between bodies |
| `malloy::particles` | `<malloy/particles/particles.hpp>` | colliding discs and spheres in a box, and gases |
| `malloy::rigid` | `<malloy/rigid/rigid.hpp>` | solid bodies that turn, collide, slide and stack |
| `malloy::springs` | `<malloy/springs/springs.hpp>` | masses joined by springs |
| `malloy::charges` | `<malloy/charges/charges.hpp>` | charged particles in electric and magnetic fields |
| `malloy::cars` | `<malloy/cars/cars.hpp>` | cars on a straight road: coasting, hills, pedals, stopping |
| `malloy::pipes` | `<malloy/pipes/pipes.hpp>` | water in tanks, pipes, valves and pumps: levels, flows, pressures, jets |
| `malloy::collide` | `<malloy/collide/collide.hpp>` | shapes, overlaps and contacts, without motion |
| `malloy::math` | `<malloy/math/math.hpp>` | vectors, quaternions and matrices |
| `malloy::time` | `<malloy/time/fixed_step.hpp>` | the fixed timestep counter |
| `malloy::sim_core` | `<malloy/sim_core/sim_core.hpp>` | the timestep setting and the result of a step |

Link only what you use. The libraries it rests on come with it, and no other
domain does. There are no `COMPONENTS` to ask for.

Scenario files, the ASCII view and the 3D render model are not in the package. They
serve MalloySim's own apps.

## In a game loop

- A world is an ordinary object that holds all its own state. There is nothing to
  start up and nothing global, so two worlds never affect each other.
- Call `validate()` once after making it, then `step()` at a fixed rate. Each call
  moves the world by its `dt`, whatever the frame rate is. When a frame is longer
  than `dt`, call it several times.
- Check `step().ok()`. A step that fails leaves the world as it was.
- Two objects that move too far in one step can pass through each other, and the step
  is still ok. The particle and rigid worlds count the ones they notice in
  `missed_pairs()`. Above 0, use a smaller `dt` (docs/04, Fast pairs and the
  timestep).
- Read positions with `bodies()`, `particles()` or `cars()` and draw them as you like. A
  `PipeWorld` has no positions: its levels are in `vessels()` and its flows in `pipes()`, and
  `reading()` works out the pressures, at the cost of a step.
- There are no built-in units: every setting and value is in units you choose, as
  long as they agree (docs/04). The cars are the exception: their gravity is 9.80665
  unless you set it, and the real ones are in metres, kilograms and seconds. Pipes are in
  those units throughout.
- The body lists are read-only. Change a world between steps through its calls
  (ADR 0020): `add()`, `remove()` and `replace()` an object, `set_settings()` or the
  like for its settings, `set_road_settings()` for a road and `set_network()` for
  springs. Pipes have `add_vessel()`, `add_pipe()` and so on, and `set_opening()`,
  `set_pump_speed()` and `set_inflow()` for the one value that is turned. One that is refused
  returns why and changes nothing.
- Push a body with `apply_impulse()`, or `apply_impulse_at()` in a rigid world, and
  not by replacing it with a faster one: that forgets what it rests on. An impulse
  is a hit or a throw. In `Rigid3DWorld` a constant force on every body is the
  setting `force`.
- A body is known by its place in the list. Removing one moves the later ones down
  by one, so move your own numbers with them.
- To repeat a run exactly, make the same changes before the same steps.

```cpp
malloy::nbody::NBody3DWorld world{{0.01}, {1.0, 0.05}, {star, planet}};
world.add(moon);                         // now bodies()[2]
world.apply_impulse(2, {0.0, 1e-4, 0.0}); // a push: mass times change of velocity
world.step();
```

An orbit from a book or a list goes in by its own numbers, with angles in radians (docs/04,
An orbit as numbers). What comes out is as seen from the body it goes round:

```cpp
// Half the long way across, eccentricity, tilt, node, argument, and where it is now.
const malloy::nbody::OrbitShape path{2.0, 0.4, 0.3, 1.0, 0.5, 0.0};
if (const auto from_star = malloy::nbody::on_orbit(path, g * (star.mass + planet.mass)))
{
    planet.position = star.position + from_star->position;
    planet.velocity = star.velocity + from_star->velocity;
}
```

A car on a road is asked in the same way. This one drives up a hill and brakes. How far it
needs to stop is known before the run, and the run comes to it:

```cpp
#include <iostream>
#include <malloy/cars/cars.hpp>

int main()
{
    using namespace malloy;

    cars::RoadSettings road;
    road.stretches = {{200.0, 0.0}, {1000.0, 0.06}}; // 200 m level, then up at 6 per cent

    cars::Car car = cars::make_car(*cars::find_real_car("ford_focus_2007"));
    car.velocity = 20.0; // m/s
    car.throttle = 1.0;
    cars::CarWorld world{{0.01}, road, {car}};
    for (int i = 0; i < 1500 && world.step().ok(); ++i) // 15 s
    {
    }

    car = world.cars()[0];
    const auto distance = cars::stopping_distance(car, car.velocity, 0.06);
    car.throttle = 0.0;
    car.brake = 1.0;
    world.replace(0, car); // how a pedal is moved
    const double from = car.position;
    while (world.cars()[0].velocity > 0.0 && world.step().ok())
    {
    }
    std::cout << *distance << " m, and the run took " << world.cars()[0].position - from << '\n';
}
```

Cars pass through each other and through everything else (ADR 0024). The weight and the
road load of a real car are published. Its push, its power at the road, its grip and the
mass its turning parts add are guesses, and `real_cars.hpp` says which.

Water in pipes works the same way too. A barrel gets a hole, which is then closed, and a bucket
of water:

```cpp
#include <iostream>
#include <malloy/pipes/pipes.hpp>

int main()
{
    using namespace malloy;

    pipes::Vessel barrel; // a tank, unless it says otherwise
    barrel.area = 0.28;   // m2
    barrel.height = 1.0;
    barrel.level = 0.9;
    const pipes::PipeSettings water = *pipes::water_at(15.0); // 15 C

    pipes::PipeWorld world{{0.01}, water, {barrel}, {}};
    world.add_pipe(pipes::drill(world.vessels(), 0, 0.05, 0.012)); // 12 mm wide, 5 cm up
    for (int i = 0; i < 6000 && world.step().ok(); ++i) // a minute
    {
    }
    if (const auto now = world.reading())
    {
        std::cout << 1000 * now->pipes[0].flow << " L/s, " << world.vessels()[0].level
                  << " m left\n";
    }

    world.set_opening(0, 0.0); // a finger on the hole
    world.pour(0, 0.01);       // and 10 litres more
    world.step();
    std::cout << world.vessels()[0].level << " m, " << world.pipe_tallies()[0].air_volume
              << " m3 gone\n";
}
```

Two things to keep in mind (ADR 0026). `Pipe` and `Vessel` hold the flow and the level as well, so
replacing one with a copy that you kept from before sets those back: use the calls for one
value. And a mouth in a tank is measured from its floor, but one in the open air from the level
that the world shares, so move the open ends of a tank's holes when you move the tank. `drill()`
works the outer end out when the hole is made.

This library is for plumbing that behaves. It is not for designing a real water supply, a dam
or a pressure vessel.

## Compiler flags

Your project gets the package's header folder and C++20 from it, and nothing else.
MalloySim's own warnings, warnings as errors and Windows hardening flags stay in its
own build. CMake treats its headers as system headers, so your warnings do not fire
inside them (with MSVC this takes CMake 3.22 or later).

**Floating point.** The libraries are compiled so that no multiply and add are
fused into one rounding, and never with fast-math (docs/04). Some of the code is in
the headers and is compiled by YOUR project, with your flags:

| Compiler | To round as MalloySim's own build does |
|---|---|
| GCC, Clang | add `-ffp-contract=off` |
| MSVC, Visual Studio 2022 and later | nothing, this is the default |
| MSVC before that | add `#pragma fp_contract(off)` before the headers, or `/fp:strict` |

Without this the physics is still right, but the last digits can differ on a
processor that fuses them. Do not use `-ffast-math`, `-Ofast` or `/fp:fast` for files that
include MalloySim: they let the compiler drop the checks for values that are not
numbers, and a linker may use your copy of a shared inline function inside the
library too. To keep fast-math elsewhere, put the files that use MalloySim in a
target without it.

## Versions

The version is `MAJOR.MINOR.PATCH`, and `CMakeLists.txt` holds it. What counts as the
API is every name in an installed header, apart from anything in a `detail`
namespace, and the target names in the table above. The `malloy::project_options` and
`malloy::project_warnings` targets are there for CMake and are not part of it.

| Change | Version |
|---|---|
| Something in the API is removed, renamed or changes meaning | `MINOR` goes up, until 1.0 |
| A change that can stop code that uses the API from compiling | the same |
| A correct run gives other numbers, such as from a new integrator | the same |
| New functions, types or settings that leave existing code and results alone | `PATCH` goes up |
| A fix for a wrong result or a crash | `PATCH` goes up |

- `find_package(malloy 0.1)` accepts 0.1 and any later patch of it, never 0.2.
- Every change that raises `MINOR` is listed in `CHANGELOG.md`, with what to do
  about it.
- There is no promise that a library built from one version works with the headers
  of another. Rebuild the package and your project together.
- From 1.0 on, only `MAJOR` may break the API. What else 1.0 promises is decided
  then.

**No version has been released yet.** `CMakeLists.txt` says 0.1.0, which is what the
first release will be. Until then, note the commit you built from.

## Licence

MalloySim is under the MIT licence, and the package has no other project's code in
it. The licence is installed at `share/licenses/malloy/LICENSE`. Keep that text with
any copy you pass on, also inside a game you sell.

## When it does not work

| Message | What it means |
|---|---|
| `Could not find a package configuration file provided by "malloy"` | `CMAKE_PREFIX_PATH` does not name the folder you installed to |
| `that is compatible with requested version` | The installed version has another minor number, or was built for another processor size |
| `LNK2038: mismatch detected for 'RuntimeLibrary'` or `'_ITERATOR_DEBUG_LEVEL'` | A Debug program got Release libraries or the other way round. Install both |
| `A sanitizer or fuzz build cannot be installed` | Use a build folder without `MALLOY_ENABLE_SANITIZERS` and `MALLOY_BUILD_FUZZERS` |
