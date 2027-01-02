cmake_minimum_required(VERSION 3.21)

if(CMAKE_SOURCE_DIR STREQUAL CMAKE_BINARY_DIR)
    message(FATAL_ERROR "In-source builds are not allowed. Use: cmake --preset windows-msvc-debug")
endif()

project(MalloySim
    VERSION 0.1.0
    DESCRIPTION "MalloySim: an all-in-one science physics simulation in C++20"
    LANGUAGES CXX
)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

include(GNUInstallDirs)

option(MALLOY_BUILD_APPS "Build MalloySim applications" ON)
option(MALLOY_BUILD_TESTS "Build MalloySim tests" ON)
# Off by default: the fuzzers need a fuzzer/sanitizer-capable toolchain (clang),
# not the default MSVC presets. See fuzz/parse_scenario_fuzzer.cpp.
option(MALLOY_BUILD_FUZZERS "Build MalloySim fuzz targets (requires clang)" OFF)
# Issue #100: ASan and UBSan for the tests and applications, independent of the
# fuzzers. GCC and the GNU-style clang driver only.
option(MALLOY_ENABLE_SANITIZERS "Build with AddressSanitizer and UndefinedBehaviorSanitizer (GCC or clang)" OFF)

add_library(malloy_project_options INTERFACE)
add_library(malloy::project_options ALIAS malloy_project_options)
target_compile_features(malloy_project_options INTERFACE cxx_std_20)

# Issue #37: exploit mitigations for every MSVC target, in every configuration.
# They sit on project_options because every library links it PUBLIC, so every
# object file and every executable gets them. $<BUILD_INTERFACE:> keeps them in
# this build: a project that uses the installed package chooses its own (issue
# #82). Control Flow Guard needs both the
# compile and the link flag; /CETCOMPAT marks the image shadow-stack compatible.
# Neither changes a result or costs measurable time.
#
# Two further hardenings were measured and declined, because the Release pair
# loop is the product (docs/06 has the timings). _MSVC_STL_HARDENING=1 costs
# about 20%, and Debug already runs the same checks through iterator
# debugging; to turn it on, add
#   target_compile_definitions(malloy_project_options INTERFACE _MSVC_STL_HARDENING=1)
# here. /sdl costs about 40%, and every warning it promotes is already an error
# under /W4 /WX below, so it would add only runtime checks; to turn it on, add
# /sdl to the target_compile_options line here.
if(MSVC)
    target_compile_options(malloy_project_options INTERFACE
        "$<BUILD_INTERFACE:/guard:cf>")
    target_link_options(malloy_project_options INTERFACE
        "$<BUILD_INTERFACE:/guard:cf;/CETCOMPAT>")
endif()

add_library(malloy_project_warnings INTERFACE)
add_library(malloy::project_warnings ALIAS malloy_project_warnings)

if(MSVC)
    set(malloy_warning_flags
        /W4
        # /WX (issue #37): the tree builds warning-free at /W4, so a new warning
        # fails the build instead of accumulating unnoticed.
        /WX
        /permissive-
        /fp:precise
    )
else()
    set(malloy_warning_flags
        -Wall
        -Wextra
        -Wpedantic
        # As /WX above (issue #66): a warning fails the build under clang and
        # GCC as well, instead of accumulating unnoticed.
        -Werror
        # The MSVC branch sets /fp:precise. GCC and Clang default to
        # -ffp-contract=fast, which lets the compiler fuse a*b+c into an FMA and
        # silently change results. docs/04 forbids fast-math, so match MSVC.
        -ffp-contract=off
    )
endif()
# For this build only, as above. A static library's PRIVATE links are exported
# too, so without this the package would name these flags.
target_compile_options(malloy_project_warnings INTERFACE
    "$<BUILD_INTERFACE:${malloy_warning_flags}>")

# ----------------------------------------------------------------------------
# Libraries
# ----------------------------------------------------------------------------

# Where the packaged libraries' headers are: in this tree for what is built
# here, and under the install prefix for a project that uses the package (issue
# #82, the last section of this file). The scenario layer, the ASCII view and
# the render model are not packaged, so they give the plain directory.
set(malloy_include_dirs
    "$<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>"
    "$<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>"
)

# malloy_math (M2): header-only Real, Vec2, Vec3, Quat and Mat3 vocabulary.
add_library(malloy_math INTERFACE)
add_library(malloy::math ALIAS malloy_math)
target_include_directories(malloy_math INTERFACE ${malloy_include_dirs})
target_link_libraries(malloy_math INTERFACE malloy::project_options)

# malloy_time (M3): header-only fixed timestep + tick counter.
add_library(malloy_time INTERFACE)
add_library(malloy::time ALIAS malloy_time)
target_include_directories(malloy_time INTERFACE ${malloy_include_dirs})
target_link_libraries(malloy_time INTERFACE malloy::math malloy::project_options)

# malloy_sim_core (M3): tiny shared simulation vocabulary (compiled STATIC).
add_library(malloy_sim_core STATIC
    src/sim_core/sim_core.cpp
)
add_library(malloy::sim_core ALIAS malloy_sim_core)
target_include_directories(malloy_sim_core PUBLIC ${malloy_include_dirs})
target_link_libraries(malloy_sim_core
    PUBLIC
        malloy::math
        malloy::project_options
    PRIVATE
        malloy::project_warnings
)

# malloy_nbody (M4): concrete N-body gravity, 2D and (M19) 3D (compiled STATIC).
add_library(malloy_nbody STATIC
    src/nbody/nbody.cpp
    src/nbody/nbody3d.cpp
    src/nbody/real_bodies.cpp
    src/nbody/two_body.cpp
)
add_library(malloy::nbody ALIAS malloy_nbody)
target_include_directories(malloy_nbody PUBLIC ${malloy_include_dirs})
target_link_libraries(malloy_nbody
    PUBLIC
        malloy::math
        malloy::sim_core
        malloy::time
        malloy::project_options
    PRIVATE
        malloy::project_warnings
)

# malloy_formula (ADR 0027): one typed line, checked once, with units and slopes
# (STATIC). It knows no physics, and is not packaged.
add_library(malloy_formula STATIC
    src/formula/evaluate.cpp
    src/formula/parse.cpp
    src/formula/units.cpp
)
add_library(malloy::formula ALIAS malloy_formula)
target_include_directories(malloy_formula PUBLIC include)
target_link_libraries(malloy_formula
    PUBLIC
        malloy::math
        malloy::project_options
    PRIVATE
        malloy::project_warnings
)

# malloy_scenario (M7): minimal text scenario/config loading (compiled STATIC).
add_library(malloy_scenario STATIC
    src/scenario/scenario.cpp
    src/scenario/run.cpp
    src/scenario/load.cpp
    src/scenario/templates.cpp
    src/scenario/quantity.cpp
    src/scenario/settings.cpp
    src/scenario/inspect.cpp
    src/scenario/rounding.cpp
    src/scenario/history.cpp
    src/scenario/problems.cpp
    src/scenario/draft.cpp
    src/scenario/write.cpp
)
add_library(malloy::scenario ALIAS malloy_scenario)
target_include_directories(malloy_scenario PUBLIC include)
target_link_libraries(malloy_scenario
    PUBLIC
        malloy::cars
        malloy::charges
        malloy::collide
        malloy::nbody
        malloy::particles
        malloy::pipes
        malloy::rigid
        malloy::springs
        malloy::sim_core
        malloy::math
        malloy::project_options
    PRIVATE
        malloy::project_warnings
)

# malloy_ascii (M8): simple 2D ASCII debug visualization (compiled STATIC).
add_library(malloy_ascii STATIC
    src/ascii/grid.cpp
)
add_library(malloy::ascii ALIAS malloy_ascii)
target_include_directories(malloy_ascii PUBLIC include)
target_link_libraries(malloy_ascii
    PUBLIC
        malloy::math
        malloy::project_options
    PRIVATE
        malloy::project_warnings
)

# malloy_scene (ADR 0022): what somebody made, and the run of it: objects with lasting
# numbers, one list of changes, one undo. The top library layer: it links the scenario
# layer and every domain, and no library links it. Not packaged.
add_library(malloy_scene STATIC
    src/scene/scene.cpp
    src/scene/change.cpp
    src/scene/worlds.cpp
    src/scene/timeline.cpp
    src/scene/file.cpp
    src/scene/forecast.cpp
    src/scene/ready.cpp
    src/scene/sizes.cpp
    src/scene/answers.cpp
    src/scene/starts.cpp
    src/scene/try_many.cpp
    src/scene/model_files.cpp
    src/scene/sha256.cpp
)
add_library(malloy::scene ALIAS malloy_scene)
target_include_directories(malloy_scene PUBLIC include)
target_link_libraries(malloy_scene
    PUBLIC
        malloy::scenario
        malloy::nbody
        malloy::particles
        malloy::rigid
        malloy::springs
        malloy::charges
        malloy::cars
        malloy::pipes
        malloy::sim_core
        malloy::math
        malloy::project_options
    PRIVATE
        malloy::project_warnings
)

# malloy_nodes (ADR 0027): nodes that make objects for a scene, those that people make
# themselves, and building again in a run. It has no Lua and no window. Not packaged.
add_library(malloy_nodes STATIC
    src/nodes/build.cpp
    src/nodes/change.cpp
    src/nodes/model.cpp
    src/nodes/rebuild.cpp
    src/nodes/share.cpp
    src/nodes/text.cpp
)
add_library(malloy::nodes ALIAS malloy_nodes)
target_include_directories(malloy_nodes PUBLIC include)
target_link_libraries(malloy_nodes
    PUBLIC
        malloy::scene
        malloy::scenario
        malloy::formula
        malloy::nbody
        malloy::particles
        malloy::math
        malloy::project_options
    PRIVATE
        malloy::project_warnings
)

# malloy_script (ADR 0025): scripts in Lua that fill a scene. Lua 5.5.1 is fetched at
# configure time from the archive of its tag, commit
# 7579fc9d7ed90240487251dfb69168f8e64e9294, and checked against the archive's SHA-256.
# The option is OFF here, so that a plain configure fetches nothing, and the viewer,
# whose option is further down, builds it too. Nothing but this library has Lua, and no
# header shows it.
option(MALLOY_BUILD_SCRIPT "Build the script library (fetches Lua 5.5.1 at configure time)" OFF)

if(MALLOY_BUILD_SCRIPT OR (MALLOY_BUILD_APPS AND MALLOY_BUILD_VIEWER))
    include(FetchContent)
    FetchContent_Declare(lua
        URL https://github.com/lua/lua/archive/refs/tags/v5.5.1.tar.gz
        URL_HASH SHA256=ffed0b0e2987e66b0142491b26c63170ffd2d86e425ff3703799f4933fd91810
        DOWNLOAD_EXTRACT_TIMESTAMP TRUE
    )
    FetchContent_MakeAvailable(lua) # it has no CMakeLists.txt, so this only unpacks it

    # Other people's code, so none of the project's warnings. Control Flow Guard and the
    # sanitizers come with project_options, as for the code that calls it.
    add_library(script_lua OBJECT src/script/lua_unit.cpp)
    target_include_directories(script_lua SYSTEM PRIVATE "${lua_SOURCE_DIR}")
    target_link_libraries(script_lua PRIVATE malloy::project_options)
    if(MSVC)
        target_compile_options(script_lua PRIVATE /w /fp:precise)
    else()
        target_compile_options(script_lua PRIVATE -w -ffp-contract=off) # as above
    endif()

    add_library(malloy_script STATIC
        src/script/for_nodes.cpp
        src/script/script.cpp
        $<TARGET_OBJECTS:script_lua>
    )
    add_library(malloy::script ALIAS malloy_script)
    target_include_directories(malloy_script PUBLIC include)
    target_include_directories(malloy_script SYSTEM PRIVATE "${lua_SOURCE_DIR}")
    target_link_libraries(malloy_script
        PUBLIC
            malloy::nodes
            malloy::scene
            malloy::scenario
            malloy::math
            malloy::project_options
        PRIVATE
            malloy::project_warnings
    )
endif()

# malloy_view3d (M41): the 3D render model, the sibling of malloy_ascii. It
# turns a 3D world's state into final world-space primitives and triangle
# meshes, and frames them with a camera, so the viewer computes no geometry of
# its own. A client of the domains like any other project, and pure: no
# graphics library is linked or included here, ever.
add_library(malloy_view3d STATIC
    src/view3d/view3d.cpp
    src/view3d/mesh.cpp
    src/view3d/pick.cpp
    src/view3d/handles.cpp
    src/view3d/road.cpp
    src/view3d/water.cpp
)
add_library(malloy::view3d ALIAS malloy_view3d)
target_include_directories(malloy_view3d PUBLIC include)
target_link_libraries(malloy_view3d
    PUBLIC
        malloy::cars
        malloy::charges
        malloy::collide
        malloy::nbody
        malloy::particles
        malloy::pipes
        malloy::rigid
        malloy::springs
        malloy::math
        malloy::project_options
    PRIVATE
        malloy::project_warnings
)

if(MALLOY_BUILD_TESTS)
    # Its tests also run every shipped 3D template, so they read the scenarios
    # through malloy_scenario, as the scenario tests do.
    add_executable(malloy_view3d_tests
        tests/view3d/view3d_tests.cpp
        tests/view3d/pick_tests.cpp
        tests/view3d/handle_tests.cpp
        tests/view3d/road_tests.cpp
        tests/view3d/water_tests.cpp
    )

    target_include_directories(malloy_view3d_tests
        PRIVATE
            tests
    )

    target_link_libraries(malloy_view3d_tests
        PRIVATE
            malloy::view3d
            malloy::scenario
            malloy::project_options
            malloy::project_warnings
    )

    target_compile_definitions(malloy_view3d_tests
        PRIVATE
            MALLOY_SCENARIO_DIR="${CMAKE_CURRENT_SOURCE_DIR}/scenarios"
    )

    add_test(NAME malloy_view3d_tests COMMAND malloy_view3d_tests)
endif()

# malloy_collide (M9): 2D and 3D collision primitives and contacts (STATIC).
add_library(malloy_collide STATIC
    src/collide/collide.cpp
    src/collide/collide3d.cpp
    src/collide/sweep.cpp
)
add_library(malloy::collide ALIAS malloy_collide)
target_include_directories(malloy_collide PUBLIC ${malloy_include_dirs})
target_link_libraries(malloy_collide
    PUBLIC
        malloy::math
        malloy::project_options
    PRIVATE
        malloy::project_warnings
)

# malloy_particles (M10): colliding particles in 2D and (M32) 3D (STATIC).
add_library(malloy_particles STATIC
    src/particles/particles.cpp
    src/particles/particles3d.cpp
    src/particles/thermo.cpp
)
add_library(malloy::particles ALIAS malloy_particles)
target_include_directories(malloy_particles PUBLIC ${malloy_include_dirs})
target_link_libraries(malloy_particles
    PUBLIC
        malloy::collide
        malloy::math
        malloy::sim_core
        malloy::time
        malloy::project_options
    PRIVATE
        malloy::project_warnings
)

# malloy_rigid (M11): 2D and (M20) 3D rigid bodies, contacts, mass properties
# (STATIC).
add_library(malloy_rigid STATIC
    src/rigid/rigid.cpp
    src/rigid/rigid3d.cpp
    src/rigid/mass_properties3d.cpp
)
add_library(malloy::rigid ALIAS malloy_rigid)
target_include_directories(malloy_rigid PUBLIC ${malloy_include_dirs})
target_link_libraries(malloy_rigid
    PUBLIC
        malloy::collide
        malloy::math
        malloy::sim_core
        malloy::time
        malloy::project_options
    PRIVATE
        malloy::project_warnings
)

# malloy_springs (M13): spring networks and deterministic force accumulation,
# in two dimensions and (M31) three.
add_library(malloy_springs STATIC
    src/springs/springs.cpp
    src/springs/springs3d.cpp
)
add_library(malloy::springs ALIAS malloy_springs)
target_include_directories(malloy_springs PUBLIC ${malloy_include_dirs})
target_link_libraries(malloy_springs
    PUBLIC
        malloy::math
        malloy::sim_core
        malloy::time
        malloy::project_options
    PRIVATE
        malloy::project_warnings
)

# malloy_charges (M18): charged particles in electric and magnetic fields,
# in two dimensions and (M29) three.
add_library(malloy_charges STATIC
    src/charges/charges.cpp
    src/charges/charges3d.cpp
)
add_library(malloy::charges ALIAS malloy_charges)
target_include_directories(malloy_charges PUBLIC ${malloy_include_dirs})
target_link_libraries(malloy_charges
    PUBLIC
        malloy::math
        malloy::sim_core
        malloy::time
        malloy::project_options
    PRIVATE
        malloy::project_warnings
)

# malloy_cars: cars on one straight road of hills (STATIC).
add_library(malloy_cars STATIC
    src/cars/cars.cpp
    src/cars/measures.cpp
    src/cars/real_cars.cpp
    src/cars/road.cpp
)
add_library(malloy::cars ALIAS malloy_cars)
target_include_directories(malloy_cars PUBLIC ${malloy_include_dirs})
target_link_libraries(malloy_cars
    PUBLIC
        malloy::math
        malloy::sim_core
        malloy::time
        malloy::project_options
    PRIVATE
        malloy::project_warnings
)

# malloy_pipes: water in tanks, pipes and pumps (STATIC).
add_library(malloy_pipes STATIC
    src/pipes/law.cpp
    src/pipes/measures.cpp
    src/pipes/order.cpp
    src/pipes/pipe_world.cpp
    src/pipes/solver.cpp
)
add_library(malloy::pipes ALIAS malloy_pipes)
target_include_directories(malloy_pipes PUBLIC ${malloy_include_dirs})
target_link_libraries(malloy_pipes
    PUBLIC
        malloy::math
        malloy::sim_core
        malloy::time
        malloy::project_options
    PRIVATE
        malloy::project_warnings
)

# malloy_model (ADR 0028): a mesh that is shaped by hand with recorded steps, the changes
# that follow a rule, and what the result weighs. Not packaged.
add_library(malloy_model STATIC
    src/model/mesh.cpp
    src/model/steps.cpp
    src/model/shapes.cpp
    src/model/pull.cpp
    src/model/cuts.cpp
    src/model/joins.cpp
    src/model/round.cpp
    src/model/modifiers.cpp
    src/model/triangles.cpp
    src/model/check.cpp
    src/model/tidy.cpp
)
add_library(malloy::model ALIAS malloy_model)
target_include_directories(malloy_model PUBLIC include)
target_link_libraries(malloy_model
    PUBLIC
        malloy::math
        malloy::rigid
        malloy::project_options
    PRIVATE
        malloy::project_warnings
)

# malloy_gltf (ADR 0030): models from other programs, in the one-file form of glTF. Two
# outside readers are fetched at configure time and checked against their archive's SHA-256:
# tinygltf 3.1.0 (commit 97789b346ed792f413b9520c80bb479f3b63368f) for the file, and Wuffs
# 0.3.6 from its mirror (commit 3bbda65fd6e7266f6cd80bc48f0c7ebce4e8f24b) for the pictures in
# it. The option is OFF here, so that a plain configure fetches nothing, and the viewer builds
# it too. Nothing but this library has either of them, and no header shows them. Not packaged.
option(MALLOY_BUILD_GLTF "Build the glTF library (fetches tinygltf 3.1.0 and Wuffs 0.3.6 at configure time)" OFF)

if(MALLOY_BUILD_GLTF OR (MALLOY_BUILD_APPS AND MALLOY_BUILD_VIEWER))
    include(FetchContent)
    FetchContent_Declare(tinygltf
        URL https://github.com/syoyo/tinygltf/archive/refs/tags/v3.1.0.tar.gz
        URL_HASH SHA256=6e3043d1353d31daa4a06b17606bc9f4c46bf8f047bddffe1a63a6a79446182e
        DOWNLOAD_EXTRACT_TIMESTAMP TRUE
        SOURCE_SUBDIR unused # its own CMakeLists.txt is not run, so this only unpacks it
    )
    FetchContent_Declare(wuffs
        URL https://github.com/google/wuffs-mirror-release-c/archive/refs/tags/v0.3.6.tar.gz
        URL_HASH SHA256=966aa37431bc13c3de0da82a9a9485341e72a74db3491d41748c37e46d89b782
        DOWNLOAD_EXTRACT_TIMESTAMP TRUE
    )
    FetchContent_MakeAvailable(tinygltf wuffs)

    # Other people's code, so none of the project's warnings. Control Flow Guard and the
    # sanitizers come with project_options, as for the code that calls it.
    add_library(gltf_readers OBJECT
        src/gltf/tinygltf_unit.cpp
        src/gltf/wuffs_unit.cpp
    )
    target_include_directories(gltf_readers SYSTEM PRIVATE
        "${tinygltf_SOURCE_DIR}" "${wuffs_SOURCE_DIR}/release/c")
    target_link_libraries(gltf_readers PRIVATE malloy::project_options)
    if(MSVC)
        target_compile_options(gltf_readers PRIVATE /w /fp:precise)
    else()
        target_compile_options(gltf_readers PRIVATE -w -ffp-contract=off) # as above
    endif()

    add_library(malloy_gltf STATIC
        src/gltf/file.cpp
        src/gltf/places.cpp
        src/gltf/read.cpp
        src/gltf/picture.cpp
        src/gltf/solid.cpp
        $<TARGET_OBJECTS:gltf_readers>
    )
    add_library(malloy::gltf ALIAS malloy_gltf)
    target_include_directories(malloy_gltf PUBLIC include)
    target_include_directories(malloy_gltf SYSTEM PRIVATE
        "${tinygltf_SOURCE_DIR}" "${wuffs_SOURCE_DIR}/release/c")
    target_link_libraries(malloy_gltf
        PUBLIC
            malloy::model
            malloy::rigid
            malloy::math
            malloy::project_options
        PRIVATE
            malloy::project_warnings
    )
endif()

if(MALLOY_BUILD_APPS)
    # The manifest makes UTF-8 the process code page (Windows 10 1903 and
    # later), so the narrow argv and the narrow path the scenario parser opens
    # both carry UTF-8, and a path outside the system code page opens (issue
    # #33). CMake merges it into the linker's own manifest; toolchains that do
    # not embed manifests do not compile it.
    add_executable(malloy_nbody_terminal
        apps/nbody_terminal/main.cpp
        apps/nbody_terminal/nbody_terminal.manifest
    )

    target_link_libraries(malloy_nbody_terminal
        PRIVATE
            malloy::ascii
            malloy::charges
            malloy::nbody
            malloy::scenario
            malloy::scene
            malloy::project_options
            malloy::project_warnings
    )
endif()

if(MALLOY_BUILD_TESTS)
    enable_testing()

    add_executable(malloy_smoke_tests
        tests/smoke/smoke_tests.cpp
    )

    target_include_directories(malloy_smoke_tests
        PRIVATE
            tests
    )

    target_link_libraries(malloy_smoke_tests
        PRIVATE
            malloy::project_options
            malloy::project_warnings
    )

    add_test(NAME malloy_smoke_tests COMMAND malloy_smoke_tests)

    add_executable(malloy_math_tests
        tests/math/vec2_tests.cpp
    )

    target_include_directories(malloy_math_tests
        PRIVATE
            tests
    )

    target_link_libraries(malloy_math_tests
        PRIVATE
            malloy::math
            malloy::project_options
            malloy::project_warnings
    )

    add_test(NAME malloy_math_tests COMMAND malloy_math_tests)

    add_executable(malloy_quat_tests
        tests/math/quat_tests.cpp
    )

    target_include_directories(malloy_quat_tests
        PRIVATE
            tests
    )

    target_link_libraries(malloy_quat_tests
        PRIVATE
            malloy::math
            malloy::project_options
            malloy::project_warnings
    )

    add_test(NAME malloy_quat_tests COMMAND malloy_quat_tests)

    add_executable(malloy_time_tests
        tests/time/fixed_step_tests.cpp
    )

    target_include_directories(malloy_time_tests
        PRIVATE
            tests
    )

    target_link_libraries(malloy_time_tests
        PRIVATE
            malloy::time
            malloy::project_options
            malloy::project_warnings
    )

    add_test(NAME malloy_time_tests COMMAND malloy_time_tests)

    add_executable(malloy_sim_core_tests
        tests/sim_core/sim_core_tests.cpp
    )

    target_include_directories(malloy_sim_core_tests
        PRIVATE
            tests
    )

    target_link_libraries(malloy_sim_core_tests
        PRIVATE
            malloy::sim_core
            malloy::project_options
            malloy::project_warnings
    )

    add_test(NAME malloy_sim_core_tests COMMAND malloy_sim_core_tests)

    add_executable(malloy_nbody_tests
        tests/nbody/nbody_world_tests.cpp
        tests/nbody/orbit_tests.cpp
    )

    target_include_directories(malloy_nbody_tests
        PRIVATE
            tests
    )

    target_link_libraries(malloy_nbody_tests
        PRIVATE
            malloy::nbody
            malloy::project_options
            malloy::project_warnings
    )

    add_test(NAME malloy_nbody_tests COMMAND malloy_nbody_tests)

    add_executable(malloy_scenario_tests
        tests/scenario/scenario_tests.cpp
        tests/scenario/front_end_tests.cpp
        tests/scenario/problem_tests.cpp
        tests/scenario/draft_tests.cpp
        tests/scenario/rounding_tests.cpp
    )

    target_include_directories(malloy_scenario_tests
        PRIVATE
            tests
    )

    target_link_libraries(malloy_scenario_tests
        PRIVATE
            malloy::scenario
            malloy::project_options
            malloy::project_warnings
    )

    # The shipped templates are a deliverable (CLAUDE.md rule 16), so the
    # scenario tests parse every one of them rather than trusting them by sight.
    target_compile_definitions(malloy_scenario_tests
        PRIVATE
            MALLOY_SCENARIO_DIR="${CMAKE_CURRENT_SOURCE_DIR}/scenarios"
    )

    add_test(NAME malloy_scenario_tests COMMAND malloy_scenario_tests)

    add_executable(malloy_scene_tests
        tests/scene/scene_tests.cpp
        tests/scene/worlds_tests.cpp
        tests/scene/timeline_tests.cpp
        tests/scene/file_tests.cpp
        tests/scene/car_tests.cpp
        tests/scene/pipe_tests.cpp
        tests/scene/ready_tests.cpp
        tests/scene/starts_tests.cpp
        tests/scene/try_many_tests.cpp
        tests/scene/answers_tests.cpp
        tests/scene/sizes_tests.cpp
        tests/scene/recipe_tests.cpp
        tests/scene/model_tests.cpp
    )
    target_include_directories(malloy_scene_tests
        PRIVATE
            tests
    )
    target_link_libraries(malloy_scene_tests
        PRIVATE
            malloy::scene
            malloy::project_options
            malloy::project_warnings
    )
    target_compile_definitions(malloy_scene_tests
        PRIVATE
            MALLOY_SCENARIO_DIR="${CMAKE_CURRENT_SOURCE_DIR}/scenarios"
            MALLOY_SCENE_DIR="${CMAKE_CURRENT_SOURCE_DIR}/scenes"
    )
    add_test(NAME malloy_scene_tests COMMAND malloy_scene_tests)

    add_executable(malloy_formula_tests
        tests/formula/formula_tests.cpp
        tests/formula/mistake_tests.cpp
    )
    target_include_directories(malloy_formula_tests PRIVATE tests)
    target_link_libraries(malloy_formula_tests
        PRIVATE
            malloy::formula
            malloy::project_options
            malloy::project_warnings
    )
    add_test(NAME malloy_formula_tests COMMAND malloy_formula_tests)

    add_executable(malloy_nodes_tests
        tests/nodes/known_tests.cpp
        tests/nodes/nodes_tests.cpp
        tests/nodes/random_tests.cpp
        tests/nodes/rebuild_tests.cpp
        tests/nodes/hands_tests.cpp
    )
    target_include_directories(malloy_nodes_tests PRIVATE tests)
    target_link_libraries(malloy_nodes_tests
        PRIVATE
            malloy::nodes
            malloy::project_options
            malloy::project_warnings
    )
    target_compile_definitions(malloy_nodes_tests
        PRIVATE
            MALLOY_SCENE_DIR="${CMAKE_CURRENT_SOURCE_DIR}/scenes"
            MALLOY_DOC_DIR="${CMAKE_CURRENT_SOURCE_DIR}/docs"
    )
    add_test(NAME malloy_nodes_tests COMMAND malloy_nodes_tests)

    add_executable(malloy_ascii_tests
        tests/ascii/grid_tests.cpp
    )

    target_include_directories(malloy_ascii_tests
        PRIVATE
            tests
    )

    target_link_libraries(malloy_ascii_tests
        PRIVATE
            malloy::ascii
            malloy::project_options
            malloy::project_warnings
    )

    add_test(NAME malloy_ascii_tests COMMAND malloy_ascii_tests)

    add_executable(malloy_collide_tests
        tests/collide/collide_tests.cpp
    )

    target_include_directories(malloy_collide_tests
        PRIVATE
            tests
    )

    target_link_libraries(malloy_collide_tests
        PRIVATE
            malloy::collide
            malloy::project_options
            malloy::project_warnings
    )

    add_test(NAME malloy_collide_tests COMMAND malloy_collide_tests)

    add_executable(malloy_particles_tests
        tests/particles/particle_world_tests.cpp
    )

    target_include_directories(malloy_particles_tests
        PRIVATE
            tests
    )

    target_link_libraries(malloy_particles_tests
        PRIVATE
            malloy::particles
            malloy::project_options
            malloy::project_warnings
    )

    add_test(NAME malloy_particles_tests COMMAND malloy_particles_tests)

    add_executable(malloy_rigid_tests
        tests/rigid/rigid_world_tests.cpp
    )

    target_include_directories(malloy_rigid_tests
        PRIVATE
            tests
    )

    target_link_libraries(malloy_rigid_tests
        PRIVATE
            malloy::rigid
            malloy::project_options
            malloy::project_warnings
    )

    add_test(NAME malloy_rigid_tests COMMAND malloy_rigid_tests)

    add_executable(malloy_springs_tests
        tests/springs/spring_world_tests.cpp
    )

    target_include_directories(malloy_springs_tests
        PRIVATE
            tests
    )

    target_link_libraries(malloy_springs_tests
        PRIVATE
            malloy::springs
            malloy::project_options
            malloy::project_warnings
    )

    add_test(NAME malloy_springs_tests COMMAND malloy_springs_tests)

    add_executable(malloy_charges_tests
        tests/charges/charge_world_tests.cpp
    )

    target_include_directories(malloy_charges_tests
        PRIVATE
            tests
    )

    target_link_libraries(malloy_charges_tests
        PRIVATE
            malloy::charges
            malloy::project_options
            malloy::project_warnings
    )

    add_test(NAME malloy_charges_tests COMMAND malloy_charges_tests)

    add_executable(malloy_cars_tests
        tests/cars/car_world_tests.cpp
        tests/cars/car_accuracy_tests.cpp
        tests/cars/real_cars_tests.cpp
    )

    target_include_directories(malloy_cars_tests
        PRIVATE
            tests
    )

    target_link_libraries(malloy_cars_tests
        PRIVATE
            malloy::cars
            malloy::project_options
            malloy::project_warnings
    )

    add_test(NAME malloy_cars_tests COMMAND malloy_cars_tests)

    add_executable(malloy_pipes_tests
        tests/pipes/pipe_world_tests.cpp
        tests/pipes/pipe_accuracy_tests.cpp
        tests/pipes/pipe_books_tests.cpp
    )

    target_include_directories(malloy_pipes_tests
        PRIVATE
            tests
    )

    target_link_libraries(malloy_pipes_tests
        PRIVATE
            malloy::pipes
            malloy::project_options
            malloy::project_warnings
    )

    add_test(NAME malloy_pipes_tests COMMAND malloy_pipes_tests)

    add_executable(malloy_model_tests
        tests/model/model_tests.cpp
        tests/model/helpers.cpp
        tests/model/shuttle.cpp
        tests/model/exact_side_tests.cpp
        tests/model/known_answers_tests.cpp
        tests/model/tools_tests.cpp
        tests/model/rounding_tests.cpp
        tests/model/modifiers_tests.cpp
        tests/model/check_tests.cpp
        tests/model/overlap_tests.cpp
        tests/model/nearly_tests.cpp
        tests/model/tidy_tests.cpp
        tests/model/replay_tests.cpp
        tests/model/judging_tests.cpp
        tests/model/refusals_tests.cpp
        tests/model/random_tests.cpp
        tests/model/world_tests.cpp
    )

    target_include_directories(malloy_model_tests
        PRIVATE
            tests
    )

    target_link_libraries(malloy_model_tests
        PRIVATE
            malloy::model
            malloy::project_options
            malloy::project_warnings
    )

    add_test(NAME malloy_model_tests COMMAND malloy_model_tests)

    # The viewer's own logic (issue #81), the part that needs no window: the run
    # controls, the layout, choosing a scenario, the camera and the plots. Built
    # without raylib and the GUI's toolkit, so it runs in every build, and so a
    # graphics header cannot creep into these files.
    add_executable(malloy_viewer_tests
        tests/viewer/run_tests.cpp
        tests/viewer/interface_tests.cpp
        tests/viewer/node_tests.cpp
        tests/viewer/scene_tests.cpp
        apps/viewer/hands.cpp
        apps/viewer/land.cpp
        apps/viewer/layout.cpp
        apps/viewer/node_desk.cpp
        apps/viewer/own_nodes.cpp
        apps/viewer/picker.cpp
        apps/viewer/picture.cpp
        apps/viewer/playback.cpp
        apps/viewer/scenes.cpp
        apps/viewer/plot.cpp
        apps/viewer/stage.cpp
        apps/viewer/world_picture.cpp
    )

    target_include_directories(malloy_viewer_tests
        PRIVATE
            tests
            apps/viewer
    )

    target_link_libraries(malloy_viewer_tests
        PRIVATE
            malloy::formula
            malloy::nodes
            malloy::scenario
            malloy::scene
            malloy::view3d
            malloy::project_options
            malloy::project_warnings
    )

    target_compile_definitions(malloy_viewer_tests
        PRIVATE
            MALLOY_SCENARIO_DIR="${CMAKE_CURRENT_SOURCE_DIR}/scenarios"
            MALLOY_SCENE_DIR="${CMAKE_CURRENT_SOURCE_DIR}/scenes"
    )

    add_test(NAME malloy_viewer_tests COMMAND malloy_viewer_tests)

    # Issue #13: the module graph is enforced at link time and nowhere else,
    # because every module puts the whole include/ tree on its consumers'
    # search path. This target reads the build files and the sources and checks
    # they agree, so it needs the repository root.
    add_executable(malloy_layering_tests
        tests/layering/layering_tests.cpp
    )

    target_include_directories(malloy_layering_tests
        PRIVATE
            tests
    )

    target_compile_definitions(malloy_layering_tests
        PRIVATE
            MALLOY_REPO_ROOT="${CMAKE_CURRENT_SOURCE_DIR}"
    )

    target_link_libraries(malloy_layering_tests
        PRIVATE
            malloy::project_options
            malloy::project_warnings
    )

    add_test(NAME malloy_layering_tests COMMAND malloy_layering_tests)

    # The number of test executables is stated in README.md and
    # docs/00_START_HERE.md, and such counts go stale. This is the only
    # place that knows the real number, so it is handed to the scenario
    # tests, which check the documents against it.
    get_property(malloy_registered_tests DIRECTORY PROPERTY TESTS)
    list(LENGTH malloy_registered_tests malloy_test_count)
    target_compile_definitions(malloy_scenario_tests
        PRIVATE
            MALLOY_TEST_EXECUTABLE_COUNT=${malloy_test_count}
    )
endif()

# The script library's tests, which are there only when it is, so they come after the
# count as the viewer's do.
if(MALLOY_BUILD_TESTS AND TARGET malloy_script)
    add_executable(malloy_script_tests
        tests/script/node_tests.cpp
        tests/script/script_tests.cpp
    )
    target_include_directories(malloy_script_tests PRIVATE tests)
    target_link_libraries(malloy_script_tests
        PRIVATE
            malloy::script
            malloy::project_options
            malloy::project_warnings
    )
    target_compile_definitions(malloy_script_tests
        PRIVATE
            MALLOY_SCRIPT_DIR="${CMAKE_CURRENT_SOURCE_DIR}/scripts"
    )
    add_test(NAME malloy_script_tests COMMAND malloy_script_tests)
endif()

# The same for the glTF library's.
if(MALLOY_BUILD_TESTS AND TARGET malloy_gltf)
    add_executable(malloy_gltf_tests
        tests/gltf/gltf_tests.cpp
        tests/gltf/known_answers_tests.cpp
        tests/gltf/ways_to_store_tests.cpp
        tests/gltf/looks_tests.cpp
        tests/gltf/refusals_tests.cpp
        tests/gltf/solids_tests.cpp
        tests/gltf/pictures_tests.cpp
        tests/gltf/random_tests.cpp
        tests/gltf/damage_tests.cpp
        tests/gltf/edges_tests.cpp
        tests/gltf/in_a_scene_tests.cpp
    )

    target_include_directories(malloy_gltf_tests PRIVATE tests)
    target_link_libraries(malloy_gltf_tests
        PRIVATE
            malloy::gltf
            malloy::scene
            malloy::project_options
            malloy::project_warnings
    )

    add_test(NAME malloy_gltf_tests COMMAND malloy_gltf_tests)
endif()

# ----------------------------------------------------------------------------
# App checks: run the real terminal app on inputs it must refuse cleanly, with a
# clear message rather than a crash or a "successful" empty run (issues #24 and
# #31), on one it must explain (issue #71), on one it must open (issue #33), on
# one shipped template of every scenario type (issue #65), and on pairs too fast
# to collide, which it must warn about (issue #90). They run the app rather than
# adding a test executable, so they are registered after the count above, which
# is unchanged. Inputs that are not templates are written at configure time, so no
# fixture files live in the repository.
#
# Every check goes through cmake/run_app_check.cmake, which requires the exit
# code AND the output (issue #65). PASS_REGULAR_EXPRESSION alone makes CTest
# ignore the exit code, so a refusal printed with exit 0, the failure #31 is
# about, used to pass. A crash has no exit code, so it fails too.
# ----------------------------------------------------------------------------
if(MALLOY_BUILD_TESTS AND MALLOY_BUILD_APPS)
    function(malloy_add_app_check name scenario exit_code pattern)
        add_test(NAME ${name}
                 COMMAND ${CMAKE_COMMAND}
                     "-DAPP=$<TARGET_FILE:malloy_nbody_terminal>"
                     "-DSCENARIO=${scenario}"
                     "-DEXPECT_EXIT=${exit_code}"
                     "-DEXPECT_OUTPUT=${pattern}"
                     -P "${PROJECT_SOURCE_DIR}/cmake/run_app_check.cmake")
    endfunction()

    set(malloy_app_inputs "${CMAKE_CURRENT_BINARY_DIR}/app_inputs")
    file(WRITE "${malloy_app_inputs}/empty.scn" "")
    file(WRITE "${malloy_app_inputs}/comment_only.scn" "# nothing but a comment\n")
    file(WRITE "${malloy_app_inputs}/charges_empty.scn" "type charges\nsteps 1\n")
    file(WRITE "${malloy_app_inputs}/charges3d_empty.scn" "type charges3d\nsteps 1\n")
    foreach(input IN ITEMS empty comment_only charges_empty charges3d_empty)
        malloy_add_app_check(malloy_app_refuses_${input}
            "${malloy_app_inputs}/${input}.scn" 1 "defines nothing to simulate")
    endforeach()

    # A scene file (ADR 0022) runs with its changes, and its checks decide. One with a
    # science that this version does not have is refused by its name.
    malloy_add_app_check(malloy_app_runs_scene
        "${PROJECT_SOURCE_DIR}/scenes/orbit_transfer.mscene" 0
        "step 7342: Push Planet.*check ok: Planet, arrived position_x 2")
    malloy_add_app_check(malloy_app_runs_cars
        "${PROJECT_SOURCE_DIR}/scenes/car_braking.mscene" 0
        "step 100: Heavy car: Brake 1.*view x .-1.20000000, 41.23145194.  y .-1.2.*check ok: Heavy car position 50.198.*check ok: brake_heat")
    malloy_add_app_check(malloy_app_runs_water
        "${PROJECT_SOURCE_DIR}/scenes/water_house.mscene" 0
        "step 300: Garden tap: Open share 1.*pumps.*check ok: Shower flow 2.65922e-04.*check ok: Meter pressure 283470")
    # Water that is put where it cannot leave: the run stops and says where.
    file(WRITE "${malloy_app_inputs}/stuck_water.mscene"
        "malloy_scene 1\nscience 1 pipes \"\"\nsetting 1 steps 9\n\
object 2 in 1 junction \"Meter\" 0 0.001 0 0\n")
    malloy_add_app_check(malloy_app_says_where_water_is_stuck
        "${malloy_app_inputs}/stuck_water.mscene" 1
        "step 1 failed: Meter gets more water than can leave it")
    file(WRITE "${malloy_app_inputs}/unknown_science.mscene"
        "malloy_scene 1\nscience 1 rates \"Outbreak\"\n")
    malloy_add_app_check(malloy_app_refuses_unknown_science
        "${malloy_app_inputs}/unknown_science.mscene" 1
        "line 2: is a science this version does not have: 'rates'")
    file(WRITE "${malloy_app_inputs}/failed_check.mscene"
        "malloy_scene 1\nscience 1 nbody3d \"\"\nsetting 1 steps 2\n\
object 2 in 1 body3 \"Moon\" 1 0 0 0 1 0 0\ncheck 2 2 position_x 7 tol 1\n")
    malloy_add_app_check(malloy_app_fails_a_failed_check
        "${malloy_app_inputs}/failed_check.mscene" 1
        "check FAILED: Moon position_x 0.002, expected 7 within 1.*1 of 1 checks failed")
    file(WRITE "${malloy_app_inputs}/change_not_taken.mscene"
        "malloy_scene 1\nscience 1 nbody3d \"\"\nsetting 1 steps 2\n\
object 2 in 1 body3 \"Moon\" 1 0 0 0 1 0 0\nchange 1 1 set 2 mass -5\n\
change 9 2 remove 2\n")
    malloy_add_app_check(malloy_app_fails_a_change_not_taken
        "${malloy_app_inputs}/change_not_taken.mscene" 1
        "step 1: NOT TAKEN: Moon: Mass -5 M .Moon: mass must be above 0.*changes at steps that the run did not come to: 1.*1 of 2 changes were not taken")
    # The boxes that are added make the steps that are left too many.
    file(WRITE "${malloy_app_inputs}/too_much_work.mscene"
        "malloy_scene 1\nscience 1 rigid3d \"\"\nsetting 1 steps 100000000\n\
setting 1 output_every 0\n\
object 2 in 1 rigid_sphere3d \"\" 1 1 0 0 0 0 0 1 0 0 0 0 0 0 0\n\
change 2 1 add 3 in 1 rigid_box3d \"\" 1 1 1 1 9 0 0 0 0 1 0 0 0 0 0 0 0\n\
change 2 1 add 4 in 1 rigid_box3d \"\" 1 1 1 1 9 9 0 0 0 1 0 0 0 0 0 0 0\n")
    malloy_add_app_check(malloy_app_refuses_too_much_work
        "${malloy_app_inputs}/too_much_work.mscene" 1
        "from step 2 on, the run asks for more work than a file may")

    # Issue #71: a file its world refuses is explained by line, object and reason,
    # not only as an invalid configuration.
    file(WRITE "${malloy_app_inputs}/bad_body.scn"
        "type nbody3d\nsteps 1\nbody3 1.0 0.0 0.0 0.0 0.0 0.0 0.0\n"
        "body3 -2.0 1.0 0.0 0.0 0.0 0.0 0.0\n")
    malloy_add_app_check(malloy_app_explains_bad_body
        "${malloy_app_inputs}/bad_body.scn" 1
        "bad_body.scn: invalid configuration\n  line 4: Body 1: mass must be above 0\n$")

    # Issue #33: a scenario whose path lies outside the ANSI code page must
    # open. The name holds a Greek psi (U+03C8, missing from the Western code
    # pages) and a rocket (U+1F680, outside every ANSI code page), so without
    # the app's UTF-8 manifest it reaches the parser as "?" and the open fails
    # on any system. Only a run that loaded the file and stepped it prints the
    # step 10 line.
    file(WRITE "${malloy_app_inputs}/two_body_ψ🚀.scn"
        "dt 0.001\nsteps 10\noutput_every 10\n"
        "body 1.0 0.0 0.0 0.0 0.0\nbody 0.000001 1.0 0.0 0.0 1.0\n")
    malloy_add_app_check(malloy_app_opens_unicode_path
        "${malloy_app_inputs}/two_body_ψ🚀.scn" 0 "step +10 +sep")

    # Issue #65: one shipped template per scenario type, run to the end. Each
    # must exit 0 and print its final report, the `step <n>` line for the last
    # multiple of output_every within steps. Both numbers are read from the
    # template here, so a template can change its length without this list
    # changing, and the type is checked against the one named, so the list
    # keeps covering every runner. The values on the line are not matched: the
    # templates' `# check` lines, which the scenario tests evaluate, pin those.
    function(malloy_add_template_check type template)
        set(scenario "${PROJECT_SOURCE_DIR}/scenarios/${template}.scn")
        set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${scenario}")
        file(STRINGS "${scenario}" keys REGEX "^(type|steps|output_every) ")
        set(declared nbody) # the parser's default type
        set(steps "")
        set(every "")
        foreach(key IN LISTS keys)
            if(key MATCHES "^type +([a-z0-9]+)")
                set(declared "${CMAKE_MATCH_1}")
            elseif(key MATCHES "^steps +([0-9]+)")
                set(steps "${CMAKE_MATCH_1}")
            elseif(key MATCHES "^output_every +([0-9]+)")
                set(every "${CMAKE_MATCH_1}")
            endif()
        endforeach()
        if(NOT declared STREQUAL type OR steps STREQUAL "" OR every STREQUAL "")
            message(FATAL_ERROR "scenarios/${template}.scn: an app check needs a "
                                "${type} template that states steps and output_every")
        endif()
        set(last 0) # output_every 0 prints only the step-0 report
        if(every GREATER 0)
            math(EXPR last "${steps} - ${steps} % ${every}")
        endif()
        malloy_add_app_check(malloy_app_runs_${type} "${scenario}" 0 "step +${last}[^0-9]")
    endfunction()

    malloy_add_template_check(nbody three_body_triangle)
    malloy_add_template_check(nbody3d inclined_orbits)
    malloy_add_template_check(particles heat_conduction)
    malloy_add_template_check(particles3d particle_collision3d)
    malloy_add_template_check(rigid tumbling_impact)
    malloy_add_template_check(rigid3d box_sphere_collision)
    malloy_add_template_check(springs spring_chain)
    malloy_add_template_check(springs3d spring_tetrahedron)
    malloy_add_template_check(charges cyclotron)
    malloy_add_template_check(charges3d magnetic_helix)

    # The app's own rigid3d E column includes the applied force's potential
    # (issue #47), which no # check line reads: the scenario tests evaluate the
    # quantities through the library, not the app. Pinned here on the final
    # report of the force template, whose energy is conserved but for the
    # integrator's derived drift; without the potential it would read 6.28e+01.
    malloy_add_app_check(malloy_app_rigid3d_energy_includes_force
        "${PROJECT_SOURCE_DIR}/scenarios/applied_force.scn" 0
        "step +2000 +E +3.02083333e-01")

    # Issue #90: a pair fast enough to pass through in one step runs to the end
    # as it always did, exit 0 and its final report on stdout, and the app says so
    # on stderr. One file per runner whose world has contacts, all the issue's
    # own pair: combined radius 1, 0.6 off centre, 4 apart in one step.
    set(fast_pairs "")
    foreach(pair IN ITEMS
            "particles|bounds -5 -5 5 5|particle 1 0.5 -1.5 0 200 0|particle 3 0.5 1.5 0.6 -200 0"
            "particles3d|bounds3 -5 -5 -5 5 5 5|particle3 1 0.5 -1.5 0 0 200 0 0|particle3 3 0.5 1.5 0.6 0 -200 0 0"
            "rigid|rigid_body 1 1 0.5 0 0 -1.5 0 0 200 0 0|rigid_body 3 1 0.5 0 0 1.5 0.6 0 -200 0 0"
            "rigid3d|rigid_body3d 1 1 1 1 0.5 -1.5 0 0 0 0 1 0 200 0 0 0 0 0|rigid_body3d 3 1 1 1 0.5 1.5 0.6 0 0 0 1 0 -200 0 0 0 0 0")
        string(REGEX MATCH "^[a-z0-9]+" type "${pair}")
        string(REPLACE "|" "\n" lines "${pair}")
        file(WRITE "${malloy_app_inputs}/fast_pair_${type}.scn"
            "type ${lines}\ndt 0.01\nsteps 1\noutput_every 1\n")
        list(APPEND fast_pairs "${malloy_app_inputs}/fast_pair_${type}.scn")
    endforeach()
    add_test(NAME malloy_app_warns_of_fast_pairs
             COMMAND ${CMAKE_COMMAND}
                 "-DAPP=$<TARGET_FILE:malloy_nbody_terminal>"
                 "-DSCENARIO=${fast_pairs}"
                 "-DEXPECT_EXIT=0"
                 "-DEXPECT_OUTPUT=step +1 +E"
                 "-DEXPECT_STDERR=fast_pair_[a-z0-9]+.scn: warning: fast (particles|bodies) passed through each other 1 time without colliding .first: 0 and 1 in step 1."
                 -P "${PROJECT_SOURCE_DIR}/cmake/run_app_check.cmake")
endif()

# ----------------------------------------------------------------------------
# The 3D viewer (M41, issue #80). malloy_viewer draws the five 3D scenario
# types in a window, and is the only target that uses a graphics library:
# raylib 6.0, fetched at configure time from its release archive and checked
# against the archive's SHA-256. That value is the one Conan Center publishes
# for this URL; the archive's SHA-512 is vcpkg's, and it holds the tag's commit
# dbc56a87da87d973a9c5baa4e7438a9d20121d28. The option is OFF here, so a plain
# configure, the fuzz build and any project using these libraries fetch
# nothing; the presets turn it on.
#
# raylib is built static, without audio, and only because the viewer links it
# (EXCLUDE_FROM_ALL). Its include directory is SYSTEM, so its headers compile
# under /external:W0 and -isystem while the viewer's own code keeps /W4 /WX and
# -Werror. raylib never receives the project's flags, which live on the two
# INTERFACE targets it does not link; Control Flow Guard (issue #37) is added
# to its objects explicitly.
#
# The block sits after the terminal app's checks, so the viewer's checks are
# registered after the test-executable count above and leave it unchanged.
# ----------------------------------------------------------------------------
option(MALLOY_BUILD_VIEWER "Build the 3D viewer (fetches raylib 6.0 at configure time)" OFF)

if(MALLOY_BUILD_VIEWER AND MALLOY_BUILD_FUZZERS)
    message(FATAL_ERROR
        "MALLOY_BUILD_VIEWER and MALLOY_BUILD_FUZZERS cannot both be on: the fuzz "
        "build instruments every target and changes its runtime library, which "
        "the viewer and raylib must not get. Configure each in its own build "
        "directory.")
endif()

if(MALLOY_BUILD_APPS AND MALLOY_BUILD_VIEWER)
    if(CMAKE_VERSION VERSION_LESS 3.28)
        message(FATAL_ERROR
            "The viewer needs CMake 3.28 or later (FetchContent's SYSTEM and "
            "EXCLUDE_FROM_ALL); this is ${CMAKE_VERSION}. Configure with "
            "-DMALLOY_BUILD_VIEWER=OFF to build everything else.")
    endif()

    include(FetchContent)
    FetchContent_Declare(raylib
        URL https://github.com/raysan5/raylib/archive/refs/tags/6.0.tar.gz
        URL_HASH SHA256=2b3ee1e2120c7a0796b33062c7e9a694dd8a8caa56a96319ac8c8ecf54a90d0b
        DOWNLOAD_EXTRACT_TIMESTAMP TRUE
        SYSTEM
        EXCLUDE_FROM_ALL
    )
    FetchContent_MakeAvailable(raylib)
    # raylib 6.0's config.h takes a feature switch from the command line when
    # one is given: no audio module, so miniaudio is not compiled at all.
    target_compile_definitions(raylib PRIVATE SUPPORT_MODULE_RAUDIO=0)
    if(MSVC)
        target_compile_options(raylib PRIVATE /guard:cf)
        if(TARGET glfw) # GLFW is an object library folded into raylib
            target_compile_options(glfw PRIVATE /guard:cf)
        endif()
    endif()

    # The GUI's toolkit (issue #81, ADR 0017): Dear ImGui 1.92.7, whose tag is
    # commit dac07199cfd761113d966eb8ad739254e10df2fe, and rlImGui, which draws
    # it through raylib, at the commit its RL60ImGui19207 branch (raylib 6.0 and
    # Dear ImGui 1.92.7) had on 2027-01-01. Neither has a CMakeLists.txt, so
    # MakeAvailable only unpacks them. The two are upgraded together.
    FetchContent_Declare(imgui
        URL https://github.com/ocornut/imgui/archive/refs/tags/v1.92.7.tar.gz
        URL_HASH SHA256=b21b14ce1ef6dd4d85fa54f68f8449a9be94f3b453aba7fe4ea2a9764e43a5ef
        DOWNLOAD_EXTRACT_TIMESTAMP TRUE
    )
    FetchContent_Declare(rlimgui
        URL https://github.com/raylib-extras/rlImGui/archive/3bc5731c4216bb8caa67fbea24aa85ce80d57ccb.tar.gz
        URL_HASH SHA256=2198c4eb4c0a2b8efc2204da046ef014a2c7b736e1483039badee6d19a7ed35a
        DOWNLOAD_EXTRACT_TIMESTAMP TRUE
    )
    # The boxes and wires of the Nodes tab (ADR 0027): imgui-node-editor, MIT, at the commit its
    # develop branch had on 2027-01-02. Its last release does not know this Dear ImGui.
    FetchContent_Declare(node_editor
        URL https://github.com/thedmd/imgui-node-editor/archive/27bcacec350a37db43e3afb8d37223237912577c.tar.gz
        URL_HASH SHA256=293cb219c0993e0c1ba0845875ce070a92c0652c24ee29bce40d3e56a214fced
        DOWNLOAD_EXTRACT_TIMESTAMP TRUE
    )
    FetchContent_MakeAvailable(imgui rlimgui node_editor)

    # One target of other people's code, so none of the project's flags: its
    # headers are SYSTEM and its objects get Control Flow Guard, as raylib's do.
    # Every file that includes a toolkit header needs the same definitions.
    set(malloy_imgui_sources
        "${imgui_SOURCE_DIR}/imgui.cpp"
        "${imgui_SOURCE_DIR}/imgui_draw.cpp"
        "${imgui_SOURCE_DIR}/imgui_tables.cpp"
        "${imgui_SOURCE_DIR}/imgui_widgets.cpp"
        "${node_editor_SOURCE_DIR}/crude_json.cpp"
        "${node_editor_SOURCE_DIR}/imgui_canvas.cpp"
        "${node_editor_SOURCE_DIR}/imgui_node_editor.cpp"
        "${node_editor_SOURCE_DIR}/imgui_node_editor_api.cpp"
    )
    function(malloy_configure_toolkit target)
        target_include_directories(${target} SYSTEM PUBLIC
            "${imgui_SOURCE_DIR}"
            "${node_editor_SOURCE_DIR}"
        )
        target_compile_definitions(${target} PUBLIC
            IMGUI_DISABLE_OBSOLETE_FUNCTIONS
            IMGUI_DISABLE_OBSOLETE_KEYIO
        )
        target_compile_features(${target} PUBLIC cxx_std_20)
        if(MSVC)
            target_compile_options(${target} PRIVATE /guard:cf)
        endif()
    endfunction()

    add_library(viewer_toolkit STATIC EXCLUDE_FROM_ALL
        ${malloy_imgui_sources}
        "${rlimgui_SOURCE_DIR}/rlImGui.cpp"
    )
    malloy_configure_toolkit(viewer_toolkit)
    target_include_directories(viewer_toolkit SYSTEM PUBLIC "${rlimgui_SOURCE_DIR}")
    target_compile_definitions(viewer_toolkit PUBLIC NO_FONT_AWESOME)
    target_link_libraries(viewer_toolkit PUBLIC raylib)

    # A console program, so its report lines and errors reach the terminal it
    # was started from; the manifest is the terminal app's (issue #33).
    # Everything but main(), the window and the system's dialog is a list of its
    # own, because the interface's tests build it over a window they script.
    set(malloy_viewer_interface
        apps/viewer/fonts.cpp
        apps/viewer/gui.cpp
        apps/viewer/gui_dialogs.cpp
        apps/viewer/gui_drawers.cpp
        apps/viewer/gui_lab.cpp
        apps/viewer/gui_nodes.cpp
        apps/viewer/gui_own_nodes.cpp
        apps/viewer/gui_script.cpp
        apps/viewer/gui_graph.cpp
        apps/viewer/gui_shelf.cpp
        apps/viewer/gui_build.cpp
        apps/viewer/gui_start.cpp
        apps/viewer/gui_tools.cpp
        apps/viewer/gui_widgets.cpp
        apps/viewer/hands.cpp
        apps/viewer/icons.cpp
        apps/viewer/land.cpp
        apps/viewer/layout.cpp
        apps/viewer/node_desk.cpp
        apps/viewer/own_nodes.cpp
        apps/viewer/picker.cpp
        apps/viewer/picture.cpp
        apps/viewer/playback.cpp
        apps/viewer/plot.cpp
        apps/viewer/program.cpp
        apps/viewer/scenes.cpp
        apps/viewer/script_desk.cpp
        apps/viewer/self_test.cpp
        apps/viewer/session.cpp
        apps/viewer/gallery.cpp
        apps/viewer/shelf.cpp
        apps/viewer/stage.cpp
        apps/viewer/stills.cpp
        apps/viewer/world_picture.cpp
    )
    # Inter, in three weights, as arrays in one file that is made here (ADR 0023).
    set(malloy_viewer_fonts "${CMAKE_CURRENT_BINARY_DIR}/viewer_fonts.cpp")
    add_custom_command(
        OUTPUT "${malloy_viewer_fonts}"
        COMMAND ${CMAKE_COMMAND} "-DFONTS=${PROJECT_SOURCE_DIR}/apps/viewer/fonts"
                "-DOUTPUT=${malloy_viewer_fonts}"
                -P "${PROJECT_SOURCE_DIR}/apps/viewer/fonts/embed_fonts.cmake"
        DEPENDS
            apps/viewer/fonts/embed_fonts.cmake
            apps/viewer/fonts/Inter-Regular.ttf
            apps/viewer/fonts/Inter-Medium.ttf
            apps/viewer/fonts/Inter-SemiBold.ttf
        COMMENT "Writing the viewer's fonts as C++"
        VERBATIM
    )
    add_library(viewer_fonts STATIC EXCLUDE_FROM_ALL "${malloy_viewer_fonts}")
    target_compile_features(viewer_fonts PUBLIC cxx_std_20)
    if(MSVC)
        target_compile_options(viewer_fonts PRIVATE /guard:cf)
    endif()
    # A script runs on a thread of its own.
    set(THREADS_PREFER_PTHREAD_FLAG ON)
    find_package(Threads REQUIRED)
    add_executable(malloy_viewer
        apps/viewer/main.cpp
        apps/viewer/file_dialog.cpp
        ${malloy_viewer_interface}
        apps/viewer/window.cpp
        apps/viewer/world_look.cpp
        apps/viewer/gl_parts.cpp
        apps/viewer/road_look.cpp
        apps/viewer/viewer.manifest
    )
    # GLFW is inside raylib; its header is used for the display's scale and work
    # area, which raylib 6.0 reports only to a window that it scales itself.
    target_include_directories(malloy_viewer SYSTEM PRIVATE
        "${raylib_SOURCE_DIR}/src/external/glfw/include"
    )
    target_link_libraries(malloy_viewer
        PRIVATE
            malloy::formula
            malloy::nodes
            malloy::scenario
            malloy::scene
            malloy::script
            malloy::view3d
            viewer_fonts
            viewer_toolkit
            raylib
            Threads::Threads
            malloy::project_options
            malloy::project_warnings
    )
    if(WIN32)
        target_link_libraries(malloy_viewer PRIVATE ole32 shell32)
    endif()

    # The interface's tests (issue #81): the whole program but its window, with
    # the keyboard and mouse scripted and the toolkit telling the test where
    # every control is. That needs the toolkit built with its test hooks on, and
    # no raylib, display or OpenGL, so it runs wherever the viewer is built.
    if(MALLOY_BUILD_TESTS)
        add_library(viewer_toolkit_hooked STATIC EXCLUDE_FROM_ALL ${malloy_imgui_sources})
        malloy_configure_toolkit(viewer_toolkit_hooked)
        target_compile_definitions(viewer_toolkit_hooked PUBLIC IMGUI_ENABLE_TEST_ENGINE)

        add_executable(malloy_viewer_gui_tests
            tests/viewer/gui_tests.cpp
            ${malloy_viewer_interface}
        )
        target_include_directories(malloy_viewer_gui_tests PRIVATE tests apps/viewer)
        target_link_libraries(malloy_viewer_gui_tests
            PRIVATE
                malloy::formula
                malloy::nodes
                malloy::scenario
                malloy::scene
                malloy::script
                malloy::view3d
                viewer_fonts
                viewer_toolkit_hooked
                Threads::Threads
                malloy::project_options
                malloy::project_warnings
        )
        target_compile_definitions(malloy_viewer_gui_tests
            PRIVATE
                MALLOY_SCENARIO_DIR="${CMAKE_CURRENT_SOURCE_DIR}/scenarios"
                MALLOY_SCENE_DIR="${CMAKE_CURRENT_SOURCE_DIR}/scenes"
                MALLOY_SCRIPT_DIR="${CMAKE_CURRENT_SOURCE_DIR}/scripts"
        )
        add_test(NAME malloy_viewer_gui_tests COMMAND malloy_viewer_gui_tests)
    endif()

    # The templates the picker lists, beside the program, whatever folder it is
    # started from. Copied fresh on every build, so one that was renamed or
    # deleted does not stay behind.
    add_custom_target(malloy_viewer_templates ALL
        COMMAND ${CMAKE_COMMAND} -E rm -rf "$<TARGET_FILE_DIR:malloy_viewer>/scenarios"
        COMMAND ${CMAKE_COMMAND} -E copy_directory "${PROJECT_SOURCE_DIR}/scenarios"
                "$<TARGET_FILE_DIR:malloy_viewer>/scenarios"
        COMMAND ${CMAKE_COMMAND} -E rm -rf "$<TARGET_FILE_DIR:malloy_viewer>/scenes"
        COMMAND ${CMAKE_COMMAND} -E copy_directory "${PROJECT_SOURCE_DIR}/scenes"
                "$<TARGET_FILE_DIR:malloy_viewer>/scenes"
        COMMAND ${CMAKE_COMMAND} -E rm -rf "$<TARGET_FILE_DIR:malloy_viewer>/scripts"
        COMMAND ${CMAKE_COMMAND} -E copy_directory "${PROJECT_SOURCE_DIR}/scripts"
                "$<TARGET_FILE_DIR:malloy_viewer>/scripts"
        COMMENT "Copying the scenarios, the scenes and the scripts beside malloy_viewer"
        VERBATIM
    )
    add_dependencies(malloy_viewer malloy_viewer_templates)

    # The viewer's app checks, run without a window or OpenGL, so they pass on
    # any runner: the refusals, a path outside the ANSI code page, the flags,
    # and for one template of each 3D type the headless report lines, which
    # must be the terminal app's lines, every one, at three frame rates.
    # viewer_check.cmake runs them all.
    if(MALLOY_BUILD_TESTS)
        set(malloy_viewer_inputs "${CMAKE_CURRENT_BINARY_DIR}/viewer_inputs")
        file(WRITE "${malloy_viewer_inputs}/empty.scn" "")
        file(WRITE "${malloy_viewer_inputs}/parse_error.scn" "type rigid3d\nnot_a_key 1\n")
        file(WRITE "${malloy_viewer_inputs}/invalid.scn"
            "type nbody3d\ndt 0.0\nsteps 1\nbody3 1.0 0.0 0.0 0.0 0.0 0.0 0.0\n")
        file(WRITE "${malloy_viewer_inputs}/orbit_ψ🚀.scn"
            "type nbody3d\ndt 0.001\nsteps 10\noutput_every 10\n"
            "body3 1.0 0.0 0.0 0.0 0.0 0.0 0.0\nbody3 0.000001 1.0 0.0 0.0 0.0 1.0 0.0\n")
        file(WRITE "${malloy_viewer_inputs}/every_step.scn"
            "type nbody3d\ndt 0.001\nsteps 1000\noutput_every 1\n"
            "body3 1.0 0.0 0.0 0.0 0.0 0.0 0.0\nbody3 0.000001 1.0 0.0 0.0 0.0 1.0 0.0\n")

        function(malloy_add_viewer_run name exit_code pattern)
            add_test(NAME ${name}
                     COMMAND ${CMAKE_COMMAND} -DMODE=run
                         "-DVIEWER=$<TARGET_FILE:malloy_viewer>"
                         ${ARGN}
                         "-DEXPECT_EXIT=${exit_code}"
                         "-DEXPECT_OUTPUT=${pattern}"
                         -P "${PROJECT_SOURCE_DIR}/apps/viewer/viewer_check.cmake")
        endfunction()
        # With --headless, where a file that does not load ends the program. In the
        # window it opens the picker with the reason, which the GUI tests check.
        malloy_add_viewer_run(malloy_viewer_refuses_no_argument 1
            "no scenario file given.*usage: malloy_viewer" "-DARGS=--headless")
        malloy_add_viewer_run(malloy_viewer_refuses_empty 1 "defines nothing to simulate"
            "-DSCENARIO=${malloy_viewer_inputs}/empty.scn" "-DARGS=--headless")
        malloy_add_viewer_run(malloy_viewer_refuses_parse_error 1 "scenario error: line 2"
            "-DSCENARIO=${malloy_viewer_inputs}/parse_error.scn" "-DARGS=--headless")
        malloy_add_viewer_run(malloy_viewer_refuses_invalid_configuration 1
            "invalid configuration"
            "-DSCENARIO=${malloy_viewer_inputs}/invalid.scn" "-DARGS=--headless")
        malloy_add_viewer_run(malloy_viewer_refuses_2d 1
            "is a 2D scenario \\(type nbody\\).*malloy_nbody_terminal"
            "-DSCENARIO=${PROJECT_SOURCE_DIR}/scenarios/two_body.scn" "-DARGS=--headless")
        malloy_add_viewer_run(malloy_viewer_refuses_scene_headless 1
            "--headless runs scenario files.*malloy_nbody_terminal runs a scene"
            "-DSCENARIO=${PROJECT_SOURCE_DIR}/scenes/car_braking.mscene" "-DARGS=--headless")
        malloy_add_viewer_run(malloy_viewer_refuses_unknown_option 1 "unknown option --fast"
            "-DSCENARIO=${PROJECT_SOURCE_DIR}/scenarios/box_stack.scn" "-DARGS=--fast")
        # Issue #33 for the viewer: only a run that opened the file prints step 10.
        malloy_add_viewer_run(malloy_viewer_opens_unicode_path 0 "step +10 +E"
            "-DSCENARIO=${malloy_viewer_inputs}/orbit_ψ🚀.scn" "-DARGS=--headless")
        # --stop-at ends the run there; the last line printed is that tick's.
        malloy_add_viewer_run(malloy_viewer_stops_at 0 "step +500 +E"
            "-DSCENARIO=${PROJECT_SOURCE_DIR}/scenarios/box_stack.scn"
            "-DARGS=--headless|--stop-at|1000" "-DEXPECT_LAST_LINE=^step +1000 +E ")
        # The clock, not the frame count, decides the steps: 31 frames of 1/60 s
        # are 0.51667 s, which at dt 0.001 and speed 1 is 516 whole steps.
        malloy_add_viewer_run(malloy_viewer_paces_by_the_clock 0 "step +516 +E"
            "-DSCENARIO=${malloy_viewer_inputs}/every_step.scn"
            "-DARGS=--headless|--frame-time|1/60|--frames|31" "-DEXPECT_LAST_LINE=^step +516 +E ")
        # --paused advances nothing: step 0 is the only report line.
        malloy_add_viewer_run(malloy_viewer_starts_paused 0 "step +0 +E"
            "-DSCENARIO=${PROJECT_SOURCE_DIR}/scenarios/box_stack.scn"
            "-DARGS=--headless|--paused" "-DEXPECT_LAST_LINE=^step +0 +E ")

        # The picker lists the folder beside the program: every template, as it
        # is in the repository, and nothing that has been renamed or removed.
        add_test(NAME malloy_viewer_ships_templates
                 COMMAND ${CMAKE_COMMAND} -DMODE=templates
                     "-DVIEWER=$<TARGET_FILE:malloy_viewer>"
                     "-DREPOSITORY=${PROJECT_SOURCE_DIR}"
                     -P "${PROJECT_SOURCE_DIR}/apps/viewer/viewer_check.cmake")

        foreach(template IN ITEMS box_stack hard_sphere_gas inclined_orbits
                                  spring_tetrahedron magnetic_helix)
            set(scenario "${PROJECT_SOURCE_DIR}/scenarios/${template}.scn")
            add_test(NAME malloy_viewer_matches_terminal_${template}
                     COMMAND ${CMAKE_COMMAND} -DMODE=same
                         "-DVIEWER=$<TARGET_FILE:malloy_viewer>"
                         "-DTERMINAL=$<TARGET_FILE:malloy_nbody_terminal>"
                         "-DSCENARIO=${scenario}"
                         "-DFRAME_TIMES=1/20|1/60|1/144"
                         -P "${PROJECT_SOURCE_DIR}/apps/viewer/viewer_check.cmake")
        endforeach()
    endif()
endif()

# ----------------------------------------------------------------------------
# Fuzzers (off by default; not registered as tests, so the count above is
# unchanged). Coverage-guided robustness for the scenario file, the one
# untrusted input (docs/06, Fuzzing): one target fuzzes the parser, the
# other the whole app behind it (issue #30). They need clang++, and the default
# MSVC presets never build them. The recipe is in fuzz/parse_scenario_fuzzer.cpp.
# ----------------------------------------------------------------------------
# ----------------------------------------------------------------------------
# Sanitizers (issue #100). The fuzz build uses the same sanitizer flags and adds
# coverage instrumentation below.
# ----------------------------------------------------------------------------
if(MALLOY_ENABLE_SANITIZERS)
    if(MSVC)
        message(FATAL_ERROR
            "MALLOY_ENABLE_SANITIZERS does not support MSVC or clang-cl yet. "
            "Use GCC or the GNU-style clang++ driver.")
    endif()
    if(NOT CMAKE_CXX_COMPILER_ID MATCHES "^(GNU|Clang|AppleClang)$" OR
       CMAKE_CXX_COMPILER_FRONTEND_VARIANT STREQUAL "MSVC")
        message(FATAL_ERROR
            "MALLOY_ENABLE_SANITIZERS needs GCC or the GNU-style clang++ driver.")
    endif()
endif()

if(MALLOY_ENABLE_SANITIZERS OR MALLOY_BUILD_FUZZERS)
    # Issue #27: instrument EVERY target, not only the fuzzers' entry points.
    # libFuzzer steers by the coverage counters compiled into the code, and
    # the sanitizers see only code compiled with them, so the libraries need
    # the flags as much as the harnesses do. Every target links
    # malloy_project_options, and an INTERFACE target's usage requirements are
    # read when the build is generated, so adding them here, after the targets
    # are defined, still reaches all of them. -fno-sanitize-recover: by default
    # UBSan prints a report and carries on, so libFuzzer would never see it.
    set(malloy_sanitizer_flags
        -fsanitize=address,undefined
        -fno-sanitize-recover=undefined
        -fno-omit-frame-pointer
        -g)
    target_compile_options(malloy_project_options INTERFACE ${malloy_sanitizer_flags})
    target_link_options(malloy_project_options INTERFACE ${malloy_sanitizer_flags})
endif()

if(MALLOY_BUILD_FUZZERS)
    # The GNU-style driver, not clang-cl: CMake links through clang++, which is
    # what makes -fsanitize=fuzzer below pull in libFuzzer and its main().
    if(NOT CMAKE_CXX_COMPILER_ID STREQUAL "Clang" OR
       CMAKE_CXX_COMPILER_FRONTEND_VARIANT STREQUAL "MSVC")
        message(FATAL_ERROR
            "MALLOY_BUILD_FUZZERS needs clang++ (the GNU-style clang driver), "
            "not MSVC or clang-cl. See fuzz/parse_scenario_fuzzer.cpp for the "
            "recipe.")
    endif()

    # Coverage instrumentation for libFuzzer; the sanitizers themselves are
    # applied above, shared with MALLOY_ENABLE_SANITIZERS.
    target_compile_options(malloy_project_options INTERFACE
        -O1 -fsanitize=fuzzer-no-link)

    add_executable(malloy_parse_scenario_fuzzer fuzz/parse_scenario_fuzzer.cpp)
    target_link_libraries(malloy_parse_scenario_fuzzer
        PRIVATE
            malloy::scenario
            malloy::project_warnings
    )
    target_link_options(malloy_parse_scenario_fuzzer PRIVATE -fsanitize=fuzzer)

    # Issue #30: the app's whole path after parsing. The harness compiles
    # apps/nbody_terminal/main.cpp in itself, so it needs what the app needs:
    # the ASCII view, the scenario loader, which brings every domain, and the scene.
    add_executable(malloy_app_fuzzer fuzz/app_fuzzer.cpp)
    target_link_libraries(malloy_app_fuzzer
        PRIVATE
            malloy::ascii
            malloy::scenario
            malloy::scene
            malloy::project_warnings
    )
    target_link_options(malloy_app_fuzzer PRIVATE -fsanitize=fuzzer)

    # A typed formula (ADR 0027), which a scene file may hold in a recipe.
    add_executable(malloy_formula_fuzzer fuzz/formula_fuzzer.cpp)
    target_link_libraries(malloy_formula_fuzzer
        PRIVATE
            malloy::formula
            malloy::project_warnings
    )
    target_link_options(malloy_formula_fuzzer PRIVATE -fsanitize=fuzzer)

    # Nodes (ADR 0027): the text of a recipe, and of a node that somebody passed on.
    add_executable(malloy_nodes_fuzzer fuzz/nodes_fuzzer.cpp)
    target_link_libraries(malloy_nodes_fuzzer
        PRIVATE
            malloy::nodes
            malloy::project_warnings
    )
    target_link_options(malloy_nodes_fuzzer PRIVATE -fsanitize=fuzzer)

    # Models from other programs (ADR 0030), with what the tests put files together with.
    if(TARGET malloy_gltf)
        add_executable(malloy_gltf_fuzzer fuzz/gltf_fuzzer.cpp)
        target_include_directories(malloy_gltf_fuzzer PRIVATE tests)
        target_link_libraries(malloy_gltf_fuzzer
            PRIVATE
                malloy::gltf
                malloy::project_warnings
        )
        target_link_options(malloy_gltf_fuzzer PRIVATE -fsanitize=fuzzer)
    endif()

    # Windows (clang++ targeting the MSVC ABI). libFuzzer's prebuilt runtime is
    # compiled against the static release CRT and without ASan's container
    # annotations, and the MSVC STL refuses to link objects that disagree with
    # it on the runtime library, the iterator debug level or the annotations
    # (/failifmismatch). So every target uses the static release CRT, in every
    # build type (which also keeps _DEBUG and its iterator level out of Debug),
    # and the STL annotations are off. The cost: ASan cannot see a vector or
    # string read past size() but inside capacity.
    if(CMAKE_CXX_SIMULATE_ID STREQUAL "MSVC")
        target_compile_definitions(malloy_project_options INTERFACE
            _DISABLE_STRING_ANNOTATION=1
            _DISABLE_VECTOR_ANNOTATION=1
            _DISABLE_OPTIONAL_ANNOTATION=1)
        get_property(malloy_fuzz_build_targets DIRECTORY PROPERTY BUILDSYSTEM_TARGETS)
        foreach(malloy_fuzz_build_target IN LISTS malloy_fuzz_build_targets)
            get_target_property(malloy_fuzz_target_type ${malloy_fuzz_build_target} TYPE)
            if(NOT malloy_fuzz_target_type STREQUAL "INTERFACE_LIBRARY")
                set_property(TARGET ${malloy_fuzz_build_target}
                             PROPERTY MSVC_RUNTIME_LIBRARY MultiThreaded)
            endif()
        endforeach()
    endif()
endif()

# ----------------------------------------------------------------------------
# The package (issue #82, ADR 0019). `cmake --install` puts the eleven libraries
# another project can use under a prefix: their public headers, the static
# libraries, the licence and the files find_package(malloy) reads. docs/13 is
# the guide to using it. The scenario layer, the ASCII view and the render model
# stay behind: they serve the apps, and a game or a simulation that links one
# domain needs none of them.
#
# Nothing here is fetched and nothing needs a display, whatever else is built
# beside it.
# ----------------------------------------------------------------------------
set(malloy_package_libraries
    math time sim_core collide nbody particles rigid springs charges cars pipes)

foreach(library IN LISTS malloy_package_libraries)
    set_target_properties(malloy_${library} PROPERTIES EXPORT_NAME ${library})
    get_target_property(type malloy_${library} TYPE)
    if(type STREQUAL "INTERFACE_LIBRARY")
        continue()
    endif()
    # Debug libraries have names of their own, so both builds fit one prefix. On
    # MSVC they cannot be mixed, and a consumer may need both.
    set_target_properties(malloy_${library} PROPERTIES DEBUG_POSTFIX d)
    if(CMAKE_CXX_COMPILER_ID STREQUAL "MSVC") # clang-cl keeps it in the objects
        # The compiler's debug information is a file of its own here. It is
        # installed beside the library, where the linker looks for it, so a
        # consumer's debug build links without LNK4099 and can step inside.
        set_target_properties(malloy_${library} PROPERTIES
            COMPILE_PDB_NAME malloy_${library}
            COMPILE_PDB_NAME_DEBUG malloy_${library}d
            COMPILE_PDB_OUTPUT_DIRECTORY "${PROJECT_BINARY_DIR}/pdb/$<CONFIG>")
    endif()
endforeach()

if(PROJECT_IS_TOP_LEVEL AND (MALLOY_ENABLE_SANITIZERS OR MALLOY_BUILD_FUZZERS))
    # Instrumented libraries link only into a program built with the same
    # instrumentation, and the package would not say so.
    install(CODE "message(FATAL_ERROR \"A sanitizer or fuzz build cannot be \
installed. Configure a build directory without MALLOY_ENABLE_SANITIZERS and \
MALLOY_BUILD_FUZZERS.\")")
elseif(PROJECT_IS_TOP_LEVEL)
    include(CMakePackageConfigHelpers)
    set(malloy_package_dir "${CMAKE_INSTALL_LIBDIR}/cmake/malloy")

    foreach(library IN LISTS malloy_package_libraries)
        install(TARGETS malloy_${library} EXPORT malloyTargets
            ARCHIVE DESTINATION "${CMAKE_INSTALL_LIBDIR}")
        # A detail/ folder holds what a library's own sources share. It is not
        # part of the API, so it is not installed.
        install(DIRECTORY include/malloy/${library}
            DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}/malloy"
            PATTERN detail EXCLUDE)
        if(CMAKE_CXX_COMPILER_ID STREQUAL "MSVC")
            get_target_property(type malloy_${library} TYPE)
            if(NOT type STREQUAL "INTERFACE_LIBRARY")
                install(FILES "${PROJECT_BINARY_DIR}/pdb/$<CONFIG>/malloy_${library}$<$<CONFIG:Debug>:d>.pdb"
                    DESTINATION "${CMAKE_INSTALL_LIBDIR}"
                    CONFIGURATIONS Debug RelWithDebInfo
                    OPTIONAL) # a build with /Z7 makes none
            endif()
        endif()
    endforeach()
    # The libraries link these two, so the export needs them. In the package the
    # first says only "C++20" and the second says nothing.
    set_target_properties(malloy_project_options PROPERTIES EXPORT_NAME project_options)
    set_target_properties(malloy_project_warnings PROPERTIES EXPORT_NAME project_warnings)
    install(TARGETS malloy_project_options malloy_project_warnings EXPORT malloyTargets)
    install(EXPORT malloyTargets NAMESPACE malloy:: DESTINATION "${malloy_package_dir}")

    configure_package_config_file(cmake/malloyConfig.cmake.in
        "${PROJECT_BINARY_DIR}/package/malloyConfig.cmake"
        INSTALL_DESTINATION "${malloy_package_dir}"
        NO_SET_AND_CHECK_MACRO)
    # Before 1.0 a minor version may break the API, so 0.2 does not satisfy a
    # request for 0.1 (docs/13).
    write_basic_package_version_file(
        "${PROJECT_BINARY_DIR}/package/malloyConfigVersion.cmake"
        COMPATIBILITY SameMinorVersion)
    install(FILES
        "${PROJECT_BINARY_DIR}/package/malloyConfig.cmake"
        "${PROJECT_BINARY_DIR}/package/malloyConfigVersion.cmake"
        DESTINATION "${malloy_package_dir}")
    install(FILES LICENSE DESTINATION "${CMAKE_INSTALL_DATADIR}/licenses/malloy")
endif()

# The installed package, used from outside: cmake/package_check.cmake installs it
# into the build directory and builds two projects against that copy, so what the
# package promises is checked on every compiler and configuration the tests run
# with. Registered here, after the test-executable count, which it leaves alone.
if(MALLOY_BUILD_TESTS AND PROJECT_IS_TOP_LEVEL)
    if(MALLOY_ENABLE_SANITIZERS OR MALLOY_BUILD_FUZZERS)
        add_test(NAME malloy_package_refuses_instrumented
                 COMMAND ${CMAKE_COMMAND} --install "${PROJECT_BINARY_DIR}"
                     --prefix "${PROJECT_BINARY_DIR}/package_check")
        set_tests_properties(malloy_package_refuses_instrumented PROPERTIES
            PASS_REGULAR_EXPRESSION "sanitizer or fuzz build cannot be installed")
    else()
        string(REPLACE ";" "," malloy_package_list "${malloy_package_libraries}")
        # Visual Studio and Xcode choose the compiler themselves.
        set(malloy_consumer_tools "")
        if(NOT CMAKE_GENERATOR MATCHES "Visual Studio|Xcode")
            set(malloy_consumer_tools
                "-DMAKE_PROGRAM=${CMAKE_MAKE_PROGRAM}"
                "-DCXX_COMPILER=${CMAKE_CXX_COMPILER}")
        endif()
        add_test(NAME malloy_package_consumers
                 COMMAND ${CMAKE_COMMAND}
                     "-DSOURCE_DIR=${PROJECT_SOURCE_DIR}"
                     "-DBUILD_DIR=${PROJECT_BINARY_DIR}"
                     "-DWORK_DIR=${PROJECT_BINARY_DIR}/package_check"
                     "-DVERSION=${PROJECT_VERSION}"
                     "-DLIBRARIES=${malloy_package_list}"
                     "-DCOMPILER_ID=${CMAKE_CXX_COMPILER_ID}"
                     "-DCONFIG=$<CONFIG>"
                     "-DGENERATOR=${CMAKE_GENERATOR}"
                     "-DPLATFORM=${CMAKE_GENERATOR_PLATFORM}"
                     "-DTOOLSET=${CMAKE_GENERATOR_TOOLSET}"
                     ${malloy_consumer_tools}
                     "-DCXX_FLAGS=${CMAKE_CXX_FLAGS}"
                     "-DEXECUTABLE_SUFFIX=${CMAKE_EXECUTABLE_SUFFIX}"
                     -P "${PROJECT_SOURCE_DIR}/cmake/package_check.cmake")
    endif()
endif()
