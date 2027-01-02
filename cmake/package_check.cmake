# Install the package and use it from outside, as another project would (issue
# #82). CTest runs this with the build's own compiler and configuration:
#
#   cmake -DSOURCE_DIR=<repository> -DBUILD_DIR=<its build> -DWORK_DIR=<scratch>
#         -DVERSION=<x.y.z> -DLIBRARIES=<name,name> -DCOMPILER_ID=<id>
#         -DCONFIG=<config> -DGENERATOR=<name>
#         [-DPLATFORM=<name>] [-DTOOLSET=<name>] [-DMAKE_PROGRAM=<path>]
#         [-DCXX_COMPILER=<path>] [-DCXX_FLAGS=<flags>]
#         -P cmake/package_check.cmake
#
# 1. Install, and check that every public header is there, that the files that say
#    how to use the libraries name no folder of this machine, and that nothing from
#    the apps came along.
# 2. Build and run tests/package, the strict checks, and examples/inclined_orbits,
#    the example of docs/13, against the installed copy.
# 3. Move the installed copy, and build and run the example again from there.
cmake_minimum_required(VERSION 3.21)

foreach(required IN ITEMS SOURCE_DIR BUILD_DIR WORK_DIR VERSION LIBRARIES GENERATOR)
    if("${${required}}" STREQUAL "")
        message(FATAL_ERROR "package_check: ${required} is not set")
    endif()
endforeach()

string(REPLACE "," ";" libraries "${LIBRARIES}")

# A packager's DESTDIR would put the install elsewhere, and a malloy_ROOT would
# find another copy.
unset(ENV{DESTDIR})
unset(ENV{malloy_ROOT})
unset(ENV{MALLOY_ROOT})

function(run what)
    execute_process(COMMAND ${ARGN}
        RESULT_VARIABLE exit_code OUTPUT_VARIABLE output ERROR_VARIABLE output)
    if(NOT "${exit_code}" STREQUAL "0")
        message("${output}")
        message(FATAL_ERROR "package_check: ${what} failed (${exit_code})")
    endif()
    message(STATUS "${what}: ok")
endfunction()

set(config_args "")
if(CONFIG)
    set(config_args --config "${CONFIG}")
endif()

# Configure, build and run one consumer, given the programs it makes.
function(use_package name source prefix)
    set(build "${WORK_DIR}/${name}")
    set(programs "${build}/bin")
    set(settings "")
    foreach(tool IN ITEMS MAKE_PROGRAM CXX_COMPILER CXX_FLAGS)
        if(NOT "${${tool}}" STREQUAL "")
            list(APPEND settings "-DCMAKE_${tool}=${${tool}}")
        endif()
    endforeach()
    if(PLATFORM)
        list(APPEND settings -A "${PLATFORM}")
    endif()
    if(TOOLSET)
        list(APPEND settings -T "${TOOLSET}")
    endif()
    set(suffix "")
    if(CONFIG)
        string(TOUPPER "_${CONFIG}" suffix)
    endif()
    run("${name}: configure" "${CMAKE_COMMAND}" -S "${source}" -B "${build}"
        -G "${GENERATOR}" ${settings}
        "-DCMAKE_BUILD_TYPE=${CONFIG}"
        "-DCMAKE_PREFIX_PATH=${prefix}"
        "-DCMAKE_RUNTIME_OUTPUT_DIRECTORY${suffix}=${programs}"
        "-DPACKAGE_PREFIX=${prefix}" "-DPACKAGE_VERSION=${VERSION}"
        "-DPACKAGE_LIBRARIES=${LIBRARIES}")
    file(STRINGS "${build}/CMakeCache.txt" found REGEX "^malloy_DIR:")
    string(FIND "${found}" "=${prefix}/" at)
    if(at EQUAL -1)
        message(FATAL_ERROR "package_check: ${name} found another package: ${found}")
    endif()
    run("${name}: build" "${CMAKE_COMMAND}" --build "${build}" ${config_args})
    foreach(program IN LISTS ARGN)
        run("${name}: ${program}" "${programs}/${program}${EXECUTABLE_SUFFIX}")
    endforeach()
endfunction()

file(REMOVE_RECURSE "${WORK_DIR}")
set(installed "${WORK_DIR}/installed")
run("install" "${CMAKE_COMMAND}" --install "${BUILD_DIR}" ${config_args} --prefix "${installed}")

file(GLOB_RECURSE files RELATIVE "${installed}" "${installed}/*")
if(NOT "${files}" MATCHES "licenses/malloy/LICENSE")
    message(FATAL_ERROR "package_check: the licence is not installed")
endif()
foreach(library IN LISTS libraries)
    file(GLOB_RECURSE headers RELATIVE "${SOURCE_DIR}"
        "${SOURCE_DIR}/include/malloy/${library}/*.hpp")
    list(FILTER headers EXCLUDE REGEX "/detail/")
    if(NOT headers)
        message(FATAL_ERROR "package_check: ${library} has no headers")
    endif()
    foreach(header IN LISTS headers)
        if(NOT header IN_LIST files)
            message(FATAL_ERROR "package_check: ${header} is not installed")
        endif()
    endforeach()
    # Visual C++ keeps a library's debug information in a file beside it. The
    # linker would find the build's own copy here, and only on this machine, so
    # look for the installed one.
    if(COMPILER_ID STREQUAL "MSVC" AND CONFIG MATCHES "^(Debug|RelWithDebInfo)$"
            AND EXISTS "${SOURCE_DIR}/src/${library}")
        set(suffix "")
        if(CONFIG STREQUAL "Debug")
            set(suffix d)
        endif()
        if(NOT "lib/malloy_${library}${suffix}.pdb" IN_LIST files)
            message(FATAL_ERROR
                "package_check: ${library}: its debug information is not installed")
        endif()
    endif()
endforeach()
file(TO_NATIVE_PATH "${SOURCE_DIR}" native_source)
file(TO_NATIVE_PATH "${BUILD_DIR}" native_build)
foreach(file IN LISTS files)
    if(file MATCHES "scenario|scene|ascii|view3d|viewer|raylib|imgui|glfw|/detail/")
        message(FATAL_ERROR "package_check: ${file} is not part of the package")
    endif()
    if(file MATCHES "\\.(cmake|hpp)$")
        file(READ "${installed}/${file}" text)
        foreach(path IN ITEMS "${SOURCE_DIR}" "${BUILD_DIR}" "${native_source}" "${native_build}"
                              "${installed}")
            string(FIND "${text}" "${path}" at)
            if(NOT at EQUAL -1)
                message(FATAL_ERROR "package_check: ${file} names ${path}")
            endif()
        endforeach()
    endif()
endforeach()

list(TRANSFORM libraries PREPEND use_ OUTPUT_VARIABLE programs)
use_package(strict "${SOURCE_DIR}/tests/package" "${installed}" ${programs})
use_package(example "${SOURCE_DIR}/examples/inclined_orbits" "${installed}" inclined_orbits)

set(moved "${WORK_DIR}/moved here")
file(RENAME "${installed}" "${moved}" RESULT problem)
if(NOT problem STREQUAL "0")
    # Windows does not move a folder while a program, such as the linker's helper,
    # still has one of its files open. A copy is as good: use_package() checks
    # which of the two was found, and no installed file names the first.
    message(STATUS "copied instead of moved: ${problem}")
    file(COPY "${installed}/" DESTINATION "${moved}")
endif()
use_package(example_after_move "${SOURCE_DIR}/examples/inclined_orbits" "${moved}"
    inclined_orbits)
