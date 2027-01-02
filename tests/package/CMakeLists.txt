# The installed package, seen from outside (issue #82). This is a project of its
# own: cmake/package_check.cmake configures it against an installed copy and
# never adds the repository. It checks what examples/inclined_orbits cannot
# show:
#
# - a version with another minor number is refused, and this one is found;
# - a target asks for the package's own headers and C++20, and for nothing else:
#   none of MalloySim's compiler, warning or hardening flags;
# - linking a library brings exactly the ones it rests on, no other domain;
# - every library links and gives a right answer on its own, with every one of its
#   installed headers included.
#
# PACKAGE_PREFIX, PACKAGE_VERSION and PACKAGE_LIBRARIES come from the script.
cmake_minimum_required(VERSION 3.21)
project(MalloyPackageTests LANGUAGES CXX)

# Before 1.0 the minor version names the API, so the ones on either side are not
# this one.
string(REGEX MATCH "^([0-9]+)\\.([0-9]+)" wanted "${PACKAGE_VERSION}")
set(major "${CMAKE_MATCH_1}")
math(EXPR before "${CMAKE_MATCH_2} - 1")
math(EXPR after "${CMAKE_MATCH_2} + 1")
foreach(minor IN ITEMS ${before} ${after})
    if(minor LESS 0)
        continue()
    endif()
    find_package(malloy ${major}.${minor} CONFIG QUIET)
    if(malloy_FOUND)
        message(FATAL_ERROR
            "malloy ${malloy_VERSION} was accepted for a request for ${major}.${minor}")
    endif()
endforeach()
find_package(malloy ${wanted} CONFIG REQUIRED)
if(NOT malloy_VERSION STREQUAL PACKAGE_VERSION)
    message(FATAL_ERROR "found malloy ${malloy_VERSION}, not ${PACKAGE_VERSION}")
endif()

# The libraries the package offers, each with the others it rests on.
set(rests_on_math "")
set(rests_on_time math)
set(rests_on_sim_core math)
set(rests_on_collide math)
set(rests_on_nbody math sim_core time)
set(rests_on_particles collide math sim_core time)
set(rests_on_rigid collide math sim_core time)
set(rests_on_springs math sim_core time)
set(rests_on_charges math sim_core time)
set(rests_on_cars math sim_core time)
set(rests_on_pipes math sim_core time)
string(REPLACE "," ";" libraries "${PACKAGE_LIBRARIES}")

# Everything `name` links, at any depth, without the malloy:: in front.
function(link_closure name result)
    set(found "")
    set(queue ${name})
    while(queue)
        list(POP_FRONT queue at)
        get_target_property(links malloy::${at} INTERFACE_LINK_LIBRARIES)
        if(NOT links)
            continue()
        endif()
        foreach(link IN LISTS links)
            string(REGEX REPLACE "^\\$<LINK_ONLY:(.*)>$" "\\1" link "${link}")
            if(NOT link MATCHES "^malloy::(.+)$")
                message(FATAL_ERROR "malloy::${at} links ${link}, which is not in the package")
            endif()
            set(link "${CMAKE_MATCH_1}")
            if(NOT link IN_LIST found)
                list(APPEND found ${link})
                list(APPEND queue ${link})
            endif()
        endforeach()
    endwhile()
    set(${result} "${found}" PARENT_SCOPE)
endfunction()

foreach(library IN LISTS libraries)
    if(NOT DEFINED rests_on_${library})
        message(FATAL_ERROR "say above what malloy::${library} rests on")
    endif()
    link_closure(${library} closure)
    foreach(target IN ITEMS ${library} ${closure})
        foreach(property IN ITEMS COMPILE_OPTIONS COMPILE_DEFINITIONS LINK_OPTIONS
                                  LINK_DIRECTORIES SOURCES PRECOMPILE_HEADERS)
            get_target_property(value malloy::${target} INTERFACE_${property})
            if(value)
                message(FATAL_ERROR "malloy::${target} hands on ${property}: ${value}")
            endif()
        endforeach()
        get_target_property(value malloy::${target} INTERFACE_COMPILE_FEATURES)
        if(value AND NOT value STREQUAL "cxx_std_20")
            message(FATAL_ERROR "malloy::${target} asks for ${value}")
        endif()
        get_target_property(value malloy::${target} INTERFACE_INCLUDE_DIRECTORIES)
        if(value AND NOT value STREQUAL "${PACKAGE_PREFIX}/include")
            message(FATAL_ERROR "malloy::${target} looks for headers in ${value}")
        endif()
    endforeach()

    # The two that carry only flags inside the repository say nothing here.
    list(REMOVE_ITEM closure project_options project_warnings)
    list(SORT closure)
    if(NOT "${closure}" STREQUAL "${rests_on_${library}}")
        message(FATAL_ERROR "malloy::${library} brings '${closure}', "
                            "expected '${rests_on_${library}}'")
    endif()

    file(GLOB headers RELATIVE "${PACKAGE_PREFIX}/include"
        "${PACKAGE_PREFIX}/include/malloy/${library}/*.hpp")
    if(NOT headers)
        message(FATAL_ERROR "no headers are installed for malloy::${library}")
    endif()
    list(TRANSFORM headers REPLACE "^(.+)$" "#include <\\1>\n")
    list(JOIN headers "" includes)
    file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/${library}/every_header.hpp" "${includes}")

    string(TOUPPER "${library}" upper)
    add_executable(use_${library} use_library.cpp)
    target_include_directories(use_${library} PRIVATE "${CMAKE_CURRENT_BINARY_DIR}/${library}")
    target_compile_definitions(use_${library} PRIVATE USE_${upper})
    target_link_libraries(use_${library} PRIVATE malloy::${library})
endforeach()

# Nothing else is offered.
file(GLOB installed RELATIVE "${PACKAGE_PREFIX}/include/malloy" "${PACKAGE_PREFIX}/include/malloy/*")
set(expected ${libraries})
list(SORT installed)
list(SORT expected)
if(NOT installed STREQUAL expected)
    message(FATAL_ERROR "the package has headers for '${installed}', expected '${expected}'")
endif()
