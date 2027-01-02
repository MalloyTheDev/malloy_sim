# A project of its own that uses one MalloySim library: gravity, and nothing
# else. It finds the installed package and never looks into the MalloySim
# repository, so copy this folder anywhere and start from it.
# docs/13_USING_THE_LIBRARIES.md says how to install the package and build this.
cmake_minimum_required(VERSION 3.21)
project(InclinedOrbits LANGUAGES CXX)

find_package(malloy 0.1 CONFIG REQUIRED)

add_executable(inclined_orbits main.cpp)
target_link_libraries(inclined_orbits PRIVATE malloy::nbody)
