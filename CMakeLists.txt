cmake_minimum_required(VERSION 3.21)
project(DriveSim VERSION 0.1.0 LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(DRIVE_BUILD_TESTS "Build physics unit tests" ON)
option(DRIVE_BUILD_VIZ   "Build the raylib debug visualizer" ON)

# Engine-independent vehicle physics core. No rendering, no engine code.
add_subdirectory(core)

# Reads car + part files (data/) into the core's parameter structs.
add_subdirectory(loader)
set(DRIVE_DATA_DIR "${CMAKE_CURRENT_SOURCE_DIR}/data")

# Generated worlds: hills, roads, surfaces.
add_subdirectory(world)

# Standard test procedures with a robot driver, and the drive_proving report tool.
add_subdirectory(proving)

if(DRIVE_BUILD_TESTS)
    enable_testing()
    add_subdirectory(tests)
endif()

if(DRIVE_BUILD_VIZ)
    add_subdirectory(viz)
endif()
