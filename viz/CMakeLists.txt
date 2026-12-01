include(FetchContent)

# raylib: tiny, dependency-free OpenGL wrapper. Debug visualizer only —
# the physics core never links against it.
set(BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
set(BUILD_GAMES    OFF CACHE BOOL "" FORCE)
FetchContent_Declare(
    raylib
    GIT_REPOSITORY https://github.com/raysan5/raylib.git
    GIT_TAG        5.5
    GIT_SHALLOW    TRUE
)
FetchContent_MakeAvailable(raylib)

add_executable(drive_viz main.cpp)
target_link_libraries(drive_viz PRIVATE drivecore driveload driveworld raylib)
target_compile_definitions(drive_viz PRIVATE DRIVE_DATA_DIR="${DRIVE_DATA_DIR}")
if(MSVC)
    target_compile_options(drive_viz PRIVATE /W4 /permissive-)
endif()
