add_library(drivecore
    src/RigidBody.cpp
    src/Ground.cpp
    src/Heightfield.cpp
    src/Suspension.cpp
    src/Tire.cpp
    src/Wheel.cpp
    src/Drivetrain.cpp
    src/Brakes.cpp
    src/Vehicle.cpp
    src/Simulation.cpp
)

target_include_directories(drivecore PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_compile_features(drivecore PUBLIC cxx_std_20)

if(MSVC)
    target_compile_options(drivecore PRIVATE /W4 /permissive- /fp:precise)
else()
    target_compile_options(drivecore PRIVATE -Wall -Wextra -Wpedantic)
endif()
