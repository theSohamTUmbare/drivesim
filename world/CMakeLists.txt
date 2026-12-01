# Generated worlds (terrain, roads). Content, not physics: the core only sees Ground.
add_library(driveworld src/RoadWorld.cpp src/RoadDriver.cpp)
target_include_directories(driveworld PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(driveworld PUBLIC drivecore)
target_compile_features(driveworld PUBLIC cxx_std_20)
if(MSVC)
    target_compile_options(driveworld PRIVATE /W4 /permissive-)
endif()
