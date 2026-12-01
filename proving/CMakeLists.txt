# Proving ground: standard test procedures (library) + a report tool.
add_library(driveproving src/Proving.cpp)
target_include_directories(driveproving PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(driveproving PUBLIC drivecore)
target_compile_features(driveproving PUBLIC cxx_std_20)

add_executable(drive_proving tools/drive_proving.cpp)
target_link_libraries(drive_proving PRIVATE driveproving driveload)
target_compile_definitions(drive_proving PRIVATE DRIVE_DATA_DIR="${DRIVE_DATA_DIR}")

if(MSVC)
    target_compile_options(driveproving PRIVATE /W4 /permissive-)
    target_compile_options(drive_proving PRIVATE /W4 /permissive-)
endif()
