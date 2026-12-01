include(FetchContent)

# nlohmann/json: the de-facto standard C++ JSON library (MIT, header-only).
# Only the loader uses it; the physics core stays dependency-free.
FetchContent_Declare(
    nlohmann_json
    URL https://github.com/nlohmann/json/releases/download/v3.11.3/json.tar.xz
    DOWNLOAD_EXTRACT_TIMESTAMP TRUE
)
FetchContent_MakeAvailable(nlohmann_json)

add_library(driveload src/CarLoader.cpp)
target_include_directories(driveload PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(driveload PUBLIC drivecore PRIVATE nlohmann_json::nlohmann_json)
target_compile_features(driveload PUBLIC cxx_std_20)

if(MSVC)
    target_compile_options(driveload PRIVATE /W4 /permissive-)
else()
    target_compile_options(driveload PRIVATE -Wall -Wextra -Wpedantic)
endif()
