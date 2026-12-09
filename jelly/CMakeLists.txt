cmake_minimum_required(VERSION 3.28)
project(Jelly LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# No machine path here. An installed SFML 3 is used only if that computer
# already exposes it through SFML_ROOT or SFML_DIR. Otherwise both sides
# download the same 3.0.2 sources.
find_package(SFML 3 QUIET COMPONENTS Graphics)

if(NOT SFML_FOUND)
    message(STATUS "Installed SFML 3 was not found. Downloading SFML 3.0.2")

    include(FetchContent)
    set(BUILD_SHARED_LIBS OFF CACHE BOOL "" FORCE)
    set(SFML_BUILD_AUDIO OFF CACHE BOOL "" FORCE)
    set(SFML_BUILD_NETWORK OFF CACHE BOOL "" FORCE)

    FetchContent_Declare(SFML
        URL https://github.com/SFML/SFML/archive/refs/tags/3.0.2.zip
        EXCLUDE_FROM_ALL
        SYSTEM)
    FetchContent_MakeAvailable(SFML)
endif()

add_executable(Jelly
    src/main.cpp
    src/Game.cpp
    src/Scene.cpp
    src/Camera.cpp
)

target_link_libraries(Jelly PRIVATE SFML::Graphics)

get_target_property(SFML_GRAPHICS_TYPE SFML::Graphics TYPE)
if(WIN32 AND SFML_GRAPHICS_TYPE STREQUAL "STATIC_LIBRARY")
    target_link_libraries(Jelly PRIVATE SFML::Main)
endif()
