cmake_minimum_required(VERSION 3.16)
project(Jelly LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(SFML 3 REQUIRED COMPONENTS Graphics)

add_executable(Jelly
    src/main.cpp
    src/Game.cpp
    src/Scene.cpp
    src/Camera.cpp
)

target_link_libraries(Jelly PRIVATE SFML::Graphics)
