cmake_minimum_required(VERSION 3.16)
project(autopilot_sil_physics VERSION 1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(MSVC)
    add_compile_options(/W4 /permissive-)
    add_compile_definitions(_USE_MATH_DEFINES)
else()
    add_compile_options(-Wall -Wextra -Wpedantic)
endif()

add_executable(physics_test
    src/physics/physics_test_main.cpp
    src/physics/DynamicsModel.cpp
)

# Include : src/physics/ pour les includes relatifs (#include "DynamicsModel.hpp")
target_include_directories(physics_test PRIVATE
    ${CMAKE_SOURCE_DIR}/src/physics
)

if(UNIX)
    target_link_libraries(physics_test PRIVATE m)
endif()

message(STATUS "Compilateur : ${CMAKE_CXX_COMPILER_ID} ${CMAKE_CXX_COMPILER_VERSION}")
message(STATUS "Standard    : C++${CMAKE_CXX_STANDARD}")
message(STATUS "Cible       : physics_test")
