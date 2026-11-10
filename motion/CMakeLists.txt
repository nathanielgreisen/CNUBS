cmake_minimum_required(VERSION 3.20)
project(CNUBSMotion VERSION 1.0.0 LANGUAGES CXX)

add_library(cnubs_motion STATIC
    src/CNUBS/CNUBS.cpp
    src/TOPP-RA/driveSettings.cpp
    src/CNUBS/heading.cpp
    src/TOPP-RA/driveKinematics.cpp
    src/CNUBS/pathing.cpp
)
add_library(cnubs::motion ALIAS cnubs_motion)
target_compile_features(cnubs_motion PUBLIC cxx_std_20)
target_include_directories(cnubs_motion PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src)

find_package(Python REQUIRED COMPONENTS Interpreter Development.Module)
find_package(pybind11 CONFIG REQUIRED)

pybind11_add_module(motion src/bindings.cpp)
target_link_libraries(motion PRIVATE cnubs::motion)