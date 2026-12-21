cmake_minimum_required(VERSION 3.20)
project(CNUBSMotion LANGUAGES CXX)

option(CNUBS_BUILD_PYTHON "Build the Python motion module" ON)

include(FetchContent)

set(EIGEN_BUILD_DOC OFF)
set(EIGEN_BUILD_TESTING OFF)
set(EIGEN_BUILD_BLAS OFF)
set(EIGEN_BUILD_LAPACK OFF)

FetchContent_Declare(
    Eigen
    GIT_REPOSITORY https://gitlab.com/libeigen/eigen.git
    GIT_TAG 5.0.1
    GIT_SHALLOW TRUE
)
FetchContent_MakeAvailable(Eigen)

add_library(cnubs_motion STATIC
    src/Robot/bigRobotConfig.cpp
    src/Robot/smallRobotConfig.cpp

    src/CNUBS/CNUBS.cpp
    src/CNUBS/heading.cpp
    src/CNUBS/pathing.cpp
    src/CNUBS/headingProfile.cpp
    src/CNUBS/headingTracking.cpp

    src/TOPP-RA/driveSettings.cpp
    src/TOPP-RA/pathConstraints.cpp
    src/TOPP-RA/passes.cpp
    src/TOPP-RA/timeParameterization.cpp
    src/TOPP-RA/trajectory.cpp

    src/TVLQR/robotModel.cpp
    src/TVLQR/linearization.cpp
    src/TVLQR/discretization.cpp
    src/TVLQR/TVLQR.cpp
)
add_library(cnubs::motion ALIAS cnubs_motion)
target_compile_features(cnubs_motion PUBLIC cxx_std_20)

target_link_libraries(cnubs_motion PUBLIC Eigen3::Eigen)
target_include_directories(cnubs_motion PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src)

if(CNUBS_BUILD_PYTHON)
    # Prefer the project's environment unless the caller selected a Python.
    if(NOT Python_EXECUTABLE AND NOT Python_ROOT_DIR AND NOT DEFINED ENV{VIRTUAL_ENV})
        foreach(_python IN ITEMS
            "${CMAKE_CURRENT_SOURCE_DIR}/../.venv/Scripts/python.exe"
            "${CMAKE_CURRENT_SOURCE_DIR}/../.venv/bin/python")
            if(EXISTS "${_python}")
                set(Python_EXECUTABLE "${_python}")
                break()
            endif()
        endforeach()
    endif()

    find_package(Python REQUIRED COMPONENTS Interpreter Development.Module)
    find_package(pybind11 CONFIG QUIET)
    if(NOT pybind11_FOUND)
        execute_process(
            COMMAND "${Python_EXECUTABLE}" -m pybind11 --cmakedir
            RESULT_VARIABLE _pybind11_result
            OUTPUT_VARIABLE _pybind11_cmake_dir
            OUTPUT_STRIP_TRAILING_WHITESPACE
            ERROR_QUIET
        )
        if(_pybind11_result EQUAL 0)
            find_package(pybind11 CONFIG REQUIRED PATHS "${_pybind11_cmake_dir}" NO_DEFAULT_PATH)
        else()
            message(FATAL_ERROR
                "pybind11 was not found for ${Python_EXECUTABLE}. "
                "Install it with: \"${Python_EXECUTABLE}\" -m pip install pybind11 "
                "or set pybind11_DIR to the directory containing pybind11Config.cmake.")
        endif()
    endif()

    pybind11_add_module(motion src/bindings.cpp)
    target_link_libraries(motion PRIVATE cnubs::motion)
    # Keep the import path the same for single- and multi-configuration generators.
    set_target_properties(motion PROPERTIES
        LIBRARY_OUTPUT_DIRECTORY "$<1:${CMAKE_BINARY_DIR}>"
        RUNTIME_OUTPUT_DIRECTORY "$<1:${CMAKE_BINARY_DIR}>"
    )
endif()
