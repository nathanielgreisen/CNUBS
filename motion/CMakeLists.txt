cmake_minimum_required(VERSION 3.20)
project(CNUBSMotion VERSION 1.0.0 LANGUAGES CXX)

if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
    include(CTest)
    set(_motion_tests_default ${BUILD_TESTING})
else()
    set(_motion_tests_default OFF)
endif()
option(CNUBS_MOTION_BUILD_TESTS "Build the standalone motion library tests" ${_motion_tests_default})

add_library(cnubs_motion STATIC
    src/QuarticCNUBS.cpp
    src/KnotGenerator.cpp
    src/ArcLengthTable.cpp
    src/HeadingProfile.cpp
    src/PathEditing.cpp
)
add_library(cnubs::motion ALIAS cnubs_motion)
target_compile_features(cnubs_motion PUBLIC cxx_std_20)
set_target_properties(cnubs_motion PROPERTIES CXX_EXTENSIONS OFF)
target_include_directories(cnubs_motion PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
if(MSVC)
    target_compile_options(cnubs_motion PRIVATE /W4 /permissive- /utf-8)
else()
    target_compile_options(cnubs_motion PRIVATE -Wall -Wextra -Wpedantic)
endif()

if(CNUBS_MOTION_BUILD_TESTS)
    enable_testing()
    add_subdirectory(tests)
endif()
