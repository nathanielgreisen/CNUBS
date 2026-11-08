cmake_minimum_required(VERSION 3.20)
project(CNUBSMotion VERSION 1.0.0 LANGUAGES CXX)

# Build scaffold for the math library, which is being rewritten from scratch.
# Change this to a compiled library when the new implementation files are ready.
add_library(cnubs_motion INTERFACE)
add_library(cnubs::motion ALIAS cnubs_motion)
target_compile_features(cnubs_motion INTERFACE cxx_std_20)
target_include_directories(cnubs_motion INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/include)
