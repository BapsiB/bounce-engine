cmake_minimum_required(VERSION 3.20)
project(bounce_measurements LANGUAGES CXX)
set(CMAKE_CXX_EXTENSIONS OFF)
add_subdirectory(../.. engine)
add_executable(probe probe.cpp)
target_link_libraries(probe PRIVATE bounce::engine)
get_target_property(fp bounce-engine COMPILE_OPTIONS)
file(WRITE ${CMAKE_BINARY_DIR}/compiler.txt
  "${CMAKE_CXX_COMPILER_ID} ${CMAKE_CXX_COMPILER_VERSION}\n${CMAKE_CXX_FLAGS} ${CMAKE_CXX_FLAGS_RELEASE}\n${fp}\n")
