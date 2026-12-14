cmake_minimum_required(VERSION 3.20)
project(bounce_engine VERSION 0.1.0 LANGUAGES CXX)

if(MSVC AND NOT CMAKE_CXX_COMPILER_ID STREQUAL "Clang")
  message(FATAL_ERROR "Use clang-cl for the required floating-point flags on Windows")
endif()
include(config/fp-determinism.cmake)
set(CMAKE_CXX_EXTENSIONS OFF)

add_library(bounce-engine STATIC
  src/core/bounce/version.cpp
  src/core/bounce/curve/polynomial.cpp
  src/core/bounce/curve/bezier.cpp
  src/core/bounce/numerics/double_double.cpp
  src/core/bounce/engine/ballistic.cpp
  src/core/bounce/engine/vca.cpp
  src/core/bounce/engine/collision_sim.cpp
  src/live/rt_collision.cpp
  src/live/hybrid_collision.cpp
  src/live/return_collision.cpp
  src/live/live_playback.cpp)
add_library(bounce::engine ALIAS bounce-engine)
target_compile_features(bounce-engine PUBLIC cxx_std_20)
target_include_directories(bounce-engine PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include")
set_target_properties(bounce-engine PROPERTIES POSITION_INDEPENDENT_CODE ON)
bounce_apply_fp_determinism(bounce-engine)
# Keep inline arithmetic in consuming translation units under the same rules.
get_target_property(engine_fp bounce-engine COMPILE_OPTIONS)
target_compile_options(bounce-engine INTERFACE ${engine_fp})

if(CMAKE_CURRENT_SOURCE_DIR STREQUAL CMAKE_SOURCE_DIR)
  add_executable(bounce-example examples/drop.cpp)
  target_link_libraries(bounce-example PRIVATE bounce::engine)
  include(CTest)
  if(BUILD_TESTING)
    add_subdirectory(tests)
    add_test(NAME example COMMAND bounce-example)
  endif()
endif()
