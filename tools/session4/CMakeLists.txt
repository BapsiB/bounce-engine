cmake_minimum_required(VERSION 3.20)
project(session4 LANGUAGES CXX)
set(CMAKE_CXX_EXTENSIONS OFF)
add_subdirectory(../.. engine)
add_library(search STATIC search.cpp)
target_link_libraries(search PUBLIC bounce::engine)
target_include_directories(search PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}" ../../src/live)

# Reuse the two original harnesses verbatim except for selecting the callback
# after reset. Only the build tree gets instrumented sources.
function(instrument target source)
  set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${source}")
  file(READ "${source}" original)
  string(REGEX REPLACE "([a-z]+)\\.reset\\(([^;]*)\\);"
    "\\1.reset(\\2); if (auto method = std::getenv(\"SOLVER\")) \\1.set_collision_search(session4::select(method));"
    code "${original}")
  if(code STREQUAL original)
    message(FATAL_ERROR "Could not install search in ${source}")
  endif()
  set(generated "${CMAKE_CURRENT_BINARY_DIR}/${target}.cpp")
  file(WRITE "${generated}" "#include <cstdlib>\n#include \"search.hpp\"\n${code}")
  add_executable(${target} "${generated}")
  target_link_libraries(${target} PRIVATE search)
endfunction()

instrument(trials ../benchmark/probe.cpp)
instrument(allocations ../../tests/live/test_realtime.cpp)
add_executable(single single.cpp)
target_link_libraries(single PRIVATE search)
enable_testing()
add_executable(regressions regressions.cpp)
target_link_libraries(regressions PRIVATE search)
add_test(NAME regressions COMMAND regressions)
foreach(method current direct ferrari hybrid)
  add_test(NAME allocations-${method} COMMAND allocations)
  add_test(NAME quartic-allocations-${method} COMMAND allocations quartic)
  set_tests_properties(allocations-${method} quartic-allocations-${method}
                       PROPERTIES ENVIRONMENT "SOLVER=${method}")
endforeach()
find_package(Python3 3.9 REQUIRED COMPONENTS Interpreter)
add_test(NAME isolation COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/oracle.py
         $<TARGET_FILE:single>)
add_test(NAME multisegment COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/oracle.py
         $<TARGET_FILE:single> --stress)
