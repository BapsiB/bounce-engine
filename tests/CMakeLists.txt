# Scenario I/O and the historical polyline comparator are research tools only.
add_library(bounce-test-support STATIC
  ../src/core/bounce/scenario/rational.cpp
  ../src/core/bounce/scenario/calibration_loader.cpp
  ../src/core/bounce/io/sha256.cpp
  ../src/core/bounce/io/event_file.cpp
  ../src/baseline/polyline.cpp
  ../src/baseline/baseline_sim.cpp
  ../src/tools/run_baseline/run_baseline.cpp
  ../src/tools/run_scenario/run_scenario.cpp)
target_include_directories(bounce-test-support PUBLIC
  ../src/core ../src ../src/tools/run_scenario ../src/tools/run_baseline)
target_link_libraries(bounce-test-support PUBLIC bounce::engine)
add_executable(bounce-run-scenario ../src/tools/run_scenario/main.cpp)
target_link_libraries(bounce-run-scenario PRIVATE bounce-test-support)
set_target_properties(bounce-run-scenario PROPERTIES RUNTIME_OUTPUT_DIRECTORY "${PROJECT_BINARY_DIR}")

add_executable(bounce-tests
  test_main.cpp test_smoke.cpp test_fp_environment.cpp
  test_polynomial_curve.cpp test_bezier_curve.cpp test_double_double.cpp
  test_ballistic.cpp test_vca.cpp test_collision_sim.cpp test_calibration_scenario.cpp
  test_event_file.cpp test_capacity.cpp test_baseline_sim.cpp
  test_t17_invariants.cpp test_t18_invariants.cpp test_t19_regressions.cpp
  test_t20_regressions.cpp test_t22_numerics_repair.cpp
  live/test_rt_collision.cpp live/test_live_playback_rt.cpp live/test_presolve.cpp
  live/test_api.cpp live/test_return.cpp live/test_corner.cpp)
target_link_libraries(bounce-tests PRIVATE bounce-test-support)
target_include_directories(bounce-tests PRIVATE ../third_party)
target_compile_definitions(bounce-tests PRIVATE BOUNCE_SOURCE_DIR="${PROJECT_SOURCE_DIR}")
add_test(NAME bounce-tests COMMAND bounce-tests)

add_executable(bounce-realtime live/test_realtime.cpp)
target_link_libraries(bounce-realtime PRIVATE bounce::engine)
add_test(NAME realtime COMMAND bounce-realtime)
add_test(NAME realtime-quartic COMMAND bounce-realtime quartic)
add_test(NAME realtime-return COMMAND bounce-realtime return)
