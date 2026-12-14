# Bounce Engine

A C++20 library for predicting impacts of point masses under constant gravity on polynomial and piecewise Bézier curves. The caller supplies the initial conditions and a clock in seconds. There is no audio, UI or file-format dependency in the library.

**The goal is minimal drift:** impacts should still land on time after hours of bouncing. The engine does not advance in small time steps. It solves the flight equation for the next impact and moves straight to it, so by design the result should not depend on the frame rate. What remains is the rounding of double-precision arithmetic, which the measurements below track.

## Drift and precision

After 100,000 bounces on a flat floor, about 25 hours of simulated time, the live engine is **45 nanoseconds** off the exact answer.

| Live run, no energy loss | Bounces | Simulated time | Largest timing error |
|---|---:|---:|---:|
| Flat floor, vertical drop | 100,000 | 24.8 h | 45 ns |
| Centred bowl | 100,000 | 39.3 h | 232 ns |
| Two-segment curve, periodic orbit | 100,000 | 55.6 h | 0.00003 ns |
| V-shaped floor, sensitive launch | 64 | 56 s | 88 ms |

The first three rows repeat a regular pattern and are compared with exact formulas. The last is compared with a high-precision simulation.

- **Position:** the largest horizontal error in the three long runs is about 10⁻¹⁴ world units.
- **Energy:** the largest relative error in those runs is below 10⁻¹⁴.
- **Single impacts:** the live solver found all 185 expected first hits in a 306-launch test, with no false hits. The largest timing error was 2.2 × 10⁻¹⁶ s.
- **Speed:** 0.8 to 9 µs of CPU time per bounce on an arm64 Mac, depending on the curve.

**Low drift is not guaranteed on every curve.** On some shapes, such as the V-shaped floor, each bounce amplifies tiny rounding errors until the path itself changes. These figures describe the tested cases only. See the [solver report](tools/session4/README.md) and [benchmark](tools/benchmark/README.md) for the methods and full results.

**Not tested yet: poor frame rates.** We have not measured how the engine behaves when updates are slow or irregular. Those tests are coming soon.

## Build and run

Use CMake 3.20+ with a C++20 compiler. The test tools use `std::format`. The library has no third-party dependencies and the doctest header is included for offline tests.

```sh
cmake -S . -B build/default -DCMAKE_BUILD_TYPE=Release
cmake --build build/default --parallel 4
ctest --test-dir build/default --output-on-failure
./build/default/bounce-example
python3 tools/benchmark/test_benchmark.py
python3 tools/benchmark/run.py --check
```

The [example](examples/drop.cpp) drops a ball from height 5 under gravity 10. It hits at 1 second and returns to height 3.75 half a second later. For a library-only consumer use a separate binary directory.

```cmake
add_subdirectory(../bounce-engine bounce-engine-build)
target_link_libraries(my_target PRIVATE bounce::engine)
```

Include [`<bounce/engine.hpp>`](include/bounce/engine.hpp). The target exports C++20 and the original [floating-point flags](config/fp-determinism.cmake). Keep round-to-nearest and gradual underflow. On threads that flush subnormals, hold a `bounce::live::ScopedIeeeSubnormals` around physics work, including priming. It restores the prior flush settings on x86 and AArch64. Other architectures rely on the caller's environment.

## Documentation

- [Using the engine](docs/api.md): a worked example, the live and offline APIs, and their limits
- [How it works](RESEARCH.md): the maths, edge cases and precision tests
- [Benchmark](tools/benchmark/README.md): how drift and CPU time are measured
- [Solver comparison](tools/session4/README.md): the current solver against the earlier one

## Licence

Released under [GPL-3.0-only](COPYING). See [third-party notices](THIRD_PARTY.md).
