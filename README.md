# Bounce Engine

A C++20 library for predicting impacts of point masses under constant gravity on polynomial and piecewise Bézier curves. The caller supplies the initial conditions and a clock in seconds. There is no audio, UI or file-format dependency in the library.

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

## Live API

The [drop example](examples/drop.cpp) uses [`bounce::live::LivePlayback`](include/bounce/live/live_playback.hpp). Each instance owns a copy of its inputs. Use it from one thread at a time.

1. Fill `LiveSetup` with connected quadratic segments ordered left to right, positive gravity and up to 100 balls with distinct integer IDs. Each launch has position, velocity and restitution in [0, 1]. Setup gravity overrides `init.g`. Reset joins each segment to the previous endpoint and derives the domain from the three controls. The vertical lookup assumes increasing x.
2. Call `reset(setup)` off the real-time thread. Optional `prime()` fills the per-ball caches. Call `advance_to(0)` to populate `peek_next_event_time(t)`. A predicted contact can still be rejected as a graze. For offline previews, `first_flight(setup, index, gravity)` returns the pending time and position.
3. Before each `advance_to(seconds)`, call `clear_diag_events()`. Read `diag_events()` and `diag_hit_points()` before the next mutation. Events are ordered by absolute time, ball ID and segment index. The event's `s` is world x, `vx` is outgoing and `seq` starts at zero. Hit points orient the normal toward the outgoing side. `diag_next_hits(span)` reports the next known hit per event, or infinity.
4. Use `state(index)` for flight origin, velocity, departure coordinates and stop flags. `pose(index, t)` evaluates the current flight without applying contacts. Use the array index here, even if the ball ID differs. A ball with no further contact continues free flight. A physically settled ball stays at its last contact.
5. Call `presolve(budget)` to cache later contacts. `set_gravity(g)` applies at each ball's next accepted rebound. `restart()` rewinds and `restart_with(g, launches)` replaces the launches on the current curve. Seeking backward restarts the simulation.

The default live search, stepping, restart and numeric accessors use fixed storage after reset. `reset`, `first_flight`, text diagnostics (`debug_ball`) and offline simulation can allocate. Each advance processes at most 256 candidate steps, including rejected contacts. Use short time slices. A large seek may exhaust that budget before reaching every contact. Check `diag_dropped()` if accumulating across advances.

### Live search and replay compatibility

`LivePlayback` and `first_flight` use the [hybrid solver](src/live/hybrid_collision.cpp) for increasing-x quadratic segments. It solves directly in time when x is linear and uses derivative roots to bracket quartic crossings otherwise. Vertical launches keep their separate lookup. Unsupported geometry falls back to the sampled search.

The hybrid recovers the first of the Session 1 contacts **7.63 µs apart**. Old launches may produce different trajectories or a different ordering of nearly simultaneous hits. To replay the old sampled search, call `playback.set_collision_search(bounce::live::rt::step_ball_next_collision_bezier)` before reset. Passing `nullptr` restores the default on the next reset. See the [solver comparison](tools/session4/README.md) for measured tradeoffs.

## Offline calculations and limits

[`bounce::core::engine`](include/bounce/engine/collision_sim.hpp) exposes ballistic motion, [collision prediction](include/bounce/engine/vca.hpp) and bulk simulation. The single-ball array holds 256 events. The vector APIs support five balls and up to one million events. Polynomial routing depends on degree and restitution. The raw Bézier search skips vertical throws. Live playback handles them separately.

The offline Bézier path and legacy live search still miss the close pair. See [research](RESEARCH.md) and [benchmark methods and results](tools/benchmark/README.md). Replays check the tested cases on the current build. They do not prove root completeness, indefinite stability or real-time deadlines.

Released under [GPL-3.0-only](COPYING). See [third-party notices](THIRD_PARTY.md).
