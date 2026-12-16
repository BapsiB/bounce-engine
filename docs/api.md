# Using the engine

Build and CMake setup are in the [README](../README.md#build-and-run). Include `<bounce/engine.hpp>` and link `bounce::engine`.

## Example

A ball dropped into a bowl. The loop jumps from one impact to the next.

```cpp
#include <bounce/engine.hpp>
#include <iostream>

int main() {
  const bounce::live::ScopedIeeeSubnormals ieee;

  bounce::live::LiveSetup setup;
  setup.gravity = 10;

  // A bowl from (-2, 2) to (2, 2), with its handle below the centre.
  setup.curve.segments.push_back(
      bounce::core::curve::compile_quadratic_bezier({-2, 2}, {0, -2}, {2, 2}));

  // Ball 1 starts at (0.5, 3) at rest. Each bounce keeps 90% of the normal speed.
  setup.balls.push_back({1, {.x0 = 0.5, .y0 = 3}, 0.9});

  bounce::live::LivePlayback sim;
  sim.reset(setup);
  sim.advance_to(0);

  double t;
  while (sim.event_count() < 5 && sim.peek_next_event_time(t)) {
    sim.clear_diag_events();
    sim.advance_to(t);
    for (const auto& hit : sim.diag_events())
      std::cout << "Ball " << hit.ball_id << " hits x = " << hit.s << " at " << hit.t << " s\n";
  }
}
```

```text
Ball 1 hits x = 0.5 at 0.758288 s
Ball 1 hits x = -1.32033 at 1.07415 s
Ball 1 hits x = -0.746408 at 2.27515 s
Ball 1 hits x = 0.68591 at 2.51105 s
Ball 1 hits x = 1.71171 at 3.38577 s
```

## Live API

The [drop example](../examples/drop.cpp) uses [`bounce::live::LivePlayback`](../include/bounce/live/live_playback.hpp). Each instance owns a copy of its inputs. Use it from one thread at a time.

1. Fill `LiveSetup` with connected quadratic segments ordered left to right, positive gravity and up to 100 balls with distinct integer IDs. Each launch has position, velocity and restitution in [0, 1]. Setup gravity overrides `init.g`. Reset joins each segment to the previous endpoint and derives the domain from the three controls. The vertical lookup assumes increasing x.
2. Call `reset(setup)` off the real-time thread. Optional `prime()` fills the per-ball caches. Call `advance_to(0)` to populate `peek_next_event_time(t)`. A predicted contact can still be rejected as a graze. For offline previews, `first_flight(setup, index, gravity)` returns the pending time and position.
3. Before each `advance_to(seconds)`, call `clear_diag_events()`. Read `diag_events()` and `diag_hit_points()` before the next mutation. Events are ordered by absolute time, ball ID and segment index. The event's `s` is world x, `vx` is outgoing and `seq` starts at zero. Hit points orient the normal toward the outgoing side. `diag_next_hits(span)` reports the next known hit per event, or infinity.
4. Use `state(index)` for flight origin, velocity, departure coordinates and stop flags. `pose(index, t)` evaluates the current flight without applying contacts. Use the array index here, even if the ball ID differs. A ball with no further contact continues free flight. A physically settled ball stays at its last contact.
5. Call `presolve(budget)` to cache later contacts. `set_gravity(g)` applies at each ball's next accepted rebound. `restart()` rewinds and `restart_with(g, launches)` replaces the launches on the current curve. Seeking backward restarts the simulation.

The default live search, stepping, restart and numeric accessors use fixed storage after reset. `reset`, `first_flight`, text diagnostics (`debug_ball`) and offline simulation can allocate. Each advance processes at most 256 candidate steps, including rejected contacts. Use short time slices. A large seek may exhaust that budget before reaching every contact. Check `diag_dropped()` if accumulating across advances.

### Live search and replay compatibility

`LivePlayback` and `first_flight` use the [hybrid solver](../src/live/hybrid_collision.cpp) for increasing-x quadratic segments. It solves directly in time when x is linear and uses derivative roots to bracket quartic crossings otherwise. Vertical launches keep their separate lookup. Unsupported geometry falls back to the sampled search.

Both searches require a minimum travel in x, so that a ball is not caught again where it left. A rebound that comes down on the spot it left travels less than that. `LivePlayback` finds it [separately](../src/live/return_collision.hpp) with either search, which lets a ball dropped from rest repeat a closed path. This relies on the departure recorded by the previous contact. A first launch that is vertical only to rounding, such as $v_x=10^{-15}$, is still missed.

A contact on the point where two segments meet at an angle, with the ball inside the angle (the bottom of a V), bounces off both segments. With the touched segment's normal alone, the ball left from the point already under the other segment and fell through. A contact within $10^{-8}$ of the point, relative to its coordinates, is reflected off each segment in turn until it leaves above both, once starting from each segment. The ball leaves along the mean of the two results, at their mean speed. In a right-angled corner both results send the ball back the way it came. An elastic ball that meets both segments equally hard, such as one dropped into a symmetric V, comes back exactly. For such a contact the event's normal is the direction of the change in velocity, and `impact_speed` is the speed along it. Crests and smooth joins are unchanged. See the [corner tests](../tests/live/test_corner.cpp).

The hybrid recovers the first of the Session 1 contacts **7.63 µs apart**. Old launches may produce different trajectories or a different ordering of nearly simultaneous hits. To replay the old sampled search, call `playback.set_collision_search(bounce::live::rt::step_ball_next_collision_bezier)` before reset. Passing `nullptr` restores the default on the next reset. See the [solver comparison](../tools/session4/README.md) for measured tradeoffs.

## Offline calculations and limits

[`bounce::core::engine`](../include/bounce/engine/collision_sim.hpp) exposes ballistic motion, [collision prediction](../include/bounce/engine/vca.hpp) and bulk simulation. The single-ball array holds 256 events. The vector APIs support five balls and up to one million events. Polynomial routing depends on degree and restitution. The raw Bézier search skips vertical throws. Live playback handles them separately.

The offline Bézier path and legacy live search still miss the close pair. See [research](../RESEARCH.md) and [benchmark methods and results](../tools/benchmark/README.md). Replays check the tested cases on the current build. They do not prove root completeness, indefinite stability or real-time deadlines.
