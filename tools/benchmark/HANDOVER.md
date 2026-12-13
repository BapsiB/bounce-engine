# Session 2 → Session 3

The engine is independent. The synth still uses its own sources. Start with the [API and build instructions](../../README.md) and [example](../../examples/drop.cpp).

## Reconnect in the synth

1. Link `bounce::engine` and remove duplicate physics translation units from the consuming targets. Keep the synth's setup parser, ball placement, UI, music controls, MIDI, host clock and scheduling there. Preserve the FP guard around priming and processing.
2. Translate the normalized curve, gravity and ordered launches into `bounce::live::LiveSetup`. Pass each ball's ID, init and restitution. Keep the original setup on the synth side for pitch, note shape, tempo reference and line/single placement. Preallocate space for 100 launches. On a changed restart use `restart_with(gravity, span)`. Keep the old no-op when at start with the same count and gravity so primed contacts survive.
3. Delegate stepping, poses, diagnostics, prediction and presolve to `LivePlayback`. Use `first_flight` for the one-ball preview. Keep the half-sample horizon, event order and float casts for display hits. Re-run the synth's **full** `python3 tools/benchmark/run.py --check` and its live tests after rewiring.

## Evidence

On macOS arm64, AppleClang 17 Release, the original synth passed the frozen check before extraction. The independent build passed 103 doctest cases (88 core, 12 live, 3 API), the example, the real-time allocation/subnormal check and five Python tests. All 17 trajectory results and six block workloads matched the [standalone comparisons](README.md), including 18,564 display hits with the original probe.

A temporary copy of the synth used the original Session 1 driver, probe, cases, RtEngine and host transport. Its setup wrapper delegated physics to the new static library. All 30 live tests and the full frozen check passed, including six combined hit/MIDI hashes and synchronized note samples. The wrapper was for verification only. No plugin or DAW was tested. Timing is excluded. Both Bézier paths still miss the 7.63 µs pair.

## Provenance

The [frozen file](baseline.json) records production revision `5788a186`. Its SHA-256 is `7fb43e164d6f323360c4c6077e3ef22fab557175c321e41f3102cefb501306ff`. Keep it unchanged. The source checkout was `a16cf6c7b2c2de18d8df117eadc4aaa06a1a9a0e`. A path-filtered fast-export/import preserved 71 commits through `0f62ba9`. The [commit map](../../config/history-map.txt) relates the two histories. The original Session 1 handover is available via `git show 0f62ba9:tools/benchmark/HANDOVER.md`. The one-ball preview follows the source's `src/plugin/single_balls.cpp` at that checkout.
