# Session 4 · Live intersections with quadratic Bézier segments

**The hybrid is now the default for live playback and preview.** In this report “Current” is the sampled solver from the start of Session 4, still available for legacy replays. The hybrid matched all 306 first-contact decisions and cut off-centre CPU time from 73.84 to 9.01 µs per hit. Peak timing error stayed unchanged in the centred bowl and increased on both wedges. Nearly simultaneous hits changed order. Ferrari alone missed six contacts.

## Reproduce

Run from the engine root with the [benchmark prerequisites](../benchmark/README.md) and Python assertions enabled.

```sh
python3 tools/benchmark/test_benchmark.py
python3 tools/session4/study.py
python3 tools/session4/replay.py
ctest --test-dir build/session4/lab --output-on-failure
```

For just the experimental tests, configure and build with `cmake -S tools/session4 -B build/session4/lab -DCMAKE_BUILD_TYPE=Release` and `cmake --build build/session4/lab --parallel 4`, then use the same CTest command. The root build has no dependency on this directory. The study calls the same hybrid that ships in the library.

The [study driver](study.py) runs the frozen check first. All 17 trajectory comparisons, six block aggregates and physics replays passed on engine `cfc37e0`, macOS 15.7.7 arm64, AppleClang 17 Release, contraction off and fast math off. [CMake](CMakeLists.txt) installs callbacks in build-tree copies of the harnesses. Current reproduced the original live hashes. All eleven tests passed in Release and under AddressSanitizer and UndefinedBehaviorSanitizer, including allocation checks on both curve types.

Outputs under `build/session4/` include `baseline/results.json`, `study.json` (inputs, hashes, signed checkpoints, peaks, both timed runs), `oracle.json` (rational enclosures and actual first contacts), `departures.json`, `order.json` and [signed traces](../benchmark/README.md#reading-the-results). Timings vary.

## Methods

The [searches](../../src/live/bezier_search.hpp) use fixed storage and target connected, increasing-x quadratic segments. Vertical motion bypasses the callback. Other launches retain the time floor ($2^{-40}$ times the coordinate scale divided by $|v_x|$), strict progress in x and the engine graze threshold. Earliest accepted time wins, then lower segment ID. Playback still orders balls by ID on ties and handles reflection and settling. The [departure test](regressions.cpp) checks that only a recorded rebound gets its small initial height discrepancy removed.

* **Current** samples the gap in time and only tries the parameter scan if time search fails.
* **Direct** uses the [stable quadratic formula](https://people.eecs.berkeley.edu/~wkahan/Qdrtcs.pdf#page=2) in time if every $X(u)$ is affine. It adds like signs for one numerator, recovers the other root via the product and handles linear and constant cases separately. Otherwise it delegates the query to current.
* **Ferrari** and **hybrid** share that reduction per segment. For nonlinear X they solve $v_x^2(Y-y_0)-v_x v_y D+gD^2/2=0$ with $D=X-x_0$. Ferrari depresses the quartic, uses the [cubic resolvent](https://dlmf.nist.gov/1.11#iii) with reversed variable sign, solves two quadratics and applies up to four Newton updates per seed.
* **[Hybrid](../../src/live/hybrid_collision.cpp)** splits at derivative roots recursively, using a quadratic for the second derivative. It checks endpoints and refines sign changes with bracketed Newton steps and midpoint fallback, capped at 96 iterations per interval. This follows the idea in [Yuksel (2022)](https://www.cemyuksel.com/research/polynomials/polynomial_roots_hpg2022.pdf). Both quartic paths check a factored height residual. The tolerance is heuristic. Extreme scales, multiple roots and nearly coincident contacts remain risks.

[Orellana and De Michele’s Algorithm 1010](https://cristiano-de-michele.netlify.app/publication/orellana-2020/orellana-2020.pdf) uses a low-rank factorization and Newton refinement of quadratic **coefficients**. See De Michele’s [2022 correction](https://doi.org/10.1145/3564270) and [2024 revision](https://doi.org/10.1145/3674833). We did not implement or time Algorithm 1010. The Ferrari results here concern our root-polishing variant only.

**Arithmetic finding.** For $(1+2^{-27})^2$ the high word is $1+2^{-26}$ and the exact remainder is $2^{-54}$. [Legacy multiplication](../../src/core/bounce/numerics/double_double.cpp) omits the product of the two lower split halves and returned a zero remainder. The first quartic prototype stopped after one off-centre hit with that arithmetic. A [local product and division](../../src/live/hybrid_arithmetic.hpp) restored the remainder and the full run. Run `build/session4/lab/regressions` to see both words. Review that issue independently before changing frozen arithmetic.

## Which contacts were found?

The known gap is $(t-43/128)^2-2^{-36}$ with $u=t$. The roots are exactly 0.335933685302734375 and 0.335941314697265625 s, separated by 7.62939453125 µs. Both lie inside one time cell (about 25 ms) and one parameter cell (1/32). Neither grid sees the sign reversal. All three alternatives returned the first time and x exactly.

[The independent audit](oracle.py) uses the supplied binary64 values as exact fractions. It removes repeated factors with a polynomial gcd, counts distinct roots by [Sturm variations on half-open intervals](https://arxiv.org/abs/2208.07904) and handles zero separately. It certifies the root counts and brackets for these input polynomials to width at most $2^{-120}$ in u (scaled time for vertical fixtures). Rational interval checks separate direction, minimum travel, squared normal speed and time order. Coincidence has no isolated impact. Error figures use enclosure midpoints. This does not certify the C++ algorithm or a trajectory after reflection.

The 306 queries include 256 seeded random launches, close and tangent quartics, near-linear X, vertical and nearly vertical motion, cancellation, zero gravity, departures, endpoints and joints. Of these, 185 require a hit. Miss means no hit returned. Later means an earlier valid root was skipped. No method chose the wrong segment on a tie.

| Search | Correct hits | Miss | Later | Extra | Peak time error (s) | Peak x / y error |
|---|---:|---:|---:|---:|---:|---:|
| Current | 183 | 1 | 1 | 5 | 4.31e−16 | 5.01e−16 / 7.05e−16 |
| Direct | 184 | 0 | 1 | 4 | 4.31e−16 | 5.01e−16 / 7.05e−16 |
| Ferrari | 179 | 6 | 0 | 0 | 2.19e−16 | 1.09e−16 / 1.09e−16 |
| Hybrid | 185 | 0 | 0 | 0 | 2.19e−16 | 1.09e−16 / 1.09e−16 |

Errors cover matched contacts only. In `quartic-later`, current returned 0.997507 s instead of 0.410150 s. A successful time scan suppresses the fallback. Four extras occurred on random launches, including launches below the graph, and one after a sub-threshold crossing. The time gap jumps to +1 outside the domain, so a sign change there need not represent contact. Ferrari missed both directions at $|v_x|=2^{-30},2^{-37}$ and nearly centred handles at $2^{-32},2^{-48}$. At $2^{-39}$ and $2^{-42}$ the travel floor deliberately excludes the near-vertical roots in this fixture.

**Integration follow-up.** A separate 3,000-query test with one to five segments found four misses on nearly vertical launches. The last Newton adjustment in u was below the stopping tolerance, yet omitting it amplified the residual when converting to time. Applying the final in-bracket correction recovered all four. The updated hybrid matched all 1,797 hits and 1,203 no-hit decisions in this additional set. CTest runs it as `multisegment`.

## Single flights and accumulated drift

[Replay](replay.py) gave every method the same 63 rounded post-impact states from each of the centred, off-centre and two wedge runs. It reconstructed the departure parameter from x and isolated each next root independently. All 252 first contacts matched for every method. On the wedge, hybrid reduced peak single-flight time error from 4.88e−16 to 2.53e−16 s. The benefit disappeared when each method drove its own rebounds.

All long runs reached 100,000 elastic impacts. No ID, side, phase, duplicate or sequence checks failed. All replay hashes matched within method. Positive signed errors are late. The periodic cases use analytical references evaluated at 60 decimal digits. The added two-segment quartic orbit has slope ±1 at x = ±1, normal incidence and hits at odd integer seconds.

| Orbit and method | Peak through 10k periods (ns) | Signed 50k → 100k hits (ns) | Peak (ns) | Peak x error | Peak relative energy error |
|---|---:|---:|---:|---:|---:|
| Vertical flat, all | 1.62 | +19.4 → +45.2 | 45.2 | 0 | 2.22e−16 |
| Centred bowl, current | 3.78 | −86.7 → −150.1 | 231.7 | 1.77e−14 | 1.95e−14 |
| Centred bowl, alternatives | 3.78 | −86.7 → −150.1 | 231.7 | 1.05e−14 | 8.88e−15 |
| Quartic orbit, current/direct | 0.00728 | −0.0146 → −0.0291 | 0.0291 | 2.44e−15 | 2.33e−15 |
| Quartic orbit, Ferrari/hybrid | 0.0000284 | 0 → 0 | 0.0000284 | 2.22e−15 | 1.67e−15 |

Adding rounded ideal flight durations in binary64 reproduced both peak and final timing errors for the vertical and centred cases. The centred peak interval error stayed at 11.2 ps. Test compensated clock accumulation separately.

The [55/90-digit references](../benchmark/cases.py) estimate only the first 64 hits of the following runs. Agreement between precisions checks convergence. Later off-centre hits have only count, replay and invariant checks.

* **Off-centre** went from −27.2 ns signed at hit 64 with current/direct to +13.0 ns with Ferrari/hybrid, also the peak magnitudes. Peak x error fell from 2.31e−8 to 1.10e−8, while peak relative energy error over 100k hits rose from 1.78e−13 to 2.86e−13.
* **Wedge and neighbour** ran for 64 hits. Peak timing errors rose from 2.98 and 5.52 ms to 87.7 and 8.73 ms with all alternatives. Peak x errors rose from 0.00428 and 0.0286 to 0.141 and 0.0446. Energy errors stayed below 6e−15. A smaller local error is a poor predictor of the path on these sensitive launches.

## Live cost and compatibility

Thread CPU µs per event includes prediction and event collection. The last three columns give **maximum CPU / wall µs per block**, taking each maximum across the spread, synchronized and added synchronized quartic workloads and their replays. Each workload used 100 balls for 12 seconds at 48 kHz, with the original half-sample horizon and presolve budget. Initial priming was outside the clock.

| Method | Centred | Off-centre | Quartic orbit | 32 frames | 128 frames | 512 frames |
|---|---:|---:|---:|---:|---:|---:|
| Current | 73.43 | 73.84 | 64.37 | 241 / 1101 | 887 / 1056 | 3601 / 3731 |
| Direct | 0.78 | 73.12 | 64.13 | 215 / 237 | 768 / 821 | 3112 / 3121 |
| Ferrari | 0.79 | 4.12 | 7.68 | 45 / 45 | 87 / 92 | 294 / 309 |
| Hybrid | 0.77 | 9.01 | 5.50 | 32 / 43 | 57 / 58 | 163 / 164 |

No CPU overruns occurred. Current had one wall overrun at 32 frames (667 µs budget). A preliminary Ferrari quartic run outside the table also saw three wall overruns there, worst 1,882 µs. These headless physics measurements exclude MIDI and cannot guarantee deadlines inside a host.

Both synchronized scenes produced 48 bursts of 100 hits in ID order at the expected times. Spread had 1,388 hits at each block size. Matching on ball ID and per-ball hit number, all alternatives preserved every hit's block and shifted times by at most 1.75 ps relative to current. Yet **462 of 1,388 sequence positions changed** at each size as near ties moved or became exact ties. Every stream still obeyed time then ball-ID order. The impact on the consuming instrument remains untested here.
