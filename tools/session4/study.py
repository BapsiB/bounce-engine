#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""Run the frozen check and Session 4 measurements in their own build tree."""
import functools
import hashlib
import json
import math
import os
import struct
import subprocess
import sys
from decimal import Decimal as D
from pathlib import Path

from oracle import METHODS, audit
import run as bench  # tools/benchmark, on sys.path via oracle

HERE = Path(__file__).resolve().parent
BUILD = HERE.parents[1] / "build/session4"
LAB = BUILD / "lab"
probe = bench.probe
FROZEN = "7fb43e164d6f323360c4c6077e3ef22fab557175c321e41f3102cefb501306ff"


def baseline():
    source = bench.HERE / "baseline.json"
    assert hashlib.sha256(source.read_bytes()).hexdigest() == FROZEN
    bench.BUILD = BUILD / "baseline"
    # The original probe() has a default path bound at definition time.
    bench.probe = functools.partial(probe, executable=bench.BUILD/"probe")
    argv = sys.argv
    try:
        sys.argv = ["run.py", "--check", "--legacy"]
        if bench.main():
            raise SystemExit("Failed frozen check")
    finally:
        sys.argv = argv
    return json.loads((bench.BUILD/"results.json").read_text())


def trajectories():
    for c in bench.cases():
        if c["segments"]:
            yield c
    # X(.5)=1, Y(.5)=5/8 and dY/dX=1 on the right, reflected on the left.
    # The existing analytic symmetric reference gives t=2k-1, x=+/-1.
    yield dict(name="quartic-orbit", state=[0, 1.125, 1, 0, 1], limit=100000,
               segments=[[-2.5, 2.5, -.75, 0, 0, 0], [0, 0, .75, 0, 2.5, 2.5]],
               xmax=2.5, restitution=1, reference="symmetric")


def workloads():
    for c in bench.block_cases():
        yield c["mode"], c
        if c["mode"] == "blocks":
            # Same beat, a genuinely quartic pair with slope +/-1/2.
            yield "quartic", dict(c, state=[0, 1.3125, 8, 0, 128], xmax=2.5,
                                  segments=[[-2.5, 1.25, -.75, 0, 0, 0],
                                            [0, 0, .75, 0, 2.5, 1.25]])


def clock_only(case):
    # Accumulate correctly rounded analytical flight durations in binary64.
    ref, info = bench.references(case)
    clock, prev, peak = 0., D(0), 0.
    for t, _ in ref:
        clock += float(t-prev)
        prev = t
        error = float(D(clock)-t)
        peak = max(peak, abs(error))
    return dict(hits=info["hits"], peak_s=peak, last_signed_s=error)


def measure(method, case, frozen):
    stream, states, summary = bench.capture(case, "live")
    assert summary["replay_equal"]
    name = case["name"]
    with (BUILD/f"{method}-{name}.f64").open("wb") as file:
        metrics = bench.measure(case, stream, states, file)
    if method == "current" and name in frozen["trajectories"]:
        old = frozen["trajectories"][name]
        assert case == old["input"] and bench.stable(summary) == bench.stable(old["live"])
        assert json.loads(json.dumps(metrics)) == old["metrics"]
    print(method, name, summary["events"], metrics.get("peak_s"), metrics["first_sequence_change"],
          flush=True)
    return dict(input=case, metrics=metrics, **summary)


def order(c, data):
    cursor, events = 0, []
    last = (-math.inf, -1)
    for block in range(c["limit"]):
        n = int(struct.unpack_from("<d", data, cursor+16)[0])
        cursor += 24
        for _ in range(n):
            t, x, y, nx, ny, speed, ball, seq = struct.unpack_from("<8d", data, cursor)
            assert all(map(math.isfinite, (t, x, y, nx, ny, speed)))
            assert 0 <= ball < c["balls"] and ball == int(ball) and seq == len(events)
            assert (t, ball) > last
            last = (t, ball)
            events.append((block, int(ball)))
            cursor += 64
    assert cursor == len(data)
    return events


def blocks(method, name, c, orders):
    # Capture the same bytes parsed by the benchmark, including empty blocks.
    sequence = []
    def record(case, mode):
        data = probe(case, mode, executable=LAB/"trials")
        sequence.append(order(case, data))
        return data

    original = bench.probe
    try:
        bench.probe = record
        row, again = bench.process(c), bench.process(c)
    finally:
        bench.probe = original
    assert bench.stable(row) == bench.stable(again) and sequence[0] == sequence[1]
    row["replay_equal"] = True
    row["replay_clocks"] = {k: v for k, v in again.items() if k.endswith(("cpu", "wall"))}
    ref = orders.setdefault(name, sequence[0])
    row["matches_current_block_and_id_order"] = ref == sequence[0]
    row["matches_current_id_order"] = [i for _, i in ref] == [i for _, i in sequence[0]]
    print(method, name, row["hits"], row["bad_hits"], row["matches_current_block_and_id_order"],
          row["cpu"]["max_us"], row["wall"]["max_us"], flush=True)
    return row


def main():
    if not __debug__:
        raise SystemExit("Run with Python assertions enabled")
    frozen = baseline()
    subprocess.run(["cmake", "-S", HERE, "-B", LAB, "-DCMAKE_BUILD_TYPE=Release"], check=True)
    subprocess.run(["cmake", "--build", LAB, "--parallel", "4"], check=True)
    isolated = audit(LAB/"single", BUILD/"oracle.json")
    result = dict(environment=frozen["environment"], baseline_sha256=FROZEN,
                  sources={str(f.relative_to(bench.ROOT)): hashlib.sha256(f.read_bytes()).hexdigest()
                           for folder in (HERE, bench.ROOT/"src/live") for f in folder.iterdir()
                           if f.suffix in (".cpp", ".hpp", ".py", ".txt")},
                  isolated=isolated["methods"], clock_only={}, methods={})
    bench.probe = functools.partial(probe, executable=LAB/"trials")
    orders = {}
    for method in METHODS:
        os.environ["SOLVER"] = method
        rows = {}
        for case in trajectories():
            rows[case["name"]] = measure(method, case, frozen)
            if method == "current" and case["reference"] in ("symmetric", "flat"):
                result["clock_only"][case["name"]] = clock_only(case)
        costs = {}
        for mode, c in workloads():
            name = f'{mode}-{c["block"]}'
            costs[name] = blocks(method, name, c, orders)
        result["methods"][method] = dict(trajectories=rows, blocks=costs)
    output = BUILD/"study.json"
    output.write_text(json.dumps(result, indent=2, allow_nan=False)+"\n")
    print(output)
    for method, data in result["methods"].items():
        for name, row in data["trajectories"].items():
            miss = name == "close" and method == "current"
            assert row["metrics"]["count_delta"] == (-1 if miss else 0)
            assert row["metrics"]["first_sequence_change"] == (1 if miss else None)
        for key, row in data["blocks"].items():
            assert row["hits"] == (1388 if key.startswith("spread") else 4800)
            assert not row["bad_hits"]
            if not key.startswith("spread"):
                assert row["bursts_100"] == 48 and row["matches_current_block_and_id_order"]


if __name__ == "__main__":
    main()
