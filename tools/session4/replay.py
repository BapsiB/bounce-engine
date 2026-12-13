#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""Compare single flights at common launches and the order of spread hits."""
import hashlib
import json
import math
import os
import struct
import subprocess
from collections import Counter

from oracle import METHODS, compare, contacts, encode
from study import BUILD, LAB, bench, probe


def departures(case):
    n = 63
    raw = probe(dict(case, limit=n), "live", True, executable=BUILD/"baseline/probe")
    assert bench.STATE.unpack_from(raw)[1] == n
    states = raw[16+n*bench.EVENT.size:]
    for i, (y, vy) in enumerate(bench.STATE.iter_unpack(states)):
        _, x, _, _, _, vx, *_ = bench.EVENT.unpack_from(raw, 16+i*bench.EVENT.size)
        # Reconstruct the hint from x. The benchmark stores the outgoing
        # velocity and contact coordinates but not the curve parameter.
        if case["reference"] == "wedge":
            hint = int(x > 0), x/4 if x > 0 else 1+x/4
        elif case["reference"] == "skew":
            hint = 0, (math.sqrt(5+2*x)-1)/2
        else:
            hint = 0, .5+x/4
        yield i+2, [x, y, vx, vy, case["state"][4]], case["segments"], hint


def same_launches():
    report = {}
    for case in bench.cases():
        name = case["name"]
        if name not in ("bowl-bezier", "off-centre", "wedge", "wedge-neighbour"):
            continue
        tests = list(departures(case))
        expected = [contacts(c)[0] for c in tests]
        assert len(tests) == 63 and all(len(e) == 1 for e in expected)
        inputs = ("\n".join(map(encode, tests))+"\n").encode()
        report[name] = {}
        for method in METHODS:
            lines = subprocess.check_output([LAB/"single", method], input=inputs,
                                            timeout=60).decode().splitlines()
            metrics = [compare(e, line) for e, line in zip(expected, lines)]
            assert len(lines) == len(tests) and all(m["status"] == "matched" for m in metrics)
            peaks = {k: max(m[k] for m in metrics) for k in "txy"}
            print(name, method, peaks)
            report[name][method] = dict(peaks=peaks, errors=metrics)
    (BUILD/"departures.json").write_text(json.dumps(report, indent=2, allow_nan=False)+"\n")


def spread(c, method, summary):
    os.environ["SOLVER"] = method
    data = probe(c, "spread", executable=LAB/"trials")
    seen, hits = Counter(), {}
    cursor, digest = 0, hashlib.sha256()
    for block in range(c["limit"]):
        start = cursor+16
        n = int(struct.unpack_from("<d", data, start)[0])
        cursor += 24
        for _ in range(n):
            t, x, y, _, _, _, ball, seq = struct.unpack_from("<8d", data, cursor)
            cursor += 64
            seen[ball] += 1
            hits[int(ball), seen[ball]] = (block, t, x, y)
        digest.update(data[start:cursor])
    assert cursor == len(data) and digest.hexdigest() == summary["physics_sha256"]
    return hits


def compare_order():
    measured = json.loads((BUILD/"study.json").read_text())["methods"]
    report = {}
    for c in bench.block_cases():
        if c["mode"] != "spread":
            continue
        name = f'spread-{c["block"]}'
        report[name] = {}
        for method in METHODS:
            hits = spread(c, method, measured[method]["blocks"][name])
            if method == "current":
                reference = hits
                continue
            assert hits.keys() == reference.keys()
            displaced = [k for k, other in zip(reference, hits) if k != other]
            row = dict(displaced=len(displaced),
                       block_changes=sum(reference[k][0] != hits[k][0] for k in hits),
                       peak_time_change=max(abs(reference[k][1]-hits[k][1]) for k in hits))
            print(name, method, row)
            report[name][method] = row
    (BUILD/"order.json").write_text(json.dumps(report, indent=2)+"\n")


if __name__ == "__main__":
    same_launches()
    compare_order()
