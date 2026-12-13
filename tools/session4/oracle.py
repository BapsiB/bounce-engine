#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""Independent first-contact audit. All polynomial and interval operations use rationals."""
import json
import math
import random
import subprocess
import sys
from fractions import Fraction as F
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "benchmark"))
from cases import cases, FLAT, SKEW

METHODS = ("current", "direct", "ferrari", "hybrid")


def trim(p):
    while p and not p[-1]:
        p.pop()
    return p


def divide(p, q):
    r = p[:]
    quot = [F(0)] * (len(p)-len(q)+1)
    while len(r) >= len(q):
        k = len(r)-len(q)
        quot[k] = r[-1]/q[-1]
        for j, a in enumerate(q):
            r[k+j] -= a*quot[k]
        trim(r)
    return quot, r


def derivative(p):
    return [i*a for i, a in enumerate(p) if i]


def integers(p):
    scale = math.lcm(*(x.denominator for x in p))
    return [int(x*scale) for x in p]


def sign(p, num, den):
    # Sign of den^degree * p(num/den), without a gcd per operation.
    v, d = p[-1], 1
    for a in reversed(p[:-1]):
        d *= den
        v = v*num + a*d
    return (v > 0) - (v < 0)


def isolate(p):
    """Enclose all distinct roots on [0,1] to width <= 2^-120."""
    p = trim(list(map(F, p)))
    if len(p) < 2:  # no isolated roots
        return []
    a, b = p, derivative(p)
    while b:
        a, b = b, divide(a, b)[1]
    square_free, remainder = divide(p, a)
    assert not remainder
    chain = [square_free, derivative(square_free)]
    while len(chain[-1]) > 1:
        chain.append([-x for x in divide(*chain[-2:])[1]])
    chain = list(map(integers, chain))

    def variations(n, d):
        s = [sign(q, n, d) for q in chain]
        s = [v for v in s if v]
        return sum(x != y for x, y in zip(s, s[1:]))

    roots = [] if square_free[0] else [(F(0), F(0))]
    # For square-free p the variation difference counts (lo, hi].
    def split(n, d, left, right):
        if left == right:
            return
        assert left > right
        if left-right == 1 and (d >= 2**120 or sign(chain[0], n+1, d) == 0):
            hi = F(n+1, d)
            roots.append((hi if not sign(chain[0], n+1, d) else F(n, d), hi))
            return
        mid = variations(2*n+1, 2*d)
        split(2*n, 2*d, left, mid)
        split(2*n+1, 2*d, mid, right)
    split(0, 1, variations(0, 1), variations(1, 1))
    return roots


def axis(p, q, r):
    return [p, 2*(q-p), p-2*q+r]


def bounds(p, u):
    """On [0,1] bound each monomial separately."""
    lo = hi = F(0)
    for i, a in enumerate(p):
        x, y = a*u[0]**i, a*u[1]**i
        lo += min(x, y)
        hi += max(x, y)
    return lo, hi


def product(a, b):
    corners = [x*y for x in a for y in b]
    return min(corners), max(corners)


def contacts(case):
    name, state, segments, departure = case
    x, y, vx, vy, g = map(F, state)
    out, roots = [], []
    for index, segment in enumerate(segments):
        X, Y = (axis(*map(F, segment[i::2])) for i in [0, 1])
        dx = [X[0]-x, *X[1:]]
        if vx:
            # From the original controls, clear denominators by 2 vx^2.
            p = [F(0)]*5
            for i in range(3):
                p[i] += 2*vx*(vx*(Y[i] - (y if i == 0 else 0))-vy*dx[i])
                for j in range(3):
                    p[i+j] += g*dx[i]*dx[j]
            us = isolate(p)
            ts = [tuple(sorted((v-x)/vx for v in bounds(X, u))) for u in us]
            far = segments[-1][4] if vx > 0 else segments[0][0]
            start = x if not departure else F(math.nextafter(x, math.copysign(math.inf, vx)))
            minimum = max(1, abs(start), abs(F(far)), abs(x))/abs(vx)/2**40
        else:
            # Vertical fixtures have dyadic u, no positive roots beyond t=4.
            positions = isolate(dx)
            if not positions:
                continue
            u, = positions
            assert u[0] == u[1]
            height = bounds(Y, u)[0]
            assert g > 0 and vy < 4*g and y+4*vy-8*g < height
            ts = [(4*a, 4*b) for a, b in isolate([height-y, -4*vy, 8*g])]
            us = [u]*len(ts)
            minimum = F(1e-9)
        for u, t in zip(us, ts):
            roots.append((index, u, t))
            if t[1] <= minimum:
                continue
            assert t[0] > minimum, name
            xb, yb = bounds(X, u), bounds(Y, u)
            if vx:
                edge = F(math.nextafter(x, math.copysign(math.inf, vx)))
                assert xb[0] > edge if vx > 0 else xb[1] < edge
            # Compare squared normal speed with the live threshold. Refuse
            # ambiguous interval comparisons instead of guessing the sign.
            a, b = bounds(derivative(X), u), bounds(derivative(Y), u)
            norm = [i+j for i, j in zip(product(a, a), product(b, b))]
            if norm[1] == 0:  # engine normal at a stationary parametrization
                a, b, norm = (1, 1), (0, 0), (1, 1)
            assert norm[0] > 0
            vertical = product(a, (vy-g*t[1], vy-g*t[0]))
            horizontal = product(b, (vx, vx))
            dot = vertical[0]-horizontal[1], vertical[1]-horizontal[0]
            speed = product(dot, dot)
            threshold = F(1e-9*(1-1e-12))**2
            if speed[1] < threshold*norm[0]:
                continue
            assert speed[0] >= threshold*norm[1], name
            out.append((index, t, xb, yb))
    out.sort(key=lambda hit: (hit[1], hit[0]))
    for left, right in zip(out, out[1:]):
        assert left[1][1] < right[1][0] or len(set(left[1]+right[1])) == 1
    return out, roots


def fixtures():
    for c in cases():
        if c["segments"] and c["name"] != "joint-exit":
            yield c["name"], c["state"], c["segments"], None
    # X=u+u², Y=1-X²+((u-m)²-d²)(u²+(2+2m)u+k).
    # Cubic and quartic terms of Y cancel exactly.
    for name, d2, k in [("tight", 2**-44, 1), ("tangent", 0, 1),
                        ("miss", -2**-44, 1), ("later", 2**-36, -2),
                        ("graze-then-hit", 0, -2)]:
        m = 5/16
        b, c = 2+2*m, m*m-d2
        y0, y1, y2 = 1+k*c, b*c-2*m*k, k-2*m*b+c-1
        segment = [0, y0, .5, y0+y1/2, 2, y0+y1+y2]
        yield "quartic-"+name, [0, 1, 1, 0, 2], [segment], None
    for i in (18, 30, 37, 39, 42):
        for direction in (-1, 1):
            yield f"near-vertical-{i}-{direction}", [0, 1, direction*2**-i, 0, 2], SKEW, None
    for i in (10, 20, 32, 48):
        yield f"near-affine-{i}", [0, .75, 1, 0, 2], [[-2, 2, 2**-i, -2, 2, 2]], None
    joint = [[0, 0, .5, 0, 1, 0], [1, 0, 1.25, .25, 2, 1]]
    for name, state, segments in [
        ("joint", [0, 0, 1, 1, 2], joint),
        ("reverse-joint", [2, 2, -1, -1, 2], joint),
        ("endpoint-start", [-1, 1, 1, 0, 2], joint),
        ("endpoint-end", [1, 1, 1, 0, 2], FLAT),
        ("finite-exit", [1, 4, 1, 0, 2], FLAT),
        ("quartic-joint", [0, 1, 1, 0, 2], [[0, 0, .125, 0, 1, 0], [1, 0, 1.75, 0, 2, 0]]),
        ("reverse-earliest", [2, 2, -1, 0, 2], [[-2, 0, 0, 0, 1, 0], [1, 0, 1.5, 2, 2, 1]]),
        ("stationary-end", [-1, 1, 1, 0, 2], [[0, 0, 0, 0, 1, 1]]),
        ("vertical-skew", [-.5, 1, 0, 0, 2], SKEW),
        ("linear", [0, .5, 1, -1, 2], [[0, 0, .5, 0, 1, -1]]),
        ("constant", [0, .5, 1, 0, 2], [[0, 0, .5, 0, 1, -1]]),
        ("coincident", [0, 0, 1, 0, 2], [[0, 0, .5, 0, 1, -1]]),
        ("cancellation", [0, 1, 1, -2**26, 2], FLAT),
        ("zero-gravity", [0, 1, 1, -1, 0], [[0, 0, .25, 0, 2, 0]]),
        ("sub-threshold", [0, 2**-31, 1, 0, 2**-30], FLAT),
        ("above-threshold", [0, 2**-30, 1, 0, 2**-29], FLAT),
        ("departure-offset", [0, -2**-50, 1, 1, 2], FLAT),
    ]:
        yield name, state, segments, None
    yield "depart", [0, 0, 1, 1, 2], FLAT, (0, .5)
    yield "depart-left", [-.5, 0, -.5, 1, 2], SKEW, (0, .5)
    yield "depart-at-joint", [1, 0, -1, 1, 2], joint, (1, 0)
    # Fixed dyadic inputs including rays launched below the graph.
    rng = random.Random(1010)
    for i in range(256):
        y = [rng.randrange(-32, 33)/16 for _ in range(3)]
        seg = [-2, y[0], rng.choice([-1, 1])*rng.randrange(1, 32)/16, y[1], 2, y[2]]
        state = [rng.randrange(-24, 25)/16, rng.randrange(-8, 48)/16,
                 rng.choice([-1, 1])*rng.randrange(1, 33)/16, rng.randrange(-32, 33)/16, 2]
        yield f"random-{i}", state, [seg], None


def encode(c):
    _, state, segments, departure = c
    return " ".join(map(str, [len(segments), *(departure or (-1, 0)), *state, *sum(segments, [])]))


def multisegment_cases():
    """Post-study stress test with larger domains and many small horizontal speeds."""
    rng = random.Random(92173)
    for i in range(3000):
        xs = sorted(rng.sample(range(-24, 25), rng.randint(1, 5)+1))
        y = rng.uniform(-2, 3)
        segments = []
        for left, right in zip(xs, xs[1:]):
            mid = (left+right)*.5
            handle = rng.choice([rng.uniform(left, right), mid, mid+rng.uniform(-.1, .1),
                                 left, right])
            end_y = rng.uniform(-2, 3)
            segments.append([left, y, handle, rng.uniform(-3, 4), right, end_y])
            y = end_y
        x = rng.uniform(xs[0], xs[-1])
        vx = rng.choice([-1, 1])*rng.choice([2.0**rng.uniform(-37, -6), rng.uniform(.1, 10)])
        state = [x, rng.uniform(-3, 7), vx, rng.uniform(-5, 5), rng.uniform(1, 30)]
        yield i, state, segments, None


def stress(executable):
    queries = list(multisegment_cases())
    inputs = ("\n".join(map(encode, queries))+"\n").encode()
    lines = subprocess.check_output([executable, "hybrid"], input=inputs, timeout=120).decode().splitlines()
    assert len(lines) == len(queries)
    hits = 0
    for case, line in zip(queries, lines):
        expected, _ = contacts(case)
        m = compare(expected, line)
        assert m["status"] in ("matched", "empty"), (case, line, m)
        if expected:
            hits += 1
            assert max(m[k] for k in "txy") < 1e-12, (case, line, m)
    print(len(queries), "queries,", hits, "hits matched")


def distance(value, interval):
    return abs(F(value) - sum(interval)/2)


def compare(expected, line):
    fields = line.split()
    i = int(fields[0])
    if not expected:
        return dict(status="extra" if i >= 0 else "empty")
    if i < 0:
        return dict(status="miss")
    t, x, y = map(float, fields[1:])
    assert all(map(math.isfinite, (t, x, y)))
    # Credit only the first root. Distinguish a jump to a later root even
    # when the event count, or the segment ID, is unchanged.
    first = expected[0]
    if min(expected, key=lambda hit: distance(t, hit[1])) != first:
        return dict(status="later")
    if i != first[0]:
        return dict(status="segment")
    return dict(status="matched", **{k: float(distance(v, interval))
                                     for k, v, interval in zip("txy", (t, x, y), first[1:])})


def audit(executable, output=None):
    queries = list(fixtures())
    refs = {c[0]: contacts(c) for c in queries}
    assert len(queries) == len(refs)
    assert [r[2] for r in refs["close"][1]] == [(t, t) for t in
                                               (F(43, 128)-F(1, 2**18), F(43, 128)+F(1, 2**18))]
    assert len(refs["quartic-later"][0]) == 3
    assert len(refs["quartic-tangent"][1]) == 1 and not refs["quartic-tangent"][0]
    assert len(refs["quartic-graze-then-hit"][0]) == 1
    assert len(refs["joint"][0]) == 2
    inputs = ("\n".join(map(encode, queries))+"\n").encode()
    report = dict(queries=len(queries), expected=sum(bool(a) for a, _ in refs.values()),
                  methods={}, cases={})
    for c in queries:
        name = c[0]
        expected, roots = refs[name]
        report["cases"][name] = dict(input=c[1:], roots=roots, accepted=expected)
    for method in METHODS:
        def capture():
            return subprocess.check_output([executable, method], input=inputs, timeout=120)
        raw = capture()
        assert raw == capture()
        lines = raw.decode().splitlines()
        assert len(lines) == len(queries)
        counts = {key: 0 for key in ("empty", "matched", "miss", "extra", "later", "segment")}
        errors = {key: (0, "") for key in "txy"}
        failures = []
        for c, line in zip(queries, lines):
            name = c[0]
            m = compare(refs[name][0], line)
            report["cases"][name][method] = dict(result=line, **m)
            counts[m["status"]] += 1
            if m["status"] == "matched":
                for k in errors:
                    errors[k] = max(errors[k], (m[k], name))
            elif m["status"] != "empty":
                failures.append((name, m["status"]))
        print(method, counts, errors, failures, flush=True)
        report["methods"][method] = dict(counts=counts, peak_errors=errors, failures=failures)
    if output:
        output.write_text(json.dumps(report, indent=2, default=str, allow_nan=False)+"\n")
    close = report["cases"]["close"]
    assert close["current"]["status"] == "miss"
    for method in METHODS[1:]:
        assert close[method]["t"] == close[method]["x"] == 0
        for name in ("tangent", "near-miss", "sub-threshold", "coincident"):
            assert report["cases"][name][method]["status"] == "empty"
    hybrid = report["methods"]["hybrid"]
    assert not hybrid["failures"]
    assert all(v[0] < 1e-14 for v in hybrid["peak_errors"].values())
    return report


if __name__ == "__main__":
    if not __debug__:
        raise SystemExit("Run with Python assertions enabled")
    if sys.argv[2:] == ["--stress"]:
        stress(Path(sys.argv[1]))
    else:
        audit(Path(sys.argv[1]), Path(sys.argv[2]) if len(sys.argv) > 2 else None)
