"""A wheel's static camber and toe: the rest lengths of the beams and the rest angles of the torsion bars at its axle
nodes, taken from those nodes turned rigidly about the wheel centre. The nodes spawn where the rim part puts them and the
beams take them to the angle asked for, the hub's own nodes staying where they are; nothing is prestressed there.

Pure Python. BeamNG axes: x left, y back, z up. Camber is negative with the top in, toe positive toe-in (radians).
"""

import math

from . import kinematics, svj_points

SETTLE_S = 0.5          # s the rest lengths and angles take to come in


def turned(pos, outer, inner, camber, toe):
    """{outer, inner: xyz}: the two axle nodes turned about their middle so that the wheel has this camber and toe."""
    a, b = pos[outer], pos[inner]
    mid = [(a[i] + b[i]) / 2 for i in range(3)]
    half = math.dist(a, b) / 2
    side = 1.0 if a[0] >= b[0] else -1.0
    axis = [side * math.cos(camber) * math.cos(toe), -math.sin(toe), -math.sin(camber) * math.cos(toe)]
    n = math.sqrt(sum(x * x for x in axis))
    return {outer: [mid[i] + half * axis[i] / n for i in range(3)], inner: [mid[i] - half * axis[i] / n for i in range(3)]}


def _wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def aimed(pos, targets, beams, bars):
    """(beams, bars) with the values that hold the nodes `targets` {id: xyz} there, the others at pos. beams: [(a, b,
    properties)], bars: [[id1, id2, id3, id4, properties]]; only those on a target node come back changed (as copies).
    A plain beam's beamPrecompression is its length there over its length at pos; a support's or a limiter's is scaled by
    that. A torsion bar's rest angle is the spawn angle less its precompressionAngle."""
    there = dict(pos, **targets)
    out_beams, out_bars = [], []
    for a, b, v in beams:
        if a in targets or b in targets:
            f = math.dist(there[a], there[b]) / math.dist(pos[a], pos[b])
            if "SUPPORT" in str(v.get("beamType", "")) or "BOUNDED" in str(v.get("beamType", "")):
                f *= v.get("beamPrecompression", 1.0)
            v = dict(v, beamPrecompression=round(f, 6), beamPrecompressionTime=SETTLE_S)
        out_beams.append((a, b, v))
    for row in bars:
        ids, v = row[:4], row[4]
        if any(n in targets for n in ids):
            change = _wrap(svj_points._angle(pos, *ids) - svj_points._angle(there, *ids))
            v = dict(v, precompressionAngle=round(v.get("precompressionAngle", 0.0) + change, 6), precompressionTime=SETTLE_S)
        out_bars.append(ids + [v])
    return out_beams, out_bars


def equilibrium(pos, free, beams, bars, steps=40):
    """{id: xyz} of the nodes `free` where the beams and torsion bars on them hold them, the others staying at pos
    (no load): least squares on every beam's and bar's energy."""
    ix = {n: i for i, n in enumerate(free)}
    springs = [(a, b, float(v.get("beamSpring") or 0), math.dist(pos[a], pos[b]) * v.get("beamPrecompression", 1.0),
                "SUPPORT" in str(v.get("beamType", ""))) for a, b, v in beams if a in ix or b in ix]
    twists = [(r[:4], float(r[4].get("spring") or 0), svj_points._angle(pos, *r[:4]) - r[4].get("precompressionAngle", 0.0))
              for r in bars if any(n in ix for n in r[:4])]

    def residuals(x):
        at = dict(pos, **{n: x[3 * i:3 * i + 3] for n, i in ix.items()})
        out = []
        for a, b, k, rest, support in springs:
            d = math.dist(at[a], at[b]) - rest
            out.append(math.sqrt(k) * (min(d, 0.0) if support else d))
        out += [math.sqrt(k) * _wrap(svj_points._angle(at, *ids) - rest) for ids, k, rest in twists]
        return out

    x = [c for n in free for c in pos[n]]
    r = residuals(x)
    cost, damp = sum(v * v for v in r), 1e-3
    for _ in range(steps):
        cols = []
        for j in range(len(x)):
            h = list(x)
            h[j] += 1e-7
            cols.append([(p - q) / 1e-7 for p, q in zip(residuals(h), r)])
        A = [[sum(a * b for a, b in zip(ci, cj)) for cj in cols] for ci in cols]
        for i in range(len(x)):
            A[i][i] *= 1 + damp
        dx = kinematics._solve(A, [-sum(a * b for a, b in zip(c, r)) for c in cols])
        y = [a + b for a, b in zip(x, dx)]
        ry = residuals(y)
        got = sum(v * v for v in ry)
        if got <= cost:
            done = max(map(abs, dx)) < 1e-9
            x, r, cost, damp = y, ry, got, damp / 10
            if done:
                break
        else:
            damp *= 10
    return {n: x[3 * i:3 * i + 3] for n, i in ix.items()}
