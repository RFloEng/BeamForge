"""Whether a whole structure stands the game's physics step.

Slide nodes, torsion bars and hydros (as beams) are counted where they are given (slide(), torsion_bar()): they add
to the stiffness at the nodes near a wheel.

Pure Python, standard library only (runs in Pyodide). The game advances in steps of dt = 1/2000 s. A vibration that
reverses every step grows when, for the whole vehicle,

    lambda = largest eigenvalue of M^-1/2 (K dt^2 + 2 C dt) M^-1/2  >=  4

K and C assembled from every |NORMAL beam (beamSpring, beamDamp), M from the node weights. Damping counts against
the limit; a beam with dampCutoffHz has its damping left out. Wheels and BOUNDED beams are not counted. lambda < 4 is needed, not enough. A sum of k / m per node is no bound: the mode spreads over many
nodes.

The eigenvalues come from a Lanczos iteration on the sparse matrix (full reorthogonalisation), the small tridiagonal
problem by bisection and inverse iteration.
"""

import json
import math
import random

from . import rigidity, values

LIMIT = 4.0              # the step's own limit
TARGET = 3.8             # what a car built here is brought under
DT = 1 / 2000
TOL = 0.005              # the eigenvalues' residual at which the iteration stops
STEPS = 250              # the most Lanczos steps


def is_normal(beam_values):
    return str(beam_values.get("beamType") or "").strip("|") in ("", "NORMAL")


def _across(u):
    """Two unit vectors square to u and each other."""
    o = (1.0, 0.0, 0.0) if abs(u[0]) < 0.9 else (0.0, 1.0, 0.0)
    a = (u[1] * o[2] - u[2] * o[1], u[2] * o[0] - u[0] * o[2], u[0] * o[1] - u[1] * o[0])
    n = math.sqrt(sum(v * v for v in a))
    a = tuple(v / n for v in a)
    return a, (u[1] * a[2] - u[2] * a[1], u[2] * a[0] - u[0] * a[2], u[0] * a[1] - u[1] * a[0])


def slide(nodes, node, links, spring, dt=DT):
    """The rows of a slide node held to its rail's nearest segment: [(s, [(node, gradient), ...])]."""
    links = [x for x in links if x in nodes]
    if node not in nodes or len(links) < 2 or not isinstance(spring, (int, float)) or spring <= 0:
        return []
    p = nodes[node]
    a, b = min(zip(links, links[1:]), key=lambda s: math.dist(p, [(nodes[s[0]][i] + nodes[s[1]][i]) / 2 for i in range(3)]))
    t = [nodes[b][i] - nodes[a][i] for i in range(3)]
    length = math.sqrt(sum(v * v for v in t))
    if length < 1e-4:
        return []
    f = min(1.0, max(0.0, sum((p[i] - nodes[a][i]) * t[i] for i in range(3)) / length ** 2))
    return [(spring * dt * dt, [(node, e), (a, tuple(-(1 - f) * v for v in e)), (b, tuple(-f * v for v in e))])
            for e in _across([v / length for v in t])]


def torsion_bar(nodes, ids, spring, damp=0.0, dt=DT):
    """The row of a torsion bar over four nodes (the angle between its arms about the middle two)."""
    if any(x not in nodes for x in ids):
        return []
    p = [nodes[x] for x in ids]

    def sub(a, b):
        return [a[i] - b[i] for i in range(3)]

    def cross(a, b):
        return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]

    def dot(a, b):
        return sum(x * y for x, y in zip(a, b))
    f, g, h = sub(p[0], p[1]), sub(p[1], p[2]), sub(p[3], p[2])
    a, b, size = cross(f, g), cross(h, g), math.sqrt(dot(g, g))
    s = (spring or 0) * dt * dt + 2 * (damp or 0) * dt
    if dot(a, a) < 1e-10 or dot(b, b) < 1e-10 or s <= 0:
        return []
    g1 = [-size / dot(a, a) * v for v in a]
    g4 = [size / dot(b, b) * v for v in b]
    u, v = dot(f, g) / (dot(a, a) * size), dot(h, g) / (dot(b, b) * size)
    g2 = [-g1[i] + u * a[i] - v * b[i] for i in range(3)]
    g3 = [-g4[i] - u * a[i] + v * b[i] for i in range(3)]
    return [(s, list(zip(ids, (g1, g2, g3, g4))))]


def _system(nodes, kg, beams, dt, extra=()):
    """(ids, rows): the nodes with a weight and a place, and one row (ia, ib, s, ux, uy, uz, wa, wb) per counted beam."""
    ids = [n for n in nodes if (kg.get(n) or 0) > 0]
    ix = {n: i for i, n in enumerate(ids)}
    w = [1.0 / math.sqrt(kg[n]) for n in ids]
    rows = []
    for a, b, v in beams:
        if a not in ix or b not in ix or not is_normal(v):
            continue
        p, q = nodes[a], nodes[b]
        ux, uy, uz = p[0] - q[0], p[1] - q[1], p[2] - q[2]
        length = math.sqrt(ux * ux + uy * uy + uz * uz)
        if length < 1e-4:
            continue
        k = v.get("beamSpring")
        c = 0 if v.get("dampCutoffHz") else v.get("beamDamp")
        s = (k if isinstance(k, (int, float)) else 0) * dt * dt + 2 * (c if isinstance(c, (int, float)) else 0) * dt
        if s <= 0:
            continue
        ia, ib = ix[a], ix[b]
        rows.append((3 * ia, 3 * ib, s, ux / length, uy / length, uz / length, w[ia], w[ib]))
    held = []                                    # (s, [(3 * index, gx, gy, gz), ...]) in mass-weighted coordinates
    for s, ends in extra:
        if all(n in ix for n, _ in ends):
            held.append((s, [(3 * ix[n], g[0] * w[ix[n]], g[1] * w[ix[n]], g[2] * w[ix[n]]) for n, g in ends]))
    return ids, rows, held


def _apply(rows, x, size, held=()):
    y = [0.0] * size
    for s, ends in held:
        f = 0.0
        for i, gx, gy, gz in ends:
            f += x[i] * gx + x[i + 1] * gy + x[i + 2] * gz
        f *= s
        for i, gx, gy, gz in ends:
            y[i] += f * gx
            y[i + 1] += f * gy
            y[i + 2] += f * gz
    for i, j, s, ux, uy, uz, wa, wb in rows:
        f = s * ((x[i] * ux + x[i + 1] * uy + x[i + 2] * uz) * wa - (x[j] * ux + x[j + 1] * uy + x[j + 2] * uz) * wb)
        g, h = f * wa, f * wb
        y[i] += g * ux
        y[i + 1] += g * uy
        y[i + 2] += g * uz
        y[j] -= h * ux
        y[j + 1] -= h * uy
        y[j + 2] -= h * uz
    return y


def _dot(a, b):
    return sum(map(float.__mul__, a, b))


def _count_below(a, b, x):
    """The eigenvalues of the tridiagonal (diagonal a, off-diagonal b) under x (Sturm)."""
    n, d = 0, 1.0
    for i, ai in enumerate(a):
        d = ai - x - (b[i - 1] * b[i - 1] / d if i else 0.0)
        if d == 0.0:
            d = -1e-30
        if d < 0:
            n += 1
    return n


def _ritz_value(a, b, rank):
    """The rank-th largest eigenvalue (0 the largest) of the tridiagonal."""
    r = [abs(b[i - 1]) if i else 0.0 for i in range(len(a))]
    for i in range(len(a) - 1):
        r[i] += abs(b[i])
    lo = min(a[i] - r[i] for i in range(len(a)))
    hi = max(a[i] + r[i] for i in range(len(a)))
    want = len(a) - 1 - rank                      # this many eigenvalues are under it
    for _ in range(60):
        mid = (lo + hi) / 2
        if _count_below(a, b, mid) > want:
            hi = mid
        else:
            lo = mid
        if hi - lo < 1e-9:
            break
    return (lo + hi) / 2


def _ritz_vector(a, b, lam):
    """The tridiagonal's eigenvector at lam, by inverse iteration."""
    n = len(a)
    y = [1.0 / math.sqrt(n)] * n
    shift = lam + 1e-9 * (abs(lam) + 1.0)
    for _ in range(3):
        d, z = [0.0] * n, [0.0] * n
        d[0] = (a[0] - shift) or 1e-30
        z[0] = y[0]
        for i in range(1, n):
            f = b[i - 1] / d[i - 1]
            d[i] = (a[i] - shift - f * b[i - 1]) or 1e-30
            z[i] = y[i] - f * z[i - 1]
        y[n - 1] = z[n - 1] / d[n - 1]
        for i in range(n - 2, -1, -1):
            y[i] = (z[i] - b[i] * y[i + 1]) / d[i]
        norm = math.sqrt(_dot(y, y))
        y = [v / norm for v in y]
    return y


def of_structure(nodes, kg, beams, limit=LIMIT, dt=DT, most=8, extra=(), vectors=False, steps=STEPS):
    """{"lambda", "over": the number of modes at or over `limit` found, "modes": [{"lambda", "nodes": [[id, share of the
    mode], ...]}]} for nodes {id: [x, y, z]}, kg {id: kg} and beams [(a, b, {beamSpring, beamDamp, beamType?,
    dampCutoffHz?})]. modes: those at or over the limit, largest first (at least the largest, at most `most`).
    extra: rows of slide() and torsion_bar(). vectors: each mode also has "x" {id: its mass-weighted motion}."""
    ids, rows, held = _system(nodes, kg, beams, dt, extra)
    size = 3 * len(ids)
    if not rows and not held:
        return {"lambda": 0.0, "over": 0, "modes": []}
    rnd = random.Random(1)
    q = [rnd.random() - 0.5 for _ in range(size)]
    norm = math.sqrt(_dot(q, q))
    basis = [[v / norm for v in q]]
    alpha, beta = [], []
    found = []                                   # [(value, ritz vector)]
    steps = min(steps, size)
    for step in range(steps):
        r = _apply(rows, basis[-1], size, held)
        alpha.append(_dot(r, basis[-1]))
        for _ in range(2):                       # full reorthogonalisation, twice
            for v in basis:
                p = _dot(r, v)
                if abs(p) > 1e-12:
                    r = [x - p * y for x, y in zip(r, v)]
        b = math.sqrt(_dot(r, r))
        last = step == steps - 1 or b < 1e-10
        if last or (step >= 20 and step % 10 == 0):
            found, done = [], True
            for rank in range(min(most, len(alpha))):
                lam = _ritz_value(alpha, beta, rank)
                if rank and lam < limit:
                    break
                y = _ritz_vector(alpha, beta, lam)
                if b * abs(y[-1]) > TOL:
                    done = False
                found.append((lam, y))
            if done or last:
                break
        beta.append(b)
        basis.append([v / b for v in r])
    modes = []
    for lam, y in found:
        if modes and abs(lam - modes[-1]["lambda"]) < 2e-3 and lam < limit:
            continue
        x = [0.0] * size
        for c, v in zip(y, basis):
            x = [s + c * t for s, t in zip(x, v)]
        total = _dot(x, x) or 1.0
        share = [(x[3 * i] ** 2 + x[3 * i + 1] ** 2 + x[3 * i + 2] ** 2) / total for i in range(len(ids))]
        top = sorted(range(len(ids)), key=lambda i: -share[i])[:12]
        modes.append({"lambda": round(lam, 4), "nodes": [[ids[i], round(share[i], 3)] for i in top]})
        if vectors:
            norm = math.sqrt(total)
            modes[-1]["x"] = {n: (x[3 * i] / norm, x[3 * i + 1] / norm, x[3 * i + 2] / norm) for i, n in enumerate(ids)}
    return {"lambda": modes[0]["lambda"] if modes else 0.0, "over": sum(1 for m in modes if m["lambda"] >= limit), "modes": modes}


def of_vehicle(model, configured, limit=LIMIT, bl=None, most=8):
    """of_structure() for a configured vehicle (beamng.configure): its beams with their values in force (the game's
    defaults where unset) and its node weights."""
    nodes = configured["geometry"]["nodes"]
    kg = {}
    for _, _, n, w, _ in values.node_weights(model, configured)[0]:
        kg[n] = kg.get(n, 0.0) + w
    bl = bl if bl is not None else rigidity.beams(model, configured)
    beams = [(b["a"], b["b"], dict(b["values"], beamType=b["type"], dampCutoffHz=b.get("cutoff"))) for b in bl]
    more, extra = _moving_parts(model, configured, nodes)
    return of_structure(nodes, kg, beams + more, limit, most=most, extra=extra)


def _moving_parts(model, configured, nodes):
    """(beams, rows) of a configured vehicle's |NORMAL hydros, slide nodes and torsion bars."""
    from . import beamng, susp_donor
    held, vars_ = beamng._parts_held(model), susp_donor._vars_of(configured)
    rails, slides, hydros, bars = {}, [], [], []
    for name in values._active(configured):
        part = (held.get(name) or {}).get("part") or {}
        pv = susp_donor._part_vars(part, vars_)
        rails.update({k: v.get("links:") or [] for k, v in (part.get("rails") or {}).items() if isinstance(v, dict)})
        for out, key in ((slides, "slidenodes"), (hydros, "hydros"), (bars, "torsionbars")):
            out += [{k: susp_donor._resolve(v, pv) for k, v in r.items()} for r in susp_donor._rows(part.get(key))]
    # a hydro between its bounds is a plain spring at the step, whatever its beamType says
    beams = [(r.get("id1"), r.get("id2"), dict(r, beamType="|NORMAL")) for r in hydros
             if r.get("id1") in nodes and r.get("id2") in nodes and "SUPPORT" not in str(r.get("beamType", ""))]
    rows = []
    for r in slides:
        rows += slide(nodes, r.get("id"), rails.get(r.get("railName"), []), r.get("spring"))
    for r in bars:
        rows += torsion_bar(nodes, [r.get(f"id{i}") for i in (1, 2, 3, 4)], r.get("spring"), r.get("damp"))
    return beams, rows


def text(result, limit=LIMIT):
    """One line about a result, with the nodes of the worst mode; a warning at or over the limit."""
    if not result["modes"]:
        return "stability: no beams to check"
    lam, names = result["lambda"], ", ".join(n for n, _ in result["modes"][0]["nodes"][:3])
    if lam >= limit:
        return (f"WARNING: lambda {lam:.2f} at {names}: at {limit:g} or over the car shakes itself apart in the game "
                f"({result['over']} mode(s) over). Soften the beams there, or make those nodes heavier")
    return f"stability: lambda {lam:.2f} (limit {limit:g}), at {names}"


def of_vehicle_json(model, configured_json):
    return json.dumps(of_vehicle(model, json.loads(configured_json)))
