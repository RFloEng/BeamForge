"""A chassis with the body mesh's shape: a few nodes just inside its outer shell, their beams and collision triangles,
clear of the wheels and of the moving suspension.

The mesh's triangles come from fit.mesh_surface (BeamNG axes, x left, y back, z up). Cutting them needs numpy (ValueError
without it); everything else is the standard library. build() is what scratch.build calls for a spec "chassis":
{"from": "mesh"}; the modules' anchors join it afterwards (chassis.join), and torsion() measures the result.
"""

import math

INSET = 0.02           # m inside the outer shell
MARGIN = 0.04          # m added to a tyre's radius and half width
NEAR = 0.05            # m between the chassis and a suspension node that moves
STEP = 0.02            # m a node is pushed at a time to get clear
GAP = 0.25             # m: stations closer than this are one
SPAN = 1.0             # m: stations further apart than this get others between, no more than SPAN_PART apart
SPAN_PART = 0.85
FLOOR_DROP = 0.04      # m: no floor node's section is taken as lower than the typical floor by more than this


# ---------------------------------------------------------------- clearance

class Envelope:
    """Where the chassis may not be. wheels: [(centre, unit axle, tyre radius, tyre width)] over travel and lock;
    moving: [(name, position)] of the suspension nodes over the same."""

    def __init__(self, wheels, moving):
        self.wheels = [(c, a, r + MARGIN, w / 2 + MARGIN) for c, a, r, w in wheels]
        self.moving = list(moving)

    def clearance(self, p):
        """(metres of room left at p, what is nearest): negative inside a wheel's envelope or too near a moving node."""
        best, what = _wheels(p, self.wheels)
        for name, q in self.moving:
            v = math.dist(p, q) - NEAR
            if v < best:
                best, what = v, name
        return best, what

    def segment(self, a, b):
        """The least clearance along the straight beam a-b (to the moving nodes exactly, to the wheels by points)."""
        d = [b[i] - a[i] for i in range(3)]
        sq = d[0] * d[0] + d[1] * d[1] + d[2] * d[2] or 1e-12
        best, what = 9.0, "nothing"
        for name, q in self.moving:
            t = max(0.0, min(1.0, ((q[0] - a[0]) * d[0] + (q[1] - a[1]) * d[1] + (q[2] - a[2]) * d[2]) / sq))
            v = math.dist(q, (a[0] + d[0] * t, a[1] + d[1] * t, a[2] + d[2] * t)) - NEAR
            if v < best:
                best, what = v, name
        half = math.sqrt(sq) / 2
        mid = [a[i] + d[i] / 2 for i in range(3)]
        near = [w for w in self.wheels if math.dist(w[0], mid) < half + math.hypot(w[2], w[3]) + 0.3]
        if near:
            n = max(8, int(2 * half / 0.02))
            for t in range(n + 1):
                v, k = _wheels([a[i] + d[i] * t / n for i in range(3)], near)
                if v < best:
                    best, what = v, k
        return best, what

    def triangle(self, a, b, c, n=6):
        return min((self.clearance([a[i] + (b[i] - a[i]) * u / n + (c[i] - a[i]) * v / n for i in range(3)])
                    for u in range(n + 1) for v in range(n + 1 - u)), key=lambda x: x[0])


def _wheels(p, wheels):
    best, what = 9.0, "nothing"
    for c, a, r, h in wheels:
        d0, d1, d2 = p[0] - c[0], p[1] - c[1], p[2] - c[2]
        along = d0 * a[0] + d1 * a[1] + d2 * a[2]
        out = math.sqrt(max(0.0, d0 * d0 + d1 * d1 + d2 * d2 - along * along)) - r
        side = abs(along) - h
        v = math.hypot(max(out, 0.0), max(side, 0.0)) if out > 0 or side > 0 else max(out, side)
        if v < best:
            best, what = v, "a wheel"
    return best, what


# ---------------------------------------------------------------- the mesh's sections

def _numpy():
    try:
        import numpy
    except ImportError:
        raise ValueError("a chassis from the mesh needs numpy")
    return numpy


def section(tris, y, step=0.02):
    """Points (x, z) of the mesh cut by the plane y, one each `step` along the cut."""
    np = _numpy()
    t = np.asarray(tris, dtype=float)
    d = t[:, :, 1] - y
    hit = t[(d.min(axis=1) < 0) & (d.max(axis=1) >= 0)]
    ends = []
    for i, j in ((0, 1), (1, 2), (2, 0)):
        a, b = hit[:, i], hit[:, j]
        cross = (a[:, 1] < y) != (b[:, 1] < y)
        f = np.where(cross, (y - a[:, 1]) / np.where(cross, b[:, 1] - a[:, 1], 1.0), 0.0)
        ends.append((cross, a + (b - a) * f[:, None]))
    if not len(hit):
        return np.zeros((0, 2))
    out = []
    pts = np.stack([p for _, p in ends], axis=1)            # (n, 3 edges, 3): two of the three cross
    mask = np.stack([c for c, _ in ends], axis=1)
    two = pts[mask].reshape(-1, 2, 3)
    length = np.linalg.norm(two[:, 1] - two[:, 0], axis=1)
    for k in range(0, int(math.ceil((length.max() if len(length) else 0.0) / step)) + 1):
        f = np.minimum(k * step / np.maximum(length, 1e-9), 1.0)
        keep = (k * step <= length + step)
        out.append((two[:, 0] + (two[:, 1] - two[:, 0]) * f[:, None])[keep])
    q = np.concatenate(out)
    return q[:, [0, 2]]


class Section:
    """One cut of the mesh, the two sides averaged."""

    def __init__(self, tris, y):
        q = section(tris, y)
        if len(q) < 10:
            raise ValueError(f"the mesh has no section at y {y:.2f}: a chassis cannot follow it")
        np = _numpy()
        self.y, self.q = y, q
        self.bottom = float(np.percentile(q[:, 1], 1))
        centre = q[np.abs(q[:, 0]) < 0.2]
        self.top = float((centre if len(centre) else q)[:, 1].max())

    def width(self, z, band=0.06):
        """Half width at height z (the mean of the two sides), 0 where the cut has nothing."""
        s = self.q[abs(self.q[:, 1] - z) <= band]
        sides = [float(abs(s[s[:, 0] * sign > 0][:, 0]).max()) for sign in (1, -1) if (s[:, 0] * sign > 0).any()]
        return sum(sides) / len(sides) if sides else 0.0

    def height(self, x, band=0.06):
        """The top of the cut at half width x (the mean of the two sides)."""
        sides = []
        for sign in (1, -1):
            s = self.q[abs(self.q[:, 0] - sign * x) <= band]
            if len(s):
                sides.append(float(s[:, 1].max()))
        return sum(sides) / len(sides) if sides else self.top


def stations(tris, front_axle, rear_axle):
    """The y of the chassis's cross sections, from the mesh and the wheelbase: nose, front axle, windscreen base, the two
    ends of the roof, engine bay, rear axle, tail."""
    np = _numpy()
    t = np.asarray(tris, dtype=float)
    nose, tail = float(t[:, :, 1].min()), float(t[:, :, 1].max())
    ys = [nose + 0.1 + 0.05 * i for i in range(int((tail - nose - 0.2) / 0.05) + 1)]
    cuts = [Section(t, y) for y in ys]
    floor = sorted(c.bottom for c in cuts)[len(cuts) // 2]
    high = max(c.top for c in cuts)
    roof = [c.y for c in cuts if c.top > floor + 0.88 * (high - floor)]
    a, b = roof[0], roof[-1]
    cowl = next((c.y for c in reversed(cuts) if c.y < a and c.top < floor + 0.68 * (high - floor)), a - 0.4)
    wanted = [(nose + 0.08, 9), (tail - 0.08, 9), (front_axle, 8), (rear_axle, 8), (a, 7), (b, 7), (cowl, 6)]
    if rear_axle - b > 0.5:
        wanted.append(((b + rear_axle) / 2, 4))
    if cowl - front_axle > 0.7:
        wanted.append(((front_axle + cowl) / 2, 3))
    out = []
    for y, _ in sorted(wanted, key=lambda w: -w[1]):
        if all(abs(y - o) >= GAP for o in out):
            out.append(y)
    out.sort()
    for a, b in zip(list(out), out[1:]):                    # a long cabin: stations between (a B pillar), or the chassis
        if b - a > SPAN:                                    # has nothing to twist against over its length
            n = int(math.ceil((b - a) / SPAN_PART))
            out += [a + (b - a) * i / n for i in range(1, n)]
    return sorted(out)


def _push(env, p):
    """p moved towards the middle (then up) until clear; None when it cannot be."""
    p = list(p)
    for _ in range(60):
        if env.clearance(p)[0] >= 0:
            return p
        if p[0] > 0.2:
            p[0] -= STEP
        else:
            p[2] += STEP
    return None


def build(tris, front_axle, rear_axle, env):
    """{"nodes": {id: xyz}, "rings": [[floor, waist, top] of the left side per station, None where there is no room],
    "stations": [y], "notes": [...]}. A node's mirror is its id with "r" for "l"."""
    nodes, rings, notes = {}, [], []
    ys = stations(tris, front_axle, rear_axle)
    cuts = [Section(tris, y) for y in ys]
    typical = sorted(c.bottom for c in cuts)[len(cuts) // 2]      # the floor most sections have
    for k, (y, s) in enumerate(zip(ys, cuts)):
        if s.bottom < typical - FLOOR_DROP:                       # something hangs under the floor: a lip, a flap
            notes.append(f"chassis: the mesh reaches {(typical - s.bottom) * 1000:.0f} mm under the typical floor at y "
                         f"{y:.2f}: the floor node there is raised to {(typical - FLOOR_DROP) * 1000:.0f} mm above the ground")
            s.bottom = typical - FLOOR_DROP
        h = s.top - s.bottom
        low = s.bottom + 0.03
        floor = [max(s.width(s.bottom + 0.09), 0.3) - INSET, y, low]
        zs = [low + 0.12 + 0.02 * i for i in range(int(max(0.0, min(h * 0.65, 0.55) - 0.12) / 0.02) + 1)]
        waist_z = max(zs, key=lambda z: (round(s.width(z), 2), z))
        waist = [max(s.width(waist_z), 0.3) - INSET, y, waist_z]
        x = max(0.2, min(s.width(s.top - 0.08) - INSET, 0.72 * waist[0]))
        top = [x, y, max(s.height(x) - INSET, waist_z + 0.12)]
        ring = []
        for name, p in (("f", floor), ("w", waist), ("t", top)):
            q = _push(env, p)
            if q is None:
                notes.append(f"chassis: no room for a node near y {y:.2f} ({name})")
                ring.append(None)
                continue
            nid = f"bh{k}{name}"
            nodes[nid + "l"] = [round(q[0], 4), round(q[1], 4), round(q[2], 4)]
            nodes[nid + "r"] = [round(-q[0], 4), round(q[1], 4), round(q[2], 4)]
            ring.append(nid)
        rings.append(ring)
    return {"nodes": nodes, "rings": rings, "stations": ys, "notes": notes}


def mirrored(n):
    return n[:-1] + ("r" if n.endswith("l") else "l")


def skin(shape, pos, swap, env):
    """(triangles [[id, id, id]] facing out, beam pairs [(a, b)]) of a built shape. swap: {node: the node that stands for
    it} (merged into an anchor); pos {id: xyz}; what crosses the envelope is left out (the wheel arches stay open)."""
    rings = shape["rings"]
    quads, braces = [], []                                  # quads as left-to-right loops
    for i, (a, b) in enumerate(zip(rings, rings[1:])):
        for s in ("l", "r"):
            for j in (0, 1):
                if all(x for x in (a[j], a[j + 1], b[j], b[j + 1])):
                    quads.append((a[j] + s, b[j] + s, b[j + 1] + s, a[j + 1] + s))
        for j in (2, 0):                                    # top and underside, braced both ways
            if a[j] and b[j]:
                q = (a[j] + "l", b[j] + "l", b[j] + "r", a[j] + "r")
                quads.append(q)
                braces += [(q[0], q[2]), (q[1], q[3])]
    for end in (rings[0], rings[-1]):
        for j in (0, 1):
            if end[j] and end[j + 1]:
                q = (end[j] + "l", end[j + 1] + "l", end[j + 1] + "r", end[j] + "r")
                quads.append(q)
                braces += [(q[0], q[2]), (q[1], q[3])]
    for ring in rings:                                      # each section: across, and diagonally (against twisting)
        for a, b in ((0, 2), (2, 0)):
            if ring[a] and ring[b]:
                braces.append((ring[a] + "l", ring[b] + "r"))
        braces += [(r + "l", r + "r") for r in ring if r]

    def s_(n):
        return swap.get(n, n)
    tris, pairs, seen = [], [], set()

    def pair(a, b):
        a, b = s_(a), s_(b)
        if a != b and frozenset((a, b)) not in seen and env.segment(pos[a], pos[b])[0] >= -1e-9:
            seen.add(frozenset((a, b)))
            pairs.append((a, b))
    have = set()
    mid = {}
    for ring in rings:
        for n in ring:
            if n:
                y = shape["nodes"][n + "l"][1]
                mid.setdefault(y, []).append(shape["nodes"][n + "l"][2])
    for q in quads:
        a, b, c, d = q
        first = math.dist(shape["nodes"][a], shape["nodes"][c]) <= math.dist(shape["nodes"][b], shape["nodes"][d]) + 1e-6
        for t in (((a, b, c), (a, c, d)) if first else ((a, b, d), (b, c, d))):
            u = [s_(n) for n in t]
            if len(set(u)) < 3 or frozenset(u) in have:
                continue
            p = [pos[n] for n in u]
            if env.triangle(*p)[0] < -1e-9:
                continue
            have.add(frozenset(u))
            e1, e2 = [p[1][i] - p[0][i] for i in range(3)], [p[2][i] - p[0][i] for i in range(3)]
            normal = [e1[1] * e2[2] - e1[2] * e2[1], e1[2] * e2[0] - e1[0] * e2[2], e1[0] * e2[1] - e1[1] * e2[0]]
            c_ = [sum(shape["nodes"][n][i] for n in t) / 3 for i in range(3)]
            ys = sorted(mid)
            zc = sum(sum(mid[y]) / len(mid[y]) for y in ys) / len(ys)
            if len({round(shape["nodes"][n][1], 3) for n in t}) == 1:      # an end cap: fore or aft
                out = [0.0, -1.0 if c_[1] < (ys[0] + ys[-1]) / 2 else 1.0, 0.0]
            else:
                here = min(ys, key=lambda y: abs(y - c_[1]))
                zc = sum(mid[here]) / len(mid[here])
                out = [c_[0], 0.0, c_[2] - zc]
            if sum(normal[i] * out[i] for i in range(3)) < 0:
                u = [u[0], u[2], u[1]]
            tris.append(u)
            for x, y_ in ((0, 1), (1, 2), (2, 0)):
                pair(t[x], t[y_])
    for a, b in braces:
        pair(a, b)
    return tris, pairs


# ---------------------------------------------------------------- torsion

def _twist(pos, beams, front, rear, force):
    """{node: displacement} of the structure with the rear mounts held and a couple of `force` N up and down on the
    front ones."""
    ids = sorted({n for a, b, _ in beams for n in (a, b)} - set(rear))
    ix = {n: 3 * i for i, n in enumerate(ids)}
    size = 3 * len(ids)
    A = [{} for _ in range(size)]
    top = 0.0
    for a, b, k in beams:
        d = [pos[a][i] - pos[b][i] for i in range(3)]
        length = math.sqrt(sum(x * x for x in d))
        if length < 1e-6 or not k > 0:
            continue
        u = [x / length for x in d]
        top = max(top, k)
        entries = [(ix[n] + i, s * u[i]) for n, s in ((a, 1.0), (b, -1.0)) if n in ix for i in range(3)]
        for i, x in entries:
            for j, y in entries:
                A[i][j] = A[i].get(j, 0.0) + k * x * y
    for i in range(size):
        A[i][i] = A[i].get(i, 0.0) + top * 1e-7
    f = [0.0] * size
    left, right = front
    f[ix[left] + 2], f[ix[right] + 2] = force, -force
    x = _cg(A, f)
    move = {n: x[i:i + 3] for n, i in ix.items()}
    move.update({n: [0.0, 0.0, 0.0] for n in rear})
    return move


def torsion(pos, beams, front, rear, force=1000.0):
    """Torsional stiffness (Nm/deg) of a structure of beams [(a, b, k N/m)]: the rear mounts held, a couple of `force` N
    up and down on the front mounts. front, rear: (left id, right id)."""
    move = _twist(pos, beams, front, rear, force)
    left, right = front
    width = abs(pos[left][0] - pos[right][0])
    return force * width / math.degrees(math.atan((move[left][2] - move[right][2]) / width))


def braces(pos, beams, front, rear, candidates, most):
    """The `most` of the candidate pairs that would stiffen the structure most against that couple: those the twist
    would stretch hardest."""
    move = _twist(pos, beams, front, rear, 1000.0)
    scored = []
    for a, b in candidates:
        if a not in move or b not in move:
            continue
        d = [pos[a][i] - pos[b][i] for i in range(3)]
        length = math.sqrt(sum(x * x for x in d))
        stretch = sum((move[a][i] - move[b][i]) * d[i] for i in range(3)) / length
        scored.append((-stretch * stretch, a, b))
    out, used = [], {}
    for _, a, b in sorted(scored):
        if used.get(a, 0) < 2 and used.get(b, 0) < 2:                # spread over the nodes, not all on one
            out.append((a, b))
            used[a], used[b] = used.get(a, 0) + 1, used.get(b, 0) + 1
            if len(out) == most:
                break
    return out


def _cg(A, b):
    """A x = b, A symmetric positive definite as rows {column: value}: conjugate gradients, diagonally preconditioned."""
    n = len(b)
    rows = [list(r.items()) for r in A]
    inv = [1.0 / A[i][i] for i in range(n)]
    x, r = [0.0] * n, list(b)
    z = [a * c for a, c in zip(inv, r)]
    p, rz = list(z), sum(a * c for a, c in zip(r, z))
    stop = sum(v * v for v in b) * 1e-16
    for _ in range(20 * n):
        q = [sum(v * p[j] for j, v in row) for row in rows]
        alpha = rz / sum(a * c for a, c in zip(p, q))
        x = [a + alpha * c for a, c in zip(x, p)]
        r = [a - alpha * c for a, c in zip(r, q)]
        if sum(v * v for v in r) <= stop:
            break
        z = [a * c for a, c in zip(inv, r)]
        rz, old = sum(a * c for a, c in zip(r, z)), rz
        p = [a + rz / old * c for a, c in zip(z, p)]
    return x

