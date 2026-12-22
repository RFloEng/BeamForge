"""The chassis that joins two suspension modules, and which motions of a structure are left free.

Pure Python, standard library only (runs in Pyodide). A structure is checked as a pin-jointed one: each beam (and
rail, torsion bar or weld) is one condition on its nodes' motions, and the motions that break none are its free
ones. A structure that is one rigid body has six. The free motions are the null space of the conditions' matrix,
found by eliminating its normal equations in a minimum degree order.

join() completes each module's anchors to one rigid group with the fewest beams, then ties the groups to the
sketch's frame as a truss (every node on three neighbours or more, not in one plane).
"""

import math

from . import structure

MIN_BEAM = 0.12          # m: no new beam shorter than this (such nodes are one node)
REACH = 1.5              # m: a new beam this long at most, unless nothing shorter holds the node
NEIGHBOURS = 3           # a chassis node's neighbours, at least (in three independent directions)
MOST = 6                 # and no more are added past this many
INTERFACE = 5            # anchors of a group tied to the cabin, those nearest it
PIVOT = 1e-7             # a pivot under this share of the largest diagonal is a free motion
ADDS = 0.02              # a candidate beam is taken when it stops this much of the free motions


# ---------------------------------------------------------------- conditions: [(node, [x, y, z] coefficient)]

def along(pos, a, b):
    """The condition of a beam: its two ends keep their distance. None when they are at one place."""
    d = [pos[a][i] - pos[b][i] for i in range(3)]
    n = math.sqrt(sum(x * x for x in d))
    if n < 1e-6:
        return None
    u = [x / n for x in d]
    return [(a, u), (b, [-x for x in u])]


def across(pos, node, a, b):
    """A slide node on the rail a to b: it stays on the line (two conditions)."""
    t = [pos[b][i] - pos[a][i] for i in range(3)]
    n2 = sum(x * x for x in t)
    if n2 < 1e-12:
        return []
    s = sum((pos[node][i] - pos[a][i]) * t[i] for i in range(3)) / n2
    n = math.sqrt(n2)
    t = [x / n for x in t]
    ref = [1.0, 0.0, 0.0] if abs(t[0]) < 0.9 else [0.0, 1.0, 0.0]
    p = sum(x * y for x, y in zip(ref, t))
    e1 = [x - p * y for x, y in zip(ref, t)]
    m = math.sqrt(sum(x * x for x in e1))
    e1 = [x / m for x in e1]
    e2 = [t[1] * e1[2] - t[2] * e1[1], t[2] * e1[0] - t[0] * e1[2], t[0] * e1[1] - t[1] * e1[0]]
    return [[(node, e), (a, [-(1 - s) * x for x in e]), (b, [-s * x for x in e])] for e in (e1, e2)]


def welded(pos, a, b):
    """Two welded nodes move together (three conditions)."""
    return [[(a, e), (b, [-x for x in e])] for e in ([1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0])]


def hinge(pos, i1, i2, i3, i4):
    """A torsion bar: the angle of the planes (1, 2, 3) and (2, 3, 4) about the line 2-3. None when flat lines."""
    def sub(a, b):
        return [pos[a][i] - pos[b][i] for i in range(3)]

    def cross(a, b):
        return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]

    def dot(a, b):
        return sum(x * y for x, y in zip(a, b))
    F, G, H = sub(i1, i2), sub(i2, i3), sub(i4, i3)
    A, B = cross(F, G), cross(H, G)
    a2, b2, g = dot(A, A), dot(B, B), math.sqrt(dot(G, G))
    if a2 < 1e-10 or b2 < 1e-10 or g < 1e-6:
        return None
    g1 = [-g / a2 * x for x in A]
    g4 = [g / b2 * x for x in B]
    s, t = dot(F, G) / (a2 * g), dot(H, G) / (b2 * g)
    g2 = [-g1[i] + s * A[i] - t * B[i] for i in range(3)]
    g3 = [-g4[i] - s * A[i] + t * B[i] for i in range(3)]
    scale = math.sqrt(sum(dot(x, x) for x in (g1, g2, g3, g4)))
    return [(n, [x / scale for x in v]) for n, v in ((i1, g1), (i2, g2), (i3, g3), (i4, g4))]


# ---------------------------------------------------------------- free motions

def free_basis(ids, conditions):
    """An orthonormal basis of the motions of nodes `ids` that keep every condition: lists of 3 len(ids) numbers
    (the rigid body motions among them)."""
    ix = {n: i for i, n in enumerate(ids)}
    conditions = [c for c in conditions if c and all(n in ix for n, _ in c)]
    adj = {i: set() for i in range(len(ids))}
    for c in conditions:
        ns = [ix[n] for n, _ in c]
        for i in ns:
            adj[i].update(x for x in ns if x != i)
    order = []                                  # minimum degree: what is eliminated first fills least
    left = {i: set(s) for i, s in adj.items()}
    while left:
        i = min(left, key=lambda x: (len(left[x]), x))
        near = left.pop(i)
        order.append(i)
        for j in near:
            left[j].discard(i)
            left[j].update(x for x in near if x != j)
    at = {i: k for k, i in enumerate(order)}
    size = 3 * len(ids)
    rows = [{} for _ in range(size)]            # rows[j]: the entries (k >= j) of the normal matrix, in the new order
    for c in conditions:
        entries = [(3 * at[ix[n]] + d, v[d]) for n, v in c for d in range(3) if v[d]]
        for i, x in entries:
            r = rows[i]
            for j, y in entries:
                if j >= i:
                    r[j] = r.get(j, 0.0) + x * y
    top = max([rows[j].get(j, 0.0) for j in range(size)] or [1.0]) or 1.0
    low, free = [None] * size, []               # low[j]: {k: l_kj}
    for j in range(size):
        r = rows[j]
        d = r.pop(j, 0.0)
        if d <= PIVOT * top:
            free.append(j)
            low[j] = {}
            continue
        col = {k: v / d for k, v in r.items() if v}
        low[j] = col
        items = sorted(col.items())
        for n, (k, lk) in enumerate(items):
            t = rows[k]
            f = lk * d
            for m, lm in items[n:]:
                t[m] = t.get(m, 0.0) - f * lm
    loose = set(free)
    basis = []
    for j0 in free:
        x = [0.0] * size
        x[j0] = 1.0
        for j in range(j0 - 1, -1, -1):
            if j not in loose:
                x[j] = -sum(v * x[k] for k, v in low[j].items())
        for v in basis:
            p = sum(map(float.__mul__, x, v))
            x = [a - p * b for a, b in zip(x, v)]
        n = math.sqrt(sum(map(float.__mul__, x, x)))
        if n > 1e-9:
            basis.append([a / n for a in x])
    # back to the order of ids
    out = []
    for v in basis:
        w = [0.0] * size
        for i in range(len(ids)):
            w[3 * i:3 * i + 3] = v[3 * at[i]:3 * at[i] + 3]
        out.append(w)
    return out


def free_motions(pos, ids, conditions):
    """(the number of free motions beyond the six of a rigid body, [the nodes that move on their own, most first])."""
    basis = free_basis(ids, conditions)
    if len(basis) <= 6:
        return 0, []
    size = 3 * len(ids)                         # the rigid body's motions taken out of the free ones
    c = [sum(pos[n][i] for n in ids) / len(ids) for i in range(3)]
    rigid = [[1.0 if j % 3 == d else 0.0 for j in range(size)] for d in range(3)]
    for d in range(3):
        v = [0.0] * size
        a, b = (d + 1) % 3, (d + 2) % 3
        for i, n in enumerate(ids):
            v[3 * i + a] = -(pos[n][b] - c[b])
            v[3 * i + b] = pos[n][a] - c[a]
        rigid.append(v)
    ortho, share = [], [0.0] * len(ids)
    for k, v in enumerate(rigid + basis):
        for u in ortho:
            p = sum(map(float.__mul__, v, u))
            v = [x - p * y for x, y in zip(v, u)]
        n = math.sqrt(sum(map(float.__mul__, v, v)))
        if n <= 1e-6:
            continue
        v = [x / n for x in v]
        ortho.append(v)
        if k >= len(rigid):
            for i in range(len(ids)):
                share[i] += v[3 * i] ** 2 + v[3 * i + 1] ** 2 + v[3 * i + 2] ** 2
    movers = sorted(range(len(ids)), key=lambda i: -share[i])
    return len(basis) - 6, [ids[i] for i in movers if share[i] > 1e-3]


def complete(pos, ids, conditions, candidates):
    """The pairs of `candidates` (in their order: the first are preferred) to add as beams so that nodes `ids` have no
    free motion but the rigid body's, each one only when it stops some motion."""
    basis = free_basis(ids, conditions)
    ix = {n: i for i, n in enumerate(ids)}
    added = []
    for a, b in candidates:
        if len(basis) <= 6:
            break
        row = along(pos, a, b)
        if not row:
            continue
        p = [0.0] * len(basis)
        for n, v in row:
            i = 3 * ix[n]
            for k, x in enumerate(basis):
                p[k] += x[i] * v[0] + x[i + 1] * v[1] + x[i + 2] * v[2]
        norm = math.sqrt(sum(x * x for x in p))
        if norm < ADDS:
            continue
        added.append((a, b))
        h = [x / norm for x in p]                       # a reflection taking h to the first axis: that one motion goes
        h[0] += 1.0 if h[0] >= 0 else -1.0
        hh = sum(x * x for x in h)
        s = [0.0] * len(basis[0])
        for f, x in zip(h, basis):
            if f:
                s = [a_ + f * b_ for a_, b_ in zip(s, x)]
        basis = [[a_ - 2 * h[k] / hh * b_ for a_, b_ in zip(basis[k], s)] for k in range(1, len(basis))]
    return added


# ---------------------------------------------------------------- the truss

def _direction(pos, a, b):
    d = [pos[b][i] - pos[a][i] for i in range(3)]
    n = math.sqrt(sum(x * x for x in d)) or 1.0
    return [x / n for x in d]


class _Links:
    def __init__(self, pos, pairs, allow=None):
        self.pos, self.near, self.added, self.allow = pos, {}, [], allow
        for a, b in pairs:
            self.near.setdefault(a, set()).add(b)
            self.near.setdefault(b, set()).add(a)

    def add(self, a, b):
        self.near.setdefault(a, set()).add(b)
        self.near.setdefault(b, set()).add(a)
        self.added.append((a, b))

    def rank(self, n, among=None):
        return structure._rank([_direction(self.pos, n, m) for m in sorted(self.near.get(n, ())) if among is None or m in among])

    def hold(self, n, targets, among=None, want=NEIGHBOURS):
        """New beams from n to the nearest of `targets` until it has `want` neighbours (of `among`) in three directions."""
        def count():
            return sum(1 for m in sorted(self.near.get(n, ())) if among is None or m in among)
        ordered = sorted((t for t in targets if t != n and t not in self.near.get(n, ())
                          and math.dist(self.pos[n], self.pos[t]) >= MIN_BEAM and (self.allow is None or self.allow(n, t))), key=lambda t: math.dist(self.pos[n], self.pos[t]))
        for t in ordered:
            r = self.rank(n, among)
            if count() >= want and r == 3:
                return
            if math.dist(self.pos[n], self.pos[t]) > REACH and count() >= 2:
                return
            raises = structure._rank([_direction(self.pos, n, m) for m in sorted(self.near.get(n, ())) if among is None or m in among]
                                     + [_direction(self.pos, n, t)]) > r
            if raises or (r == 3 and count() < want):
                self.add(n, t)
            elif count() < want - (3 - r) and count() < MOST:
                self.add(n, t)


def _pairs(pos, a, b=None):
    """Candidate beams, shortest first: within a, or from a to b."""
    if b is None:
        out = [(x, y) for i, x in enumerate(a) for y in a[i + 1:]]
    else:
        out = [(x, y) for x in a for y in b if x != y]
    out = [(x, y) for x, y in out if math.dist(pos[x], pos[y]) >= MIN_BEAM]
    return sorted(out, key=lambda p: math.dist(pos[p[0]], pos[p[1]]))


def join(pos, groups, cabin, beams, welds=(), allow=None):
    """The new beams [(a, b)] of a chassis. pos {id: [x, y, z]}; groups: each module's anchor ids; cabin: the frame's
    ids; beams: the pairs that hold already; welds: welded pairs; allow: a test (a, b) a new beam has to pass."""
    links = _Links(pos, beams, allow)
    have = {frozenset(p) for p in beams}

    def conditions(ids):
        inside = set(ids)
        pairs = sorted(have, key=sorted) + [frozenset(p) for p in links.added]
        out = [along(pos, *sorted(p)) for p in pairs if len(p) == 2 and p <= inside]
        for a, b in welds:
            if a in inside and b in inside:
                out += welded(pos, a, b)
        return out

    def fresh(cands):
        return [(a, b) for a, b in cands if b not in links.near.get(a, ()) and (allow is None or allow(a, b))]
    for g in list(groups) + [cabin]:                                # each group one rigid body
        if len(g) >= 3:
            for a, b in complete(pos, list(g), conditions(g), fresh(_pairs(pos, list(g)))):
                links.add(a, b)
    for g in groups:                                                # each group to the cabin
        if not cabin:
            break
        face = sorted(g, key=lambda n: min(math.dist(pos[n], pos[m]) for m in cabin))[:INTERFACE]
        for n in face:
            links.hold(n, cabin, among=set(cabin))
    chassis = list(dict.fromkeys([n for g in groups for n in g] + list(cabin)))
    for n in chassis:                                               # every node on three neighbours, not in a plane
        links.hold(n, chassis, among=set(chassis))
    if len(chassis) >= 3:                                           # and the whole one rigid body
        for a, b in complete(pos, chassis, conditions(chassis), fresh(_pairs(pos, chassis))):
            links.add(a, b)
    return links.added


def mount(pos, ids, targets, beams, allow=None):
    """The new beams [(a, b)] that hold each of a block's nodes `ids` on three of `targets` in three directions."""
    links = _Links(pos, beams, allow)
    among = set(targets)
    for n in ids:
        links.hold(n, targets, among=among)
    return links.added
