"""The car's mass as the game counts it (nodes, and the nodes it builds for every rim and tyre), and the share of a
total among the nodes that may change, for a centre of mass and as near as may be the moments of inertia.

Pure Python. BeamNG axes: x left, y back (the front axle at y = 0), z up.
"""

PULL = 0.02            # how much a node's weight holds to its first one, against the inertia
ROUNDS = 800


def wheel_mass(*parts):
    """kg of one wheel from its parts' pressureWheels properties (the rim's, then the tyre's), as the game builds it:
    two tyre nodes and two hub nodes a ray."""
    p = {}
    for part in parts:
        for row in (part or {}).get("pressureWheels") or []:
            if isinstance(row, dict):
                p.update(row)

    def num(key, default=0.0):
        v = p.get(key)
        return float(v) if isinstance(v, (int, float)) else default
    rays = num("numRays", 16)
    tyre = num("nodeWeight") if p.get("hasTire", True) is not False else 0.0
    hub = num("hubNodeWeight", 25.0)
    if isinstance(p.get("tireWeight"), (int, float)) and tyre:
        tyre = p["tireWeight"] / (2 * rays)
    if isinstance(p.get("hubWeight"), (int, float)):
        hub = p["hubWeight"] / (2 * rays)
    gain = num("hubWeightGainRatio")
    if gain:
        tyre *= 1 - gain
        hub += tyre * gain
    return 2 * rays * (tyre + hub)


def totals(points):
    """(mass, [x, y, z] of the centre, {"Ixx", "Iyy", "Izz"}) of point masses [(position, kg)]. Ixx is roll (about the
    length), Iyy pitch, Izz yaw, in the SVJ's sense."""
    m = sum(k for _, k in points)
    c = [sum(p[i] * k for p, k in points) / m for i in range(3)]
    d = [[(p[i] - c[i]) ** 2 for i in range(3)] + [k] for p, k in points]
    return m, c, {"Ixx": sum(k * (x + z) for x, _, z, k in d), "Iyy": sum(k * (y + z) for _, y, z, k in d),
                  "Izz": sum(k * (x + y) for x, y, _, k in d)}


def _project(g, floor, ys, total, moment):
    """The point nearest g with every weight at least its floor, the total and the moment about y = 0 as asked (with the
    floors in force where they do not allow it)."""
    free = list(range(len(g)))
    out = list(floor)
    while free:
        n = len(free)
        sy = sum(ys[i] for i in free)
        syy = sum(ys[i] ** 2 for i in free)
        held = [i for i in range(len(g)) if i not in set(free)]
        r1 = sum(g[i] for i in free) - (total - sum(floor[i] for i in held))
        r2 = sum(g[i] * ys[i] for i in free) - (moment - sum(floor[i] * ys[i] for i in held))
        det = n * syy - sy * sy
        if det > 1e-9:
            a, b = (r1 * syy - r2 * sy) / det, (n * r2 - sy * r1) / det
        else:
            a, b = r1 / n, 0.0
        low = [i for i in free if g[i] - a - b * ys[i] < floor[i]]
        if not low:
            for i in free:
                out[i] = g[i] - a - b * ys[i]
            break
        gone = set(low)
        free = [i for i in free if i not in gone]
    return out


def share(free, fixed, floor, total, cg_y, inertia=None, cg_z=None):
    """{node: kg} for the nodes `free` = {node: (position, first kg)}: with `fixed` [(position, kg)] they make `total`
    kg with the centre of mass at y = cg_y, no node under floor[node], and come as near `inertia` {"Ixx", ...} as they
    can while holding to their first weights; with cg_z the centre's height too is aimed at. A total over the first
    weights' is added to every free node alike (a share by weight would pile it on the heaviest)."""
    ids = sorted(free)
    pos = [free[n][0] for n in ids]
    low = [floor[n] for n in ids]
    ys = [p[1] for p in pos]
    spare = total - sum(k for _, k in fixed)
    moment = total * cg_y - sum(p[1] * k for p, k in fixed)
    first = [free[n][1] for n in ids]
    scale = spare / sum(first)
    more = (spare - sum(first)) / len(first)
    prior = _project([k + more for k in first] if more > 0 else [k * scale for k in first], low, ys, spare, moment)
    if not inertia and cg_z is None:
        return dict(zip(ids, prior))
    zc = cg_z if cg_z is not None else (sum(p[2] * k for p, k in zip(pos, prior)) + sum(p[2] * k for p, k in fixed)) / total
    inertia = inertia or {}

    def arms(p):
        x, y, z = p[0] ** 2, (p[1] - cg_y) ** 2, (p[2] - zc) ** 2
        return {"Ixx": x + z, "Iyy": y + z, "Izz": x + y}
    keys = [k for k in ("Ixx", "Iyy", "Izz") if inertia.get(k)]
    cols = [[arms(p)[k] / inertia[k] for p in pos] for k in keys]
    rest = [sum(arms(p)[k] * w for p, w in fixed) / inertia[k] - 1.0 for k in keys]
    if cg_z is not None:                                    # the height, as one more thing to come near (5 mm is 1)
        unit = total * 0.02
        cols.append([p[2] / unit for p in pos])
        rest.append((sum(p[2] * w for p, w in fixed) - total * cg_z) / unit)
    step = 0.5 / (sum(sum(c * c for c in col) for col in cols) + PULL / 100.0)
    m, look, t = list(prior), list(prior), 1.0
    for _ in range(ROUNDS):                                 # accelerated projected gradient
        err = [r + sum(c * w for c, w in zip(col, look)) for col, r in zip(cols, rest)]
        grad = [2 * sum(e * col[i] for e, col in zip(err, cols)) + 2 * PULL * (look[i] - prior[i]) / 100.0
                for i in range(len(ids))]
        new = _project([w - step * g for w, g in zip(look, grad)], low, ys, spare, moment)
        nt = (1 + (1 + 4 * t * t) ** 0.5) / 2
        look = [a + (t - 1) / nt * (a - b) for a, b in zip(new, m)]
        m, t = new, nt
    return dict(zip(ids, m))
