"""A donor suspension module put on the SVJ's own points: its pivots, hub joints, spring mounts and steering rack.

Pure Python, standard library only (runs in Pyodide). Used by scratch.build for a suspension_donor axle with
"svj_points": true. The donor keeps its beams' stiffness and damping; what moves are its nodes:

  links        the module's arms and rods (hub node to a node that is not the hub's) are paired with the SVJ's by the
               least summed distance of both ends from the wheel centre, and both ends put on the SVJ's points
  springs      the spring unit's mounts go to the SVJ's spring mounts; rate, damping and preload are the SVJ's, taken
               through the motion ratios measured on the new geometry
  rack         the rail ends go to the tie rods' inner points; the steering hydros' factor gives the SVJ's rack travel
  limiters     bounds keep the donor's wheel travel; one-way (support) beams keep their gap and stay unloaded at rest

apply() changes a copy of the extracted module: it first moves it to the SVJ's wheel centres (where susp_donor.place
would put it, which then moves nothing), then moves the nodes. set_units(), set_preload() and check() work on the built car.
"""

import copy
import itertools
import math
import re

from . import dampers, kinematics, susp_donor, svj as svjmod, values

NEAR = 0.06            # m: an unmapped node this close to a mapped one it has a beam with is moved away
HELPER_ARM = 0.02      # m: a torsion bar with an arm or an axis shorter than this is degenerate
PARALLEL = 10.0        # degrees: or an arm this close to the axis
STEP = 0.005           # m of wheel travel each way for the slopes
FOOT_APART = 0.05        # m: a strut's foot this far from the lower ball joint needs a node of its own
TRAVEL = 0.06          # m of wheel travel each way that should be free of the limiters
TOL = 0.001            # m: a mapped node this far from its SVJ point is an error
RACK_AGREE = 0.15      # a reading of steering.rack_travel within this of the geometry's is taken
FLAT = 0.02            # |d length / d wheel travel| under this: a limiter's allowance is kept in metres


def _sub(a, b):
    return [a[0] - b[0], a[1] - b[1], a[2] - b[2]]


def _add(a, b, s=1.0):
    return [a[0] + s * b[0], a[1] + s * b[1], a[2] + s * b[2]]


def _dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _cross(a, b):
    return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]


def _unit(a):
    n = math.sqrt(_dot(a, a))
    return [x / n for x in a] if n > 1e-12 else [0.0, 0.0, 0.0]


def _kind(props):
    return str(props.get("beamType", "")).replace("|", "").strip() or "NORMAL"


def _num(v, default=0.0):
    return float(v) if isinstance(v, (int, float)) and not isinstance(v, bool) else default


def _spring_unit(props):
    k = _num(props.get("beamSpring"))
    return "precompressionRange" in props and 0 < k < values.STRUCTURE_K


def _damper_unit(props):
    return _kind(props) == "BOUNDED" and "beamDampRebound" in props and _num(props.get("beamDamp")) > 0


def _rigid(props):
    """A beam that sets the kinematics: it has stiffness, is no spring or damper unit and no one-way beam."""
    return _num(props.get("beamSpring")) > 0 and _kind(props) != "SUPPORT" and not _spring_unit(props) and not _damper_unit(props)


# ---------------------------------------------------------------- the linear (stepped) kinematics of a module

def _angle(p, i1, i2, i3, i4):
    F, G, H = _sub(p[i1], p[i2]), _sub(p[i2], p[i3]), _sub(p[i4], p[i3])
    A, B = _cross(F, G), _cross(H, G)
    g = math.sqrt(_dot(G, G))
    return math.atan2(_dot(_cross(B, A), G) / g if g else 0.0, _dot(A, B))


def _bar_rows(p, i1, i2, i3, i4):
    """The gradient of a torsion bar's angle (Blondel and Karplus), or None when its lines are flat."""
    F, G, H = _sub(p[i1], p[i2]), _sub(p[i2], p[i3]), _sub(p[i4], p[i3])
    A, B = _cross(F, G), _cross(H, G)
    a2, b2, g = _dot(A, A), _dot(B, B), math.sqrt(_dot(G, G))
    if a2 < 1e-10 or b2 < 1e-10 or g < 1e-6:
        return None
    g1 = [-g / a2 * x for x in A]
    g4 = [g / b2 * x for x in B]
    s, t = _dot(F, G) / (a2 * g), _dot(H, G) / (b2 * g)
    g2 = [-g1[i] + s * A[i] - t * B[i] for i in range(3)]
    g3 = [-g4[i] - s * A[i] + t * B[i] for i in range(3)]
    return [(i1, g1), (i2, g2), (i3, g3), (i4, g4)]


class Kinematics:
    """A module's motion with its body nodes held: the positions of least beam energy for given wheel heights.

    pos {id: xyz}; free: the ids that move; beams [(a, b, props)] (only those that set the kinematics are used);
    slides [(node, rail end, rail end, k)]; bars [(i1, i2, i3, i4, k)]; wheels {corner: (outer, inner)}."""

    def __init__(self, pos, free, beams, slides, bars, wheels):
        self.pos = {n: list(v) for n, v in pos.items()}
        self.free = [n for n in free if n in self.pos]
        self.ix = {n: i for i, n in enumerate(self.free)}
        self.beams = [(a, b, _num(v.get("beamSpring")), math.dist(pos[a], pos[b])) for a, b, v in beams
                      if _rigid(v) and a in pos and b in pos and (a in self.ix or b in self.ix) and math.dist(pos[a], pos[b]) > 1e-6]
        self.kmax = max([k for _, _, k, _ in self.beams] or [1e6])
        self.wheels = wheels
        for o, i in wheels.values():                        # the rim's own axle
            self.beams.append((o, i, self.kmax, math.dist(pos[o], pos[i])))
        self.slides = []
        for n, a, b, k in slides:
            if n in pos and a in pos and b in pos:
                d = _sub(pos[b], pos[a])
                t = _dot(_sub(pos[n], pos[a]), d) / (_dot(d, d) or 1.0)
                self.slides.append((n, a, b, t, _num(k) or self.kmax))
        self.bars = [(i1, i2, i3, i4, _num(k), _angle(pos, i1, i2, i3, i4)) for i1, i2, i3, i4, k in bars
                     if all(x in pos for x in (i1, i2, i3, i4)) and _num(k) > 0]

    def solve(self, heights, lengths=None, start=None, steps=8):
        """Positions with each wheel centre moved up heights[corner] metres. lengths: {beam number: length} in place
        of the built ones (a steering hydro)."""
        p = {n: list(v) for n, v in (start or self.pos).items()}
        big = self.kmax * 100.0
        n3 = 3 * len(self.free)
        for _ in range(steps):
            A = [[0.0] * n3 for _ in range(n3)]
            f = [0.0] * n3

            def put(rows, k, err):
                ent = [(3 * self.ix[n] + d, v[d]) for n, v in rows if n in self.ix for d in range(3) if v[d]]
                for i, x in ent:
                    f[i] -= k * x * err
                    for j, y in ent:
                        A[i][j] += k * x * y
            for i, (a, b, k, L) in enumerate(self.beams):
                d = _sub(p[a], p[b])
                n = math.sqrt(_dot(d, d))
                u = [x / n for x in d]
                put([(a, u), (b, [-x for x in u])], k, n - (lengths or {}).get(i, L))
            for node, a, b, t, k in self.slides:
                line = _sub(p[b], p[a])
                u = _unit(line)
                off = _sub(p[node], _add(p[a], line, t))
                off = _add(off, u, -_dot(off, u))
                e1 = _unit(_cross(u, [1.0, 0.0, 0.0] if abs(u[0]) < 0.9 else [0.0, 1.0, 0.0]))
                for e in (e1, _cross(u, e1)):
                    s = max(0.0, min(1.0, _dot(_sub(p[node], p[a]), u) / math.sqrt(_dot(line, line))))
                    put([(node, e), (a, [-(1 - s) * x for x in e]), (b, [-s * x for x in e])], k, _dot(off, e))
            for i1, i2, i3, i4, k, a0 in self.bars:
                rows = _bar_rows(p, i1, i2, i3, i4)
                if rows:
                    err = (_angle(p, i1, i2, i3, i4) - a0 + math.pi) % (2 * math.pi) - math.pi
                    put(rows, k, err)
            for c, (o, i) in self.wheels.items():
                z = (p[o][2] + p[i][2]) / 2 - (self.pos[o][2] + self.pos[i][2]) / 2
                up = [0.0, 0.0, 0.5]
                put([(o, up), (i, up)], big, z - heights.get(c, 0.0))
            for i in range(n3):
                A[i][i] += self.kmax * 1e-7
            x = kinematics._solve(A, f)
            for n, i in self.ix.items():
                for d in range(3):
                    p[n][d] += x[3 * i + d]
            if max((abs(v) for v in x), default=0.0) < 1e-7:
                break
        return p

    def slopes(self):
        """(positions with the wheels STEP down, and STEP up)."""
        return (self.solve({c: -STEP for c in self.wheels}), self.solve({c: STEP for c in self.wheels}))

    def at(self, h):
        """Positions with every wheel moved h metres, walked there in steps of 10 mm."""
        p, n = None, max(1, int(math.ceil(abs(h) / 0.01)))
        for i in range(1, n + 1):
            p = self.solve({c: h * i / n for c in self.wheels}, start=p)
        return p


def camber_toe(pos, outer, inner):
    """(camber, toe) of a wheel in degrees, as suspension.py signs them: camber negative with the top in, toe positive
    toe-in."""
    a = _sub(pos[outer], pos[inner])
    return (-math.degrees(math.atan2(a[2], math.hypot(a[0], a[1]))), -math.degrees(math.atan2(a[1], abs(a[0]))))


def _dl(lo, hi, a, b):
    """d length / d wheel travel of the line a-b (positive: longer as the wheel goes up)."""
    return (math.dist(hi[a], hi[b]) - math.dist(lo[a], lo[b])) / (2 * STEP)


def _module_model(data, pos, extra_free=()):
    """The Kinematics of an extracted module at positions pos {donor id: xyz}."""
    rim = {n for w in data["wheels"].values() for n in (w["node1"], w["node2"])}
    free = [n for n in data["nodes"] if n not in rim] + sorted(rim) + list(extra_free)
    beams = data["beams"] + data["anchor_beams"] + [[a, b, v] for a, b, v in data["hydros"]]
    slides = []
    for r in data["slides"]:
        links = (data["rails"].get(r.get("railName")) or {}).get("links:") or []
        if len(links) >= 2:
            slides.append((r.get("id"), links[0], links[-1], r.get("spring")))
    bars = [(t[0], t[1], t[2], t[3], t[4].get("spring")) for t in data["torsion"]]
    wheels = {c: (w["node1"], w["node2"]) for c, w in data["wheels"].items()}
    return Kinematics(pos, free, beams, slides, bars, wheels)


# ---------------------------------------------------------------- the SVJ's side

def corner_points(svj, corner):
    """An SVJ corner relative to its wheel centre, BeamNG axes: {"points": {name: xyz}, "links": [(link, inner point
    name, outer point name)], "lower": spring's lower mount, "upper": its upper one, "wheel": the wheel centre}."""
    c = (svj.get("suspension") or {}).get(corner) or {}
    topo = c.get("topology") or {}
    hps = (topo.get("upright") or {}).get("hardpoints") or {}
    if "wheel_center" not in hps:
        raise ValueError(f"svj_points: the SVJ's {corner} has no wheel_center hardpoint")
    wc = svjmod.from_sae(hps["wheel_center"])

    def rel(p):
        return _sub(svjmod.from_sae(p), wc)
    pts = {k: rel(v) for k, v in hps.items() if isinstance(v, list) and len(v) == 3}
    links, strut = [], None
    for link in topo.get("links") or []:
        name = str(link.get("name", "link"))
        ins = [p for p in link.get("inboard_points") or [] if isinstance(p, list) and len(p) == 3]
        ref = str(link.get("outboard_ref") or "").split(".")[-1]
        for i, p in enumerate(ins):
            pts[f"{name}.{i}"] = rel(p)
        if link.get("type") == "strut" or re.fullmatch(r"(macpherson_)?strut", name):
            strut = (f"{name}.0", ref) if ins and ref in pts else None
            continue
        if re.search(r"push|pull|rocker|anti_roll|arb|sway", name):
            continue
        if not ins or ref not in pts:
            raise ValueError(f"svj_points: {corner}'s link {name} has no inboard point or outboard hardpoint")
        links += [(name, f"{name}.{i}", ref) for i in range(min(2, len(ins)))]     # further points carry springs or bars
    out = {"points": pts, "links": links, "wheel": wc, "lower": None, "upper": None}
    sp = c.get("spring") or {}
    for key, mount, hard in (("upper", "inboard_mount", strut and strut[0]), ("lower", "outboard_mount", strut and strut[1])):
        if isinstance(sp.get(mount), list) and len(sp[mount]) == 3:
            out[key] = rel(sp[mount])
        elif hard:
            out[key] = pts[hard]
    return out


def rack_travel(svj, sp):
    """(rack travel each way in m, note): steering.rack_travel read as lock to lock or as each way, whichever the
    geometry of this corner (sp: corner_points) agrees with for steering.max_steer_angle; else the geometry's."""
    st = svj.get("steering") or {}
    given, angle = st.get("rack_travel"), st.get("max_steer_angle")
    if not isinstance(angle, (int, float)) or angle <= 0:
        if isinstance(given, (int, float)) and given > 0:
            return given / 2, "rack travel: half of steering.rack_travel (no max_steer_angle to check it against)"
        raise ValueError("svj_points: the SVJ's steering has neither rack_travel nor max_steer_angle")
    pts = sp["points"]
    tie = next(((i, o) for n, i, o in sp["links"] if re.search(r"tie|steer|toe", n)), None)
    top, bottom = pts.get("upper_ball_joint") or sp.get("upper"), pts.get("lower_ball_joint")    # (a strut: its top)
    if not tie or not top or not bottom:
        raise ValueError("svj_points: the steered corner needs a tie rod, a lower ball joint and an upper one or a strut top")
    inner, end = pts[tie[0]], pts[tie[1]]
    axis, length = _unit(_sub(top, bottom)), math.dist(inner, end)
    need = []
    for th in (angle, -angle):
        r = _sub(end, bottom)
        c, s = math.cos(th), math.sin(th)
        k = _dot(axis, r)
        x = _cross(axis, r)
        t = [bottom[i] + r[i] * c + x[i] * s + axis[i] * k * (1 - c) for i in range(3)]
        h = length ** 2 - (t[1] - inner[1]) ** 2 - (t[2] - inner[2]) ** 2
        if h < 0:
            raise ValueError("svj_points: the tie rod cannot reach the steering arm at max_steer_angle")
        sign = 1.0 if t[0] - inner[0] >= 0 else -1.0
        need.append(abs(t[0] - sign * math.sqrt(h) - inner[0]))
    geo = sum(need) / 2
    text = f"the geometry needs {need[0] * 1000:.1f} / {need[1] * 1000:.1f} mm of rack each way for {math.degrees(angle):.1f} deg"
    if isinstance(given, (int, float)) and given > 0:
        for each, how in ((given / 2, "lock to lock"), (given, "each way")):
            if abs(each - geo) <= RACK_AGREE * geo:
                return each, f"steering: rack_travel {given} m read as {how} ({each * 1000:.1f} mm each way); {text}"
    return geo, f"steering: rack_travel {given} matches neither reading within {RACK_AGREE:.0%}; {text}, which is used"


# ---------------------------------------------------------------- matching

def find_links(data, positions):
    """[(outer hub node, inner node)] of one side's links, and the helper nodes. positions: {id: xyz}."""
    rim = {n for w in data["wheels"].values() for n in (w["node1"], w["node2"])}
    ties = {}
    for a, b, v in data["beams"] + data["anchor_beams"]:
        if _kind(v) == "NORMAL" and _num(v.get("beamSpring")) > 0 and not _spring_unit(v):
            ties.setdefault(a, set()).add(b)
            ties.setdefault(b, set()).add(a)
    hub = {n for r in rim for n in ties.get(r, ()) if n not in rim}
    slid = {r.get("id") for r in data["slides"]}
    cand = {(o, i) for o in hub for i in ties.get(o, ()) if i not in hub and i not in rim and i not in slid and i in positions
            and (ties[i] - hub - rim or len(ties[i] & hub) < 2)}   # tied to the hub alone by several beams: the hub's own node
    helpers = set()
    for h in data["nodes"]:
        if h in hub or h in rim:
            continue
        for o in ties.get(h, set()) & hub:
            if sum(1 for n in ties[h] if n != o and (o, n) in cand) >= 2:
                helpers.add(h)
    return sorted((o, i) for o, i in cand if i not in helpers), helpers, hub


def match(links, positions, centre, sp):
    """Pair donor links [(outer, inner)] with the SVJ's by the least summed distance of both ends from the wheel
    centre. A donor node takes one point only. Returns [((outer, inner), (link, inner name, outer name))]."""
    theirs = sp["links"]
    if len(links) != len(theirs):
        raise ValueError(f"svj_points: the donor's corner has {len(links)} links ({', '.join(f'{o}-{i}' for o, i in links)}), "
                         f"the SVJ's {len(theirs)} ({', '.join(i for _, i, _ in theirs)})")
    if len(links) > 8:
        raise ValueError("svj_points: more than eight links at a corner")
    pts = sp["points"]
    cost = [[math.dist(_sub(positions[o], centre), pts[to]) + math.dist(_sub(positions[i], centre), pts[ti])
             for _, ti, to in theirs] for o, i in links]
    best = None
    for perm in itertools.permutations(range(len(theirs))):
        total = sum(cost[d][s] for d, s in enumerate(perm))
        if best is not None and total >= best[0]:
            continue
        at, ok = {}, True
        for d, s in enumerate(perm):
            for node, point in zip(links[d], (theirs[s][2], theirs[s][1])):
                if node in at and math.dist(at[node], pts[point]) > TOL:
                    ok = False
                at[node] = pts[point]
        if ok:
            best = (total, perm)
    if best is None:
        raise ValueError("svj_points: the donor's links cannot be paired with the SVJ's (one node would need two points)")
    return [(links[d], theirs[s]) for d, s in enumerate(best[1])]


# ---------------------------------------------------------------- moving the module

def _unit_ends(data, positions):
    """({"spring": (lower, upper), ...}, per corner side) from the unit beams: an end that slides on a rail is taken
    as the rail's far end."""
    rails = {}
    for r in data["slides"]:
        links = (data["rails"].get(r.get("railName")) or {}).get("links:") or []
        if len(links) >= 2:
            rails[r.get("id")] = (links[0], links[-1])
    out = []
    for n, (a, b, v) in enumerate(data["beams"]):
        if not _spring_unit(v):
            continue
        ends = [a, b]
        for i, e in enumerate(ends):
            if e in rails:
                other = ends[1 - i]
                ends[i] = max(rails[e], key=lambda x: math.dist(positions[x], positions[other]))
        lower, upper = sorted(ends, key=lambda x: positions[x][2])
        out.append((n, lower, upper))
    return out


def _strut_feet(d, every, svj, notes):
    """A donor's strut may slide on the line from the lower ball joint to its top, where the SVJ's runs from the top to the
    strut_lower point beside it: there the hub is given a node of its own for the strut's foot (braced to the hub and rim
    nodes as the ball joint's node is, with the same beams), and the rail and the units end on it."""
    _, _, hub = find_links(d, every)
    rim = {n for w in d["wheels"].values() for n in (w["node1"], w["node2"])}
    linked = {o for o, _ in find_links(d, every)[0]}
    units = _unit_ends(d, every)
    for c, w in sorted(d["wheels"].items()):
        sp = corner_points(svj, c)
        joint, foot = sp["points"].get("lower_ball_joint"), sp["lower"]
        if not joint or not foot or "upper_ball_joint" in sp["points"] or math.dist(joint, foot) < FOOT_APART:
            continue
        side = 1.0 if w["centre"][0] >= 0 else -1.0
        for _, lower, upper in units:
            if every[upper][0] * side <= 0 or lower not in linked:
                continue
            rails = [r for r in d["rails"].values() if {lower, upper} <= set(r.get("links:") or [])]
            if not rails:
                continue
            new = "bfstrut" + c.lower()
            d["nodes"][new] = {"pos": list(every[lower]), "kg": d["nodes"][lower]["kg"], "props": dict(d["nodes"][lower]["props"])}
            every[new] = list(every[lower])
            braces = [[new, b if a == lower else a, dict(v)] for a, b, v in d["beams"]
                      if lower in (a, b) and (b if a == lower else a) in (hub | rim) and _kind(v) == "NORMAL"
                      and _num(v.get("beamSpring")) > 0 and not _spring_unit(v)]
            if len(braces) < 3:
                raise ValueError(f"svj_points: {c}'s strut foot cannot be braced to the hub ({len(braces)} beams to copy)")
            for row in d["beams"]:
                if {row[0], row[1]} == {lower, upper}:
                    row[0 if row[0] == lower else 1] = new
            d["beams"] += braces
            for r in rails:
                r["links:"] = [new if x == lower else x for x in r["links:"]]
            notes.append(f"{c}: the SVJ's strut foot is {math.dist(joint, foot) * 1000:.0f} mm from the lower ball joint: a hub "
                         f"node of its own ({new}) takes the strut's rail and units from {lower}")


def _to_wheels(d, centres):
    """The module moved to the new wheel centres first, as susp_donor.place moves it (each side by its wheel's offset,
    the centre line by the mean), so everything here is measured on the car's own lengths, across the sides too."""
    off = {c: _sub(centres[c], d["wheels"][c]["centre"]) for c in d["wheels"]}
    mean = [sum(o[i] for o in off.values()) / len(off) for i in range(3)]
    side = {}
    for c, w in d["wheels"].items():
        side[1 if w["centre"][0] > 0 else -1] = off[c]

    def moved(p):
        return _add(p, side.get(susp_donor._side(p[0]), mean))
    for t in ("nodes", "anchors"):
        for v in d[t].values():
            v["pos"] = moved(v["pos"])
    for c, w in d["wheels"].items():
        for key in ("pos1", "pos2"):
            if key in w:
                w[key] = _add(w[key], off[c])
        w["centre"] = list(centres[c])


def _crossed_ties(d, links, pairing, corners, sps, target, notes):
    """An SVJ whose tie rods cross the centre line (each one's inner joint on the other wheel's side): the rack's ends stay
    on their own sides, with their housing and hydros, and each tie rod goes to the end on the side its inner joint is
    on. The rack moves as one body, so the steering is the same. Changes d's beams, links and pairing in place."""
    ends = {n for v in d["rails"].values() if {x for a, b, _ in d["hydros"] for x in (a, b)} & set(v.get("links:") or [])
            for n in v.get("links:") or []}
    ties = {}
    for s, c in corners.items():
        for k, ((o, i), (_, ti, _)) in enumerate(pairing[c]):
            if i in ends:
                ties[s] = (k, o, i, ti)
    if set(ties) != {"L", "R"}:
        return
    (kl, ol, il, tl), (kr, or_, ir, tr) = ties["L"], ties["R"]
    xl = target(corners["L"], sps[corners["L"]]["points"][tl])[0]
    xr = target(corners["R"], sps[corners["R"]]["points"][tr])[0]
    if xl >= xr or il == ir:
        return
    swap = {frozenset((ol, il)): (ol, ir), frozenset((or_, ir)): (or_, il)}
    for t in ("beams", "anchor_beams"):
        for row in d[t]:
            to = swap.get(frozenset(row[:2]))
            if to:
                row[0], row[1] = to
    links[:] = [swap.get(frozenset(x), x) for x in links]
    for s, k, o, other in (("L", kl, ol, ir), ("R", kr, or_, il)):
        pairing[corners[s]][k] = ((o, other), pairing[corners[s]][k][1])
    notes.append(f"the SVJ's tie rods cross the centre line ({abs(xl - xr):.3f} m past each other): each goes to the rack "
                 "end on its joint's side")


def apply(data, svj, axle_name):
    """A copy of an extracted module with its nodes on the SVJ's points. Returns (data, info); info: {"targets":
    {donor id: SVJ point relative to the wheel centre}, "corner_of": {donor id: corner}, "units", "limits", "notes",
    "old": the unmoved kinematics' numbers}."""
    d = copy.deepcopy(data)
    AX = d["axle"]
    notes = [f"{axle_name}: {d['model']}'s module on the SVJ's points"]
    if d["torsion_hydros"]:
        raise ValueError("svj_points: a steering box (torsion hydros) cannot be put on the SVJ's points yet: a rack is needed")
    # non-steering hydros (axle lift) are plain beams here
    steer = []
    for a, b, v in d["hydros"]:
        if str(v.get("inputSource") or "steering").startswith("steering"):
            steer.append([a, b, v])
            continue
        keep = {k: v[k] for k in ("beamSpring", "beamDamp", "beamDeform", "beamStrength") if isinstance(v.get(k), (int, float))}
        d["beams"].append([a, b, dict(keep, beamType="|NORMAL", beamPrecompression=1.0)])
        notes.append(f"hydro {a}-{b} ({v.get('inputSource')}) is a plain beam")
    d["hydros"] = steer

    _to_wheels(d, {c: corner_points(svj, c)["wheel"] for c in d["wheels"]})
    every = {n: v["pos"] for t in ("nodes", "anchors") for n, v in d[t].items()}
    for w in d["wheels"].values():
        for n in (w["node1"], w["node2"]):
            every.setdefault(n, list(w["centre"]))
    rim = {n for w in d["wheels"].values() for n in (w["node1"], w["node2"])}
    for c, w in d["wheels"].items():                          # the rim nodes a part does not define: on the axle line
        half = 0.07 if w["centre"][0] >= 0 else -0.07
        for n, s, key in ((w["node1"], 1, "pos1"), (w["node2"], -1, "pos2")):
            if n not in d["nodes"]:
                every[n] = list(w.get(key) or [w["centre"][0] + s * half, w["centre"][1], w["centre"][2]])
    # beams on nodes the module does not have (place() leaves them out too)
    for t in ("beams", "anchor_beams"):
        keep = [n for n, (a, b, v) in enumerate(d[t]) if a in every and b in every and ("id3:" not in v or v["id3:"] in every)]
        if t == "beams":
            for k in ("springs", "dampers"):
                d[k] = [keep.index(i) for i in d[k] if i in keep]
        d[t] = [d[t][n] for n in keep]
    _strut_feet(d, every, svj, notes)
    old = dict(every)
    old_model = _module_model(d, old, extra_free=[])
    lo0, hi0 = old_model.slopes()

    links, helpers, hub = find_links(d, every)
    corners = {c[1]: c for c in d["wheels"]}                  # "L" / "R" -> corner
    if set(corners) != {"L", "R"}:
        raise ValueError("svj_points: a left and a right wheel are needed")
    sps = {c: corner_points(svj, c) for c in corners.values()}
    sides, pairing, targets, corner_of = {}, {}, {}, {}
    for s, c in corners.items():
        sign = 1 if s == "L" else -1
        mine = [(o, i) for o, i in links if old[o][0] * sign > susp_donor.SIDE]
        pairing[c] = match(mine, old, d["wheels"][c]["centre"], sps[c])
        sides[c] = sign

    def mirrored(a, b):
        return math.dist([-old[a][0], old[a][1], old[a][2]], old[b]) < 0.02
    left, right = corners["L"], corners["R"]
    for (o, i), s in pairing[left]:
        if not any(s[1:] == t[1:] and mirrored(o, p) and mirrored(i, q) for (p, q), t in pairing[right]):
            raise ValueError(f"svj_points: the right side's pairing is not the left's mirrored ({o}-{i})")
    for c, pairs in pairing.items():
        notes.append(f"{c} links: " + ", ".join(f"{o}-{i} = {s[2]} / {s[1]}" for (o, i), s in pairs))

    def target(c, rel):
        return _add(d["wheels"][c]["centre"], rel)

    _crossed_ties(d, links, pairing, corners, sps, target, notes)

    def put(node, c, rel):
        if node in targets and math.dist(targets[node], rel) > TOL:
            raise ValueError(f"svj_points: node {node} would need two SVJ points")
        targets[node], corner_of[node] = list(rel), c

    link_beams = []
    for c, pairs in pairing.items():
        pts = sps[c]["points"]
        for (o, i), (_, ti, to) in pairs:
            put(o, c, pts[to])
            put(i, c, pts[ti])
    # spring mounts
    units = _unit_ends(d, old)
    if len(units) != len(d["wheels"]):
        raise ValueError(f"svj_points: {len(units)} spring units on the module's two corners")
    for _, lower, upper in units:
        c = left if old[upper][0] > 0 else right
        sp = sps[c]
        if not sp["lower"] or not sp["upper"]:
            raise ValueError(f"svj_points: the SVJ's {c} has no spring mounts")
        put(upper, c, sp["upper"])
        if lower not in targets:
            put(lower, c, sp["lower"])
        else:
            notes.append(f"{c}: the spring's lower mount {lower} is a link's joint and stays there")

    new = dict(old)
    for n, rel in targets.items():
        new[n] = target(corner_of[n], rel)

    # rack: the rail ends are tie rod inners (mapped above); the other rack nodes go with their side's end
    rack = set()
    for a, b, _ in d["hydros"]:
        rack |= {a, b}
    rack_rails = {r for r, v in d["rails"].items() if rack & set(v.get("links:") or [])}
    for r in d["slides"]:
        links_ = (d["rails"].get(r.get("railName")) or {}).get("links:") or []
        node = r.get("id")
        if len(links_) < 2 or node not in new or node in targets:
            continue
        a, b = links_[0], links_[-1]
        if r.get("railName") in rack_rails:
            end = min((a, b), key=lambda x: abs(old[x][0] - old[node][0]))
            moved = _add(old[node], _sub(new[end], old[end]))
            line = _sub(new[b], new[a])
            t = _dot(_sub(moved, new[a]), line) / _dot(line, line)
            if not 0 < t < 1:
                raise ValueError(f"svj_points: rack node {node} falls outside the rack")
            new[node] = _add(new[a], line, t)
        else:
            line0 = _sub(old[b], old[a])
            t = _dot(_sub(old[node], old[a]), line0) / _dot(line0, line0)
            new[node] = _add(new[a], _sub(new[b], new[a]), t)
    slid = {r.get("id") for r in d["slides"]}

    # arm helpers: the same coordinates in their arm's frame (two inners, one outer)
    outer_links = {}
    for o, i in links:
        outer_links.setdefault(o, []).append(i)
    ties = {}
    for a, b, v in d["beams"] + d["anchor_beams"]:
        if _kind(v) == "NORMAL" and _num(v.get("beamSpring")) > 0:
            ties.setdefault(a, set()).add(b)
            ties.setdefault(b, set()).add(a)
    for h in sorted(helpers):
        if h in targets or h in slid:
            continue
        arm = next(((o, [i for i in ins if i in ties.get(h, ())]) for o, ins in sorted(outer_links.items())
                    if o in ties.get(h, ()) and len([i for i in ins if i in ties.get(h, ())]) >= 2), None)
        if not arm:
            continue
        o, (i1, i2) = arm[0], arm[1][:2]
        u, v = _sub(old[i2], old[i1]), _sub(old[o], old[i1])
        n = _unit(_cross(u, v))
        r = _sub(old[h], old[i1])
        w = _dot(r, n)
        r = _add(r, n, -w)
        uu, uv, vv = _dot(u, u), _dot(u, v), _dot(v, v)
        det = uu * vv - uv * uv
        a = (vv * _dot(r, u) - uv * _dot(r, v)) / det
        b = (uu * _dot(r, v) - uv * _dot(r, u)) / det
        u1, v1 = _sub(new[i2], new[i1]), _sub(new[o], new[i1])
        new[h] = _add(_add(_add(new[i1], u1, a), v1, b), _unit(_cross(u1, v1)), w)

    # other nodes stay (translated with the wheel), but not on top of a mapped one they are tied to
    for a, b, _ in d["beams"] + d["anchor_beams"]:
        for m, x in ((a, b), (b, a)):
            if m in targets and x in new and x not in targets and x not in rim and x not in slid:
                gap = math.dist(new[m], new[x])
                if gap < NEAR and math.dist(old[m], old[x]) >= NEAR:
                    way = _unit(_sub(new[x], new[m])) if gap > 1e-6 else _unit(_sub(old[x], old[m]))
                    new[x] = _add(new[m], way, NEAR)
                    notes.append(f"{x} was {gap * 1000:.0f} mm from {m}: moved {NEAR * 1000:.0f} mm away from it")

    # merges: two inners on one point; a second outer on one point gives its link to the first
    swap = {}
    inners = sorted({i for _, i in links})
    for n, a in enumerate(inners):
        for b in inners[n + 1:]:
            if a not in swap and b not in swap and math.dist(new[a], new[b]) < TOL:
                swap[b] = a
                for t in ("nodes", "anchors"):
                    if a in d[t]:
                        gone = d["nodes"].get(b) or d["anchors"].get(b)
                        d[t][a]["kg"] += gone["kg"]
                notes.append(f"{b} and {a} are one SVJ point: merged into {a}")
    reroute = {}
    outers = sorted({o for o, _ in links}, key=lambda n: (math.dist(old[n], new[n]), n))
    for n, a in enumerate(outers):
        for b in outers[n + 1:]:
            if a not in reroute and b not in reroute and math.dist(new[a], new[b]) < TOL:
                reroute[b] = a
    for o, i in links:
        link_beams.append(frozenset((swap.get(reroute.get(o, o), reroute.get(o, o)), swap.get(i, i))))
    beams = []
    for t, table in (("beams", d["beams"]), ("anchor_beams", d["anchor_beams"])):
        for n, (a, b, v) in enumerate(table):
            if (a, b) in links or (b, a) in links:
                if a in reroute:
                    a = reroute[a]
                elif b in reroute:
                    b = reroute[b]
            beams.append((t, n, swap.get(a, a), swap.get(b, b), v, a in swap or b in swap))
    best = {}
    for t, n, a, b, v, _ in beams:                              # the stiffest of each pair and type
        key = (frozenset((a, b)), _kind(v))
        if key not in best or _num(v.get("beamSpring")) > best[key][0]:
            best[key] = (_num(v.get("beamSpring")), t, n)
    merged = {(frozenset((a, b)), _kind(v)) for _, _, a, b, v, m in beams if m}
    out, at = {"beams": [], "anchor_beams": []}, {}
    for t, n, a, b, v, _ in beams:
        key = (frozenset((a, b)), _kind(v))
        if a == b or (key in merged and best[key][1:] != (t, n)):
            continue
        at[(t, n)] = len(out[t])
        out[t].append([a, b, v])
    d["beams"], d["anchor_beams"] = out["beams"], out["anchor_beams"]
    for k in ("springs", "dampers"):
        d[k] = [at[("beams", i)] for i in d[k] if ("beams", i) in at]

    # a hub node left without its link by the reroute, close to a joint: into the nearest hub node
    for b, a in sorted(reroute.items()):
        mapped = [n for n in targets if n in hub and n not in reroute]
        near = min(mapped, key=lambda n: math.dist(old[b], new[n]))
        del targets[b], corner_of[b]
        new[b] = old[b]
        if math.dist(new[b], new[near]) < NEAR:
            d["nodes"][near]["kg"] += d["nodes"][b]["kg"]
            swap[b] = near
            notes.append(f"{b}: its link goes to {a}; {NEAR * 1000:.0f} mm from {near}, merged into it")
        else:
            notes.append(f"{b}: its link goes to {a} (one SVJ joint), {b} stays a plain hub node")
    for b in swap:
        for t in ("nodes", "anchors"):
            d[t].pop(b, None)
        targets.pop(b, None)
        corner_of.pop(b, None)

    doubled = _merge_beams(d, swap)
    if doubled:
        notes.append(f"{doubled} beams that a merge of nodes had made double are left out (one stays for each pair)")

    def s_(x):
        return swap.get(x, x)
    for r in d["slides"]:
        r["id"] = s_(r.get("id"))
    for rail in d["rails"].values():
        rail["links:"] = [s_(x) for x in rail.get("links:") or []]
    d["hydros"] = [[s_(a), s_(b), v] for a, b, v in d["hydros"]]
    d["torsion"] = [[s_(x) for x in t[:4]] + [t[4]] for t in d["torsion"]]
    for row in d["wheel_rows"].values():
        for k, v in list(row.items()):
            if isinstance(v, str) and k != "wheelDir":
                row[k] = s_(v)
    for t in ("beams", "anchor_beams"):
        for _, _, v in d[t]:
            if "id3:" in v:
                v["id3:"] = s_(v["id3:"])
    for t in ("nodes", "anchors"):
        for n in d[t]:
            d[t][n]["pos"] = list(new[n])
    for n in list(new):
        if n in swap:
            del new[n]
    link_set = set(link_beams)

    for t in d["torsion"]:                                      # no degenerate hinges
        if not all(x in new for x in t[:4]):
            continue
        axis = _sub(new[t[2]], new[t[1]])
        for end, foot in ((t[0], t[1]), (t[3], t[2])):
            arm = _sub(new[end], new[foot])
            away = math.sqrt(_dot(_cross(arm, _unit(axis)), _cross(arm, _unit(axis))))
            la = math.sqrt(_dot(arm, arm))
            if math.sqrt(_dot(axis, axis)) < HELPER_ARM or away < HELPER_ARM or away < la * math.sin(math.radians(PARALLEL)):
                raise ValueError(f"svj_points: torsion bar {'-'.join(t[:4])} is degenerate on the SVJ's points")

    # preloads of the links (the donor's camber and toe settings) would pull the joints off their points
    reset = []
    for t in ("beams", "anchor_beams"):
        for a, b, v in d[t]:
            L0, L1 = math.dist(old[a], old[b]), math.dist(new[a], new[b])
            pre = _num(v.get("beamPrecompression"), 1.0)
            if _kind(v) == "NORMAL" and frozenset((a, b)) in link_set and pre != 1.0:
                v["beamPrecompression"] = 1.0
                v.pop("beamPrecompressionTime", None)
                reset.append(f"{a}-{b} {pre:g}")
            elif _kind(v) == "SUPPORT" and abs(L1 - L0) > 1e-4:         # the same gap, unloaded at rest
                v["beamPrecompression"] = round(min(1.0, max(0.05, 1 - max(L0 * (1 - pre), 0.0) / L1)), 4) if pre < 1 else 1.0
    if reset:
        notes.append(f"link preloads of the donor set to 1: {', '.join(reset)}")

    model = _module_model(d, new)
    lo, hi = model.slopes()
    info = {"targets": targets, "corner_of": corner_of, "svj": sps, "notes": notes, "helpers": sorted(helpers),
            "new": new, "units": {}, "limits": []}

    # limiters: the donor's wheel travel, on the new lengths
    for t in ("beams", "anchor_beams"):
        for n, (a, b, v) in enumerate(d[t]):
            if _kind(v) != "BOUNDED":
                continue
            L0, L1 = math.dist(old[a], old[b]), math.dist(new[a], new[b])
            s0, s1 = abs(_dl(lo0, hi0, a, b)), abs(_dl(lo, hi, a, b))
            ratio = s1 / s0 if s0 > FLAT and s1 > FLAT else 1.0
            rest = _num(v.get("precompressionRange"), L0 * (_num(v.get("beamPrecompression"), 1.0) - 1.0))
            gaps = {}
            for side, rng, bound, sign in (("long", "longBoundRange", "beamLongBound", 1), ("short", "shortBoundRange", "beamShortBound", -1)):
                if isinstance(v.get(rng), (int, float)):
                    gaps[side] = (rng, v[rng] + sign * rest)
                else:
                    r = _num(v.get(bound), 1.0)
                    if r < 1.0:
                        gaps[side] = (bound, r * (L0 + rest) + sign * rest)
            info["limits"].append({"table": t, "row": n, "a": a, "b": b, "length": L1, "ratio": ratio, "gaps": gaps,
                                   "stops": _num(v.get("beamLimitSpring")) > 1 or _num(v.get("beamLimitDamp")) > 1,
                                   "name": v.get("name")})
            if not _spring_unit(v):
                _set_bounds(v, info["limits"][-1], L1 * (_num(v.get("beamPrecompression"), 1.0) - 1.0))

    # units: motion ratios on the new geometry
    for n, (a, b, v) in enumerate(d["beams"]):
        kind = "spring" if _spring_unit(v) else "damper" if _damper_unit(v) else None
        if not kind:
            continue
        side = [x for x in (a, b) if abs(new[x][0]) > susp_donor.SIDE]
        c = left if new[side[0]][0] > 0 else right
        mr = -_dl(lo, hi, a, b)
        if mr < dampers.MIN_MR:
            raise ValueError(f"svj_points: {c}'s {kind} {a}-{b} moves {mr:.2f} m per m of wheel travel")
        info["units"].setdefault(c, {})[kind] = {"row": n, "mr": mr}
    for c in d["wheels"]:
        if set(info["units"].get(c, ())) != {"spring", "damper"}:
            raise ValueError(f"svj_points: {c} needs one spring and one damper unit")
    info["phi"] = {n: (hi[n][2] - lo[n][2]) / (2 * STEP) for n in model.free}

    # steering: the hydros give the SVJ's rack travel, turning the same way as the donor's
    if d["hydros"]:
        each, text = rack_travel(svj, sps[left])
        notes.append(text)
        turns = _wheel_turns(svj, notes)
        for a, b, v in d["hydros"]:
            f = _num(v.get("factor"))
            if not f:
                raise ValueError(f"svj_points: steering hydro {a}-{b} has no factor")
            v["factor"] = round(math.copysign(each / math.dist(new[a], new[b]), f), 5)
            if turns:
                v["steeringWheelLock"] = round(turns * 180, 1)
        info["rack"] = each
        info["turns"] = turns
    return d, info


def _wheel_turns(svj, notes):
    """The SVJ's steering wheel turns lock to lock, or None: under one turn it is no steering wheel's (a source without one
    gives a small angle), and the car's steering.turns or the donor's lock stands."""
    turns, _ = values.svj_steering(svj)
    if turns is not None and turns < 1:
        notes.append(f"steering: the SVJ's {turns:g} turns lock to lock is under one turn, no steering wheel's: the car's "
                     "steering.turns is used, else the donor's lock")
        return None
    return turns


def _merge_beams(d, swap):
    """The module's beams with the merged nodes' names, in place. Where two nodes become one, their beams to a third would
    lie on top of each other and double its stiffness: of the plain structural ones (|NORMAL, no spring or damper unit) one
    stays for each pair, the stiffest. Pairs the donor itself doubles stay. Returns how many were left out."""
    plain = lambda v: _kind(v) == "NORMAL" and _num(v.get("beamSpring")) > 0 and not _spring_unit(v)      # noqa: E731
    rows, pairs = [], {}
    for t in ("beams", "anchor_beams"):
        for n, (a, b, v) in enumerate(d[t]):
            x, y = swap.get(a, a), swap.get(b, b)
            rows.append((t, n, x, y, v))
            if x != y and plain(v):
                pairs.setdefault(frozenset((x, y)), {}).setdefault(frozenset((a, b)), []).append((_num(v.get("beamSpring")), t, n))
    drop = set()
    for was in pairs.values():
        if len(was) < 2:
            continue
        keep = max(was.values(), key=lambda g: max(k for k, _, _ in g))
        drop |= {(t, n) for g in was.values() if g is not keep for _, t, n in g}
    out, at = {"beams": [], "anchor_beams": []}, {}
    for t, n, x, y, v in rows:
        if x == y or (t, n) in drop:
            continue
        at[(t, n)] = len(out[t])
        out[t].append([x, y, v])
    d["beams"], d["anchor_beams"] = out["beams"], out["anchor_beams"]
    for k in ("springs", "dampers"):
        d[k] = [at[("beams", i)] for i in d[k] if ("beams", i) in at]
    return len(drop)


def _set_bounds(v, lim, rest):
    """Write a limiter's bounds for the gaps (metres from the built length, scaled to the wheel travel) and a beam
    whose rest length is `rest` longer than built."""
    for side, sign in (("long", 1), ("short", -1)):
        if side not in lim["gaps"]:
            continue
        key, gap = lim["gaps"][side]
        allow = max(0.0, gap * lim["ratio"] - sign * rest)
        if key.endswith("Range"):
            v[key] = round(allow, 4)
        else:
            v[key] = round(allow / (lim["length"] + rest), 4)


# ---------------------------------------------------------------- on the built car

def set_units(car, pl, svj):
    """The SVJ's rate and damping on the module's units (through their motion ratios)."""
    AX, info = pl["axle"], pl["svj"]
    wheel = dampers.wheel_values(svj).get("front" if AX == "F" else "rear") or {}
    missing = [k for k in ("wheel_rate", "bump", "bump_fast", "rebound", "rebound_fast", "split") if not wheel.get(k)]
    if missing:
        raise ValueError(f"svj_points: the SVJ gives no {', '.join(missing)} for the {AX} axle")
    wheel = dict(wheel, **_at_the_wheel(svj, "front" if AX == "F" else "rear", wheel))
    for c, units in info["units"].items():
        sp, dm = units["spring"], units["damper"]
        v = car.beams[pl["beam_at"][sp["row"]]][2]
        v["beamSpring"] = round(wheel["wheel_rate"] / sp["mr"] ** 2)
        v = car.beams[pl["beam_at"][dm["row"]]][2]
        r = dm["mr"]
        v.update(beamDamp=round(wheel["bump"] / r ** 2), beamDampFast=round(wheel["bump_fast"] / r ** 2),
                 beamDampRebound=round(wheel["rebound"] / r ** 2), beamDampReboundFast=round(wheel["rebound_fast"] / r ** 2),
                 beamDampVelocitySplit=round(wheel["split"] * r, 3))


def _at_the_wheel(svj, axle, wheel):
    """dampers.wheel_values reads a rate and curves as the wheel's. Where the SVJ says they are the unit's own
    (spring x_rate_reference "element", a damper quoted at the damper), they are taken to the wheel by the motion ratio
    of the SVJ's own geometry (suspension.study_svj), squared: the keys of `wheel` that change."""
    susp = svj.get("suspension") or {}
    corner = susp.get("FL" if axle == "front" else "RL") or {}
    spring, damper = corner.get("spring") or {}, corner.get("damper") or {}
    if spring.get("x_rate_reference") != "element":
        return {}
    from . import suspension
    got = suspension.study_svj(svj)["corners"].get(axle, {}).get("static", {}).get("motion_ratio")
    if not isinstance(got, (int, float)) or not 0.1 < got < 3:
        raise ValueError(f"svj_points: the {axle} spring's rate is the unit's own and the SVJ gives no motion ratio for it")
    out = {"wheel_rate": wheel["wheel_rate"] * got * got, "motion_ratio": got, "element_rate": wheel["wheel_rate"]}
    if damper.get("reference") == "damper":
        k = (got / (damper.get("motion_ratio") or 1.0)) ** 2    # wheel_values has already used the ratio it had
        out.update({key: wheel[key] * k for key in ("bump", "bump_fast", "rebound", "rebound_fast")})
        out["split"] = wheel["split"] * (damper.get("motion_ratio") or 1.0) / got
    return out


def set_preload(car, pl, corner_kg, wheel_kg):
    """precompressionRange for the car's own weight at the built height, and the spring rows' bounds with it.
    corner_kg: the car's weight on one corner of the axle. Returns {corner: report}."""
    info, report = pl["svj"], {}
    for c, units in info["units"].items():
        sp, dm = units["spring"], units["damper"]
        moving = wheel_kg + sum(car.kg[pl["map"][n]] * f * (1.0 if info["corner_side"](n) == c else 0.5)
                                for n, f in info["phi"].items()
                                if info["corner_side"](n) in (c, None) and pl["map"].get(n) in car.kg and n not in info["rim"])
        sprung = corner_kg - moving
        i = pl["beam_at"][sp["row"]]
        v = car.beams[i][2]
        pre = sprung * 9.81 / sp["mr"] / v["beamSpring"]
        if not 0 < pre <= values.MAX_PRELOAD:
            raise ValueError(f"svj_points: {c} would need {pre * 1000:.0f} mm of spring preload for {sprung:.0f} kg")
        v["precompressionRange"] = round(pre, 4)
        for lim in info["limits"]:
            if lim["table"] == "beams" and lim["row"] == sp["row"]:
                _set_bounds(v, lim, pre)
        d = car.beams[pl["beam_at"][dm["row"]]][2]
        rate = v["beamSpring"] * sp["mr"] ** 2
        report[c] = {"motion_ratio": round(sp["mr"], 3), "damper_motion_ratio": round(dm["mr"], 3), "spring": v["beamSpring"],
                     "wheel_rate": round(rate), "bump": d["beamDamp"], "rebound": d["beamDampRebound"],
                     "preload_mm": round(pre * 1000, 1), "sprung_kg": round(sprung, 1),
                     "frequency_hz": round(math.sqrt(rate / sprung) / (2 * math.pi), 2)}
    return report


def check(car, pl, wheel_centres, study):
    """Checks on the built car for one axle: each corner's largest distance from an SVJ point (ValueError over TOL),
    camber and toe change per 10 mm against the SVJ's curves, free travel of the limiters, the rack and steering."""
    info, AX = pl["svj"], pl["axle"]
    ids = pl["map"]
    out = {}
    pos = {n: list(car.nodes[ids[n]]) for n in info["new"] if ids.get(n) in car.nodes}
    for c, w in info["wheels"].items():
        shift = _sub(wheel_centres[c], w["centre"])
        for n in (w["node1"], w["node2"]):
            pos[n] = _add(info["rim_pos"][n], shift)
    data = info["data"]
    for c in info["wheels"]:
        err = 0.0
        for n, rel in info["targets"].items():
            if info["corner_of"][n] != c:
                continue
            err = max(err, math.dist(car.nodes[ids[n]], _add(wheel_centres[c], rel)))
        if err > TOL:
            raise ValueError(f"svj_points: {c} is {err * 1000:.1f} mm from the SVJ's points")
        out[c] = {"point_error_mm": round(err * 1000, 3)}
    model = _module_model(data, pos)
    lo, hi = model.slopes()
    theirs = (study or {}).get("corners", {}).get("front" if AX == "F" else "rear")
    ref = {}
    if theirs:
        cu = theirs["curves"]
        t = cu.get("travel_mm") or [f["travel_mm"] for f in theirs["frames"]]
        i = min(range(len(t)), key=lambda j: abs(t[j]))
        for key in ("toe_deg", "camber_deg"):
            ref[key] = (cu[key][i + 2] - cu[key][i - 2]) / (t[i + 2] - t[i - 2]) * 10
    for c, w in info["wheels"].items():
        a, b = camber_toe(lo, w["node1"], w["node2"]), camber_toe(hi, w["node1"], w["node2"])
        got = {"camber_deg": b[0] - a[0], "toe_deg": b[1] - a[1]}
        for key, name in (("toe_deg", "toe"), ("camber_deg", "camber")):
            out[c][f"{name}_per_10mm"] = round(got[key], 3)
            if ref:
                out[c][f"{name}_svj"] = round(ref[key], 3)
                out[c][f"{name}_ok"] = abs(got[key] - ref[key]) <= max(0.2 * abs(ref[key]), 0.03)
                if not out[c][f"{name}_ok"]:
                    raise ValueError(f"svj_points: {c}'s {name} changes {got[key]:+.3f} deg per 10 mm of bump, the SVJ's "
                                     f"{ref[key]:+.3f}: the donor does not guide this wheel as the SVJ's suspension does")
    # free travel: the first limiter each way
    for h, key in ((TRAVEL, "bump"), (-TRAVEL, "rebound")):
        walk = [(0.0, pos)]
        p = None
        for i in range(1, 17):
            t = math.copysign(0.005 * i, h)
            p = model.solve({c: t for c in info["wheels"]}, start=p)
            walk.append((abs(t), p))
        for c in info["wheels"]:
            first = None
            for lim in info["limits"]:
                if not lim["stops"] or info["corner_side"](lim["a"]) != c and info["corner_side"](lim["b"]) != c:
                    continue
                row = car.beams[pl["beam_at"][lim["row"]] if lim["table"] == "beams" else pl["anchor_at"][lim["row"]]][2]
                a, b = lim["a"], lim["b"]
                L = math.dist(pos[a], pos[b])
                rest = _num(row.get("precompressionRange"), L * (_num(row.get("beamPrecompression"), 1.0) - 1.0))
                top = L + rest + _num(row.get("longBoundRange"), _num(row.get("beamLongBound"), 1.0) * (L + rest))
                low = L + rest - _num(row.get("shortBoundRange"), _num(row.get("beamShortBound"), 1.0) * (L + rest))
                for travel, q in walk[1:]:
                    n = math.dist(q[a], q[b])
                    if n > top + 1e-4 or n < low - 1e-4:
                        if first is None or travel < first[0]:
                            first = (travel, f"{ids.get(a, a)}-{ids.get(b, b)}")
                        break
            out[c][f"free_{key}_mm"] = round((first[0] if first else 0.08) * 1000)
            out[c][f"{key}_stop"] = first[1] if first else None
    if data["hydros"]:
        out["steering"] = steer_angles(model, data, info)
    return out


def steer_angles(model, data, info):
    """The wheels' angles (degrees, + the wheel's front to the left) at steering input +1 and -1, from the hydros'
    lengths."""
    index = {(a, b): n for n, (a, b, _, _) in enumerate(model.beams)}      # the last of a pair: the hydro
    out = {}
    for s in (1, -1):
        p = None
        for step in range(1, 9):
            lengths = {index[(a, b)]: math.dist(model.pos[a], model.pos[b]) * (1 + _num(v["factor"]) * s * step / 8)
                       for a, b, v in data["hydros"]}
            p = model.solve({}, lengths=lengths, start=p)
        for c, w in info["wheels"].items():
            y0 = _sub(model.pos[w["node1"]], model.pos[w["node2"]])
            y1 = _sub(p[w["node1"]], p[w["node2"]])
            turn = math.degrees(math.atan2(y0[0] * y1[1] - y0[1] * y1[0], y0[0] * y1[0] + y0[1] * y1[1]))
            out[f"{c} {s:+d}"] = round(turn, 2)
    return out


def place_info(pl, data, info, base):
    """What the later steps need of a placed module: where its beams are in car.beams (from number `base`, the order
    susp_donor.place keeps) and the module's own data."""
    every = data["beams"] + data["anchor_beams"]
    where, j = {}, base
    for i, (a, b, v) in enumerate(every):
        if a in pl["map"] and b in pl["map"] and ("id3:" not in v or v["id3:"] in pl["map"]):
            where[i] = j
            j += 1
    n = len(data["beams"])
    pl["axle"] = data["axle"]
    pl["beam_at"] = {i: where[i] for i in range(n) if i in where}
    pl["anchor_at"] = {i - n: where[i] for i in range(n, len(every)) if i in where}
    info["limits"] = [lim for lim in info["limits"] if lim["row"] in (pl["beam_at"] if lim["table"] == "beams" else pl["anchor_at"])]
    rim = {x for w in data["wheels"].values() for x in (w["node1"], w["node2"])}
    info["data"], info["wheels"], info["rim"] = data, data["wheels"], rim
    info["rim_pos"] = {x: info["new"].get(x) for x in rim}
    left = next(c for c in data["wheels"] if c[1] == "L")
    right = next(c for c in data["wheels"] if c[1] == "R")
    info["corner_side"] = lambda x: left if info["new"][x][0] > susp_donor.SIDE else right if info["new"][x][0] < -susp_donor.SIDE else None
    pl["svj"] = info
    return pl
