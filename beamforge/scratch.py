"""A BeamNG vehicle made from scratch: a sketch's structure, wheels, an engine, a gearbox and a steering rack.

Pure Python, standard library only (runs in Pyodide). UNVERIFIED IN-GAME: the first version, to be tested in BeamNG.

What is generated
  structure  the sketch (skeleton.build: rigid parts, joints, tubes, stable values), in the vehicle's frame: the SVJ frame
             placed with the front axle at y = 0 and the ground at z = 0
  wheels     the rim and tyre parts of the user's install (archetypes, donors.py) as slots of a hub part per axle: the
             rim's own axle nodes, put on the wheel centres by the slot's nodeOffset (as the vanilla cars do), braced to
             the corner's upright; a wheel data part per axle with the brakes and the wheel rows (node1 outer, node2
             inner, the steering axis on the upright's ball joints), after the hub part so its rows take that axle's
             tyre; a base.pc choosing the tyre for the rim's tyre slot. The wheels show the rims' and tyres' meshes
  powertrain the engine block's nodes, beams and data (mainEngine, sounds, vehicleController) and the gearbox's chain
             and data from archetype parts, moved to the engine's place and mounted to the nearest frame nodes; the
             torque curve, ratios and final drive as set; a driveline for FWD, RWD or AWD; a fuel tank. An electric
             motor (an archetype with a "device") drives the differentials directly, its reduction as their gear ratio
             (as the vanilla electric sports car's motors do), with a battery and the vehicle controller's electric shift logic
  steering   a rack between the tie rods' inner ends: a rail with two slider nodes held to the frame and two hydros
             crosswise, as the vanilla cars do; it turns the way the tie rods ask (ahead of the axle or behind it)
             to the lock angle asked for
  the rest   refNodes, an external camera, the vehicle controller, info.json
With "suspension_donor" each axle is a vanilla car's module (susp_donor.py: the suspension, the body nodes it is tied
to and the donor's own beams among them) and the structure generated here only joins them: the modules' anchors are
chassis nodes, the sketch is the frame between them (chassis.join). The whole is then brought under the physics step's
limit (stability.py) and checked: no beam without stiffness, no node free to move.
Everything copied from a donor part comes from the user's own install at export time; nothing of it is in BeamForge.
"""

import copy
import json
import math
import re

from . import beamng, chassis, jbeam, rigidity, skeleton, stability, svj as svjmod, values

RACK_KG, SLIDER_KG = 3.0, 2.0
MOUNTS = 3               # beams from each engine or gearbox node to the frame
LINK_DAMP, LINK_DEFORM, LINK_STRENGTH = 150, 85000, 350000   # a vanilla suspension link's (archetype.BEAM_RESET): its damping, where it
                                                                # yields and where it breaks, the least
EV_REDUCTION = 8.0       # an electric motor's single reduction when none is given (the vanilla electric sports car's: 7.6, and a race one)
BATTERY_KWH = 60.0
SLIDER_IN = 0.1          # m: the rack's sliders this far inside its ends
DRIVETRAIN = ("FWD", "RWD", "AWD")
STRIP = ("breakTriggerBeam", "deformGroups", "axleBeams")   # names of beams of the donor car that are not here
MIN_K = 100000           # N/m: no generated beam softer: a node is made heavier before a beam goes without stiffness
STRUCT_DAMP = 125        # N s/m: the most a generated structure beam takes (damping counts against the step's limit)
JOIN_K = 2000000         # N/m: a joining beam between a module and the frame, before the whole car is measured
ROUNDS = 80              # rounds of softening and weight before a car is given up
TORSION = 6000.0         # Nm/deg asked of a mesh chassis when neither the spec nor the SVJ says
DONOR_RIM_KG = 4.5       # a wheel's axle node, for a donor's own figures
NODE_LAMBDA = 3.4        # a donor suspension node: no mode it has a large share of over this, or over the donor's own for it
NODE_PROVEN = 3.2        # a donor's own figure under this does not tighten it (it says where the donor is, not what it stands)
NODE_SHARE = 0.15        # of a mode's motion: a large share
NODE_ROUNDS = 40
SELF_GAP = 0.03          # m: a self-colliding node nearer a collision triangle than this at rest is taken out of it
LOW = 0.06               # m: no node nearer the ground than this at rest
MIN_SPREAD = 0.44        # a generated node's beams: the least distance from one plane (_spread)
WHEEL_PAD = 0.01         # m: added to a wheel's radius and half width for the mesh left out of the sections
NOT_CHASSIS = (r"(^|[_:])(wheel(?!_?(arch|house|well))|tyre|tire|mud_?flaps?|wishbone|upright|hub|halfshaft|tie_?rod|"
               r"brake|susp)")      # mesh nodes that are no body (beyond gltf.not_body and morph.MESH_INSIDE)
REF_SQUARE = 0.5         # degrees: the same on a donor car
REF_ANGLE = 11.0         # degrees: the most a reference node's direction from "ref" may be off its axis
REF_REACH = 0.2          # m: and no nearer to "ref" than this
REF_AXES = (("back", 1), ("left", 0), ("up", 2))     # BeamNG: back +y, left +x, up +z
BRACES = 12              # beams a round against a mesh chassis's twisting, and the rounds
BRACE_ROUNDS = 8
BRACE_REACH = 1.6        # m: the longest
PANEL = re.compile(r"mass_bodies\.(hood|trunk|door|bumper|rear_wing|wing|spoiler|exhaust)")   # the SVJ's opening panels
REF_NEW = 0.4            # m: a reference node of its own this far from "ref"
TRAVEL = 0.06            # m of wheel travel each way a mesh chassis is kept clear of
LOCK = 35.0              # degrees of front wheel lock the same, at least
HULL_KG = 5.0            # kg a mesh chassis node starts with
POWERTRAIN_KG = 150.0    # kg: the engine and gearbox are not made lighter than this for a total
NODE_FLOOR = 1.0         # kg: no structure node lighter


def _vars(part):
    out = {}
    t = part.get("variables")
    if isinstance(t, list) and t and isinstance(t[0], list):
        head = [str(h) for h in t[0]]
        for row in t[1:]:
            if isinstance(row, list) and len(row) == len(head):
                rec = dict(zip(head, row))
                if isinstance(rec.get("name"), str):
                    out[rec["name"]] = rec.get("default")
    return out


def _resolve(v, vars_):
    """A donor value with its tuning variables put in (an expression "$=..." evaluated); other strings as they are."""
    if isinstance(v, str) and v.startswith("$"):
        try:
            return jbeam.to_float(vars_.get(v, v) if not v.startswith("$=") else v, vars_, None)
        except (jbeam.UnresolvedValue, TypeError, ValueError, ZeroDivisionError):
            return None
    if isinstance(v, dict):
        return {k: _resolve(x, vars_) for k, x in v.items() if k not in STRIP}
    if isinstance(v, list):
        return [_resolve(x, vars_) for x in v]
    return v


def _part(source):
    """The donor part a choice points at ({"model", "part"}) and its tuning variables' defaults."""
    if not source:
        return None, {}
    held = beamng._parts_held(source["model"] if source["model"] != "common" else "common")
    rec = held.get(source["part"])
    if not rec:
        raise ValueError(f"{source['part']} ({source['model']}) is not among the read files: learn from the install again")
    return rec["part"], _vars(rec["part"])


def _table_rows(t):
    """(header, [rows as dicts with the inline dict merged and the property rows in force]) of a jbeam table."""
    if not (isinstance(t, list) and t and isinstance(t[0], list)):
        return [], []
    head = [str(h).rstrip(":") for h in t[0]]
    props, out = {}, []
    for r in t[1:]:
        if isinstance(r, dict):
            props.update(r)
        elif isinstance(r, list) and r:
            rec = dict(props)
            rec.update(dict(zip(head, r)))
            if isinstance(r[-1], dict):
                rec.update(r[-1])
            out.append(rec)
    return head, out


def _merged_props(t):
    out = {}
    for r in (t or [])[1:]:
        if isinstance(r, dict):
            out.update(r)
    return out


def _unit(v):
    n = math.sqrt(sum(x * x for x in v))
    return [x / n for x in v] if n > 1e-12 else [0.0, 0.0, 0.0]


def _sub(a, b):
    return [a[i] - b[i] for i in range(3)]


def _dot(a, b):
    return sum(a[i] * b[i] for i in range(3))


class _Car:
    """The vehicle as it is built: nodes {id: [x, y, z] BeamNG}, their kg and properties, beams with values."""

    def __init__(self):
        self.nodes, self.kg, self.props, self.beams, self.notes = {}, {}, {}, [], []
        self.ks, self.cs = {}, {}
        self.donor = set()                  # the numbers in beams of a donor's own beams: theirs, never touched
        self.rails = set()                  # the donors' rails' names
        self.extra, self.hydro_beams = [], []   # stability: the rows of slide nodes and torsion bars, the hydros as beams

    def node(self, nid, pos, kg, **props):
        self.nodes[nid] = [round(x, 4) for x in pos]
        self.kg[nid] = kg
        self.props[nid] = props
        self.ks.setdefault(nid, 0.0)
        self.cs.setdefault(nid, 0.0)

    def stable(self, a, b, aim="p90", want=None):
        """Stable values for a beam between a and b (rigidity.beam_values) for the nodes as they are loaded so far;
        never without stiffness: where the nodes have no room left for MIN_K they are made heavier."""
        def ask():
            return rigidity.beam_values(self.kg[a], self.kg[b], (self.ks.get(a, 0.0), self.ks.get(b, 0.0)),
                                        (self.cs.get(a, 0.0), self.cs.get(b, 0.0)), aim=aim, want=want)
        floor = MIN_K if want is None else min(MIN_K, want)
        v = ask()
        if v["beamSpring"] < floor:
            for n in (a, b):
                need = (self.ks.get(n, 0.0) + floor) * rigidity.DT ** 2 / rigidity.VANILLA["node_k"]["p90"]
                if n in self.nodes and self.kg[n] < need:
                    self.notes.append(f"node {n}: made {need * 1.02 - self.kg[n]:.1f} kg heavier for one more beam")
                    self.kg[n] = round(need * 1.02, 3)
            v = ask()
        return {"beamSpring": max(v["beamSpring"], round(floor)), "beamDamp": v["beamDamp"]}

    def beam(self, a, b, values=None, aim="p90", want=None, donor=False, **extra):
        """A beam; without values, stable ones (stable()). donor: the values are a donor's and are kept as they are (a
        damper is springless by design); any other beam gets a stiffness and no more than STRUCT_DAMP of damping."""
        if not donor:
            if values is None:
                values = self.stable(a, b, aim, want)
            elif not values.get("beamSpring"):
                values = dict(values, **self.stable(a, b, aim, want))
            if isinstance(values.get("beamDamp"), (int, float)):
                values = dict(values, beamDamp=min(values["beamDamp"], STRUCT_DAMP))
        else:
            self.donor.add(len(self.beams))
        self.ks[a] = self.ks.get(a, 0.0) + float(values.get("beamSpring") or 0)
        self.ks[b] = self.ks.get(b, 0.0) + float(values.get("beamSpring") or 0)
        self.cs[a] = self.cs.get(a, 0.0) + float(values.get("beamDamp") or 0)
        self.cs[b] = self.cs.get(b, 0.0) + float(values.get("beamDamp") or 0)
        self.beams.append([a, b, dict(values, **extra)])

    def nearest(self, pos, among, k):
        return sorted(among, key=lambda n: math.dist(self.nodes[n], pos))[:k]


def _structure(car, sketch, yf, zg):
    """The sketch's nodes and beams (stable values), and its build (to find parts, joints and roles)."""
    opts = sketch.get("opts") or {}
    res = skeleton.build(sketch["parts"], 1.0, (0, 0, 0), (0.0, 0.0, 0.0), opts.get("tol") or skeleton.TOL,
                         opts.get("flat") or skeleton.FLAT, opts.get("kinds"))
    kg, bv, _, _ = skeleton.values(res, opts.get("tubes"), opts.get("min_kg") or skeleton.MIN_KG)
    for n, v in res["nodes"].items():
        if not v["reference"]:
            car.node(n, svjmod.from_sae(v["pos"], yf, zg), kg[n], group=f"sk_{v['owner']}" if v["owner"] else "")
    kinds = {p["name"]: p["kind"] for p in res["parts"]}
    for i, b in enumerate(res["beams"]):
        v = {k: bv[i][k] for k in ("beamSpring", "beamDamp", "beamDeform", "beamStrength")}
        if kinds.get(b["part"]) == "link":                  # arms, uprights, tie rods: a vanilla suspension's damping and limits
            v["beamDamp"] = min(v["beamDamp"], LINK_DAMP)
            for k, floor in (("beamDeform", LINK_DEFORM), ("beamStrength", LINK_STRENGTH)):
                if isinstance(v[k], (int, float)) and v[k] < floor:
                    v[k] = floor
        car.beam(b["a"], b["b"], v)
    return res


def _upright(res, corner, spec):
    """The part that carries a corner's wheel: the one named, else the corner's part with the hub role (upright_fl)."""
    name = spec.get("hub") or next((p["name"] for p in res["parts"] if p["role"] == "hub" and p["name"].endswith("_" + corner.lower())), None)
    up = next((p for p in res["parts"] if p["name"] == name), None)
    if not up or len(up["nodes"]) < 3:
        raise ValueError(f"{corner}: no upright part with three nodes or more ({name or 'none named'}) to carry the wheel")
    return up


def _steer_axis(car, res, upright):
    """The upright's ball joints (its nodes shared with the arms), upper first; else its highest and lowest nodes."""
    joints = [n for j in res["joints"] if any(upright in ps for ps in j["parts"]) for n in j["nodes"]]
    up = next(p for p in res["parts"] if p["name"] == upright)
    cand = [n for n in dict.fromkeys(joints) if n in up["nodes"]] or up["nodes"]
    cand = sorted(cand, key=lambda n: -car.nodes[n][2])
    return cand[0], cand[-1]


HUB_DEPTH = 0.15      # m: a hub's extra node sits this far inboard of the wheel centre (the archetype's h5)


def _hub_node(car, c, w):
    """A hub of three nodes is a flat plate: the wheel's two axle nodes braced to it make a body with no spare beam, and a
    single broken one lets the wheel fold. A vanilla hub is a body of more nodes: one more is added, across the wheel from the
    upright's node off the steering axis and inboard of the wheel (as archetype.py's h5), beamed to the upright's nodes (the
    wheel's axle nodes follow it, braced to every upright node)."""
    up = w["upright_nodes"]
    off = [n for n in up if n not in (w["steer_up"], w["steer_down"])]
    if not off:
        return
    ctr = w["centre"]
    p = car.nodes[off[0]]
    side = 1.0 if ctr[0] > 0 else -1.0
    q = [ctr[0] - side * HUB_DEPTH, 2 * ctr[1] - p[1], ctr[2]]
    name = f"bfhub{c.lower()}"
    car.node(name, q, 4.0, group=f"sk_{w['upright']}")
    for u in up:
        car.beam(name, u, aim="p90")
    w["upright_nodes"] = list(up) + [name]


def _toe_change(car, w, free, link=None):
    """The wheel's toe change, degrees per 100 mm of bump, by pushing the wheel centre up 10 mm on the corner's beams (the
    frame held), a toe link from an upright node to a fixed point (a: node, point) added. A wheel's axle is two virtual nodes
    tied to the upright."""
    from . import dampers
    nodes = dict(car.nodes)
    beams = [(x[0], x[1], float(x[2].get("beamSpring") or 0)) for x in car.beams if x[0] in nodes and x[1] in nodes
             and float(x[2].get("beamSpring") or 0) > 0]
    kmax = max([k for _, _, k in beams] or [1e6])
    c = w["centre"]
    nodes.update({"_wc": c, "_in": [c[0] - 0.1, c[1], c[2]], "_out": [c[0] + 0.1, c[1], c[2]]})
    for v in ("_wc", "_in", "_out"):
        beams += [(v, u, kmax) for u in w["upright_nodes"]]
    if link:
        nodes["_fix"] = list(link[1])
        beams.append((link[0], "_fix", kmax / 10))
    out = {}
    dampers.motion_ratios(nodes, beams, list(free) + ["_wc", "_in", "_out"], ["_wc"], {}, (), out)
    d0 = math.atan2(nodes["_out"][1] - nodes["_in"][1], nodes["_out"][0] - nodes["_in"][0])
    d1 = math.atan2(out["_out"][1] - out["_in"][1], out["_out"][0] - out["_in"][0])
    return math.degrees(d1 - d0) * 10                       # 10 mm pushed -> per 100 mm


def _lock_uprights(car, wheels, frame):
    """An upright on two ball joints can still turn about the line between them. Where no link (a tie rod, a toe link) ends
    on its other nodes, one is added: a rod from the upright's furthest node to a pickup on the frame, its place the one
    that changes the wheel's toe least over the travel (bump steer): a grid of points inboard of the upright, each tried on
    the corner's beams; the pickup is a node tied to the three nearest frame nodes."""
    fset = set(frame)
    for c, w in sorted(wheels.items()):
        up = set(w["upright_nodes"])
        off = [n for n in up if n not in (w["steer_up"], w["steer_down"])]
        if not off or any((x[0] in off and x[1] not in up) or (x[1] in off and x[0] not in up) for x in car.beams):
            continue
        a = max(off, key=lambda n: abs(car.nodes[n][0]) + abs(car.nodes[n][2]))
        p = car.nodes[a]
        free, stack = set(), list(up)                       # the corner: what hangs on the upright, up to the frame
        while stack:
            n = stack.pop()
            if n in free or n in fset or n not in car.nodes:
                continue
            free.add(n)
            stack += [x[1] if x[0] == n else x[0] for x in car.beams if n in (x[0], x[1])]
        side = 1.0 if p[0] > 0 else -1.0
        best = None
        for din in (0.25, 0.35, 0.45, 0.55):
            for dy in (-0.4, -0.3, -0.2, -0.1, 0.0, 0.1, 0.2, 0.3, 0.4):
                for dz in (-0.15, -0.1, -0.05, 0.0, 0.05, 0.1, 0.15):
                    q = [p[0] - side * din, p[1] + dy, p[2] + dz]
                    if math.dist(p, q) < 0.3:
                        continue
                    try:
                        t = abs(_toe_change(car, w, free, (a, q)))
                    except (ValueError, ZeroDivisionError, KeyError):
                        continue
                    if best is None or t < best[0] - 1e-6:
                        best = (t, q)
        if best is None:
            continue
        t, q = best
        pick = f"bftoe{c.lower()}"
        car.node(pick, q, 4.0, group="sk_frame")
        for f in car.nearest(q, frame, 3):
            car.beam(pick, f, aim="p90")
        car.beam(a, pick, aim="p90")
        car.notes.append(f"{c}: no link holds the upright against turning about its joints: a toe link added from {a} to a new "
                         f"frame pickup {pick} (toe change {t:.2f} deg per 100 mm of bump, the least of the places tried)")


def _rim_axle(rim, vars_):
    """The rim part's own axle nodes, by side: {+1 (left): (inner id, outer id, inner x, outer x, kg), -1: ...}, local to
    its slot (the hub part's nodeOffset puts them on the wheel). The vanilla rims define them so (an inner and an outer node per side)."""
    _, rows = _table_rows(rim.get("nodes"))
    by = {1: [], -1: []}
    for r in rows:
        x = _resolve(r.get("posX"), vars_)
        if isinstance(r.get("id"), str) and isinstance(x, (int, float)) and abs(x) > 1e-6:
            by[1 if x > 0 else -1].append((abs(x), r["id"], float(_resolve(r.get("nodeWeight", 4.5), vars_) or 4.5)))
    out = {}
    for side, ns in by.items():
        if len(ns) >= 2:
            ns.sort()
            out[side] = (ns[0][1], ns[-1][1], ns[0][0], ns[-1][0], ns[0][2])
    if len(out) < 2:
        raise ValueError("the rim part has no axle nodes on both sides")
    return out


def _wheel_slot(rim):
    """The slot type of the rim's tyre (a rim's child slot): its type and default part."""
    t = rim.get("slots") or rim.get("slots2")
    if isinstance(t, list) and t and isinstance(t[0], list):
        head = [str(h) for h in t[0]]
        for r in t[1:]:
            if isinstance(r, list):
                rec = dict(zip(head, r))
                kind = rec.get("type") or rec.get("name")
                if isinstance(kind, str) and kind.startswith("tire"):
                    return kind, rec.get("default")
    return None, None


def _copy_nodes(car, part, vars_, delta, prefix_group):
    """A donor part's nodes moved by delta (BeamNG): their ids, weights and properties kept. Returns the ids."""
    head, rows = _table_rows(part.get("nodes"))
    ids = []
    for r in rows:
        nid = r.get("id")
        if not isinstance(nid, str) or nid in car.nodes:
            continue
        pos = [_resolve(r.get(k), vars_) for k in ("posX", "posY", "posZ")]
        if any(p is None for p in pos):
            continue
        props = {k: _resolve(v, vars_) for k, v in r.items() if k not in ("id", "posX", "posY", "posZ", "nodeWeight")}
        car.node(nid, [pos[i] + delta[i] for i in range(3)], float(_resolve(r.get("nodeWeight", 25), vars_) or 25), **props)
        ids.append(nid)
    return ids


def _copy_beams(car, part, vars_, ids):
    """A donor part's beams between the given nodes (their values resolved), so a copied engine block stays one."""
    _, rows = _table_rows(part.get("beams"))
    keep = set(ids)
    n = 0
    for r in rows:
        a, b = r.get("id1"), r.get("id2")
        if a in keep and b in keep and "BOUNDED" not in str(r.get("beamType", "")):
            vals = {k: _resolve(r[k], vars_) for k in ("beamSpring", "beamDamp", "beamDeform", "beamStrength") if k in r}
            vals = {k: v for k, v in vals.items() if v is not None}
            for k in ("beamSpring", "beamDamp"):             # unset in the donor: the game's default, written out
                vals.setdefault(k, rigidity.DEFAULTS[k])
            car.beam(a, b, vals, donor=True)
            n += 1
    return n


def _mount(car, ids, frame, label):
    """Each of a block's nodes tied to its nearest frame nodes by stable beams."""
    for n in ids:
        for f in car.nearest(car.nodes[n], frame, MOUNTS):
            car.beam(n, f, aim="p50")
    car.notes.append(f"{label}: {len(ids)} nodes mounted to the frame by {MOUNTS} beams each")


def _rack(car, res, wheels, steering, frame):
    """The steering rack: the tie rods' inner ends (rack ends) on a rail, two sliders held to the frame, two hydros.
    Returns (hydros table, rails, slidenodes) or None."""
    ends = {}
    for corner in ("FL", "FR"):
        tie = next((p for p in res["parts"] if p["role"] == "tie" and p["name"].endswith("_" + corner.lower())), None)
        if not tie or corner not in wheels:
            continue
        hub = set(wheels[corner]["upright_nodes"])
        inner = [n for n in tie["nodes"] if n not in hub and n in car.nodes]
        outer = [n for n in tie["nodes"] if n in hub]
        if inner and outer:
            ends[corner] = (min(inner, key=lambda n: abs(car.nodes[n][0])), outer[0])
    if len(ends) < 2:
        car.notes.append("steering: no tie rods (tie_rod_fl and tie_rod_fr parts ending on the uprights): the front wheels do not steer")
        return None
    (el, ol), (er, orr) = ends["FL"], ends["FR"]
    for e in (el, er):
        car.kg[e] = max(car.kg[e], RACK_KG)
    car.beam(el, er, aim="p90")                                # the rack bar
    L, R = car.nodes[el], car.nodes[er]
    axis = _unit(_sub(L, R))
    sl, sr = "bfrackl", "bfrackr"
    car.node(sl, [L[i] - SLIDER_IN * axis[i] for i in range(3)], SLIDER_KG, group="bf_steering")
    car.node(sr, [R[i] + SLIDER_IN * axis[i] for i in range(3)], SLIDER_KG, group="bf_steering")
    for s in (sl, sr):
        for f in car.nearest(car.nodes[s], frame, 4):
            car.beam(s, f, aim="p50")
    # the lock: the rack travel that turns the wheel by the lock angle about its steering axis
    lock = math.radians(steering.get("lock_deg") or 35.0)
    w = wheels["FL"]
    up, down = car.nodes[w["steer_up"]], car.nodes[w["steer_down"]]
    u = _unit(_sub(up, down))
    o = car.nodes[ol]
    r = _sub(o, down)
    arm = math.sqrt(max(0.0, _dot(r, r) - _dot(r, u) ** 2))
    travel = arm * math.sin(lock)
    length = math.dist(car.nodes[el], car.nodes[sr])
    factor = travel / length if length > 1e-6 else 0.1
    # positive input turns right: with the tie rods behind the axle the rack moves left (+x), ahead of it right
    behind = o[1] > w["centre"][1]
    sign = 1.0 if behind else -1.0
    turns = steering.get("turns") or 3.0
    hyd = {"steeringWheelLock": round(turns * 180, 1), "inRate": 0.7, "outRate": 0.7}
    hydros = [["id1:", "id2:"], {"beamPrecompression": 1.0, "beamType": "|NORMAL", "beamLongBound": 1, "beamShortBound": 1},
              {"beamSpring": 7001000, "beamDamp": 40, "beamDeform": "FLT_MAX", "beamStrength": 124000},
              [el, sr, dict(hyd, factor=round(sign * factor, 4))], [er, sl, dict(hyd, factor=round(-sign * factor, 4))]]
    rails = {"bf_steeringrack": {"links:": [er, el], "broken:": [], "looped": False, "capped": True}}
    slides = [["id:", "railName", "attached", "fixToRail", "tolerance", "spring", "strength", "capStrength"],
              [sr, "bf_steeringrack", True, True, 0.0, 12001000, "FLT_MAX", "FLT_MAX"],
              [sl, "bf_steeringrack", True, True, 0.0, 12001000, "FLT_MAX", "FLT_MAX"]]
    car.notes.append(f"steering: rack {'behind' if behind else 'ahead of'} the axle, {math.degrees(lock):.0f} deg at full lock "
                     f"(travel {travel * 1000:.0f} mm), {turns:g} turns lock to lock")
    return hydros, rails, slides


def _suspension(car, res, wheels, spec, frame, held_extra=()):
    """The springs and dampers: one unit per corner on the sketch's damper part (dampers.py), its motion ratio measured
    on the structure, its beams given the wheel's stiffness and damping (spec["suspension"][axle], else defaults on the
    corner's sprung mass). A strut (the unit's lower end on the upright, no upper arm) gets its guide: a slide node on the
    upright riding a rail up the strut. Returns (beam rows, rails, slidenode rows, per corner report)."""
    from . import dampers
    from .components import WHEEL_KG
    units = {}
    for d in res.get("dampers") or []:
        c = dampers._corner_of(d["part"])
        if c in wheels:
            units[c] = d
    missing = [c for c in sorted(wheels) if c not in units]
    if missing:
        raise ValueError("no spring and damper for " + ", ".join(missing) + ": draw a damper part for each corner "
                         "(damper_fl...: its top on the frame, its lower end on an arm or the upright), or Sketch: Add dampers")
    frame_set = set(frame)
    rigid_of = {}                                           # node -> the corner parts (not frame, not damper) it is in
    kinds = {p["name"]: p["kind"] for p in res["parts"]}
    for n, v in res["nodes"].items():                      # a helper node is in no part: its body's owner's
        ps = v["parts"] or ([v["owner"]] if v.get("owner") else [])
        rigid_of[n] = [p for p in ps if kinds.get(p) not in ("frame", "damper")]
    # the car's weight on each corner (its nodes, the wheels), and each corner's unsprung share
    tot = sum(car.kg[n] for n in car.nodes) + WHEEL_KG * len(wheels)
    ycg = (sum(car.kg[n] * car.nodes[n][1] for n in car.nodes) + sum(WHEEL_KG * w["centre"][1] for w in wheels.values())) / tot
    yf_ = sum(w["centre"][1] for c, w in wheels.items() if c[0] == "F") / max(1, sum(1 for c in wheels if c[0] == "F"))
    yr_ = sum(w["centre"][1] for c, w in wheels.items() if c[0] == "R") / max(1, sum(1 for c in wheels if c[0] == "R"))
    front_share = min(0.9, max(0.1, (yr_ - ycg) / (yr_ - yf_))) if abs(yr_ - yf_) > 0.5 else 0.5
    rows, rails, slides, report = [], {}, [], {}
    guides, ends, virtual = [], {}, {}
    for c, d in sorted(units.items()):
        a, b = d["a"], d["b"]
        on_frame = [n for n in (a, b) if n in frame_set]
        moving = [n for n in (a, b) if rigid_of.get(n) and n not in frame_set]
        if len(moving) != 1:
            raise ValueError(f"{d['part']}: one end must be on an arm or the upright and the other on the frame (or free, "
                             "to be tied to it)")
        bottom = moving[0]
        top = a if bottom == b else b
        if top not in frame_set:                            # a top in the air: tied to the frame
            for f in car.nearest(car.nodes[top], frame, 3):
                car.beam(top, f, aim="p50")
            car.notes.append(f"{d['part']}: its top is on no frame node: tied to the 3 nearest")
        w = wheels[c]
        suffix = "_" + c.lower()
        arms = [p for p in res["parts"] if p["name"].lower().endswith(suffix) and p["role"] == "arm"]
        strut = bottom in w["upright_nodes"] and not any("upper" in p["name"].lower() for p in arms) and len(arms) <= 1
        if strut:                                           # the strut's guide (BeamNG's MacPherson: a slide node on a rail)
            B, T = car.nodes[bottom], car.nodes[top]
            s = f"bfstrut{c.lower()}"
            car.node(s, [B[i] + dampers.SLIDE_AT * (T[i] - B[i]) for i in range(3)], 2.0, group=f"sk_{w['upright']}")
            for u in w["upright_nodes"]:
                car.beam(s, u, aim="p90")
            rails[f"bf_strut_{c}"] = {"links:": [bottom, top], "broken:": [], "looped": False, "capped": True}
            slides.append([s, f"bf_strut_{c}", True, True, 0.0, 15001000, "FLT_MAX", "FLT_MAX"])
            guides.append((s, bottom, top, dampers.SLIDE_AT))
        ends[c] = (bottom, top, strut)
        vn = f"bfwc{c.lower()}"
        virtual[c] = vn
    # the motion ratios: each axle's wheels pushed up together, the frame and the steering rack held
    susp = {n for n, ps in rigid_of.items() if ps and n not in frame_set and n in car.nodes} - set(held_extra)
    susp |= {g[0] for g in guides}
    for w_ in wheels.values():                              # a node added to the hub moves with it
        susp |= {n for n in w_["upright_nodes"] if n in car.nodes and n not in frame_set}
    nodes = dict(car.nodes)
    kmax = max([float(x[2].get("beamSpring") or 0) for x in car.beams] or [1e6])
    beams = [(x[0], x[1], float(x[2].get("beamSpring") or 0)) for x in car.beams if x[0] in nodes and x[1] in nodes
             and float(x[2].get("beamSpring") or 0) > 0]
    for c, vn in virtual.items():                           # the wheel centre, held to its upright
        nodes[vn] = wheels[c]["centre"]
        beams += [(vn, u, kmax) for u in wheels[c]["upright_nodes"]]
    mr = {}
    for AX in ("F", "R"):
        cs_ = [c for c in ends if c[0] == AX]
        if cs_:
            mr.update(dampers.motion_ratios(nodes, beams, sorted(susp | set(virtual.values())), [virtual[c] for c in cs_],
                                            {c: ends[c][:2] for c in cs_}, [g for g in guides if any(g[1] == ends[c][0] for c in cs_)]))
    # the values: the wheel's, through the measured ratio
    given = spec.get("suspension") or {}
    dt = rigidity.DT
    rows.append(dict(_RESET_BOUNDED))
    for c in sorted(ends):
        bottom, top, strut = ends[c]
        axle = "front" if c[0] == "F" else "rear"
        r = abs(mr.get(c) or 0.0)
        if r < dampers.MIN_MR:
            car.notes.append(f"{units[c]['part']}: it moves {r:.2f} m per m of wheel travel: placed wrong (it must "
                             f"shorten as the wheel goes up); taken as {dampers.MIN_MR}")
            r = dampers.MIN_MR
        w = wheels[c]
        unsprung = WHEEL_KG + sum(car.kg[n] for n in w["upright_nodes"])
        share = front_share if axle == "front" else 1 - front_share
        n_ax = sum(1 for x in wheels if x[0] == c[0])
        sprung = max(20.0, tot * share / n_ax - unsprung)
        v = dampers.defaults(sprung, axle)
        v.update({k: x for k, x in (given.get(axle) or {}).items() if isinstance(x, (int, float)) and not isinstance(x, bool) and x > 0})
        k = v["wheel_rate"] / (r * r)
        damp = {key: v[key] / (r * r) for key in ("bump", "bump_fast", "rebound", "rebound_fast")}
        pre = sprung * 9.81 / r / k
        for n in (bottom, top):                             # the ends heavy enough for the unit at the physics step
            need = max((car.ks.get(n, 0.0) + k) * dt * dt / rigidity.VANILLA["node_k"]["p90"],
                       (car.cs.get(n, 0.0) + max(damp["bump"], damp["rebound"])) * dt / rigidity.VANILLA["node_c"]["p90"])
            if car.kg[n] < need:
                car.notes.append(f"{units[c]['part']}: node {n} made {need * 1.02 - car.kg[n]:.1f} kg heavier to carry it")
                car.kg[n] = round(need * 1.02, 3)
        rows.append(dict(_RESET_BOUNDED, beamSpring=round(k), beamDamp=0, beamLimitSpring=49000, beamLimitDamp=500))
        rows.append([bottom, top, {"name": f"spring_{c}", "precompressionRange": round(pre, 4), "longBoundRange": 1,
                                   "shortBoundRange": 0.1, "boundZone": 0.08, "beamLimitDampRebound": 0, "dampCutoffHz": 500}])
        rows.append(dict(_RESET_BOUNDED, beamSpring=0, beamDamp=round(damp["bump"]), beamLimitSpring=0, beamLimitDamp=0))
        rows.append([bottom, top, {"name": f"damper_{c}", "beamDampFast": round(damp["bump_fast"]), "beamDampRebound": round(damp["rebound"]),
                                   "beamDampReboundFast": round(damp["rebound_fast"]),
                                   "beamDampVelocitySplit": round((v.get("split") or dampers.SPLIT) * r, 3), "dampCutoffHz": 500}])
        rows.append(dict(_RESET_BOUNDED, beamSpring=0, beamDamp=0, beamLimitSpring=181000, beamLimitDamp=5000))
        rows.append([bottom, top, {"name": f"limit_{c}", "longBoundRange": round(0.12 * r, 3), "shortBoundRange": round(0.15 * r, 3),
                                   "boundZone": 0.02, "beamLimitDampRebound": 0, "dampCutoffHz": 500}])
        for n in (bottom, top):
            car.ks[n] = car.ks.get(n, 0.0) + k
            car.cs[n] = car.cs.get(n, 0.0) + max(damp["bump"], damp["rebound"])
        report[c] = {"part": units[c]["part"], "motion_ratio": round(r, 3), "strut": strut, "wheel_rate": round(v["wheel_rate"]),
                     "spring": round(k), "bump": round(damp["bump"]), "rebound": round(damp["rebound"]), "preload_mm": round(pre * 1000),
                     "sprung_kg": round(sprung, 1)}
        car.notes.append(f"{c}: {units[c]['part']}{' (strut, guided)' if strut else ''}, motion ratio {r:.2f}: spring "
                         f"{k / 1000:.0f} N/mm for {v['wheel_rate'] / 1000:.0f} N/mm at the wheel, damping bump {damp['bump']:.0f} / "
                         f"rebound {damp['rebound']:.0f} N s/m, preload {pre * 1000:.0f} mm")
    rows.append(dict(_RESET_NORMAL))
    return rows, rails, slides, report


_RESET_BOUNDED = {"beamType": "|BOUNDED", "beamLongBound": 1, "beamShortBound": 1, "beamPrecompression": 1,
                  "beamDeform": "FLT_MAX", "beamStrength": "FLT_MAX"}
_RESET_NORMAL = {"beamType": "|NORMAL", "beamPrecompression": 1, "beamSpring": 4300000, "beamDamp": 580,
                 "beamDeform": 80000, "beamStrength": "FLT_MAX", "beamLimitSpring": 0, "beamLimitDamp": 0}


SLIDE_HEAD = ["id:", "railName", "attached", "fixToRail", "tolerance", "spring", "strength", "capStrength"]
DAMPER_KEYS = ("beamDamp", "beamDampFast", "beamDampRebound", "beamDampReboundFast")


def _donor_parts(car, donors, placed, wheels, spec):
    """The donors' steering (rack, hydros), slide nodes and rails as the main part's tables, torsion bars kept on the car, and the
    springs and dampers scaled to this car's weight on each axle (the donor's frequency kept: its spring and damper beams times
    the ratio of this car's corner weight to the donor's). Returns (steering tables or None, beam rows, rails, slide rows, report)."""
    from .components import WHEEL_KG
    tot = sum(car.kg[n] for n in car.nodes) + WHEEL_KG * len(wheels)
    ycg = (sum(car.kg[n] * car.nodes[n][1] for n in car.nodes) + sum(WHEEL_KG * w["centre"][1] for w in wheels.values())) / tot
    yf_ = sum(w["centre"][1] for c, w in wheels.items() if c[0] == "F") / max(1, sum(1 for c in wheels if c[0] == "F"))
    yr_ = sum(w["centre"][1] for c, w in wheels.items() if c[0] == "R") / max(1, sum(1 for c in wheels if c[0] == "R"))
    front_share = min(0.9, max(0.1, (yr_ - ycg) / (yr_ - yf_))) if abs(yr_ - yf_) > 0.5 else 0.5
    rails, slide_rows, hydros, tors, turned, report = {}, [], [], [], [], {}
    dt = rigidity.DT
    for AX, pl in sorted(placed.items()):
        data = donors[AX]
        share = front_share if AX == "F" else 1 - front_share
        dshare = data["share"] if AX == "F" else 1 - data["share"]
        r = (tot * share) / max(1.0, data["mass"] * dshare)
        r = min(3.0, max(0.35, r))
        if pl.get("svj"):                                   # the SVJ's springs and dampers instead of the donor's scaled
            from . import svj_points
            svj_points.set_units(car, pl, spec["svj"])
            pl["corner_kg"] = tot * share / 2
            r = 1.0
        for i in pl["springs"]:
            car.beams[i][2]["beamSpring"] = round(float(car.beams[i][2].get("beamSpring") or 0) * r)
        for i in pl["dampers"]:
            v = car.beams[i][2]
            for k in DAMPER_KEYS:
                if isinstance(v.get(k), (int, float)):
                    v[k] = round(v[k] * r)
        for i in pl["springs"] + pl["dampers"]:             # the units' ends heavy enough for the new numbers at the physics step
            a, b, v = car.beams[i]
            for n in (a, b):
                need = max(float(v.get("beamSpring") or 0) * dt * dt / rigidity.VANILLA["node_k"]["p90"],
                           max(float(v.get(k) or 0) for k in DAMPER_KEYS) * dt / rigidity.VANILLA["node_c"]["p90"])
                if n in car.kg and car.kg[n] < need:
                    car.kg[n] = round(need * 1.02, 3)
        rails.update(pl["rails"])
        for rec in pl["slides"]:
            slide_rows.append([rec.get("id"), rec.get("railName"), rec.get("attached", True), rec.get("fixToRail", True),
                               rec.get("tolerance", 0.0), rec.get("spring"), rec.get("strength", "FLT_MAX"), rec.get("capStrength", "FLT_MAX")])
        hydros += pl["hydros"]
        tors += pl["torsion"]
        turned += pl["torsion_hydros"]
        report[AX] = {"donor": data["model"], "parts": data["parts"], "scale": round(r, 2), "corner_kg": round(tot * share / 2),
                      "donor_corner_kg": round(data["mass"] * dshare / 2)}
        if pl.get("svj"):
            continue
        car.notes.append(f"{AX}: {data['model']}'s suspension ({', '.join(data['parts'])}), springs and dampers times {r:.2f} "
                         f"for {tot * share / 2:.0f} kg a corner (the donor's {data['mass'] * dshare / 2:.0f})")
    car.torsion = tors
    turns = (spec.get("steering") or {}).get("turns")
    car.torsion_hydros = [t[:4] + [dict(t[4], steeringWheelLock=round(turns * 180, 1)) if turns and "steeringWheelLock" in t[4]
                                   else t[4]] for t in turned]
    steering = None
    if hydros:
        head = [["id1:", "id2:"], {"beamPrecompression": 1.0, "beamType": "|NORMAL", "beamLongBound": 1, "beamShortBound": 1}]
        rows = []
        for a, b, props in hydros:
            if turns and "steeringWheelLock" in props:
                props = dict(props, steeringWheelLock=round(turns * 180, 1))
            rows.append([a, b, props])
        steering = (head + rows, rails, [SLIDE_HEAD] + slide_rows)
        rails, slide_rows = {}, []
    return steering, [], rails, slide_rows, report


def _welds(car):
    """[(node, node)]: the welded couplers (a node with couplerTag and couplerWeld, and the nearest node with that tag)."""
    out = []
    for n, p in car.props.items():
        if p.get("couplerTag") and p.get("couplerWeld") is True:
            reach = p.get("couplerStartRadius", p.get("couplerRadius", 0.2))
            near = [(math.dist(car.nodes[n], car.nodes[o]), o) for o, q in car.props.items() if o != n and q.get("tag") == p["couplerTag"]]
            if near and min(near)[0] <= (reach if isinstance(reach, (int, float)) else 0.2):
                out.append((n, min(near)[1]))
    return out


def _merge_frame(car, sketched, anchors, placed):
    """Frame nodes closer than chassis.MIN_BEAM to an anchor, or to each other, become that node (no short beams).
    Returns {frame node: the node that stands for it}."""
    keep, swap = list(anchors), {}
    for n in sketched:
        near = min(keep, key=lambda k: math.dist(car.nodes[k], car.nodes[n]), default=None)
        if near is not None and math.dist(car.nodes[near], car.nodes[n]) < chassis.MIN_BEAM:
            swap[n] = near
        else:
            keep.append(n)
    if not swap:
        return swap
    beams, donor, at = [], set(), {}
    pairs = {frozenset(x[:2]) for i, x in enumerate(car.beams) if i in car.donor}
    for i, (a, b, v) in enumerate(car.beams):
        na, nb = swap.get(a, a), swap.get(b, b)
        if i not in car.donor:                              # a beam of the frame: gone when it has no length or is there
            if na == nb or frozenset((na, nb)) in pairs:
                continue
            pairs.add(frozenset((na, nb)))
        else:
            donor.add(len(beams))
        at[i] = len(beams)
        beams.append([na, nb, v])
    car.beams, car.donor = beams, donor
    for pl in placed.values():
        for key in ("springs", "dampers"):
            pl[key] = [at[i] for i in pl[key]]
        for key in ("beam_at", "anchor_at"):
            if key in pl:
                pl[key] = {n: at[i] for n, i in pl[key].items()}
    for n, m in swap.items():
        if n in car.nodes:
            if m not in anchors:
                car.kg[m] = max(car.kg[m], car.kg[n])
            for table in (car.nodes, car.kg, car.props, car.ks, car.cs):
                table.pop(n, None)
    car.notes.append(f"chassis: {len(swap)} frame nodes within {chassis.MIN_BEAM * 1000:.0f} mm of another one merged into it")
    return swap


def _joining_values(car, a, b):
    k = min(rigidity.VANILLA["beam_k"]["p50"] / (rigidity.DT ** 2 * (1 / car.kg[a] + 1 / car.kg[b])), JOIN_K)
    k = max(MIN_K, round(k, -3))
    ratio = rigidity.VANILLA["beam_c"]["p50"] / rigidity.VANILLA["beam_k"]["p50"]
    return {"beamSpring": k, "beamDamp": round(min(k * rigidity.DT * ratio, STRUCT_DAMP), 1)}


def _join(car, cabin, placed, blocks, allow=None):
    """The chassis: each module's anchors made one rigid body, the frame between them, the engine and gearbox (blocks:
    [(label, node ids)]) on the anchors and the frame."""
    groups = [placed[AX]["anchors"] for AX in sorted(placed)]
    chassis_ids = list(dict.fromkeys([n for g in groups for n in g] + cabin))
    held = [(a, b) for a, b, v in car.beams if v.get("beamSpring") and "SUPPORT" not in str(v.get("beamType", ""))]
    new = chassis.join(car.nodes, groups, cabin, held, _welds(car), allow)
    for a, b in new:
        car.beam(a, b, _joining_values(car, a, b))
    car.notes.append(f"chassis: {len(new)} beams join the modules' {sum(len(g) for g in groups)} anchors and the frame's {len(cabin)} nodes")
    held += new
    for label, ids in blocks:
        mounts = chassis.mount(car.nodes, ids, chassis_ids, held, allow)
        for a, b in mounts:
            car.beam(a, b, _joining_values(car, a, b))
        held += mounts
        car.notes.append(f"{label}: {len(ids)} nodes mounted to the modules' anchors and the frame by {len(mounts)} beams")


def _whole(car, rim_nodes, rim_beams):
    """(nodes, kg, beams) of the car as the game gets it: its own and the rims' axle nodes."""
    return dict(car.nodes, **rim_nodes), car.kg, [(a, b, v) for a, b, v in car.beams] + rim_beams


def _lambda(car, rim_nodes, rim_beams, limit, **more):
    """stability.of_structure of the whole car: its beams and hydros, slide nodes and torsion bars."""
    nodes, kg, beams = _whole(car, rim_nodes, rim_beams)
    return stability.of_structure(nodes, kg, beams + car.hydro_beams, limit=limit, extra=car.extra, **more)


def _moving(car, rim_nodes, placed):
    """(beams, rows) a donor's modules add to the structure the step sees: the |NORMAL hydros, the slide nodes' hold on
    their rails and the torsion bars."""
    nodes = dict(car.nodes, **rim_nodes)
    hydros, rows = [], []
    for _, pl in sorted(placed.items()):
        # a hydro between its bounds is a plain spring at the step, whatever its beamType says
        hydros += [(a, b, dict(v, beamType="|NORMAL")) for a, b, v in pl["hydros"] if "SUPPORT" not in str(v.get("beamType", ""))]
        for r in pl["slides"]:
            rows += stability.slide(nodes, r["id"], pl["rails"][r["railName"]]["links:"], r.get("spring"))
        for t in pl["torsion"]:
            rows += stability.torsion_bar(nodes, t[:4], t[4].get("spring"), t[4].get("damp"))
    return hydros, rows


def _limit_nodes(car, rim_nodes, rim_beams, placed, proven):
    """Each suspension node of a donor's module held to NODE_LAMBDA, or the donor's own figure for it (proven {car node:
    lambda}), by lowering the plain beams that carry the mode there: the step's limit for the whole car is not enough near
    a wheel. Masses and positions stay. Raises ValueError where lowering cannot reach it."""
    watch = dict.fromkeys(rim_nodes, NODE_LAMBDA)
    units = set()
    for _, pl in sorted(placed.items()):
        units |= set(pl["springs"]) | set(pl["dampers"])
        for n in pl["map"].values():
            if n not in pl["anchors"] and (n in car.nodes or n in rim_nodes):
                watch[n] = min(NODE_LAMBDA, max(NODE_PROVEN, proven.get(n, NODE_LAMBDA)))
    where = dict(car.nodes, **rim_nodes)

    def mirror(n):
        p = [-where[n][0], where[n][1], where[n][2]]
        return next((o for o in where if math.dist(where[o], p) < 0.003), n)
    twin = {n: mirror(n) for n in watch}
    plain = [i for i, (a, b, v) in enumerate(car.beams) if i not in units and stability.is_normal(v) and (v.get("beamSpring") or 0) > 0]
    was = {}
    for _ in range(NODE_ROUNDS):
        r = _lambda(car, rim_nodes, rim_beams, NODE_PROVEN - 0.05, most=80, vectors=True)
        over, factor = [], {}
        for mode in r["modes"]:
            for n, share in mode["nodes"]:
                if share <= NODE_SHARE or n not in watch or mode["lambda"] <= watch[n] + 0.002:
                    continue
                over.append((n, mode["lambda"]))
                pair = {n, twin[n]}
                energy = []
                for i in plain:
                    a, b, v = car.beams[i]
                    if a not in pair and b not in pair:
                        continue
                    d = [where[a][k] - where[b][k] for k in range(3)]
                    length = math.sqrt(sum(x * x for x in d))
                    if length < 1e-4:
                        continue
                    xa, xb = ([c / math.sqrt(car.kg[m]) for c in mode["x"].get(m, (0, 0, 0))] for m in (a, b))
                    stretch = sum((xa[k] - xb[k]) * d[k] / length for k in range(3))
                    c = 0 if v.get("dampCutoffHz") else (v.get("beamDamp") or 0)
                    s = v["beamSpring"] * stability.DT ** 2 + 2 * c * stability.DT
                    energy.append((s * stretch * stretch, i))
                total, got = sum(e for e, _ in energy), 0.0
                f = max(0.85, (watch[n] - 0.02) / mode["lambda"])
                for e, i in sorted(energy, reverse=True):
                    if got >= 0.7 * total:
                        break
                    got += e
                    a, b, _ = car.beams[i]
                    other = frozenset((mirror(a), mirror(b)))
                    for j in plain:                             # and its mirror image: the car stays symmetric
                        if j == i or frozenset(car.beams[j][:2]) == other:
                            factor[j] = min(f, factor.get(j, 1.0))
        if not over:
            break
        lowered = 0
        for i, f in sorted(factor.items()):
            a, b, v = car.beams[i]
            k = max(MIN_K, round(v["beamSpring"] * f))
            if k >= v["beamSpring"]:
                continue
            lowered += 1
            was.setdefault(i, v["beamSpring"])
            car.beams[i][2] = dict(v, beamSpring=k, beamDamp=round((v.get("beamDamp") or 0) * k / v["beamSpring"], 1))
        if not lowered:
            break
    else:
        over = over or [("?", 0)]
    if over:
        worst = max(over, key=lambda x: x[1])
        raise ValueError(f"stability: {worst[0]} stays in a mode at lambda {worst[1]:.2f}, over the {watch.get(worst[0], NODE_LAMBDA):g} "
                         "a suspension node stands: the beams there cannot be lowered to it")
    if was:
        car.notes.append(f"stability: {len(was)} beams at suspension nodes lowered so no mode there is over {NODE_LAMBDA:g} (or the "
                         "donor's own): " + ", ".join(f"{car.beams[i][0]}-{car.beams[i][1]} {k / 1e6:.1f} to "
                                                      f"{car.beams[i][2]['beamSpring'] / 1e6:.1f} MN/m" for i, k in sorted(was.items())))


def _settle(car, rim_nodes, rim_beams):
    """The structure brought under stability.TARGET: the generated beams at the nodes of a mode over it are softened;
    where there is nothing left to soften, those nodes are made heavier. A donor's beams are never changed."""
    softened, heavier = set(), 0.0
    for _ in range(ROUNDS):
        r = _lambda(car, rim_nodes, rim_beams, stability.TARGET)
        if r["lambda"] <= stability.TARGET:
            break
        done = set()
        for mode in r["modes"]:
            if mode["lambda"] <= stability.TARGET:
                continue
            top, share = [], 0.0
            for n, s in mode["nodes"]:
                top.append(n)
                share += s
                if share >= 0.6 or len(top) >= 6:
                    break
            at = [i for i, (a, b, v) in enumerate(car.beams) if a in top or b in top]
            total = sum(float(car.beams[i][2].get("beamSpring") or 0) for i in at) or 1.0
            soft = [i for i in at if i not in car.donor and car.beams[i][2].get("beamSpring", 0) > MIN_K]
            weigh = [n for n in top if n in car.nodes]
            if soft and sum(car.beams[i][2]["beamSpring"] for i in soft) / total > 0.15:
                f = max(0.6, stability.TARGET / mode["lambda"] * 0.97)
                for i in soft:
                    if i in done:
                        continue
                    done.add(i)
                    softened.add(i)
                    v = car.beams[i][2]
                    k = max(MIN_K, round(v["beamSpring"] * f))
                    car.beams[i][2] = dict(v, beamSpring=k, beamDamp=round((v.get("beamDamp") or 0) * k / v["beamSpring"], 1))
            else:
                if not weigh:                               # only rim nodes move: the car's nodes tied to them
                    weigh = [n for a, b, _ in rim_beams for n in (a, b) if n in car.nodes and (a in top or b in top)]
                for n in weigh:
                    if n in done:
                        continue
                    done.add(n)
                    kg = round(car.kg[n] * min(1.25, mode["lambda"] / stability.TARGET * 1.02), 3)
                    heavier += kg - car.kg[n]
                    car.kg[n] = kg
        if not done:
            break
    if softened or heavier:
        car.notes.append(f"stability: {len(softened)} generated beams softened and {heavier:.1f} kg added to reach "
                         f"lambda {stability.TARGET:g}")


def _free(car, rim_nodes, rim_beams, placed, welds):
    """(free motions beyond a rigid body's, the nodes that move in them) with the springs holding their length."""
    nodes, _, beams = _whole(car, rim_nodes, rim_beams)
    cond = [chassis.along(nodes, a, b) for a, b, v in beams
            if (v.get("beamSpring") or 0) > 0 and "SUPPORT" not in str(v.get("beamType", ""))]
    for a, b in welds:
        cond += chassis.welded(nodes, a, b)
    for pl in placed.values():
        cond += [chassis.along(nodes, a, b) for a, b, _ in pl["hydros"]]
        for rec in pl["slides"]:
            links = pl["rails"][rec["railName"]]["links:"]
            cond += chassis.across(nodes, rec["id"], links[0], links[-1])
        cond += [chassis.hinge(nodes, *t[:4]) for t in pl["torsion"] + pl["torsion_hydros"]]
    return chassis.free_motions(nodes, list(nodes), cond)


def _zero_beams(car):
    """The |NORMAL beams without stiffness, a donor's dampers (springless, with damping) left aside."""
    return [(a, b) for i, (a, b, v) in enumerate(car.beams) if stability.is_normal(v) and not (v.get("beamSpring") or 0) > 0
            and not (i in car.donor and (v.get("beamDamp") or 0) > 0)]


def axle_y(wheels, AX):
    """The y of an axle: the mean of its wheel centres."""
    at = [w["centre"][1] for c, w in wheels.items() if c[0] == AX]
    return sum(at) / len(at)


def _verify(car, rim_nodes, rim_beams, placed):
    """A donor car is not written unless it passes: the step's limit, no beam without stiffness, no free node."""
    lam = _lambda(car, rim_nodes, rim_beams, stability.TARGET)
    zero = _zero_beams(car)
    free, loose = _free(car, rim_nodes, rim_beams, placed, _welds(car))
    wrong = []
    if lam["lambda"] > stability.TARGET + 0.005:
        wrong.append(f"lambda {lam['lambda']:.2f} over {stability.TARGET:g} at {', '.join(n for n, _ in lam['modes'][0]['nodes'][:4])}")
    if zero:
        wrong.append(f"{len(zero)} beams without stiffness ({', '.join(a + '-' + b for a, b in zero[:4])})")
    if free:
        wrong.append(f"{free} free motions, nodes without support: {', '.join(loose[:8])}")
    if wrong:
        raise ValueError("the car would not stand in the game: " + "; ".join(wrong))
    return {"lambda": lam["lambda"], "zero_beams": len(zero), "free_motions": free}


# ---------------------------------------------------------------- the chassis from the mesh, and the mass

def _envelope(car, placed, wheels, rubber, lock):
    """hull.Envelope of the placed modules: the wheels and the nodes that move, over their travel and lock."""
    from . import hull
    rings = []
    for c, w in sorted(wheels.items()):
        radius, width = rubber[c[0]][:2]
        turns = range(-5, 6) if c[0] == "F" else (0,)
        for dz in (-TRAVEL, -TRAVEL / 2, 0.0, TRAVEL / 2, TRAVEL):
            for t in turns:
                a = math.radians(lock * t / 5)
                centre = [w["centre"][0], w["centre"][1], w["centre"][2] + dz]
                rings.append((centre, [math.cos(a), math.sin(a), 0.0], radius, width))
    moving = []
    for AX, pl in sorted(placed.items()):
        held = set(pl["anchors"])
        for n in sorted(set(pl["map"].values()) - held):
            if n in car.nodes:
                p = car.nodes[n]
                moving += [(f"the suspension node {n}", [p[0], p[1], p[2] + dz])
                           for dz in (-TRAVEL, -TRAVEL / 2, 0.0, TRAVEL / 2, TRAVEL)]
    return hull.Envelope(rings, moving)


def _triangles(spec, yf, zg):
    """The mesh triangles a chassis is taken from: given, or read from the body's mesh files, the running gear and the mud
    flaps left out by name."""
    chas = spec["chassis"]
    if chas.get("triangles") is not None:
        return chas["triangles"]
    if not (spec.get("svj") and chas.get("files")):
        raise ValueError("chassis from the mesh: give the svj and its mesh files, or the triangles")
    from . import fit
    try:
        tris = fit.mesh_surface(spec["svj"], chas["files"], yf, zg, without=NOT_CHASSIS)
    except ImportError:
        raise ValueError("a chassis from the mesh needs numpy")
    if tris is None:
        raise ValueError("chassis from the mesh: the files hold no body mesh")
    return tris


def _outside_wheels(tris, wheels, rubber):
    """(the triangles without those lying inside a wheel's cylinder, how many there were): what a mesh draws of a wheel,
    its brake and hub under whatever name is no part of the body."""
    from . import hull
    np = hull._numpy()
    t = np.asarray(tris, dtype=float)
    keep = np.ones(len(t), dtype=bool)
    for c, w in sorted(wheels.items()):
        radius, width = rubber[c[0]][:2]
        d = t - np.asarray(w["centre"], dtype=float)
        inside = (np.abs(d[:, :, 0]) <= width / 2 + WHEEL_PAD) & (np.hypot(d[:, :, 1], d[:, :, 2]) <= radius + WHEEL_PAD)
        keep &= ~inside.all(axis=1)
    return t[keep], int((~keep).sum())


def _near_triangle(p, a, b, c):
    """The distance of point p from the triangle abc."""
    def sub(x, y):
        return [x[i] - y[i] for i in range(3)]

    def dot(x, y):
        return sum(i * j for i, j in zip(x, y))

    def cross(x, y):
        return [x[1] * y[2] - x[2] * y[1], x[2] * y[0] - x[0] * y[2], x[0] * y[1] - x[1] * y[0]]
    n = cross(sub(b, a), sub(c, a))
    size = math.sqrt(dot(n, n))
    if size > 1e-9:
        n = [v / size for v in n]
        h = dot(sub(p, a), n)
        q = [p[i] - h * n[i] for i in range(3)]
        if all(dot(cross(sub(y, x), sub(q, x)), n) >= -1e-12 for x, y in ((a, b), (b, c), (c, a))):
            return abs(h)

    def edge(x, y):
        d = sub(y, x)
        f = min(1.0, max(0.0, dot(sub(p, x), d) / (dot(d, d) or 1.0)))
        return math.dist(p, [x[i] + f * d[i] for i in range(3)])
    return min(edge(a, b), edge(b, c), edge(c, a))


def _no_self_contact(car, triangles):
    """A node that collides with its own car and sits at rest nearer than SELF_GAP to a collision triangle it is no corner
    of is pushed off it for good, loading everything it hangs on: it gets selfCollision false (its collision with the
    world stays)."""
    off = []
    for n, p in car.nodes.items():
        if not car.props[n].get("selfCollision"):
            continue
        near = min((_near_triangle(p, *[car.nodes[x] for x in t]) for t in triangles if n not in t), default=None)
        if near is not None and near < SELF_GAP:
            car.props[n]["selfCollision"] = False
            off.append(f"{n} {near * 1000:.0f} mm")
    if off:
        car.notes.append(f"chassis: selfCollision off on {len(off)} nodes that rest under {SELF_GAP * 1000:.0f} mm from a "
                         "collision triangle: " + ", ".join(off))


def _clear_of_ground(car, ground=0.0):
    """The lowest node's height over the ground at rest, m; ValueError under LOW: the car would drag on it."""
    low = sorted((p[2] - ground, n) for n, p in car.nodes.items())
    under = [f"{n} {z * 1000:.0f} mm" for z, n in low if z < LOW]
    if under:
        raise ValueError(f"nodes under {LOW * 1000:.0f} mm from the ground at rest, the car would drag: {', '.join(under[:8])}")
    return low[0]


def _mesh_nodes(car, spec, placed, wheels, rubber, yf, zg):
    """The chassis nodes cut from the mesh, added to the car: (the shape, the envelope)."""
    from . import hull
    lock = max(LOCK, float((spec.get("steering") or {}).get("lock_deg") or 0))
    env = _envelope(car, placed, wheels, rubber, lock)
    axle = {AX: sum(w["centre"][1] for c, w in wheels.items() if c[0] == AX) / 2 for AX in "FR"}
    tris, gone = _outside_wheels(_triangles(spec, yf, zg), wheels, rubber)
    if gone:
        car.notes.append(f"chassis: {gone} mesh triangles inside the wheels left out of the sections")
    shape = hull.build(tris, axle["F"], axle["R"], env)
    for n, pos in shape["nodes"].items():
        car.node(n, pos, HULL_KG, group="sk_frame")
    car.notes += shape["notes"]
    return shape, env


def _share_mass(car, rim_nodes, rim_beams, want, free_ids, blocks, wheels, rubber):
    """The total and the centre of mass asked for, by the weights of the chassis's nodes (the frame's and the anchors);
    the engine and gearbox at `powertrain` kg; suspension, rims and tyres as they are. No node under what the physics
    step asks of it (_settle). Returns the report."""
    from . import massfit
    block = [n for _, ids in blocks for n in ids]
    have = sum(car.kg[n] for n in block)
    goal = max(float(want.get("powertrain") or POWERTRAIN_KG), POWERTRAIN_KG)
    if have > goal:
        for n in block:
            car.kg[n] = round(car.kg[n] * goal / have, 3)
    wheel = [(w["centre"], rubber[c[0]][2]) for c, w in sorted(wheels.items())]
    free_ids = sorted(set(free_ids) - set(block))
    first = {n: car.kg[n] for n in free_ids}
    floor = {n: NODE_FLOOR for n in free_ids}
    total, cg_y = float(want["total"]), float(want["cg_x"])

    def pos(n):
        return car.nodes[n] if n in car.nodes else rim_nodes[n]
    for turn in range(ROUNDS):
        fixed = [(pos(n), k) for n, k in sorted(car.kg.items()) if n not in floor] + wheel
        kg = massfit.share({n: (car.nodes[n], first[n]) for n in free_ids}, fixed, floor, total, cg_y, want.get("inertia"),
                           want.get("cg_z"))
        for n, k in kg.items():
            car.kg[n] = round(max(floor[n], k), 3)
        lam = _lambda(car, rim_nodes, rim_beams, stability.TARGET)["lambda"]
        if lam <= stability.TARGET:
            break
        before = dict(car.kg)
        _settle(car, rim_nodes, rim_beams)
        for n in free_ids:
            if car.kg[n] > before[n] + 1e-6:
                floor[n] = car.kg[n]
    m, centre, inertia = massfit.totals([(pos(n), k) for n, k in car.kg.items()] + wheel)
    groups = {"chassis frame": [n for n in free_ids if car.props[n].get("group") == "sk_frame"],
              "engine and gearbox": block}
    groups["anchors"] = [n for n in free_ids if n not in set(groups["chassis frame"])]
    out = {"total": round(m, 1), "cg_x": round(centre[1], 4), "cg_height": round(centre[2], 4),
           "inertia": {k: round(v) for k, v in inertia.items()},
           "groups": {k: round(sum(car.kg[n] for n in v), 1) for k, v in groups.items()},
           "wheels": {AX: round(rubber[AX][2], 1) for AX in sorted(rubber)},
           "at_floor": sum(1 for n in free_ids if car.kg[n] <= floor[n] + 0.01)}
    out["groups"]["suspension and rims"] = round(sum(car.kg.values()) - sum(out["groups"].values()), 1)
    out["off"] = {"total_pct": round(100 * (m / total - 1), 2), "cg_x_mm": round(1000 * (centre[1] - cg_y), 1)}
    car.notes.append(f"mass: {m:.1f} kg with wheels (asked {total:g}), centre {centre[1]:.3f} m behind the front axle (asked "
                     f"{cg_y:g}), {centre[2]:.3f} high; inertia " + ", ".join(f"{k} {v:.0f}" for k, v in inertia.items()))
    return out


def _mounts(car, placed, spec):
    """{axle: (left, right)}: each axle's strut or damper tops, the anchors nearest the SVJ's spring mounts (the highest
    anchors without them)."""
    out = {}
    for AX, pl in placed.items():
        pair = []
        for side, c in ((1, AX + "L"), (-1, AX + "R")):
            ends = [n for n in pl["anchors"] if car.nodes[n][0] * side > 0]
            corner = ((spec.get("svj") or {}).get("suspension") or {}).get(c) or {}
            at = (corner.get("spring") or {}).get("inboard_mount")
            if ends and at:
                at = svjmod.from_sae(at, 0.0, 0.0)
                pair.append(min(sorted(ends), key=lambda n: math.dist(car.nodes[n], at)))
            elif ends:
                pair.append(max(sorted(ends), key=lambda n: car.nodes[n][2]))
        if len(pair) == 2:
            out[AX] = tuple(pair)
    return out


def _shell_beams(car, made):
    """[(a, b, k)]: the stiff beams among the chassis's nodes."""
    inside = set(made["chassis"])
    return [(a, b, float(v["beamSpring"])) for a, b, v in car.beams if a in inside and b in inside
            and stability.is_normal(v) and (v.get("beamSpring") or 0) > 0]


def _stiffen(car, placed, made, env, spec, want):
    """Beams added where the twist stretches hardest, when the chassis is under `want` Nm/deg. Returns the number."""
    from . import hull
    mounts = _mounts(car, placed, spec)
    if len(mounts) != 2 or not want:
        return 0
    beams = _shell_beams(car, made)
    if hull.torsion(car.nodes, beams, mounts["F"], mounts["R"]) >= want:
        return 0
    have = {frozenset(x[:2]) for x in car.beams}
    ids = [n for n in made["chassis"] if n in car.nodes]
    cands = [(a, b) for i, a in enumerate(ids) for b in ids[i + 1:] if frozenset((a, b)) not in have
             and chassis.MIN_BEAM <= math.dist(car.nodes[a], car.nodes[b]) <= BRACE_REACH
             and env.segment(car.nodes[a], car.nodes[b])[0] >= 0]
    new = hull.braces(car.nodes, beams, mounts["F"], mounts["R"], cands, BRACES)
    for a, b in new:
        made["beams"].append(len(car.beams))
        car.beam(a, b, _joining_values(car, a, b))
    return len(new)


def _chassis_checks(car, placed, made, env, spec):
    """The least clearance of the chassis (its nodes and the beams generated for it) and its torsional stiffness."""
    from . import hull
    worst = min(((env.clearance(car.nodes[n])[0], env.clearance(car.nodes[n])[1], n) for n in made["nodes"]), key=lambda x: x[0])
    for i in made["beams"]:
        a, b = car.beams[i][:2]
        got = env.segment(car.nodes[a], car.nodes[b])
        if got[0] < worst[0]:
            worst = (got[0], got[1], f"{a}-{b}")
    spread = sorted((_spread(car.nodes, n, _partners(car, n)), n) for n in made["nodes"])
    weak = [f"{n} {s:.2f}" for s, n in spread if s < MIN_SPREAD]
    if weak:
        car.notes.append(f"chassis: nodes held nearly in one plane (spread under {MIN_SPREAD:g}): {', '.join(weak)}")
    mounts = _mounts(car, placed, spec)
    torsion = None
    if len(mounts) == 2:
        torsion = round(hull.torsion(car.nodes, _shell_beams(car, made), mounts["F"], mounts["R"]))
    car.notes.append(f"chassis: {len(made['nodes'])} nodes cut from the mesh, {len(made['triangles'])} collision triangles; least "
                     f"clearance {worst[0] * 1000:.0f} mm ({worst[2]} to {worst[1]}); torsional stiffness {torsion} Nm/deg")
    return {"clearance_mm": round(worst[0] * 1000, 1), "clearance_at": f"{worst[2]} to {worst[1]}", "torsion_nm_deg": torsion,
            "torsion_between": mounts, "least_spread": round(spread[0][0], 3), "least_spread_node": spread[0][1]}


# ---------------------------------------------------------------- static camber and toe

def _align(car, rim_nodes, rim_beams, wheels, svj):
    """The SVJ's static camber and toe on every wheel that states them (alignment.py): {corner: the wheel's angles where
    its beams and torsion bars hold it, deg, against the SVJ's}."""
    from . import alignment, fit, svj_points
    pos = dict(car.nodes, **rim_nodes)
    targets, want = {}, {}
    for c, w in sorted(wheels.items()):
        camber, toe, _ = fit.svj_alignment((((svj or {}).get("suspension") or {}).get(c) or {}).get("alignment"))
        if camber is None and toe is None:
            continue
        camber, toe = camber or 0.0, toe or 0.0
        want[c] = (math.degrees(camber), math.degrees(toe))
        targets.update(alignment.turned(pos, w["node1"], w["node2"], camber, toe))
    if not want:
        return {}
    beams, bars = alignment.aimed(pos, targets, [(a, b, v) for a, b, v in car.beams], car.torsion)
    for i, (a, b, v) in enumerate(beams):
        if v is not car.beams[i][2]:
            car.beams[i][2] = v
    car.torsion = bars
    out = {}
    for c in sorted(want):
        pair = [wheels[c]["node1"], wheels[c]["node2"]]
        at = alignment.equilibrium(pos, pair, beams + rim_beams, bars)
        camber, toe = svj_points.camber_toe(at, *pair)
        out[c] = {"camber_deg": round(camber, 3), "toe_deg": round(toe, 3), "svj_camber_deg": round(want[c][0], 3),
                  "svj_toe_deg": round(want[c][1], 3)}
        if abs(camber - want[c][0]) > 0.1 or abs(toe - want[c][1]) > 0.1:
            raise ValueError(f"alignment: {c} would rest at camber {camber:.2f} and toe {toe:.2f} deg, the SVJ's are "
                             f"{want[c][0]:.2f} and {want[c][1]:.2f}")
    car.notes.append("static alignment: " + ", ".join(f"{c} camber {v['camber_deg']:.2f} toe {v['toe_deg']:.2f} deg" for c, v in out.items()))
    return out


def _off_axis(car, ref, n, axis):
    """Degrees between the direction from node ref to node n and the +axis."""
    d = _sub(car.nodes[n], car.nodes[ref])
    length = math.sqrt(_dot(d, d))
    return math.degrees(math.acos(max(-1.0, min(1.0, d[axis] / length)))) if length > 1e-9 else 180.0


def _ref_set(car, ref, among):
    """{"back", "left", "up": the nearest node of `among` along that axis from ref (the straightest of the near ones, in
    steps of 3 degrees), or None}."""
    out = {}
    for name, axis in REF_AXES:
        ok = [(int(_off_axis(car, ref, n, axis) // 3), math.dist(car.nodes[n], car.nodes[ref]), n) for n in among
              if n != ref and math.dist(car.nodes[n], car.nodes[ref]) >= REF_REACH and _off_axis(car, ref, n, axis) <= REF_ANGLE]
        out[name] = min(ok)[2] if ok else None
    return out


def _spread(nodes, node, partners):
    """How far from one plane the beams from `node` to `partners` lie: the smallest singular value of their unit vectors.
    0: all in a plane (or fewer than three), the node is free to swing out of it; 1: three square to each other."""
    m = [[0.0] * 3 for _ in range(3)]
    for p in partners:
        d = [nodes[p][i] - nodes[node][i] for i in range(3)]
        length = math.sqrt(sum(x * x for x in d))
        if length > 1e-6:
            for i in range(3):
                for j in range(3):
                    m[i][j] += d[i] * d[j] / length ** 2
    # the smallest eigenvalue of a symmetric 3 x 3 matrix, in closed form
    q = (m[0][0] + m[1][1] + m[2][2]) / 3
    off = m[0][1] ** 2 + m[0][2] ** 2 + m[1][2] ** 2
    p = math.sqrt((sum((m[i][i] - q) ** 2 for i in range(3)) + 2 * off) / 6)
    if p < 1e-12:
        return math.sqrt(max(q, 0.0))
    b = [[(m[i][j] - (q if i == j else 0.0)) / p for j in range(3)] for i in range(3)]
    det = (b[0][0] * (b[1][1] * b[2][2] - b[1][2] * b[2][1]) - b[0][1] * (b[1][0] * b[2][2] - b[1][2] * b[2][0])
           + b[0][2] * (b[1][0] * b[2][1] - b[1][1] * b[2][0]))
    phi = math.acos(max(-1.0, min(1.0, det / 2))) / 3
    return math.sqrt(max(q + 2 * p * math.cos(phi + 2 * math.pi / 3), 0.0))


def _partners(car, node):
    """The nodes a |NORMAL beam with stiffness ties `node` to."""
    return list(dict.fromkeys(b if a == node else a for a, b, v in car.beams
                              if node in (a, b) and stability.is_normal(v) and (v.get("beamSpring") or 0) > 0))


def _hold_sideways(car, node, among, allow=None):
    """A generated node tied only to nodes of one side lies nearly in a plane with them and swings out of it (a reference
    node that does turns the car's axes as it drives): it is tied to the mirror images of its partners too, two at least,
    and to whatever else it takes to reach MIN_SPREAD. ValueError where nothing does."""
    held = _partners(car, node)
    if _spread(car.nodes, node, held) >= MIN_SPREAD:
        return

    def fits(n):
        return n != node and n not in held and math.dist(car.nodes[n], car.nodes[node]) >= chassis.MIN_BEAM \
            and (not allow or allow(node, n))
    mirrors = []
    for p in held:
        at = [-car.nodes[p][0], car.nodes[p][1], car.nodes[p][2]]
        mirrors += [n for n in car.nodes if fits(n) and math.dist(car.nodes[n], at) < 0.003 and n not in mirrors]
    added = []
    for n in mirrors:
        if len(added) >= 2 and _spread(car.nodes, node, held) >= MIN_SPREAD:
            break
        held.append(n)
        added.append(n)
    while _spread(car.nodes, node, held) < MIN_SPREAD:
        best = max((n for n in among if fits(n)), key=lambda n: (_spread(car.nodes, node, held + [n]), n), default=None)
        if best is None or _spread(car.nodes, node, held + [best]) <= _spread(car.nodes, node, held) + 1e-6:
            raise ValueError(f"chassis: {node}'s beams lie nearly in one plane (spread {_spread(car.nodes, node, held):.2f}, "
                             f"{MIN_SPREAD:g} asked) and no node clear of the wheels holds it out of it")
        held.append(best)
        added.append(best)
    for n in added:
        car.beam(node, n, _joining_values(car, node, n))


def _new_ref(car, ref, axis, among, env):
    """A node of its own straight along `axis` from ref, braced to the structure, clear of the wheels and the moving nodes
    (env): its id, or None where there is no such place."""
    name = "bfref" + "lbu"[axis]
    held = [(a, b) for a, b, v in car.beams if v.get("beamSpring")]
    allow = (lambda a, b: env.segment(car.nodes[a], car.nodes[b])[0] >= 0) if env else None
    for d in (REF_NEW, 0.3, 0.5, 0.25, 0.65, -REF_NEW, -0.3, -0.6):
        pos = list(car.nodes[ref])
        pos[axis] = round(pos[axis] + d, 4)
        if d < 0 or (env and env.clearance(pos)[0] < 0):    # (the game reads the axis' sense: along it only)
            continue
        if any(math.dist(pos, p) < chassis.MIN_BEAM for p in car.nodes.values()):
            continue
        car.node(name, pos, 4.0, group="sk_frame")
        new = chassis.mount(car.nodes, [name], among, held, allow) + [(name, ref)]
        if len(new) >= 3 and (not env or env.segment(car.nodes[name], car.nodes[ref])[0] >= 0):
            for a, b in new:
                if not any({x[0], x[1]} == {a, b} for x in car.beams):
                    car.beam(a, b, _joining_values(car, a, b))
            _hold_sideways(car, name, among, allow)
            return name
        for table in (car.nodes, car.kg, car.props, car.ks, car.cs):
            table.pop(name, None)
    return None


def _square_refs(car, among, env):
    """[ref, back, left, up] within REF_SQUARE of the vehicle's axes: ref low on the right with its mirror node as left, back
    and up nodes of the structure that are straight enough, else new ones."""
    low = min(car.nodes[n][2] for n in among)
    mid = (min(car.nodes[n][1] for n in among) + max(car.nodes[n][1] for n in among)) / 2
    choices = []
    for ref in sorted(among):
        p = car.nodes[ref]
        if p[0] >= -REF_REACH / 2:
            continue
        left = next((n for n in sorted(among) if math.dist(car.nodes[n], [-p[0], p[1], p[2]]) < 1e-3), None)
        if left is None:
            continue
        found = {}
        for name, axis in (("back", 1), ("up", 2)):
            ok = [(math.dist(p, car.nodes[n]), n) for n in among if n != ref and math.dist(p, car.nodes[n]) >= REF_REACH
                  and _off_axis(car, ref, n, axis) <= REF_SQUARE]
            found[name] = min(ok)[1] if ok else None
        cost = sum(1 for v in found.values() if not v) + 2 * (p[2] - low) + 0.5 * abs(p[1] - mid)
        choices.append((cost, ref, left, found))
    for _, ref, left, found in sorted(choices, key=lambda c: c[:2]):
        ids, made = [ref, found["back"], left, found["up"]], []
        for at, axis in ((1, 1), (3, 2)):
            if ids[at] is None:
                ids[at] = _new_ref(car, ref, axis, among, env)
                if ids[at] is None:
                    break
                made.append(ids[at])
        if all(ids):
            for n in made:
                car.notes.append(f"reference nodes: {n} added straight from {ref} and braced")
            return ids
        for n in made:                                      # not this ref: its new node taken out again
            car.beams = [x for x in car.beams if n not in (x[0], x[1])]
            for table in (car.nodes, car.kg, car.props, car.ks, car.cs):
                table.pop(n, None)
    raise ValueError(f"no reference nodes within {REF_SQUARE} deg of the vehicle's axes")


def _ref_nodes(car, among, env=None, square=False):
    """The refNodes table: BeamNG reads the vehicle's axes from them, so ref, back, left and up must be nearly square
    (back along +y, left +x, up +z, within REF_ANGLE), as the vanilla cars'. among: nodes of the rigid structure (the
    frame's, a module's anchors; never a suspension's). ref is taken low on the right side. Where no set of them is
    square enough, the missing ones are new nodes braced to the structure."""
    low = min(car.nodes[n][2] for n in among)
    mid = (min(car.nodes[n][1] for n in among) + max(car.nodes[n][1] for n in among)) / 2

    def cost(ref, found):
        worst = max(_off_axis(car, ref, found[name], axis) for name, axis in REF_AXES if found[name])
        return (worst / 10 + 2 * (car.nodes[ref][2] - low) + 2 * max(0.0, car.nodes[ref][0])
                + 0.5 * abs(car.nodes[ref][1] - mid))
    best = None
    for ref in among:
        found = _ref_set(car, ref, among)
        if all(found.values()) and (best is None or cost(ref, found) < best[0]):
            best = (cost(ref, found), ref, found)
    if best:
        _, ref, found = best
    else:
        def score(ref):
            return (-sum(1 for v in _ref_set(car, ref, among).values() if v), car.nodes[ref][2] + car.nodes[ref][0])
        ref = min(among, key=score)
        found = _ref_set(car, ref, among)
        for name, axis in REF_AXES:
            if found[name]:
                continue
            new = "bfref" + name[0]
            pos = list(car.nodes[ref])
            pos[axis] += REF_NEW
            car.node(new, pos, 4.0, group="sk_frame")
            held = [(a, b) for a, b, v in car.beams if v.get("beamSpring")]
            for a, b in chassis.mount(car.nodes, [new], among, held) + [(new, ref)]:
                if not any({x[0], x[1]} == {a, b} for x in car.beams):
                    car.beam(a, b, _joining_values(car, a, b))
            _hold_sideways(car, new, among)
            found[name] = new
            car.notes.append(f"reference nodes: none of the structure is {name} of {ref}: {new} added and braced")
    ids = [ref] + [found[name] for name, _ in REF_AXES]
    off = {name: _off_axis(car, ref, found[name], axis) for name, axis in REF_AXES}
    if square and max(off.values()) > REF_SQUARE:           # a donor car: the game takes its direction from these
        ids = _square_refs(car, among, env)
        ref, found = ids[0], {name: n for (name, _), n in zip(REF_AXES, ids[1:])}
        off = {name: _off_axis(car, ref, found[name], axis) for name, axis in REF_AXES}
    if any(a > REF_ANGLE for a in off.values()) or any(math.dist(car.nodes[ref], car.nodes[n]) < REF_REACH for n in ids[1:]):
        raise ValueError("no square set of reference nodes: " + ", ".join(f"{n} {a:.0f} deg off" for n, a in off.items()))
    car.notes.append(f"reference nodes: ref {ref}, " + ", ".join(f"{name} {found[name]} ({off[name]:.1f} deg)" for name, _ in REF_AXES))
    return [["ref:", "back:", "left:", "up:"], ids]


def build(car_json):
    """The vehicle's files: {"files": {path: text}, "notes": [...], "counts": {...}}. car: {"id", "name", "brand",
    "sketch": {"parts", "opts"}, "wheels": {corner: {"center" (SVJ m), "hub"?, "steered"?, "driven"?}}, "layout",
    "engine": {"source", "torque", "idle_rpm", "max_rpm", "position" (SVJ m)?}, "gearbox": {"source", "ratios"},
    "final_drive", "tyre": {"front", "rear"} (sources), "rim": {"front", "rear"}, "steering": {"lock_deg", "turns"},
    "brakes": {"front", "rear"} (Nm), "fuel_l"}."""
    spec = json.loads(car_json)
    vid = spec["id"]
    if not re.fullmatch(r"[a-z0-9_]+", vid or ""):
        raise ValueError("the vehicle id must be lower case letters, digits and _")
    yf, zg = 0.0, 0.0                                       # front axle at y = 0, ground at z = 0
    car = _Car()
    donor_spec = spec.get("suspension_donor") or {}
    cut = (spec.get("chassis") or {}).get("from")           # "mesh": the frame is cut from the body mesh, not sketched
    if cut not in (None, "mesh"):
        raise ValueError(f"chassis from {cut}: only from the mesh")
    donors, infos = {}, {}
    if donor_spec:                                          # the suspension of a vanilla car: the sketch is the frame only
        from . import susp_donor
        for key, AX in (("front", "F"), ("rear", "R")):
            d = donor_spec.get(key)
            if d and d.get("model"):
                donors[AX] = susp_donor.extract(d["model"], AX, d.get("config"))
                if d.get("svj_points"):                     # its pivots, joints, mounts and rack on the SVJ's points
                    from . import svj_points
                    if not spec.get("svj"):
                        raise ValueError("suspension_donor svj_points: the spec needs the svj")
                    own = susp_donor.node_lambda(donors[AX], DONOR_RIM_KG)
                    donors[AX], infos[AX] = svj_points.apply(donors[AX], spec["svj"], key)
                    infos[AX]["proven"] = own
                    if infos[AX].get("turns"):              # the SVJ's turns lock to lock
                        spec = dict(spec, steering=dict(spec.get("steering") or {}, turns=infos[AX]["turns"]))
        if not donors:
            raise ValueError("suspension_donor: a vehicle for the front, the rear or both")
        if not cut:
            sk = dict(spec["sketch"])
            sk["parts"] = [p for p in sk["parts"] if skeleton.kind_of(p["name"]) not in ("link", "damper")]
            spec = dict(spec, sketch=sk)
    if cut and set(donors) != {"F", "R"}:
        raise ValueError("chassis from the mesh: a donor's suspension on both axles")
    if spec.get("alignment") and set(infos) != {"F", "R"}:
        raise ValueError("alignment: the donors' suspensions on the SVJ's points (svj_points) on both axles")
    if spec.get("mass") and set(infos) != {"F", "R"}:
        raise ValueError("mass: the donors' suspensions on the SVJ's points (svj_points) on both axles")
    res = {"nodes": {}, "parts": [{"name": "frame", "kind": "frame"}]} if cut else _structure(car, spec["sketch"], yf, zg)
    frame = [n for n, v in res["nodes"].items() if not v["reference"] and not v["helper"]
             and any(p["kind"] == "frame" for p in res["parts"] if p["name"] in v["parts"])]
    if len(frame) < 4 and not cut:
        raise ValueError("the sketch needs a frame part (a structure, not a suspension link) with four nodes or more")
    layout = (spec.get("layout") or "RWD").upper()
    if layout not in DRIVETRAIN:
        raise ValueError(f"layout {layout}: one of {', '.join(DRIVETRAIN)}")

    # wheels: the rim and tyre parts of the user's install as slots of a hub part per axle (their own axle nodes, put on
    # the wheel centres by the slot's nodeOffset, as the vanilla cars do), braced to the uprights; then a wheel data part
    # per axle with the brakes and the wheel rows, after the hub part so the rows take that axle's tyre
    wheels = {}
    for corner, w in sorted((spec.get("wheels") or {}).items()):
        if corner[0] in donors:                             # the donor's hub is the upright: no sketch part
            wheels[corner] = {"centre": svjmod.from_sae(w["center"], yf, zg), "upright_nodes": [], "steer_up": None,
                              "steer_down": None, "upright": None}
            continue
        up = _upright(res, corner, w)
        upn = [n for n in up["nodes"] if n in car.nodes]
        su, sd = _steer_axis(car, res, up["name"])
        wheels[corner] = {"centre": svjmod.from_sae(w["center"], yf, zg), "upright_nodes": upn, "steer_up": su, "steer_down": sd,
                          "upright": up["name"]}
    if len(wheels) < 3:
        raise ValueError("at least three wheels (FL, FR, RL, RR) with a centre each")
    _lock_uprights(car, wheels, frame)
    for c, w in sorted(wheels.items()):
        _hub_node(car, c, w)
    layout_driven = {"FWD": ("F",), "RWD": ("R",), "AWD": ("F", "R")}
    driven = layout_driven[layout]
    brakes = spec.get("brakes") or {}
    extra_parts, pc_parts, slots = {}, {}, [["type", "default", "description"]]
    donor_placed = {}
    rim_nodes, rim_beams = {}, []                          # the rims' axle nodes as the game places them, and their beams
    reserved = set()                                       # ids a donor's module may not take
    rubber = {}                                            # per axle: the tyre's radius and width, one wheel's mass
    if donors:
        sources = [(spec.get("engine") or {}).get("source"), (spec.get("gearbox") or {}).get("source")]
        for src in sources + [(spec.get("rim") or {}).get(a) for a in ("front", "rear")]:
            part, _ = _part(src)
            reserved |= {r.get("id") for r in _table_rows((part or {}).get("nodes"))[1] if isinstance(r.get("id"), str)}
    for ax, AX in (("front", "F"), ("rear", "R")):
        corners = [c for c in wheels if c[0] == AX]
        if not corners:
            continue
        rim, rvars = _part((spec.get("rim") or {}).get(ax))
        if not rim:
            raise ValueError(f"choose a rim for the {ax} axle (Wheels)")
        tyre_src = (spec.get("tyre") or {}).get(ax)
        tslot, tdefault = _wheel_slot(rim)
        tyre, tvars = _part(tyre_src)
        if tyre and tslot and tyre.get("slotType") == tslot:
            pc_parts[tslot] = tyre_src["part"]
            if tyre_src.get("overrides"):                       # the tyre with the user's values: a part of this car
                from . import tyres as tyremod
                name = f"{vid}_tire_{AX}"
                extra_parts[name] = tyremod.custom_part(tyre, tvars, name, tyre_src["overrides"])
                pc_parts[tslot] = name
                car.notes.append(f"{ax} tyre: {tyre_src['part']} with " + ", ".join(f"{k} {v}" for k, v in tyre_src["overrides"].items()))
        elif tyre_src:
            car.notes.append(f"{ax}: the tyre {tyre_src['part']} does not fit the rim {spec['rim'][ax]['part']} "
                             f"(it takes {tslot}); its own tyre {tdefault} is used")
        axle = _rim_axle(rim, rvars)
        if cut or spec.get("mass"):
            if not tyre or tslot not in pc_parts:
                raise ValueError(f"choose a tyre that fits the {ax} rim (Wheels)")
            worn = extra_parts.get(pc_parts[tslot]) or _resolve(copy.deepcopy(tyre), tvars)
            sizes = {k: v for row in worn.get("pressureWheels") or [] if isinstance(row, dict) for k, v in row.items()}
            if not (isinstance(sizes.get("radius"), (int, float)) and isinstance(sizes.get("tireWidth"), (int, float))):
                raise ValueError(f"{tyre_src['part']} states no radius and width")
            from . import massfit
            rubber[AX] = (sizes["radius"], sizes["tireWidth"], massfit.wheel_mass(_resolve(copy.deepcopy(rim), rvars), worn))
        cx = sum(abs(wheels[c]["centre"][0]) for c in corners) / len(corners)
        cy = sum(wheels[c]["centre"][1] for c in corners) / len(corners)
        cz = sum(wheels[c]["centre"][2] for c in corners) / len(corners)
        mid = (axle[1][2] + axle[1][3]) / 2
        offset = {"x": round(cx - mid, 4), "y": round(cy, 4), "z": round(cz, 4)}
        hub = f"{vid}_hub_{AX}"
        hbeams = [["id1:", "id2:"], {"beamType": "|NORMAL", "beamPrecompression": 1, "beamDeform": 150000, "beamStrength": "FLT_MAX"}]
        rows = [["name", "hubGroup", "group", "node1:", "node2:", "nodeS", "nodeArm:", "wheelDir"],
                {"brakeTorque": float(brakes.get(ax) or (2000 if AX == "F" else 1200)), "parkingTorque": 0 if AX == "F" else 1500,
                 "enableBrakeThermals": False, "selfCollision": False, "collision": True, "enableHubcaps": False}]
        placed = None
        if AX in donors:                                                # a donor's corner: its hub is braced to the rim as it was
            from . import susp_donor
            rim_map = {}
            for c in corners:
                w = wheels[c]
                inner, outer, _, _, rim_kg = axle[1 if w["centre"][0] >= 0 else -1]
                for n in (inner, outer):
                    car.kg.setdefault(n, rim_kg)
                    car.ks.setdefault(n, 0.0)
                    car.cs.setdefault(n, 0.0)
                rim_map[c] = (outer, inner)
            base = len(car.beams)
            placed = susp_donor.place(car, donors[AX], {c: wheels[c] for c in corners}, rim_map, reserved)
            if AX in infos:
                svj_points.place_info(placed, donors[AX], infos[AX], base)
                car.notes += infos[AX]["notes"]
            donor_placed[AX] = placed
        for c in corners:
            w = wheels[c]
            side = 1 if w["centre"][0] >= 0 else -1                      # BeamNG x: left +
            inner, outer, _, _, rim_kg = axle[side]
            w.update(node1=outer, node2=inner)
            if placed:
                wr = placed["wheel_rows"][c]
                have = set(car.nodes) | {inner, outer}
                inline = {}
                for key in ("torqueCoupling", "torqueArm", "torqueArm2", "steerAxisUp", "steerAxisDown"):
                    if wr.get(key) in have:
                        inline[key + ":"] = wr[key]
                arm = wr.get("nodeArm") if wr.get("nodeArm") in have else None
                on_rim = {x for a, b, _ in car.beams for x, y in ((a, b), (b, a)) if y in (inner, outer)}
                hubn = sorted((n for n in on_rim if n in car.nodes and n not in placed["anchors"]
                              and math.dist(car.nodes[n], w["centre"]) < 0.4), key=lambda n: math.dist(car.nodes[n], w["centre"]))
                if "torqueCoupling:" not in inline or "torqueArm:" not in inline:   # the donor's reaction nodes are not here
                    if len(hubn) >= 2:
                        arm = arm or hubn[0]
                        far = max(hubn, key=lambda n: math.dist(car.nodes[n], car.nodes[arm]))
                        inline["torqueCoupling:"], inline["torqueArm:"] = arm, far
                        car.notes.append(f"{c}: the donor's torque reaction nodes are not on this corner: taken on its hub ({arm}, {far})")
                    else:
                        raise ValueError(f"{c}: the donor's corner has no hub nodes to take the wheel's torque")
                inline.setdefault("torqueArm2:", outer)
                arm = arm or inline["torqueCoupling:"]
                rows.append([c, f"wheel_{c}", f"tire_{c}", outer, inner, 9999, arm, wr.get("wheelDir", -1 if side > 0 else 1), inline])
                continue
            for n in (inner, outer):                                    # the rim's axle nodes braced to the upright
                car.kg.setdefault(n, rim_kg)
                car.ks.setdefault(n, 0.0)
                car.cs.setdefault(n, 0.0)
                for u in w["upright_nodes"]:
                    v = car.stable(n, u)
                    for a, b in ((n, u),):
                        car.ks[a] += v["beamSpring"]
                        car.ks[b] += v["beamSpring"]
                        car.cs[a] += v["beamDamp"]
                        car.cs[b] += v["beamDamp"]
                    hbeams.append([n, u, {"beamSpring": v["beamSpring"], "beamDamp": v["beamDamp"]}])
            inline = {"torqueCoupling:": w["upright_nodes"][0], "torqueArm:": w["upright_nodes"][1 % len(w["upright_nodes"])], "torqueArm2:": outer}
            if AX == "F":
                inline.update({"steerAxisUp:": w["steer_up"], "steerAxisDown:": w["steer_down"]})
            rows.append([c, f"wheel_{c}", f"tire_{c}", outer, inner, 9999, w["upright_nodes"][0], -1 if side > 0 else 1, inline])
        ids_here = {axle[s_][i] for s_ in (1, -1) for i in (0, 1)}
        for r in _table_rows(rim.get("nodes"))[1]:
            if r.get("id") in ids_here:
                x, y, z = (_resolve(r.get(k), rvars) or 0.0 for k in ("posX", "posY", "posZ"))
                ox = offset["x"]
                rim_nodes[r["id"]] = [x + math.copysign(ox, x) if x else ox, y + offset["y"], z + offset["z"]]
        for r in _table_rows(rim.get("beams"))[1]:
            if r.get("id1") in ids_here and r.get("id2") in ids_here and "BOUNDED" not in str(r.get("beamType", "")):
                rim_beams.append((r["id1"], r["id2"], {k: _resolve(r[k], rvars) for k in ("beamSpring", "beamDamp") if k in r}))
        rim_beams += [(a, b, v) for a, b, v in hbeams[2:]]
        extra_parts[hub] = {"information": {"authors": "BeamForge", "name": f"{ax.capitalize()} hubs"}, "slotType": hub,
                            "slots": [["type", "default", "description"],
                                      [rim["slotType"], spec["rim"][ax]["part"], f"{ax.capitalize()} wheels", {"nodeOffset": offset}]],
                            "beams": hbeams}
        wd = f"{vid}_wheeldata_{AX}"
        extra_parts[wd] = {"information": {"authors": "BeamForge", "name": f"{ax.capitalize()} wheel data"}, "slotType": wd, "pressureWheels": rows}
        slots += [[hub, hub, f"{ax.capitalize()} hubs"], [wd, wd, f"{ax.capitalize()} wheel data"]]

    # powertrain
    eng = spec.get("engine") or {}
    epart, evars = _part(eng.get("source"))
    edev = (eng.get("source") or {}).get("device")
    electric = bool(edev) and isinstance((epart or {}).get(edev), dict)
    if not epart or not (electric or isinstance(epart.get("mainEngine"), dict)):
        raise ValueError("choose an engine (Powertrain, from the vanilla cars)")
    gpart, gvars = _part((spec.get("gearbox") or {}).get("source")) if not electric else (None, {})
    if not gpart and not electric:
        raise ValueError("choose a gearbox (Powertrain, from the vanilla cars)")
    eids_donor = [r.get("id") for r in _table_rows(epart.get("nodes"))[1]]
    dpos = [[_resolve(r.get(k), evars) for k in ("posX", "posY", "posZ")] for r in _table_rows(epart.get("nodes"))[1]]
    dpos = [p for p in dpos if None not in p]
    if not dpos:
        raise ValueError(f"{eng['source']['part']} has no nodes to copy")
    dc = [sum(p[i] for p in dpos) / len(dpos) for i in range(3)]
    front = [wheels[c] for c in wheels if c[0] == "F"]
    fc = [sum(w["centre"][i] for w in front) / len(front) for i in range(3)]
    target = svjmod.from_sae(eng["position"], yf, zg) if eng.get("position") else [0.0, fc[1] + (0.05 if layout == "FWD" else 0.35), fc[2] + 0.05]
    delta = [target[i] - dc[i] for i in range(3)]
    eids = _copy_nodes(car, epart, evars, delta, "engine")
    n_eb = _copy_beams(car, epart, evars, eids)
    gids = _copy_nodes(car, gpart, gvars, delta, "gearbox") if gpart else []
    n_gb = _copy_beams(car, gpart, gvars, gids + eids) if gpart else 0
    blocks = [(f"{'motor' if electric else 'engine'} ({eng['source']['part']})", eids)]
    if gids:
        blocks.append((f"gearbox ({spec['gearbox']['source']['part']})", gids))
    made = None
    if donors:                                             # the frame joins the modules; the blocks sit on both
        if cut:
            shape, env = _mesh_nodes(car, spec, donor_placed, wheels, rubber, yf, zg)
            frame = sketched = list(shape["nodes"])
        else:
            sketched = [n for n, v in res["nodes"].items() if not v["reference"] and n in car.nodes]
        anchors = [n for pl in donor_placed.values() for n in pl["anchors"]]
        swap = _merge_frame(car, sketched, anchors, donor_placed)
        frame = [n for n in frame if n not in swap]
        if len(frame) < 4:
            raise ValueError("the sketch's frame has under four nodes of its own left beside the donors' anchors")
        cabin = [n for n in sketched if n not in swap]
        allow = None
        if cut:
            from . import hull
            first = len(car.beams)
            for m in sorted(set(swap.values())):            # the body follows an anchor that stands for a frame node too
                g = car.props[m].get("group")
                g = list(g) if isinstance(g, list) else [g] if g else []
                if "sk_frame" not in g:
                    car.props[m] = dict(car.props[m], group=g + ["sk_frame"])
            triangles, pairs = hull.skin(shape, car.nodes, swap, env)
            have = {frozenset(x[:2]) for x in car.beams}
            for a, b in pairs:
                if frozenset((a, b)) not in have:
                    car.beam(a, b, _joining_values(car, a, b))
            allow = lambda a, b: env.segment(car.nodes[a], car.nodes[b])[0] >= 0      # noqa: E731
        _join(car, cabin, donor_placed, blocks, allow)
        if cut:
            made = {"nodes": cabin, "triangles": triangles, "beams": list(range(first, len(car.beams))),
                    "chassis": list(dict.fromkeys(cabin + [n for pl in donor_placed.values() for n in pl["anchors"]]
                                                  + [n for _, ids in blocks for n in ids]))}
    else:
        for label, ids in blocks:
            _mount(car, ids, frame, label)

    main_engine = _resolve(copy.deepcopy(epart[edev] if electric else epart["mainEngine"]), evars)
    main_engine.update({"torque": [["rpm", "torque"]] + [[float(r), float(t)] for r, t in (eng.get("torque") or [])] if eng.get("torque") else main_engine.get("torque"),
                        "energyStorage": "mainBattery" if electric else ["mainTank"], "thermalsEnabled": False})
    if electric:
        main_engine["uiName"] = "Motor"
        for k in ("electricsThrottleName", "electricsThrottleFactorName"):   # a donor's split front / rear throttles
            main_engine.pop(k, None)
    if eng.get("idle_rpm") and not electric:
        main_engine["idleRPM"] = float(eng["idle_rpm"])
    for k, key in (("inertia", "inertia"), ("friction", "friction")) + ((("engine_brake", "engineBrakeTorque"),) if not electric else ()):
        if isinstance(eng.get(k), (int, float)):
            main_engine[key] = float(eng[k])
    if isinstance(eng.get("mass"), (int, float)) and eids:     # the engine's mass: its block's node weights scaled to it
        k = eng["mass"] / sum(car.kg[n] for n in eids)
        for n in eids:
            car.kg[n] = round(car.kg[n] * k, 3)
    if eng.get("max_rpm") and electric:
        main_engine["maxRPM"] = float(eng["max_rpm"])
    elif eng.get("max_rpm"):
        main_engine.update(maxRPM=float(eng["max_rpm"]), revLimiterRPM=float(eng["max_rpm"]), hasRevLimiter=True)
    if eng.get("torque") and not electric:                  # the donor block's damage limits, raised to the given curve's
        peak = max(float(t) for _, t in eng["torque"])
        rated = main_engine.get("maxTorqueRating")
        if isinstance(rated, (int, float)) and rated < peak:
            main_engine["maxTorqueRating"] = round(peak * 1.2)
            car.notes.append(f"engine: rated for {rated:g} Nm, raised to {main_engine['maxTorqueRating']} for the SVJ's {peak:.0f}")
        spun = main_engine.get("maxPhysicalRPM")
        if isinstance(spun, (int, float)) and eng.get("max_rpm") and spun < float(eng["max_rpm"]):
            main_engine["maxPhysicalRPM"] = round(float(eng["max_rpm"]) * 1.08)
    main_engine.pop("turbocharger", None) if eng.get("torque") else None
    main_engine["torqueReactionNodes:"] = [n for n in (main_engine.get("torqueReactionNodes:") or []) if n in car.nodes] or eids[:3]
    for k in ("waterDamage", "radiator", "engineBlock", "particulates"):
        main_engine.pop(k, None)
    fuel = main_engine.get("requiredEnergyType") or "gasoline"

    grows = [r for r in ((gpart or {}).get("powertrain") or [])[1:] if isinstance(r, list)]
    gdev = (spec.get("gearbox") or {}).get("source", {}).get("device") or "gearbox"
    gearbox = _resolve(copy.deepcopy((gpart or {}).get(gdev) or {}), gvars)
    ratios = (spec.get("gearbox") or {}).get("ratios")
    if ratios and not electric:
        old = gearbox.get("gearRatios") or [-3.5, 0]
        k = next((i for i, x in enumerate(old[:3]) if x == 0), 1)
        back = (spec.get("gearbox") or {}).get("reverse")   # the reverse ratio, when it is stated too
        head = [-abs(float(back)), 0] if back else list(old[:k + 1])
        gearbox["gearRatios"] = head + [float(x) for x in ratios]
    if "gearboxNode:" in gearbox:
        gearbox["gearboxNode:"] = [n for n in gearbox["gearboxNode:"] if n in car.nodes] or gids[:1] or eids[:1]
    fd = float(spec.get("final_drive") or (EV_REDUCTION if electric else 4.0))
    if electric:                                            # the motor drives the differentials: no gearbox
        pt = [["type", "name", "inputName", "inputIndex"], ["electricMotor", "mainMotor", "dummy", 0]]
        out_dev = "mainMotor"
        if fd < 5:
            car.notes.append(f"final drive {fd}: an electric motor's single reduction is usually 7 to 10")
    else:
        pt = [["type", "name", "inputName", "inputIndex"], ["combustionEngine", "mainEngine", "dummy", 0]]
        out_dev = "gearbox"
    for r in grows:                                         # the gearbox part's own chain (clutch or converter, gearbox)
        rr = _resolve(copy.deepcopy(r), gvars)
        if rr[1] == gdev:
            out_dev = rr[1]
        pt.append(rr)
    sections = {}
    for r in grows:
        if isinstance(gpart.get(r[1]), dict) and r[1] != gdev:
            sections[r[1]] = _resolve(copy.deepcopy(gpart[r[1]]), gvars)
    halfshaft = lambda c, diff, i: ["shaft", f"wheelaxle{c}", diff, i, {"uiName": f"{c} halfshaft", "friction": 0.77, "dynamicFriction": 0.0019}]   # noqa: E731
    spindle = lambda c: ["shaft", f"spindle{c}", f"wheelaxle{c}", 1, {"connectedWheel": c, "friction": 0.8, "dynamicFriction": 0.0015}]   # noqa: E731
    diffs = spec.get("diffs") or {}
    if layout == "AWD":
        split = diffs.get("split") if isinstance(diffs.get("split"), (int, float)) else 0.4
        centre = {"diffType": "open", "diffTorqueSplit": round(split, 3), "gearRatio": 1, "uiName": "Centre Differential"}
        centre.update(values.bng_diff(diffs.get("center")))
        pt.append(["differential", "differential_C", out_dev, 1, centre])
        feeds = {"F": ("differential_C", 1), "R": ("differential_C", 2)}
    else:
        feeds = {driven[0]: (out_dev, 1)}
    for ax in driven:
        src, idx = feeds[ax]
        pt.append(["shaft", f"driveshaft_{ax}", src, idx, {"friction": 0.5, "dynamicFriction": 0.0005, "uiName": f"Driveshaft {ax}"}])
        dset = {"diffType": "open", "gearRatio": fd, "uiName": f"{'Front' if ax == 'F' else 'Rear'} Differential", "defaultVirtualInertia": 0.25}
        dset.update(values.bng_diff(diffs.get("front" if ax == "F" else "rear")))
        pt.append(["differential", f"differential_{ax}", f"driveshaft_{ax}", 1, dset])
        sections[f"differential_{ax}"] = {"friction": 1.5, "dynamicFriction": 0.0007, "torqueLossCoef": 0.016}
        for i, c in enumerate((f"{ax}L", f"{ax}R"), 1):
            if c in wheels:
                pt.append(halfshaft(c, f"differential_{ax}", i))
                pt.append(spindle(c))

    # the components (fuel, driver, battery, ballast...): each one's mass on the frame nodes nearest its place
    comps = spec.get("components") or []
    if comps:
        from . import components as compmod
        added = 0.0
        for c in comps:
            if isinstance(c.get("mass"), (int, float)) and c.get("position") and c["mass"] > 0:
                for n, kg in compmod.spread(car.nodes, frame, float(c["mass"]), svjmod.from_sae(c["position"], yf, zg)).items():
                    car.kg[n] = round(car.kg[n] + kg, 3)
                added += c["mass"]
        car.notes.append(f"components: {len(comps)}, {added:.0f} kg on the frame nodes nearest each")

    vc = {}
    for part, vars_ in ((epart, evars), (gpart, gvars)):
        if isinstance((part or {}).get("vehicleController"), dict):
            vc.update(_resolve(copy.deepcopy(part["vehicleController"]), vars_))
    idle, start = main_engine.get("idleRPM"), vc.get("clutchLaunchStartRPM")
    if isinstance(idle, (int, float)) and isinstance(start, (int, float)) and start < idle:     # the donor's launch, over this idle
        for k in ("clutchLaunchStartRPM", "clutchLaunchTargetRPM"):
            if isinstance(vc.get(k), (int, float)):
                vc[k] = round(vc[k] + idle - start)
    if electric:                                            # one motor, by its name here (a donor may name a front and a rear one)
        vc.update({"shiftLogicName": "electricMotor", "motorNames": ["mainMotor"]})
        vc.setdefault("topSpeedLimitReverse", 15)
        vc.setdefault("onePedalRegenCoef", 0.85)
    if donors:                                              # the donor's steering, springs and dampers, scaled to this car's weight
        steering, srows, srails, sslides, susp_report = _donor_parts(car, donors, donor_placed, wheels, spec)
    else:
        steering = _rack(car, res, wheels, spec.get("steering") or {}, frame)
        rack_ends = [steering[0][3][0], steering[0][4][0]] if steering else []
        srows, srails, sslides, susp_report = _suspension(car, res, wheels, spec, frame, rack_ends)

    rigid = frame + [n for pl in donor_placed.values() for n in pl["anchors"]]
    held, seen = len(car.beams), set(car.nodes)
    ref_rows = _ref_nodes(car, rigid, env if cut else None, bool(donors))
    if made:                                                # its new nodes and braces: part of the chassis checked
        made["nodes"] = made["nodes"] + sorted(set(car.nodes) - seen)
        made["beams"] += list(range(held, len(car.beams)))
    checks = {}
    if donors:
        if infos:
            car.hydro_beams, car.extra = _moving(car, rim_nodes, donor_placed)
        _settle(car, rim_nodes, rim_beams)
        mass_report, braced = None, 0
        want = made and (spec["chassis"].get("torsion") or (((spec.get("svj") or {}).get("chassis") or {}).get("chassis_stiffness") or {}).get("torsional_stiffness")
                        or TORSION)
        for _ in range(BRACE_ROUNDS):                        # stiffened until the twist asked for holds after settling
            got = _stiffen(car, donor_placed, made, env, spec, want) if made else 0
            if not got:
                break
            braced += got
            _settle(car, rim_nodes, rim_beams)
        if braced:
            car.notes.append(f"chassis: {braced} braces added against twisting")
        if spec.get("mass"):
            light = [n for n in frame if n in car.nodes] + [n for pl in donor_placed.values() for n in pl["anchors"]]
            mass_report = _share_mass(car, rim_nodes, rim_beams, spec["mass"], light, blocks, wheels, rubber)
            front = (axle_y(wheels, "R") - mass_report["cg_x"]) / (axle_y(wheels, "R") - axle_y(wheels, "F"))
            for AX, pl in donor_placed.items():
                pl["corner_kg"] = mass_report["total"] * (front if AX == "F" else 1 - front) / 2
                susp_report[AX]["corner_kg"] = round(pl["corner_kg"])
        if infos:
            from . import components, suspension, svj_points
            study = suspension.study_svj(spec["svj"])
            centres = {c: w["centre"] for c, w in wheels.items()}
            for AX in sorted(infos):
                pl = donor_placed[AX]
                unsprung = components.WHEEL_KG
                if mass_report:                             # the wheel as the game weighs it, with the rim's axle nodes
                    c = next(c for c in wheels if c[0] == AX)
                    unsprung = rubber[AX][2] + car.kg[wheels[c]["node1"]] + car.kg[wheels[c]["node2"]]
                units = svj_points.set_preload(car, pl, pl["corner_kg"], unsprung)
                got = svj_points.check(car, pl, centres, study)
                susp_report[AX].update(svj_points={c: dict(got[c], **units[c]) for c in units}, steering=got.get("steering"),
                                       rack_travel=infos[AX].get("rack"))
                for c in sorted(units):
                    u, g = units[c], got[c]
                    car.notes.append(f"{c}: on the SVJ's points to {g['point_error_mm']:g} mm; spring {u['spring'] / 1000:.0f} N/mm "
                                     f"(MR {u['motion_ratio']}, {u['wheel_rate'] / 1000:.0f} at the wheel), preload {u['preload_mm']:.0f} mm, "
                                     f"{u['frequency_hz']} Hz; toe {g['toe_per_10mm']:+.3f} (SVJ {g.get('toe_svj')}), camber "
                                     f"{g['camber_per_10mm']:+.3f} (SVJ {g.get('camber_svj')}) deg per 10 mm of bump; free travel "
                                     f"+{g['free_bump_mm']} / -{g['free_rebound_mm']} mm")
            if not spec.get("alignment"):
                car.notes.append("static camber: the SVJ's is not applied (the donor's wheel setting is kept)")
        aligned = _align(car, rim_nodes, rim_beams, wheels, spec["svj"]) if spec.get("alignment") else None
        if infos:
            proven = {donor_placed[AX]["map"][n]: v for AX in infos for n, v in infos[AX]["proven"].items() if n in donor_placed[AX]["map"]}
            _limit_nodes(car, rim_nodes, rim_beams, donor_placed, proven)
        checks = _verify(car, rim_nodes, rim_beams, donor_placed)
        if aligned is not None:
            checks["alignment"] = aligned
        if mass_report:
            for AX in sorted(infos):
                for c, u in susp_report[AX]["svj_points"].items():
                    u["unsprung_kg"] = round(donor_placed[AX]["corner_kg"] - u["sprung_kg"], 1)
            checks["mass"] = mass_report
        if made:
            _no_self_contact(car, made["triangles"])
            height, lowest = _clear_of_ground(car)
            checks["lowest_mm"], checks["lowest_node"] = round(height * 1000), lowest
            checks.update(_chassis_checks(car, donor_placed, made, env, spec))
            if checks["torsion_nm_deg"] is None or checks["torsion_nm_deg"] < want:
                raise ValueError(f"chassis: {checks['torsion_nm_deg']} Nm/deg between the strut tops, under the {want:g} asked")
        car.notes.append(f"checks: lambda {checks['lambda']:.2f} (at most {stability.TARGET:g}), no beam without stiffness, "
                         f"no free node")
    else:
        lam = stability.of_structure(*_whole(car, rim_nodes, rim_beams))
        checks = {"lambda": lam["lambda"], "zero_beams": len(_zero_beams(car))}
        car.notes.append(stability.text(lam))
    if donors:
        ref = ref_rows[1][0]
        checks["ref_angles_deg"] = {name: round(_off_axis(car, ref, n, axis), 3)
                                    for (name, axis), n in zip(REF_AXES, ref_rows[1][1:])}

    # the main part
    p = {"information": {"authors": "BeamForge", "name": spec.get("name") or vid}, "slotType": "main",
         "refNodes": ref_rows,
         "cameraExternal": {"distance": 5.0, "distanceMin": 2, "offset": {"x": 0, "y": 0, "z": 0.45}, "fov": 65},
         "controller": [["fileName"], ["vehicleController", {}]],
         "powertrain": pt, **sections, "vehicleController": vc, "slots": slots}
    if electric:
        kwh = float(spec.get("battery_kwh") or BATTERY_KWH)
        p.update({"mainMotor": main_engine, "energyStorage": [["type", "name"], ["electricBattery", "mainBattery"]],
                  "mainBattery": {"energyType": "electricEnergy", "batteryCapacity": kwh, "startingCapacity": kwh}})
        snd = main_engine.get("soundConfig")                # the motor's sound: a section of its part, by name
        if isinstance(snd, str) and isinstance(epart.get(snd), dict):
            p[snd] = _resolve(copy.deepcopy(epart[snd]), evars)
        else:
            main_engine.pop("soundConfig", None)
        car.notes.append(f"electric: {eng['source']['part']} driving the differentials (reduction {fd}), a {kwh:.0f} kWh battery")
    else:
        p.update({"mainEngine": main_engine, "gearbox": gearbox,
                  "energyStorage": [["type", "name"], ["fuelTank", "mainTank"]],
                  "mainTank": {"energyType": fuel, "fuelCapacity": float(spec.get("fuel_l") or 50), "startingFuelCapacity": float(spec.get("fuel_l") or 50)}})
        for k in ("soundConfig", "soundConfigExhaust"):
            if isinstance(epart.get(k), dict):
                p[k] = _resolve(copy.deepcopy(epart[k]), evars)
    if steering:
        p["hydros"], p["rails"], p["slidenodes"] = steering
    if getattr(car, "torsion", None):                       # a donor's torsion bars (the hub's and the arms' hinges)
        p["torsionbars"] = [["id1:", "id2:", "id3:", "id4:"]] + car.torsion
    if getattr(car, "torsion_hydros", None):                # a donor's steering box
        p["torsionHydros"] = [["id1:", "id2:", "id3:", "id4:"]] + car.torsion_hydros
    if srails:                                              # the struts' guides
        p["rails"] = {**(p.get("rails") or {}), **srails}
        p["slidenodes"] = (p.get("slidenodes") or [["id:", "railName", "attached", "fixToRail", "tolerance", "spring", "strength", "capStrength"]]) + sslides
    if made:                                                 # the mesh chassis's shell, to hit things with; no air on it
        p["triangles"] = [["id1:", "id2:", "id3:"], {"dragCoef": 0, "liftCoef": 0}] + made["triangles"]
    cda = (spec.get("aero") or {}).get("cda")
    if cda:                                                  # the drag plate: no body, so one triangle takes the drag
        from . import aero
        plate = aero.drag_plate(car.nodes, frame, float(cda))
        if plate:
            ids, coef = plate
            p["triangles"] = (p.get("triangles") or [["id1:", "id2:", "id3:"]]) + [
                {"triangleType": "NONCOLLIDABLE", "dragCoef": coef, "liftCoef": 0}, ids]
            car.notes.append(f"aero: a drag plate on {', '.join(ids)} for a drag area of {cda} m2 (dragCoef {coef} %), no lift")
    nrows = [["id", "posX", "posY", "posZ"], {"selfCollision": False}, {"collision": True}, {"nodeMaterial": "|NM_METAL"}, {"frictionCoef": 0.5}]
    for n, pos in car.nodes.items():
        extra = {k: v for k, v in car.props[n].items() if v not in (None, "")}
        extra["nodeWeight"] = round(car.kg[n], 3)
        nrows.append([n, pos[0], pos[1], pos[2], extra])
    p["nodes"] = nrows
    p["beams"] = [["id1:", "id2:"], {"beamType": "|NORMAL", "beamPrecompression": 1, "beamDeform": 80000, "beamStrength": "FLT_MAX"}] + car.beams + srows
    # the body: the SVJ's meshes (the sketch is in its frame: they sit on it as they are), following the frame's nodes
    binary, svj_body = {}, spec.get("body") or {}
    mesh_files = {}
    if svj_body.get("svj") and svj_body.get("files"):
        from . import export
        found = svjmod.visual_bindings(svj_body["svj"])
        bindings = [b for b in found if b["path"] == "chassis"]
        panels = [b for b in found if PANEL.match(b["path"])] if svj_body.get("panels") else []
        groups = sorted({f"sk_{p_['name']}" for p_ in res["parts"] if p_["kind"] == "frame"})
        attach = [{"path": "chassis", "node": b["node"], "mesh_ref": b["mesh_ref"], "part": f"{vid}_body", "groups": groups,
                   "exclude": [x["node"] for x in panels]} for b in bindings]
        attach += [{"path": b["path"], "node": b["node"], "mesh_ref": b["mesh_ref"], "part": f"{vid}_body", "groups": groups}
                   for b in panels]                        # hood, trunk and doors: fixed to the same nodes for now
        svjm = export.svj_meshes(svj_body["svj"], svj_body["files"], {"yf": yf, "ground": zg}, attach, vid) if attach else []
        for m in svjm:
            export._add_flexbody(p, m["name"], m["groups"])
        if svjm:
            from . import dae
            import base64
            mesh_files[f"vehicles/{vid}/{vid}_svj.dae"] = dae.write(svjm)
            mats, images = export.svj_materials(svjm, vid)
            mesh_files[f"vehicles/{vid}/{vid}_svj.materials.json"] = json.dumps(mats, indent=2)
            binary = {path: base64.b64encode(data).decode("ascii") for path, data in images.items()}
            car.notes.append(f"body: the SVJ's mesh ({sum(len(m['indices']) // 3 for m in svjm)} triangles, {len(images)} textures) on the frame's nodes")
    jb = {f"{vid}_body": p, **extra_parts}
    info = {"Name": spec.get("name") or vid, "Brand": spec.get("brand") or "BeamForge", "Author": "BeamForge", "Type": "Car",
            "Body Style": "Custom", "Description": "Made from scratch in BeamForge.", "Years": {"min": 2026, "max": 2026},
            "default_pc": "base"}
    pc = {"format": 2, "model": vid, "parts": dict(pc_parts), "vars": {}}
    mass = round(sum(car.kg.values()), 1)
    car.notes.append(f"{len(car.nodes)} nodes, {len(car.beams)} beams, {mass} kg of nodes (wheels and tyres come on top);"
                     f" engine block {len(eids)} nodes and {n_eb} beams copied, gearbox {len(gids)} nodes and {n_gb} beams")
    bands = {"ok": 0, "high": 0, "extreme": 0, "beyond": 0}
    for n in car.kg:                                         # the structure's nodes and the rims' axle nodes
        bands[rigidity.node_index(car.kg[n], car.ks[n], car.cs[n])[2]] += 1
    return json.dumps({"files": {f"vehicles/{vid}/info.json": json.dumps(info, indent=1),
                                 f"vehicles/{vid}/{vid}.jbeam": json.dumps(jb, indent=1),
                                 f"vehicles/{vid}/base.pc": json.dumps(pc, indent=1), **mesh_files},
                       "binary": binary, "suspension": susp_report,
                       "notes": car.notes, "counts": {"nodes": len(car.nodes), "beams": len(car.beams), "mass": mass,
                                                      "bands": bands, "wheels": len(wheels), **checks}})
