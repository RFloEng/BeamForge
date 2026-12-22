"""The donors of an archetype car chosen from its SVJ.

A donor is not picked by a type label: each held car's real suspension module is put on the SVJ's points (measure), and
only those that go on compete (rank), by one cost. The other parts (engine, gearbox, rims, tyres, engine position,
layout, final drive, differentials) come from the SVJ against the catalogue of the held cars (parts_for); whatever the
SVJ does not say takes a named default and a note. build_first tries the best pairs until one passes checks()."""

import copy
import json
import math
import re

from . import beamng, chassis, donors, gltf, scratch, stability, susp_donor, suspension, svj as svjmod, svj_points, values

AXLES = {"front": "F", "rear": "R"}

# ---------------------------------------------------------------- the cost: one unit is a beam 2.7 times its length

W_STRAIN = 1.0          # per unit of |ln length ratio| (95th percentile): the donor's beams were designed for their lengths
W_MOVE = 2.0            # per metre a node goes against its wheel (95th percentile): half a metre is as bad as W_STRAIN's unit
W_LOAD = 0.3            # per unit of |ln wheel load ratio|: springs, arms and hub were sized for the donor's own load
W_SOFT = 2.0            # per share of the module's stiffness the node limit takes away: a softer corner than the donor's
W_RACK = 0.2            # the rack on the other side of the axle than the donor's: its mounts and arms were made for its side

# ---------------------------------------------------------------- hard rejections

LAMBDA_BROKEN = 6.0     # a module this far over the step's limit (4) as mapped is distorted, not merely in need of a limit
SOFT_MOST = 0.25        # more of its beams' stiffness taken away to reach the node limit is another suspension, not the donor's
RACK_SIDE = 0.03        # m: a rack this close to the axle is on neither side of it

POINT_MM = 1.0          # the built car's SVJ points, at most this far off
TRIES = 4               # pairs tried before giving up


def _quantile(xs, q):
    xs = sorted(xs)
    return xs[min(len(xs) - 1, int(q * len(xs)))] if xs else 0.0


def _with_rims(data):
    """data with every wheel's axle node positions filled in (a module's wheels may state their centre only)."""
    for w in data["wheels"].values():
        half = 0.07 if w["centre"][0] >= 0 else -0.07
        w.setdefault("pos1", [w["centre"][0] + half, w["centre"][1], w["centre"][2]])
        w.setdefault("pos2", [w["centre"][0] - half, w["centre"][1], w["centre"][2]])
    return data


def _positions(d):
    pos = {n: v["pos"] for t in ("nodes", "anchors") for n, v in d[t].items()}
    for w in d["wheels"].values():
        pos[w["node1"]], pos[w["node2"]] = w["pos1"], w["pos2"]
    return pos


def _shape(old, new):
    """How far the mapping took the module: its nodes against their wheel, and its beams' lengths."""
    a, b = _positions(old), _positions(new)

    def against(d, pos, n, side):
        ws = [w["centre"] for w in d["wheels"].values() if not side or w["centre"][0] * side > 0]     # the centre line: the mean
        return [pos[n][i] - sum(w[i] for w in ws) / len(ws) for i in range(3)]
    moved = [math.dist(against(old, a, n, susp_donor._side(a[n][0])), against(new, b, n, susp_donor._side(a[n][0]))) for n in a if n in b]
    ratios = []
    for x, y, v in old["beams"] + old["anchor_beams"]:
        if x in b and y in b and svj_points._kind(v) == "NORMAL" and svj_points._num(v.get("beamSpring")) > 0:
            l0, l1 = math.dist(a[x], a[y]), math.dist(b[x], b[y])
            if l0 > 0.005 and l1 > 0.001:
                ratios.append(abs(math.log(l1 / l0)))
    return {"move_median": _quantile(moved, 0.5), "move_p95": _quantile(moved, 0.95),
            "strain_median": _quantile(ratios, 0.5), "strain_p95": _quantile(ratios, 0.95)}


def _loads(svj, data, mapped, axle):
    """(SVJ track over the donor's, SVJ load on a wheel of this axle over the donor's); None where not known."""
    def track(d):
        xs = [w["centre"][0] for w in d["wheels"].values()]
        return max(xs) - min(xs)
    ratio = track(mapped) / track(data) if track(data) > 0 else None
    ch = svj.get("chassis") or {}
    mass, wb, cg = ch.get("mass_total"), ch.get("wheelbase"), ch.get("center_of_gravity")
    load = None
    if mass and wb and cg and data.get("mass"):
        front = min(0.9, max(0.1, 1 + cg[0] / wb))           # (SAE: x forward, the CG behind the front axle is negative)
        mine = data.get("share", 0.5)
        share = (front, mine) if axle == "front" else (1 - front, 1 - mine)
        load = mass * share[0] / (data["mass"] * share[1])
    return ratio, load


def _rack(old, new):
    """(donor's, SVJ's) rack ahead (-) or behind (+) the axle, m, or None without a rack."""
    ends = {n for v in old["rails"].values() if {x for a, b, _ in old["hydros"] for x in (a, b)} & set(v.get("links:") or [])
            for n in v.get("links:") or []}
    out = []
    for d in (old, new):
        pos = _positions(d)
        here = [pos[n][1] - sum(w["centre"][1] for w in d["wheels"].values()) / len(d["wheels"]) for n in ends if n in pos]
        if not here:
            return None
        out.append(sum(here) / len(here))
    return tuple(out)


def _limited(mapped, info, own, study):
    """The mapped module as a car of its own, held to the builder's node limits (scratch._limit_nodes, the donor's own
    figures as there) and checked as the builder checks it: {"lambda_limited", "softened", "free_motions"}. ValueError where
    the limits cannot be reached, or a wheel does not move as the SVJ's (study: suspension.study_svj's; None: not asked)."""
    AX = mapped["axle"]
    car = scratch._Car()
    rim, rim_nodes = {}, {}
    for c, w in mapped["wheels"].items():
        ids = (f"rim{c}o", f"rim{c}i")
        rim[c] = ids
        for n, key in zip(ids, ("pos1", "pos2")):
            car.kg[n], car.ks[n], car.cs[n] = scratch.DONOR_RIM_KG, 0.0, 0.0
            rim_nodes[n] = list(w[key])
    pl = susp_donor.place(car, mapped, {c: {"centre": w["centre"]} for c, w in mapped["wheels"].items()}, rim, notes=[])
    svj_points.place_info(pl, mapped, info, 0)
    centres = {c: w["centre"] for c, w in mapped["wheels"].items()}
    placed = {AX: pl}
    car.hydro_beams, car.extra = scratch._moving(car, rim_nodes, placed)
    before = [v.get("beamSpring") or 0 for _, _, v in car.beams]
    proven = {pl["map"][n]: v for n, v in own.items() if n in pl["map"]}
    try:
        scratch._limit_nodes(car, rim_nodes, [], placed, proven)
    except ValueError as e:
        raise ValueError(f"the builder's node limits cannot be reached: {e}")
    svj_points.check(car, pl, centres, study)
    lost = sum(k - (v.get("beamSpring") or 0) for k, (_, _, v) in zip(before, car.beams))
    total = sum(k for k in before)
    watch = set(rim_nodes) | {n for n in pl["map"].values() if n not in pl["anchors"]}
    worst = 0.0
    for mode in scratch._lambda(car, rim_nodes, [], 2.0, most=80, vectors=True)["modes"]:
        if any(n in watch and s > scratch.NODE_SHARE for n, s in mode["nodes"]):
            worst = max(worst, mode["lambda"])
    hold = [(a, b, {"beamSpring": 1.0}) for i, a in enumerate(pl["anchors"]) for b in pl["anchors"][i + 1:]]  # the chassis
    free, _ = scratch._free(car, rim_nodes, hold, placed, scratch._welds(car))
    return {"lambda_limited": worst, "softened": lost / total if total else 0.0, "free_motions": free}


def measure(model, svj, axle, data=None, study=None):
    """One held model's default configuration put on the SVJ's points of an axle ("front" or "rear"): {"model", "axle",
    "ok", "reason", "figures"}. data: the module (susp_donor.extract's), read from the held files without it; never
    changed. svj: in the corner view (frame.to_sae, unified.adopt); study: its suspension study, made without it."""
    out = {"model": model, "axle": axle, "ok": False, "reason": "", "figures": {}}
    f = out["figures"]
    try:
        data = _with_rims(copy.deepcopy(data) if data is not None else susp_donor.extract(model, AXLES[axle]))
    except Exception as e:                                                     # any car of the install is tried
        out["reason"] = f"no usable {axle} module: {e}"
        return out
    try:
        own = susp_donor.node_lambda(copy.deepcopy(data), scratch.DONOR_RIM_KG)
        mapped, info = svj_points.apply(copy.deepcopy(data), svj, axle)
        mapped = _with_rims(mapped)
        after = susp_donor.node_lambda(copy.deepcopy(mapped), scratch.DONOR_RIM_KG)
        f["lambda_own"] = max(own.values(), default=0.0)
        f["lambda_applied"] = max(after.values(), default=0.0)
        f.update(_shape(data, mapped))
        f["track_ratio"], f["load_ratio"] = _loads(svj, data, mapped, axle)
        rack = _rack(data, mapped) if axle == "front" else None
        f["rack"] = rack
        f["rack_flip"] = bool(rack and rack[0] * rack[1] < 0 and min(abs(rack[0]), abs(rack[1])) > RACK_SIDE)
    except Exception as e:
        out["reason"] = f"does not go on the SVJ's points: {str(e).replace('svj_points: ', '')}"
        return out
    if f["lambda_applied"] > LAMBDA_BROKEN:
        out["reason"] = (f"node lambda {f['lambda_applied']:.1f} as mapped (the step's limit is {stability.LIMIT:g}): "
                         "the mapping distorts the module")
        return out
    try:
        if study is None:
            try:
                study = suspension.study_svj(svj)
            except Exception:                              # an SVJ the study cannot read: its curves are not asked for
                f["no_study"] = True
        f.update(_limited(mapped, info, own, study))
    except Exception as e:
        out["reason"] = str(e).replace("svj_points: ", "")
        return out
    if f["softened"] > SOFT_MOST:
        out["reason"] = f"the node limits take {f['softened']:.0%} of its stiffness away (at most {SOFT_MOST:.0%})"
    elif f["free_motions"]:
        out["reason"] = f"{f['free_motions']} free motions with its anchors held"
    else:
        out["ok"] = True
    return out


# ---------------------------------------------------------------- ranking

def cost(figures):
    """{term: cost}; their sum ranks the donors (lower is better)."""
    load = figures.get("load_ratio")
    return {"strain": W_STRAIN * figures.get("strain_p95", 0.0), "move": W_MOVE * figures.get("move_p95", 0.0),
            "load": W_LOAD * abs(math.log(load)) if load else 0.0, "soft": W_SOFT * figures.get("softened", 0.0),
            "rack": W_RACK if figures.get("rack_flip") else 0.0}


def rank(measures):
    """(the measures that go on, cheapest first, each with "cost" and "terms"; the rejected ones)."""
    good, bad = [], []
    for m in measures:
        if m["ok"]:
            terms = cost(m["figures"])
            good.append(dict(m, terms=terms, cost=sum(terms.values())))
        else:
            bad.append(m)
    return sorted(good, key=lambda m: (m["cost"], m["model"])), sorted(bad, key=lambda m: m["model"])


def choose(measures):
    """{"best": the cheapest or None, "rest": the others in order, "rejected": [...]}."""
    good, bad = rank(measures)
    return {"best": good[0] if good else None, "rest": good[1:], "rejected": bad}


def pairs(front, rear, most=TRIES):
    """The (front, rear) pairs of two ranked lists, cheapest first, at most `most`."""
    every = sorted(((a, b) for a in front for b in rear), key=lambda p: (p[0]["cost"] + p[1]["cost"], p[0]["model"], p[1]["model"]))
    return every[:most]


def build_first(front, rear, build, most=TRIES):
    """build(front model, rear model) on the pairs in cost order until one does not raise ValueError: {"result",
    "pair" (models) or None, "failures": [(front, rear, why)]}."""
    failures = []
    for a, b in pairs(front, rear, most):
        try:
            return {"result": build(a["model"], b["model"]), "pair": (a["model"], b["model"]), "failures": failures}
        except ValueError as e:
            failures.append((a["model"], b["model"], str(e)))
    return {"result": None, "pair": None, "failures": failures}


# ---------------------------------------------------------------- the other parts

LAYOUTS = {"FF": "FWD", "FR": "RWD", "MR": "RWD", "RR": "RWD", "AWD": "AWD", "4WD": "AWD", "FWD": "FWD", "RWD": "RWD"}
ORIENT = {"FF": "x", "FR": "behind", "MR": "behind", "RR": "ahead", "AWD": "behind", "4WD": "behind"}  # where the gearbox lies
CYLINDERS_DEFAULT = 4   # where the SVJ gives no cylinders: the commonest engine
# the gearbox types in order of likeness to the one the SVJ names
LIKE_GEARBOX = {"manual": ("manual", "sequential", "dct"), "sequential": ("sequential", "manual", "dct"),
                "dct": ("dct", "sequential", "manual", "automatic"), "automatic": ("automatic", "dct", "cvt"), "cvt": ("cvt", "automatic")}
IDLE_TORQUE = 0.4       # of the peak: an idle where the curve gives less can stall against the donor engine's friction
IDLE_MOST = 0.25        # of max rpm: an assumed idle is never higher
IDLE_STEP = 50          # rpm an assumed idle is rounded up to
ENGINE_UP = 0.10        # m: a default engine centre this far over the wheels' centres
ENGINE_X = {"FF": 0.05, "FR": -0.35, "AWD": 0.15, "4WD": 0.15}      # m ahead (+) of the front axle, front engines
ENGINE_MR = 0.55        # m ahead of the rear axle: a default mid engine
ENGINE_RR = 0.25        # m behind the rear axle: a default rear engine
TURNS = 2.5             # steering wheel turns lock to lock where the SVJ gives none
LOCK_DEG = 30.0         # front wheel lock where the SVJ gives none
TYRE_RADIUS = 0.015     # m of radius off as much as
TYRE_WIDTH = 0.025      # m of width off: the two add up, and tyres in the same whole step are told apart by their use
SURFACE_USE = {"gravel": ("rally", "gravel", "offroad"), "snow": ("rally", "snow", "winter"), "tarmac": ("asphalt", "race", "sport"),
               "road": ("sport", "standard")}


def engine_axis(engine_part, engine_vars, gearbox_part, gearbox_vars):
    """Where a gearbox lies from its engine, by their nodes: "x" (beside: a transverse unit), "behind" or "ahead" (in
    line); None when either has no nodes."""
    def centre(part, vars_):
        head, rows = scratch._table_rows(part.get("nodes"))
        pts = [[scratch._resolve(r.get(k), vars_) for k in ("posX", "posY", "posZ")] for r in rows]
        pts = [p for p in pts if all(isinstance(x, (int, float)) for x in p)]
        return [sum(p[i] for p in pts) / len(pts) for i in range(3)] if len(pts) >= 3 else None
    a, b = centre(engine_part, engine_vars), centre(gearbox_part, gearbox_vars)
    if not a or not b:
        return None
    dx, dy = b[0] - a[0], b[1] - a[1]
    return "x" if abs(dx) > abs(dy) else "behind" if dy > 0 else "ahead"


def model_parts(model):
    """What parts_for needs of one held model, plain data: the catalogue (with common's), and {(engine part, gearbox
    part): where the gearbox lies} for its own engines and gearboxes; engines without nodes and rims without axle nodes
    are left out."""
    cat = donors.catalogue([model])
    axis, keep = {}, []
    for e in cat["engines"]:
        part, evars = scratch._part(e)
        if len(scratch._table_rows(part.get("nodes"))[1]) < 4:
            continue
        keep.append(e)
        slots = set(re.findall(r'"([A-Za-z0-9_]+)"', json.dumps([part.get("slots"), part.get("slots2")])))
        for g in cat["gearboxes"]:
            if g["model"] != e["model"]:
                continue
            gpart, gvars = scratch._part(g)
            at = engine_axis(part, evars, gpart, gvars)
            if at:
                axis[(e["part"], g["part"])] = (at, g.get("slot") in slots)
    rims = []
    for r in cat["rims"]:
        part, rvars = scratch._part(r)
        try:
            scratch._rim_axle(part, rvars)
        except ValueError:
            continue
        rims.append(r)
    return {"engines": keep, "gearboxes": cat["gearboxes"], "tyres": cat["tyres"], "rims": rims, "axis": axis}


def merge_parts(many):
    """The model_parts of several models as one, common's parts once."""
    out = {"engines": [], "gearboxes": [], "tyres": [], "rims": [], "axis": {}}
    seen = set()
    for one in many:
        for k in ("engines", "gearboxes", "tyres", "rims"):
            for e in one[k]:
                if (k, e["model"], e["part"]) not in seen:
                    seen.add((k, e["model"], e["part"]))
                    out[k].append(e)
        out["axis"].update(one["axis"])
    return out


def engine_place(svj, files):
    """The centre (SVJ m) of the SVJ's engine mesh (powertrain.engine.visual), or None."""
    vis = (((svj.get("powertrain") or {}).get("engine") or {}).get("visual") or {})
    path = (files or {}).get(vis.get("mesh_ref")) or (next(iter(files.values())) if files and len(files) == 1 else None)
    if not vis.get("node") or not path:
        return None
    with open(path, "rb") as fh:
        data = fh.read()
    glb = path.lower().endswith(".glb")
    if not gltf.has_node(data, vis["node"], glb):
        return None
    raw = gltf.positions(data, is_glb=glb, under=vis["node"])
    if not raw:
        return None
    axes = svjmod.gltf_axes(svj)
    off = svjmod.mesh_offset(svj, data, glb)[0] or [0.0, 0.0, 0.0]
    pts = [[a + b for a, b in zip(svjmod.gltf_to_sae(p, axes), off)] for p in raw]
    return [round((min(p[i] for p in pts) + max(p[i] for p in pts)) / 2, 3) for i in range(3)]


def _corner(svj, axle):
    susp = svj.get("suspension") or {}
    return next((susp[c] for c in (("FL", "FR") if axle == "front" else ("RL", "RR")) if isinstance(susp.get(c), dict)), {})


def wheel_size(svj, axle):
    """{"radius", "width" (m), "surface"} of an axle's tyre from the SVJ; keys missing where it says nothing."""
    c = _corner(svj, axle)
    tire, wheel = c.get("tire") or {}, c.get("wheel") or {}
    size = values.tyre_size(svj, c)
    loaded = tire.get("loaded_radius") or wheel.get("loaded_radius")
    out = {}
    radius = tire.get("unloaded_radius") or wheel.get("unloaded_radius")
    if not radius:
        radius = max(size.get("diameter", 0) / 2, loaded + values.DEFLECTION if loaded else 0)
    if radius:
        out["radius"] = radius
    width = tire.get("width") or tire.get("section_width") or wheel.get("tire_section_width") or size.get("width")
    if width:
        out["width"] = width
    ref = str(tire.get("set_ref") or wheel.get("set_ref") or "")
    info = ((svj.get("tires") or {}).get("sets") or {}).get(ref) or {}
    out["surface"] = next((s for s in SURFACE_USE if s in ref.lower()), "road" if info.get("tyre_class") == "road" else None)
    return out


def _wheels_for(svj, cat, axle, notes):
    """({"model", "part"} rim, the same tyre): the tyre nearest the SVJ's by radius and width, then by use, among those a
    rim of the catalogue takes (the rim follows the tyre's bead); of those rims the width nearest the tyre's less an inch."""
    AX = AXLES[axle].upper()
    want = wheel_size(svj, axle)
    if "radius" not in want or "width" not in want:
        notes.append(f"{axle}: the SVJ gives no tyre radius and width; a 0.31 m, 205 mm tyre is taken")
    radius, width = want.get("radius", 0.31), want.get("width", 0.205)
    uses = SURFACE_USE.get(want.get("surface"), ())
    other = "rear" if axle == "front" else "front"
    rims = {}
    for r in cat["rims"]:
        if r.get("tyre_slot") and not re.search(rf"_{'R' if AX == 'F' else 'F'}(_|$)", r["part"]):
            rims.setdefault(r["tyre_slot"], []).append(r)
    fit = [t for t in cat["tyres"] if t.get("axle") != other and t.get("slot") in rims
           and isinstance(t.get("radius"), (int, float)) and isinstance(t.get("tireWidth"), (int, float))]
    if not fit:
        raise ValueError(f"no tyre with a rim for the {axle} axle")

    def near(t):
        use = uses.index(t["use"]) if t["use"] in uses else len(uses)
        off = abs(t["radius"] - radius) / TYRE_RADIUS + abs(t["tireWidth"] - width) / TYRE_WIDTH
        return (int(off), use, off, t["model"] != "common", t["part"])
    tyre = min(fit, key=near)
    rim = min(rims[tyre["slot"]], key=lambda r: (abs((r.get("width_in") or 6.0) - (width / 0.0254 - 1.0)),
                                                 r["model"] != "common", r["part"]))
    notes.append(f"{axle} wheels: tyre {tyre['part']} (radius {tyre['radius']:.3f}, width {tyre['tireWidth'] * 1000:.0f} mm; "
                 f"SVJ {radius:.3f}, {width * 1000:.0f}) on {rim['part']}")
    return ({"model": rim["model"], "part": rim["part"]}, {"model": tyre["model"], "part": tyre["part"]})


def _cylinders(svj):
    eng = (svj.get("powertrain") or {}).get("engine") or {}
    lay = eng.get("layout") or {}
    n, arr = lay.get("cylinders"), str(lay.get("arrangement") or "").upper()[:1]
    if not n:
        m = re.match(r"^([IVBHW])(\d{1,2})$", str(eng.get("configuration") or "").upper())
        if not m:
            return None
        arr, n = m.group(1), m.group(2)
    return ({"F": "B", "": "I", "L": "I", "S": "I"}.get(arr, arr), int(n))


def idle_for(torque, donor_idle, max_rpm):
    """An idle for an SVJ that gives none, or None where the donor engine's stands: the lowest rpm at which the SVJ's curve
    reaches IDLE_TORQUE of its peak, rounded up to IDLE_STEP, at most IDLE_MOST of max_rpm, and only if over the donor's."""
    curve = sorted((r, t) for r, t in torque)
    want = IDLE_TORQUE * max(t for _, t in curve)
    at = next(i for i, (_, t) in enumerate(curve) if t >= want)
    rpm = curve[at][0]
    if at:
        (r0, t0), (r1, t1) = curve[at - 1], curve[at]
        rpm = r0 + (r1 - r0) * (want - t0) / (t1 - t0)
    rpm = math.ceil(rpm / IDLE_STEP - 1e-9) * IDLE_STEP
    if max_rpm:
        rpm = min(rpm, int(IDLE_MOST * max_rpm / IDLE_STEP) * IDLE_STEP)
    return rpm if rpm > (donor_idle or 0) else None


def engine_for(svj, cat, torque, layout, notes):
    """(engine entry, gearbox entry) of one car: cylinders, then where its gearbox lies for the layout, then the
    gearbox's type, then torque."""
    pt = svj.get("powertrain") or {}
    electric = str((pt.get("engine") or {}).get("kind") or "").lower() == "electric"
    if electric:
        raise ValueError("an electric car's motor is not chosen yet")
    cyl = _cylinders(svj)
    if not cyl:
        cyl = (None, CYLINDERS_DEFAULT)
        notes.append(f"engine: the SVJ gives no cylinders; {CYLINDERS_DEFAULT} are assumed")
    lay = str(pt.get("layout") or "").upper()
    place = ORIENT.get(lay)
    kind = str((pt.get("gearbox") or {}).get("type") or "").lower() or None
    if not kind:
        notes.append("gearbox: the SVJ gives no type; a manual is preferred")
    kind = kind or "manual"
    gears = len((pt.get("gearbox") or {}).get("ratios") or [])
    peak = max((t for _, t in torque), default=None)
    boxes = {}
    for g in cat["gearboxes"]:
        boxes[(g["model"], g["part"])] = g
    best = None
    for e in cat["engines"]:
        if e["kind"] != "combustion" or e.get("fuel") not in ("gasoline", "diesel"):
            continue
        same = 2
        m = re.match(r"^([IVBHW])(\d+)$", e.get("cylinders") or "")
        if m:
            a = {"H": "B"}.get(m.group(1), m.group(1))
            same = 2 if int(m.group(2)) != cyl[1] else 0 if cyl[0] in (None, a) else 1
        for (ep, gp), (axis, slotted) in cat["axis"].items():
            g = boxes.get((e["model"], gp))
            if ep != e["part"] or not g:
                continue
            torque_off = abs(math.log(e["peak_torque"] / peak)) if peak and e["peak_torque"] > 0 else 0.0
            like = LIKE_GEARBOX.get(kind, (kind,))
            key = (same, 0 if place is None or axis == place else 1, e.get("fuel") != "gasoline",
                   like.index(g["type"]) if g["type"] in like else len(like),
                   0 if slotted else 1, round(torque_off, 1), abs(g["gears"] - gears) if gears else 0, torque_off, e["part"], g["part"])
            if best is None or key < best[0]:
                best = (key, e, g, axis)
    if not best:
        raise ValueError("no engine with a gearbox among the held cars")
    key, e, g, axis = best
    if key[0]:
        notes.append(f"engine: no {cyl[0] or ''}{cyl[1]}-cylinder fits; {e['cylinders']} taken")
    if place and axis != place:
        notes.append(f"engine: no unit with its gearbox {place} fits the {lay} layout; one with it {axis} is taken")
    if g["type"] != kind:
        notes.append(f"gearbox: no {kind} one on that engine; {g['type']} is taken (the SVJ's ratios replace its own)")
    notes.append(f"engine: {e['part']} ({e['cylinders']}, {e['peak_torque']:.0f} Nm; its curve is replaced by the SVJ's) with "
                 f"{g['part']} ({g['type']}, {g['gears']} gears)")
    return e, g


def parts_for(svj, cat, files=None):
    """(the car spec's powertrain, wheel and steering entries, notes) from the SVJ and the catalogue (merge_parts)."""
    notes = []
    sp = values.svj_powertrain(svj)
    pt = svj.get("powertrain") or {}
    lay = sp["layout"] or ""
    layout = LAYOUTS.get(lay) or LAYOUTS.get(str((svj.get("vehicle_info") or {}).get("drive_type") or "").upper())
    if not layout:
        layout = "RWD"
        notes.append("layout: the SVJ gives none; RWD is taken")
    if not sp["torque"]:
        raise ValueError("the SVJ has no engine torque curve")
    e, g = engine_for(svj, cat, sp["torque"], layout, notes)
    ch = svj.get("chassis") or {}
    wb = ch.get("wheelbase") or 2.5
    at = engine_place(svj, files)
    if at:
        notes.append(f"engine position: the SVJ's engine mesh, {at}")
    else:
        place = lay if lay in ENGINE_X or lay in ("MR", "RR") else {"FWD": "FF", "RWD": "FR", "AWD": "AWD"}[layout]
        x = -(wb - ENGINE_MR) if place == "MR" else -(wb + ENGINE_RR) if place == "RR" else ENGINE_X[place]
        radius = wheel_size(svj, "rear" if place in ("MR", "RR") else "front").get("radius", 0.31)
        at = [round(x, 3), 0.0, -round(radius + ENGINE_UP, 3)]
        notes.append(f"engine position: the SVJ gives none; the usual place of a {place} layout is assumed, {at}")
    engine = {"source": {"model": e["model"], "part": e["part"]}, "position": at, "torque": sp["torque"]}
    for k in ("idle_rpm", "max_rpm", "inertia"):
        if sp[k]:
            engine[k] = sp[k]
            continue
        idle = idle_for(sp["torque"], e.get("idle_rpm"), sp["max_rpm"] or e.get("max_rpm")) if k == "idle_rpm" else None
        if idle:
            engine[k] = idle
            notes.append(f"engine idle_rpm: not in the SVJ; {idle} assumed, where its curve reaches {IDLE_TORQUE:.0%} of the peak "
                         f"(at the donor engine's {e.get('idle_rpm') or 0:g} it could stall)")
        else:
            notes.append(f"engine {k}: not in the SVJ; the donor engine's")
    gearbox = {"source": {"model": g["model"], "part": g["part"], "device": g["device"]}}
    if sp["ratios"]:
        gearbox["ratios"] = sp["ratios"]
    else:
        notes.append("gear ratios: not in the SVJ; the donor gearbox's")
    if sp["reverse"]:
        gearbox["reverse"] = sp["reverse"]
    gb = pt.get("gearbox") or {}
    diffs = pt.get("differentials") or []
    fd = gb.get("final_drive") or next((d.get("final_drive") for d in diffs if d.get("location") != "center" and d.get("final_drive")), None)
    if not fd:
        fd = 4.0
        notes.append("final drive: not in the SVJ; 4.0 is taken")
    out = {"layout": layout, "engine": engine, "gearbox": gearbox, "final_drive": fd, "rim": {}, "tyre": {}}
    d = dict(sp["diffs"])
    if sp["split"] is not None:
        d["split"] = sp["split"]
    elif layout == "AWD":
        notes.append("torque split: not in the SVJ; the builder's")
    if not sp["diffs"]:
        notes.append("differentials: not in the SVJ; open")
    out["diffs"] = d
    for axle in AXLES:
        out["rim"][axle], out["tyre"][axle] = _wheels_for(svj, cat, axle, notes)
    st = svj.get("steering") or {}
    lock = math.degrees(st["max_steer_angle"]) if st.get("max_steer_angle") else LOCK_DEG
    if not st.get("max_steer_angle"):
        notes.append(f"steering lock: not in the SVJ; {LOCK_DEG:g} deg")
    turns = values.svj_steering(svj)[0]
    if not turns or turns < 1:
        turns = TURNS
        notes.append(f"steering wheel: the SVJ gives no turns lock to lock; {TURNS:g} are assumed")
    out["steering"] = {"lock_deg": lock, "turns": turns}
    notes.append("brakes: the builder's torques (the SVJ's are not converted)")
    return out, notes


def car_spec(svj, files, front, rear, parts, vid, name):
    """The car scratch.build takes: the two donors on the SVJ's points, the chassis cut from the mesh, parts_for's
    entries, the SVJ's mass and alignment."""
    bound = {b["mesh_ref"] for b in svjmod.visual_bindings(svj)}
    files = {k: v for k, v in files.items() if k in bound} or files            # (an options mesh is not part of the car)
    ch = svj.get("chassis") or {}
    cg = ch.get("center_of_gravity")
    if not (ch.get("mass_total") and cg):
        raise ValueError("the SVJ needs chassis.mass_total and center_of_gravity")
    wheels = {c: {"center": svj["suspension"][c]["topology"]["upright"]["hardpoints"]["wheel_center"]} for c in ("FL", "FR", "RL", "RR")}
    mass = {"total": ch["mass_total"], "cg_x": -cg[0]}
    if ch.get("inertia"):
        mass["inertia"] = ch["inertia"]
    if len(cg) > 2 and cg[2]:
        mass["cg_z"] = -cg[2]
    car = dict(copy.deepcopy(parts), id=vid, name=name, wheels=wheels, svj=svj, mass=mass, alignment=True,
               suspension_donor={"front": {"model": front, "svj_points": True}, "rear": {"model": rear, "svj_points": True}},
               chassis={"from": "mesh", "files": files}, body={"svj": svj, "files": files, "panels": True})
    return car


# ---------------------------------------------------------------- the built car's checks

def self_contact(jbeam):
    """[(node, m)] of the self-colliding nodes resting nearer than scratch.SELF_GAP to a collision triangle they are no
    corner of; jbeam: the built main jbeam file, read."""
    out = []
    for part in jbeam.values():
        if "triangles" not in part:
            continue
        head, nodes = scratch._table_rows(part.get("nodes"))
        pos = {r["id"]: [r["posX"], r["posY"], r["posZ"]] for r in nodes}
        noncoll, tris = False, []
        for row in part["triangles"][1:]:
            if isinstance(row, dict):
                noncoll = "NONCOLL" in str(row.get("triangleType")) if "triangleType" in row else noncoll
            elif not noncoll and all(n in pos for n in row[:3]):
                tris.append(row[:3])
        for r in nodes:
            if not r.get("selfCollision"):
                continue
            n = r["id"]
            near = min((scratch._near_triangle(pos[n], *[pos[x] for x in t]) for t in tris if n not in t), default=None)
            if near is not None and near < scratch.SELF_GAP:
                out.append((n, near))
    return out


def checks(out, vid):
    """The figures of a built car (scratch.build's result), or ValueError saying which check it fails: the whole car's
    stability, the SVJ's points, beams without stiffness, free nodes, the ground, self-contact."""
    c = out["counts"]
    points = [u["point_error_mm"] for ax in out["suspension"].values() for u in (ax.get("svj_points") or {}).values()]
    hit = self_contact(json.loads(out["files"][f"vehicles/{vid}/{vid}.jbeam"]))
    got = {"lambda": c["lambda"], "points_mm": max(points) if points else None, "zero_beams": c["zero_beams"],
           "free_motions": c["free_motions"], "lowest_mm": c.get("lowest_mm"), "self_contact": len(hit),
           "mass": (c.get("mass") or {}) if isinstance(c.get("mass"), dict) else {}}
    wrong = []
    if got["lambda"] > stability.TARGET + 0.005:
        wrong.append(f"lambda {got['lambda']:.2f}")
    if len(points) < 4 or got["points_mm"] > POINT_MM:
        wrong.append(f"SVJ points off by {got['points_mm']} mm")
    if got["zero_beams"]:
        wrong.append(f"{got['zero_beams']} beams without stiffness")
    if got["free_motions"]:
        wrong.append(f"{got['free_motions']} free motions")
    if got["lowest_mm"] is None or got["lowest_mm"] < scratch.LOW * 1000 - 0.5:
        wrong.append(f"lowest node {got['lowest_mm']} mm from the ground")
    if hit:
        wrong.append("self-contact at " + ", ".join(n for n, _ in hit[:6]))
    if wrong:
        raise ValueError("checks: " + "; ".join(wrong))
    return got
