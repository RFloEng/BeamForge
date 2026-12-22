"""A suspension corner copied from a vanilla car: the hub, the arms, the springs and dampers, the steering rack, with the
numbers the game's developers tuned, put on a new car's wheel centres.

Pure Python, standard library only (runs in Pyodide). Nothing of the game is kept in BeamForge: the corner is read from the
user's own install (beamng.add_files) each time.

extract(model, axle, config)   the donor's module: the nodes, beams, rails, slide nodes, hydros and torsion bars of its
                               suspension part and of its spring-damper and steering children, the wheel rows, and its
                               anchors: every node of the car's body tied to it (in either direction: the module's beams
                               to the body and the body's beams to the module) with its weight and properties, and the
                               donor's own beams among them
place(car, data, ...)          the module on the new car: each side moved to its wheel centre as it was (the donor's
                               geometry kept whole), the anchors as real chassis nodes, its rim nodes the new car's rim ids

The corner stays the donor's: a hub, a lower arm and a strut keep their shapes, so what the game's developers made stable
here is stable. What the new car brings is its frame (the sketch), its mass (the springs and dampers are scaled to it, scale())
and its wheel positions.
"""

import copy
import json
import math
import re

from . import beamng, jbeam, values

SKIP_SLOTS = re.compile(r"differential|brake|brakepad|^wheel_|wheeldata|power_steering|swaybar|tire|tyre|hubcap|abs|esc", re.I)
NOT_STRUCTURE = re.compile(r"seat|exhaust|muffler|bumper|fender|door|hood|glass|windshield|window|engine|intake|radiator|swaybar"
                           r"|brake|wheel(?!_?arch|_?well|_?house)|tire|tyre|mirror|light|mudflap|tank|halfshaft|driveshaft", re.I)
WHEEL_ZONE = 0.3          # m: a node this close to the donor wheel centre that the corner does not define is the wheel's, not the body's
SIDE = 0.03               # m: |x| under this is on the centre line


def _vars_of(configured):
    return {x["name"]: x["value"] for x in configured.get("variables") or [] if isinstance(x, dict) and "name" in x}


def _resolve(v, vars_):
    """A donor value with its tuning variables put in (an expression "$=..." evaluated); other strings as they are."""
    if isinstance(v, str) and v.startswith("$"):
        try:
            x = vars_.get(v, v) if not v.startswith("$=") else v
            return jbeam.to_float(x, vars_, None)
        except (jbeam.UnresolvedValue, TypeError, ValueError, ZeroDivisionError):
            return None
    if isinstance(v, dict):
        return {k: _resolve(x, vars_) for k, x in v.items()}
    if isinstance(v, list):
        return [_resolve(x, vars_) for x in v]
    return v


def _rows(t):
    """[rec dict with the property rows in force and the inline dict merged] of a jbeam table, in order."""
    if not (isinstance(t, list) and t and isinstance(t[0], list)):
        return []
    head = [str(h).rstrip(":") for h in t[0]]
    props, out = {}, []
    for r in t[1:]:
        if isinstance(r, dict):
            props.update(r)
        elif isinstance(r, list) and r:
            rec = dict(props)
            body = r[:-1] if isinstance(r[-1], dict) else r
            rec.update(dict(zip(head, body)))
            if isinstance(r[-1], dict):
                rec.update(r[-1])
            out.append(rec)
    return out


WHEEL_KEYS = ("nodeArm", "torqueCoupling", "torqueArm", "torqueArm2", "steerAxisUp", "steerAxisDown", "wheelDir")


def _wheel_row(r):
    """The wheel row's node references and direction (its inline keys written with a colon, as jbeam does)."""
    return {k.rstrip(":"): v for k, v in r.items() if k.rstrip(":") in WHEEL_KEYS}


def subtree(configured, axle):
    """The suspension part of an axle in the donor's configuration and the parts of its slots (those that make the corner:
    not brakes, wheels, differentials, anti-roll bars). [(slot, part)]."""
    found = []

    def walk(n, inside):
        slot, part = n.get("slot") or "", n.get("part") or ""
        here = inside
        if not inside and re.search(rf"suspension_{axle}$", slot, re.I) and part:
            here = True
            found.append((slot, part))
        elif inside and part and not SKIP_SLOTS.search(slot) and not re.search(r"differential", part, re.I):
            found.append((slot, part))
        for c in n.get("children") or []:
            walk(c, here and not (inside and SKIP_SLOTS.search(slot)))
    walk(configured["tree"], False)
    return found


def _structural(model, part):
    """A body part an anchor may belong to: structure, not a seat, a door, the engine or another thing bolted on."""
    return not NOT_STRUCTURE.search(str(part or "").replace(model, ""))


def _part_vars(part, vars_):
    pv = dict(vars_)
    for r in _rows(part.get("variables")):                  # a part's own variable not set by the configuration
        if isinstance(r.get("name"), str) and r["name"] not in pv:
            pv[r["name"]] = r.get("default")
    return pv


def _part_beams(part, pv, pos):
    """[[id1, id2, {values resolved}]] of a part's beams."""
    out = []
    for r in _rows(part.get("beams")):
        a, b = r.get("id1"), r.get("id2")
        if not (isinstance(a, str) and isinstance(b, str)):
            continue
        props = {k: _resolve(v, pv) for k, v in r.items() if k not in ("id1", "id2", "optional")}
        props = {k: v for k, v in props.items() if v is not None and v != ""}
        if r.get("optional") is True and (a not in pos or b not in pos):
            continue
        out.append([a, b, props])
    return out


def _supports(props):
    """A one-way or collision beam: it holds nothing at rest, so it makes no anchor of its far end."""
    return "SUPPORT" in str(props.get("beamType", ""))


def _holds(props):
    return not _supports(props) and any(isinstance(props.get(k), (int, float)) and props[k] > 0 for k in ("beamSpring", "beamDamp"))


def extract(model, axle, config=None, held=None):
    """The donor's module, or raises ValueError. model: the vehicle (its files read); axle "F" or "R"."""
    configured = json.loads(beamng.configure(model, config)) if held is None else held
    geo = configured["geometry"]
    pos = geo.get("rest") or geo["nodes"]
    parts_held = beamng._parts_held(model)
    vars_ = _vars_of(configured)
    chosen = subtree(configured, axle)
    if not chosen:
        raise ValueError(f"{model} has no {axle} suspension part in its configuration {configured['config']}")
    out = {"model": model, "axle": axle, "parts": [p for _, p in chosen], "nodes": {}, "beams": [], "slides": [], "rails": {},
           "hydros": [], "torsion_hydros": [], "torsion": [], "wheel_rows": {}, "ext": {}, "springs": [], "dampers": [], "notes": []}
    defined = set()
    for _, name in chosen:
        for r in _rows((parts_held.get(name) or {}).get("part", {}).get("nodes")):
            if isinstance(r.get("id"), str):
                defined.add(r["id"])
    wheels = {w["name"]: w for w in configured["wheels"] if w["name"][0] == axle}
    rim_ids = {n for w in wheels.values() for n in (w["node1"], w["node2"])}
    out["wheels"] = {c: {"node1": w["node1"], "node2": w["node2"],
                         "centre": [(pos[w["node1"]][i] + pos[w["node2"]][i]) / 2 for i in range(3)],
                         "pos1": list(pos[w["node1"]]), "pos2": list(pos[w["node2"]])} for c, w in wheels.items()}
    for slot, name in chosen:
        part = (parts_held.get(name) or {}).get("part") or {}
        pv = _part_vars(part, vars_)
        for r in _rows(part.get("nodes")):
            nid = r.get("id")
            if not isinstance(nid, str) or nid not in pos:
                continue
            props = {k: _resolve(v, pv) for k, v in r.items() if k not in ("id", "posX", "posY", "posZ", "nodeWeight")}
            out["nodes"][nid] = {"pos": list(pos[nid]), "kg": float(_resolve(r.get("nodeWeight", 25), pv) or 25), "props": props}
        for a, b, props in _part_beams(part, pv, pos):
            out["beams"].append([a, b, props])
            if str(props.get("name", "")).startswith("spring_"):
                out["springs"].append(len(out["beams"]) - 1)
            elif str(props.get("name", "")).startswith("damper_"):
                out["dampers"].append(len(out["beams"]) - 1)
        for r in _rows(part.get("slidenodes")):
            out["slides"].append({k: _resolve(v, pv) for k, v in r.items()})
        for k, v in (part.get("rails") or {}).items():
            out["rails"][k] = copy.deepcopy(v)
        for r in _rows(part.get("hydros")):
            a, b = r.get("id1"), r.get("id2")
            props = {k: _resolve(v, pv) for k, v in r.items() if k not in ("id1", "id2")}
            out["hydros"].append([a, b, props])
        for r in _rows(part.get("torsionHydros")):              # a steering box turning its arm
            ids = [r.get(f"id{i}") for i in (1, 2, 3, 4)]
            props = {k: _resolve(v, pv) for k, v in r.items() if k not in ("id1", "id2", "id3", "id4")}
            out["torsion_hydros"].append(ids + [props])
        for r in _rows(part.get("torsionbars")):
            ids = [r.get(f"id{i}") for i in (1, 2, 3, 4)]
            props = {k: _resolve(v, pv) for k, v in r.items() if k not in ("id1", "id2", "id3", "id4")}
            out["torsion"].append(ids + [props])
        for r in _rows(part.get("pressureWheels")):
            c = r.get("name")
            if c in wheels:
                out["wheel_rows"][c] = _wheel_row(r)
    if len(out["wheel_rows"]) < len(wheels):                    # the wheel rows are in the wheeldata part, which is not a corner's
        for name in [p for s, p in subtree_all(configured, axle)]:
            for r in _rows((parts_held.get(name) or {}).get("part", {}).get("pressureWheels")):
                c = r.get("name")
                if c in wheels and c not in out["wheel_rows"]:
                    out["wheel_rows"][c] = _wheel_row(r)
    # the module's anchors: every node of the body tied to it by a beam that holds, a rail, a torsion bar, a weld or a
    # wheel row, whichever side the tie is written on (the module's parts name the body's nodes, and the body's parts name
    # the module's: a strut tower's node is often tied to the strut only from the body's side)
    own = set(out["nodes"])

    def refs():                                                 # the body nodes the module's own rows name
        for a, b, props in out["beams"]:
            if not _supports(props):
                yield a
                yield b
        for a, b, _ in out["hydros"]:
            yield a
            yield b
        for t in out["torsion"] + out["torsion_hydros"]:
            yield from t[:4]
        for r in out["slides"]:
            yield r.get("id")
        for rail in out["rails"].values():
            yield from rail.get("links:") or []
        for row in out["wheel_rows"].values():
            for k in ("nodeArm", "torqueCoupling", "torqueArm", "torqueArm2", "steerAxisUp", "steerAxisDown"):
                yield row.get(k)

    def of_wheel(n):
        return any(math.dist(pos[n], w["centre"]) < WHEEL_ZONE for w in out["wheels"].values())
    for n in set(x for x in refs() if isinstance(x, str)):
        if n in own or n in rim_ids or n not in pos:
            continue
        if of_wheel(n):
            out["notes"].append(f"{n}: a node of the donor's wheel or brake, left out with the beams that hang on it")
            continue
        out["ext"][n] = list(pos[n])
    owner = geo.get("parts") or {}
    mine = {name for _, name in chosen}
    others = []                                                 # the other active parts' beams
    for name in values._active(configured):
        if name in mine or not _structural(model, name):
            continue
        part = (parts_held.get(name) or {}).get("part") or {}
        others += _part_beams(part, _part_vars(part, vars_), pos)
    anchors = set(out["ext"])
    for a, b, props in others:                                  # the body's beams that end on the module
        if not _holds(props):
            continue
        for x, y in ((a, b), (b, a)):
            if x in own and y not in own and y not in rim_ids and y in pos and not of_wheel(y):
                anchors.add(y)
    for a, b in geo.get("welds") or []:                         # welded couplers (strut mounts)
        for x, y in ((a, b), (b, a)):
            if x in own and y not in own and y not in rim_ids:
                anchors.add(y)
    dropped = sorted(n for n in anchors if not _structural(model, owner.get(n)))
    anchors -= set(dropped)
    if dropped:
        out["notes"].append(f"anchors left out, not of the structure: {', '.join(dropped)}")

    kg, rows = {}, {}
    for _, _, n, w, _ in values.node_weights(model, configured)[0]:
        kg[n] = kg.get(n, 0.0) + w
    for name in values._active(configured):
        part = (parts_held.get(name) or {}).get("part") or {}
        pv = None
        for r in _rows(part.get("nodes")):
            if r.get("id") in anchors:
                pv = pv or _part_vars(part, vars_)
                rows[r["id"]] = {k: _resolve(v, pv) for k, v in r.items() if k not in ("id", "posX", "posY", "posZ", "nodeWeight", "group")}
    out["anchors"] = {n: {"pos": list(pos[n]), "kg": float(kg.get(n) or 25.0), "props": rows.get(n, {})} for n in sorted(anchors)}
    tied = anchors | own
    out["anchor_beams"] = [[a, b, props] for a, b, props in others if a in tied and b in tied and (a in anchors or b in anchors)]
    out["rim_ids"] = sorted(rim_ids)
    mc = values.mass_and_cg(model, configured)
    wb = (configured.get("measure") or {}).get("wheelbase") or 2.5
    out["mass"] = float(mc.get("mass") or 1000.0)
    out["share"] = min(0.9, max(0.1, 1 - float(mc.get("cg_behind_front_axle") or wb / 2) / wb))   # the front's share of its weight
    return out


def node_lambda(data, rim_kg, share=0.15):
    """{node: the largest step eigenvalue (stability.py) of a mode in which it has over `share` of the motion} in a donor's
    module as it is: its own nodes, anchors, beams, slide nodes, hydros and torsion bars. rim_kg: a wheel axle node's."""
    from . import stability
    pos = {n: list(v["pos"]) for t in ("nodes", "anchors") for n, v in data[t].items()}
    kg = {n: v["kg"] for t in ("nodes", "anchors") for n, v in data[t].items()}
    for w in data["wheels"].values():
        for key, at in (("node1", "pos1"), ("node2", "pos2")):
            pos[w[key]], kg[w[key]] = list(w[at]), rim_kg
    beams = [(a, b, v) for a, b, v in data["beams"] + data["anchor_beams"]]
    beams += [(a, b, dict(v, beamType="|NORMAL")) for a, b, v in data["hydros"] if "SUPPORT" not in str(v.get("beamType", ""))]
    rails = {k: v.get("links:") or [] for k, v in data["rails"].items() if isinstance(v, dict)}
    extra = []
    for r in data["slides"]:
        extra += stability.slide(pos, r.get("id"), rails.get(r.get("railName"), []), r.get("spring"))
    for t in data["torsion"]:
        extra += stability.torsion_bar(pos, t[:4], t[4].get("spring"), t[4].get("damp"))
    out = {}
    for mode in stability.of_structure(pos, kg, beams, limit=2.5, most=60, extra=extra)["modes"]:
        for n, s in mode["nodes"]:
            if s > share:
                out[n] = max(out.get(n, 0.0), mode["lambda"])
    return out


def subtree_all(configured, axle):
    """Every part under the axle's suspension part, wheel data and all."""
    found = []

    def walk(n, inside):
        slot, part = n.get("slot") or "", n.get("part") or ""
        here = inside
        if not inside and re.search(rf"suspension_{axle}$", slot, re.I) and part:
            here = True
        if here and part:
            found.append((slot, part))
        for c in n.get("children") or []:
            walk(c, here)
    walk(configured["tree"], False)
    return found


def _side(x):
    return 1 if x > SIDE else -1 if x < -SIDE else 0


def place(car, data, wheels, rim, reserved=(), notes=None):
    """The donor's module on the new car's wheels. wheels: {corner: {"centre": [x, y, z]}} of this axle; rim: {corner:
    (outer id, inner id)}; reserved: node ids the module may not take (the engine's, the rims'). Adds nodes and beams to
    car; returns {"rails", "slides", "hydros", "torsion", "wheel_rows": {corner: inline dict}, "springs": [beam index],
    "dampers": [beam index], "anchors": [car id], "map": {donor id: car id}}."""
    notes = notes if notes is not None else car.notes
    corners = [c for c in data["wheels"] if c in wheels]
    if len(corners) < len(data["wheels"]):
        raise ValueError(f"the donor's {data['axle']} suspension has {len(data['wheels'])} wheels, the new car's axle {len(wheels)}")
    off = {c: [wheels[c]["centre"][i] - data["wheels"][c]["centre"][i] for i in range(3)] for c in corners}
    mean = [sum(off[c][i] for c in corners) / len(corners) for i in range(3)]
    left = next((c for c in corners if data["wheels"][c]["centre"][0] > 0), None)
    right = next((c for c in corners if data["wheels"][c]["centre"][0] < 0), None)

    def offset(p):
        s = _side(p[0])
        return off[left] if s > 0 and left else off[right] if s < 0 and right else mean

    ids = {}                                                  # donor id -> car id
    for c in corners:                                         # the rim: the donor's outer node is the new rim's outer
        outer, inner = rim[c]
        ids[data["wheels"][c]["node1"]] = outer
        ids[data["wheels"][c]["node2"]] = inner
    taken = set(car.nodes) | set(car.kg) | set(reserved)

    def add(nid, n, props):
        new = nid
        while new in taken:
            new += "_" + data["axle"].lower()
        taken.add(new)
        d = offset(n["pos"])
        car.node(new, [n["pos"][i] + d[i] for i in range(3)], n["kg"], **{k: v for k, v in props.items() if v not in (None, "")})
        ids[nid] = new
        return new
    for nid, n in data["nodes"].items():                      # the module's own nodes, at their wheel
        if nid not in ids:                                    # (the rim's are the new rim's)
            add(nid, n, n["props"])
    anchors = [add(nid, n, dict(n["props"], group="bf_anchor")) for nid, n in data["anchors"].items() if nid not in ids]
    notes.append(f"{data['model']} {data['axle']} suspension copied: {len(data['nodes'])} nodes and {len(anchors)} anchors "
                 f"({sum(car.kg[a] for a in anchors):.0f} kg), {len(data['beams'])} + {len(data['anchor_beams'])} beams")
    skipped = 0
    base_beam = len(car.beams)
    every = data["beams"] + data["anchor_beams"]
    kept = []
    for i, (a, b, props) in enumerate(every):
        if a not in ids or b not in ids or ("id3:" in props and props["id3:"] not in ids):
            skipped += 1
            continue
        vals = dict(props)
        if "id3:" in vals:
            vals["id3:"] = ids[vals["id3:"]]
        for k in ("beamSpring", "beamDamp"):
            if not isinstance(vals.get(k), (int, float)):
                vals[k] = 0.0
        car.beam(ids[a], ids[b], vals, donor=True)
        kept.append(i)
    # the springs and dampers' beam numbers in car.beams (the order kept)
    where = {i: base_beam + j for j, i in enumerate(kept)}
    springs = [where[i] for i in data["springs"] if i in where]
    dampers = [where[i] for i in data["dampers"] if i in where]
    if skipped:
        notes.append(f"{skipped} beams of the donor's module left out: they hang on nodes it does not have here")
    out = {"rails": {}, "slides": [], "hydros": [], "torsion_hydros": [], "torsion": [], "wheel_rows": {}, "springs": springs, "dampers": dampers,
           "anchors": anchors, "map": ids}
    named = {}
    for name, rail in data["rails"].items():
        links = [ids.get(x) for x in rail.get("links:") or []]
        if all(links):
            named[name] = name
            while named[name] in car.rails:                   # both donors may name theirs alike
                named[name] += "_" + data["axle"].lower()
            car.rails.add(named[name])
            out["rails"][named[name]] = dict(rail, **{"links:": links})
    for r in data["slides"]:
        if r.get("id") in ids and r.get("railName") in named:
            out["slides"].append(dict(r, id=ids[r["id"]], railName=named[r["railName"]]))
    for a, b, props in data["hydros"]:
        if a in ids and b in ids:
            out["hydros"].append([ids[a], ids[b], props])
    for key in ("torsion", "torsion_hydros"):
        for t in data.get(key) or []:
            if all(x in ids for x in t[:4]):
                out[key].append([ids[x] for x in t[:4]] + [t[4]])
    for c in corners:
        row = data["wheel_rows"].get(c) or {}
        out["wheel_rows"][c] = {k: (ids.get(v, v) if isinstance(v, str) and k != "wheelDir" else v) for k, v in row.items() if v is not None}
    return out
