"""Where a built car is stiffer, softer or out of room, against its base: nodes by stability index, beams by stiffness.

    python tools/stiffness_view.py <mod.zip> --base sunburst2 --config sport_RS_M --out views/stiffness

Writes car.png (side and top of the whole car) and one corner_<wheel>.png per wheel (the nodes within --reach of the wheel), and prints each
corner's nodes that have no stiffness left to take.

Nodes: colour by band of the stability index k / m * dt^2 (rigidity.band: grey as most vanilla cars' nodes, yellow high, orange extreme, red
beyond any vanilla car: those are checks.stiff_nodes); size by mass; a black ring on a node at the limit its base allows (rigidity._limits:
the link stiffening cannot add to it; about half the base's own nodes are at it by that rule). Beams: blue softer than the base's between the same two nodes, red stiffer, green not in the base.
"""

import argparse
import json
import math
import os
import sys
import zipfile

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from beamforge import beamng, checks, rigidity  # noqa: E402

FULL = 0.98              # a node is out of room from this share of its limit
SOFTER, STIFFER = 0.8, 1.25
BAND_COLOUR = {"ok": "#b0b0b0", "high": "#e9c46a", "extreme": "#f4801f", "beyond": "#d62728"}


def _pairs(bl):
    out = {}
    for b in bl:
        k = b["values"].get("beamSpring", 0.0)
        if k > 0:
            key = tuple(sorted((b["a"], b["b"])))
            out[key] = out.get(key, 0.0) + k
    return out


def analyse(base_model, base, new_model, new):
    """base, new: the configured vehicles (beamng.configure). {"nodes": {id: {"pos", "part", "kg", "ki", "ci", "band", "load" (share of
    the node's limit), "room" (N/m it can still take), "full"}}, "beams": [(a, b, ratio or None when the base has no such beam)]}."""
    bl = rigidity.beams(new_model, new)
    base_bl = rigidity.beams(base_model, base)
    limit_k, _ = rigidity._limits(base_model, base, base_bl)
    ordered = sorted(limit_k.values())
    median = ordered[len(ordered) // 2] if ordered else 0.0
    pos, parts = new["geometry"]["nodes"], new["geometry"].get("parts") or {}
    nodes = {}
    for n, ki, ci, kg in rigidity.stability(new_model, new, bl):
        if n not in pos:
            continue
        total = ki * kg / rigidity.DT ** 2
        allowed = limit_k.get(n, median) * kg
        load = total / allowed if allowed else 0.0
        nodes[n] = {"pos": pos[n], "part": parts.get(n), "kg": kg, "ki": ki, "ci": ci, "band": rigidity.band(ki, ci), "load": load,
                    "room": max(0.0, allowed - total), "full": load >= FULL}
    was = _pairs(base_bl)
    beams = [(a, b, k / was[(a, b)] if was.get((a, b)) else None) for (a, b), k in sorted(_pairs(bl).items()) if a in pos and b in pos]
    return {"nodes": nodes, "beams": beams}


def beyond(data):
    """The nodes drawn red for stiffness: the same set checks.stiff_nodes counts."""
    return {n for n, d in data["nodes"].items() if d["ki"] > rigidity.VANILLA["node_k"]["max"]}


def near(data, centre, reach):
    return {n for n, d in data["nodes"].items() if math.dist(d["pos"], centre) <= reach}


def _colour(ratio):
    if ratio is None:
        return "#2a9d3f", 0.8
    if ratio < SOFTER:
        return "#1f5fd0", 1.0
    if ratio > STIFFER:
        return "#d62728", 1.0
    return "#d0d0d0", 0.4


def _draw(plt, data, ids, path, title, views, labels):
    fig, axs = plt.subplots(1, len(views), figsize=(7 * len(views), 6.5))
    axs = [axs] if len(views) == 1 else axs
    nodes = data["nodes"]
    for ax, (name, i, j) in zip(axs, views):
        for a, b, ratio in data["beams"]:
            if a in ids and b in ids and a in nodes and b in nodes:
                colour, width = _colour(ratio)
                p, q = nodes[a]["pos"], nodes[b]["pos"]
                ax.plot([p[i], q[i]], [p[j], q[j]], c=colour, lw=width, zorder=1 if colour == "#d0d0d0" else 2)
        ds = [nodes[n] for n in sorted(ids)]
        ax.scatter([d["pos"][i] for d in ds], [d["pos"][j] for d in ds], s=[8 + 14 * min(d["kg"], 10) for d in ds],
                   c=[BAND_COLOUR[d["band"]] for d in ds], edgecolors=["black" if d["full"] else "none" for d in ds], linewidths=1.0, zorder=3)
        if labels:
            for n in sorted(ids):
                if nodes[n]["full"]:
                    ax.annotate(n, (nodes[n]["pos"][i], nodes[n]["pos"][j]), fontsize=6, zorder=4)
        ax.set_title(name)
        ax.set_aspect("equal")
        ax.grid(alpha=0.3)
    fig.suptitle(title + "\nbeams: blue softer than the base, red stiffer, green new; nodes: yellow/orange/red = high/extreme/beyond; black ring = no room left")
    fig.savefig(path, dpi=90, bbox_inches="tight")
    plt.close(fig)
    print(path)


def _load(path):
    with zipfile.ZipFile(path) as z:
        files = {n: z.read(n).decode("utf-8-sig", "replace") for n in z.namelist() if n.lower().endswith((".jbeam", ".pc", ".json"))}
    beamng.add_files(json.dumps(files))
    return files


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("mod", help="the built car's mod zip")
    ap.add_argument("--base", required=True)
    ap.add_argument("--config", help="the base configuration the car was built on")
    ap.add_argument("--id", help="the built car's model name (default: the one in the zip)")
    ap.add_argument("--vehicles", default=os.environ.get("BEAMNG_VEHICLES"), help="the game's content/vehicles folder")
    ap.add_argument("--reach", type=float, default=0.75, help="a corner is the nodes within this of the wheel (m)")
    ap.add_argument("--out", default=os.path.join("views", "stiffness"))
    a = ap.parse_args(argv)
    if not a.vehicles or not os.path.isdir(a.vehicles):
        ap.error("--vehicles (or BEAMNG_VEHICLES) must be the game's content/vehicles folder")
    beamng.reset()
    _load(os.path.join(a.vehicles, "common.zip"))
    _load(os.path.join(a.vehicles, a.base + ".zip"))
    files = _load(a.mod)
    models = sorted({f.split("/")[1] for f in files if f.startswith("vehicles/") and f.endswith(".jbeam")} - {"common", a.base})
    new_id = a.id or (models[0] if len(models) == 1 else None)
    if not new_id:
        ap.error(f"--id needed: the zip holds {models}")
    base = json.loads(beamng.configure(a.base, a.config))
    new = json.loads(beamng.configure(new_id))
    data = analyse(a.base, base, new_id, new)
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    os.makedirs(a.out, exist_ok=True)
    nodes = data["nodes"]
    print(f"{new_id} against {a.base} {base['config']}: {len(nodes)} nodes, {sum(d['full'] for d in nodes.values())} with no room, "
          f"{len(beyond(data))} beyond any vanilla car")
    own = analyse(a.base, base, a.base, base)["nodes"]
    print(f"  (the base itself has no room on {sum(d['full'] for d in own.values())} of {len(own)} nodes: a node's limit is its own value "
          f"or the base's median, whichever is higher, so compare against that)")
    for line in checks.stiff_nodes(new_id, new):
        print("  " + line)
    _draw(plt, data, set(nodes), os.path.join(a.out, "car.png"), f"{new_id}: whole car",
          (("side", 1, 2), ("top", 0, 1)), labels=False)
    for w in new.get("wheels") or []:
        ids = near(data, w["centre"], a.reach)
        if not ids:
            continue
        _draw(plt, data, ids, os.path.join(a.out, f"corner_{w['name']}.png"), f"{new_id}: wheel {w['name']}",
              (("side", 1, 2), ("front", 0, 2), ("top", 0, 1)), labels=True)
        full = sorted((n for n in ids if nodes[n]["full"]), key=lambda n: -nodes[n]["load"])
        print(f"\nwheel {w['name']}: {len(full)} of {len(ids)} nodes have no room")
        for n in full:
            d = nodes[n]
            print(f"  {n:8s} {d['kg']:6.2f} kg  {d['load']:5.2f} of its limit  {d['part']}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
