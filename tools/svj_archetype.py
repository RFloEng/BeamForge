"""An archetype car from an SVJ alone: the donors chosen from the SVJ, the car built and checked, in one command.

    python tools/svj_archetype.py path/to/car.svj.json --id bf_mycar --name "My car (BF)" [--vehicles <BeamNG>/content/vehicles]
        [--front <model>] [--rear <model>] [--out out/] [--diagnose]
    python tools/svj_archetype.py --list <file or folder> [...]        only the ranking, no build

Every held car with a suspension is tried on the SVJ's points (beamforge/donor_choice.py), in parallel; the best pair is
built, and the next one in cost order when the build or a check fails (at most 4 pairs). Exit code 1 and no zip when none
passes.

--vehicles defaults to the BEAMNG_VEHICLES environment variable: the folder with the game's vehicle zips. Everything is
read from your install; nothing of the game is kept here.
"""

import argparse
import base64
import glob
import json
import os
import sys
import time
import zipfile
from concurrent.futures import ProcessPoolExecutor

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from beamforge import beamng, donor_choice, export, frame, pipeline, scratch, stability, suspension, unified  # noqa: E402

TEXT = (".jbeam", ".pc", ".json")
PROCESSES = 6
AXLES = ("front", "rear")


def load_zip(path):
    with zipfile.ZipFile(path) as z:
        beamng.add_files(json.dumps({n: z.read(n).decode("utf-8-sig", "replace") for n in z.namelist() if n.lower().endswith(TEXT)}))


def hold(vehicles, *models):
    """Only common's and these models' files held."""
    beamng.reset()
    for m in dict.fromkeys(("common",) + models):
        load_zip(os.path.join(vehicles, m + ".zip"))


def cars(vehicles):
    """The models of the folder that have a front suspension slot."""
    out = []
    for path in sorted(glob.glob(os.path.join(vehicles, "*.zip"))):
        model = os.path.basename(path)[:-4]
        if model == "common":
            continue
        with zipfile.ZipFile(path) as z:
            if any(b'suspension_F"' in z.read(n) for n in z.namelist() if n.lower().endswith(".jbeam")):
                out.append(model)
    return out


def read_svj(path):
    with open(path, encoding="utf-8") as fh:
        doc = json.load(fh)
    frame.to_sae(doc)
    unified.adopt(doc)
    return doc


def try_model(task):
    """One game car against every SVJ and both axles (a worker's job): {"model", "measures": [per SVJ {axle: measure}],
    "parts": model_parts or None, "error"}."""
    vehicles, model, paths, only = task
    out = {"model": model, "measures": [], "parts": None, "error": None}
    try:
        hold(vehicles, model)
    except Exception as e:
        out["error"] = f"{type(e).__name__}: {e}"
        return out
    modules = {}
    for axle in AXLES:
        try:
            modules[axle] = donor_choice.susp_donor.extract(model, donor_choice.AXLES[axle])
        except Exception:
            modules[axle] = None                          # (measure says why)
    for path in paths:
        try:
            svj = read_svj(path)
        except Exception as e:
            svj, bad = None, f"{type(e).__name__}: {e}"
        try:
            study = suspension.study_svj(svj) if svj else None
        except Exception:
            study = None                                  # (measure tries it itself and goes on without)
        got = {}
        for axle in AXLES:
            if only.get(axle) and only[axle] != model:
                continue
            got[axle] = (donor_choice.measure(model, svj, axle, modules[axle], study) if svj is not None else
                         {"model": model, "axle": axle, "ok": False, "reason": f"the SVJ cannot be read: {bad}", "figures": {}})
        out["measures"].append(got)
    try:
        out["parts"] = donor_choice.model_parts(model)
    except Exception as e:
        out["error"] = f"parts: {type(e).__name__}: {e}"
    return out


def trials(vehicles, paths, only, processes):
    models = cars(vehicles)
    if not models:
        raise SystemExit(f"no car with a front suspension in {vehicles}")
    with ProcessPoolExecutor(max_workers=processes) as pool:
        return list(pool.map(try_model, [(vehicles, m, paths, only) for m in models]))


def ranked(results, n, axle, override=None):
    """donor_choice.choose's result for the n-th SVJ's axle."""
    measures = [r["measures"][n][axle] for r in results if r["measures"] and axle in r["measures"][n]]
    if override:
        measures = [m for m in measures if m["model"] == override]
        if not measures:
            raise SystemExit(f"--{axle} {override}: no such car")
        if not measures[0]["ok"]:
            print(f"WARNING: --{axle} {override} was rejected ({measures[0]['reason']}); tried anyway")
            measures = [dict(measures[0], ok=True)]
    return donor_choice.choose(measures)


def order(choice):
    return ([choice["best"]] if choice["best"] else []) + choice["rest"]


def figures(m):
    f = m["figures"]
    load = f.get("load_ratio")
    return (f"{m['model']:12s} cost {m['cost']:.3f} | lambda {f.get('lambda_applied', 0):.2f} -> {f.get('lambda_limited', 0):.2f} "
            f"| move {f.get('move_p95', 0) * 1000:.0f} mm | strain p50 {f.get('strain_median', 0):.2f} p95 {f.get('strain_p95', 0):.2f} "
            f"| track {f.get('track_ratio') or 0:.2f} | load {load or 0:.2f} | softened {f.get('softened', 0):.1%} "
            f"| free {f.get('free_motions', '?')}{' | rack on the other side' if f.get('rack_flip') else ''}")


def show(axle, choice, most=8):
    good = order(choice)
    print(f"{axle}: {len(good)} donors go on, {len(choice['rejected'])} rejected")
    for m in good[:most]:
        print("   ", figures(m))
    if len(good) > most:
        print("    also:", ", ".join(f"{m['model']} {m['cost']:.3f}" for m in good[most:]))
    reasons = {}
    for m in choice["rejected"]:
        reasons.setdefault(m["reason"][:150], []).append(m["model"])
    for why, who in sorted(reasons.items(), key=lambda x: -len(x[1])):
        print(f"    rejected {', '.join(who)}: {why}")


def list_table(paths, results):
    """One line per SVJ: the chosen pair and its cost, or why there is no donor."""
    lines, none = [], {}
    for n, path in enumerate(paths):
        name = os.path.basename(path)[:-len(".svj.json")]
        cols, missing = [], []
        for axle in AXLES:
            choice = ranked(results, n, axle)
            best = choice["best"]
            if best:
                cols.append(f"{axle} {best['model']:12s} {best['cost']:.3f} ({len(order(choice))} go on)")
            else:
                reasons = {}
                for m in choice["rejected"]:
                    reasons[m["reason"][:150]] = reasons.get(m["reason"][:150], 0) + 1
                # the commonest reason of the donors of the right kind: what a car's own build rules out says nothing of the SVJ
                other = ("links, the SVJ's", "no usable", "a steering box")
                close = {r: k for r, k in reasons.items() if not any(x in r for x in other)} or reasons
                why = max(close.items(), key=lambda x: x[1])
                cols.append(f"{axle} NONE")
                missing.append(f"{axle}: {why[0]} ({why[1]} cars)")
        lines.append(f"{name:52s} " + " | ".join(cols) + ("   [" + "; ".join(missing) + "]" if missing else ""))
        if missing:
            none[name] = missing
    lines.append("")
    lines.append(f"{len(paths)} SVJs: {len(paths) - len(none)} with a donor on both axles, {len(none)} without")
    for name, why in none.items():
        lines.append(f"    {name}: {'; '.join(why)}")
    return "\n".join(lines)


def build_one(vehicles, a, svj, files, parts, spec_parts, front, rear):
    """scratch.build of one pair and its checks: (out, checks). ValueError when either fails."""
    used = [front, rear] + [spec_parts[k]["source"]["model"] for k in ("engine", "gearbox")]
    used += [spec_parts[k][x]["model"] for k in ("rim", "tyre") for x in AXLES]
    hold(vehicles, *used)
    spec = donor_choice.car_spec(svj, files, front, rear, spec_parts, a.id, a.name or a.id)
    try:
        out = json.loads(scratch.build(json.dumps(spec)))
        got = donor_choice.checks(out, a.id)
    except (KeyError, ZeroDivisionError, IndexError) as e:
        raise ValueError(f"{type(e).__name__}: {e}")
    beamng.add_files(json.dumps(out["files"]))                # read back as the game would
    c = json.loads(beamng.configure(a.id, "base"))
    r = stability.of_vehicle(a.id, c)
    got["read_back"] = {"lambda": r["lambda"], "missing": c["missing"]}
    if c["missing"]:
        raise ValueError(f"checks: missing parts {c['missing'][:5]}")
    if r["lambda"] >= stability.LIMIT:
        raise ValueError(f"checks: read back, lambda {r['lambda']:.2f} is over the physics step's limit")
    return out, got


def write_zip(path, out, diagnose):
    with zipfile.ZipFile(path, "w", zipfile.ZIP_DEFLATED) as z:
        for p, text in out["files"].items():
            z.writestr(p, text)
        for p, data in (out.get("binary") or {}).items():
            z.writestr(p, base64.b64decode(data))
        if diagnose:
            z.writestr("lua/vehicle/extensions/auto/bf_check.lua", export.DIAGNOSE_LUA)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("svj", nargs="+", help="the .svj.json (its meshes are looked for beside it); with --list, files or folders")
    ap.add_argument("--id", help="the new vehicle's folder name (lower case, digits, _)")
    ap.add_argument("--name", help="the name in the game (default: the id)")
    ap.add_argument("--front", help="take this car's front suspension")
    ap.add_argument("--rear", help="take this car's rear suspension")
    ap.add_argument("--vehicles", default=os.environ.get("BEAMNG_VEHICLES"), help="the game's content/vehicles folder")
    ap.add_argument("--out", default="out", help="folder for the mod zip")
    ap.add_argument("--list", action="store_true", help="only rank the donors")
    ap.add_argument("--diagnose", action="store_true", help="add the game extension that logs broken and deformed beams")
    ap.add_argument("--processes", type=int, default=PROCESSES)
    a = ap.parse_args(argv)
    if not a.vehicles or not os.path.isdir(a.vehicles):
        ap.error("--vehicles (or BEAMNG_VEHICLES) must be the game's content/vehicles folder")
    paths = []
    for p in a.svj:
        paths += sorted(glob.glob(os.path.join(p, "**", "*.svj.json"), recursive=True)) if os.path.isdir(p) else [p]
    if not paths or not all(os.path.isfile(p) for p in paths):
        ap.error("no such SVJ")
    if not a.list and (not a.id or len(paths) != 1):
        ap.error("a build takes one SVJ and --id (or --list)")
    only = {"front": a.front, "rear": a.rear} if len(paths) == 1 else {}
    t = time.time()
    results = trials(a.vehicles, paths, {}, max(1, min(PROCESSES, a.processes)))
    print(f"{len(results)} cars tried on {len(paths)} SVJs in {time.time() - t:.0f} s")
    for r in results:
        if r["error"]:
            print(f"    {r['model']}: {r['error']}")
    if a.list and len(paths) > 1:
        print(list_table(paths, results))
        return 0
    choice = {axle: ranked(results, 0, axle, only.get(axle)) for axle in AXLES}
    for axle in AXLES:
        show(axle, choice[axle])
    if a.list:
        return 0
    if not all(order(choice[x]) for x in AXLES):
        print("no donor for " + " and ".join(x for x in AXLES if not order(choice[x])) + ": nothing built")
        return 1
    svj = read_svj(paths[0])
    files = pipeline.svj_mesh_files(svj, os.path.dirname(os.path.abspath(paths[0])))
    parts = donor_choice.merge_parts([r["parts"] for r in results if r["parts"]])
    try:
        spec_parts, notes = donor_choice.parts_for(svj, parts, files)
    except ValueError as e:
        print(f"parts: {e}: nothing built")
        return 1
    print("parts from the SVJ:")
    for n in notes:
        print("   ", n)

    def build(front, rear):
        print(f"building with front {front}, rear {rear}", flush=True)
        try:
            return build_one(a.vehicles, a, svj, files, parts, spec_parts, front, rear)
        except ValueError as e:
            print(f"    failed: {e}")
            raise
    got = donor_choice.build_first(order(choice["front"]), order(choice["rear"]), build)
    if not got["pair"]:
        print(f"none of {len(got['failures'])} pairs passes: no zip")
        return 1
    out, checked = got["result"]
    for n in out["notes"]:
        print("    note:", n[:600])
    os.makedirs(a.out, exist_ok=True)
    zpath = os.path.join(a.out, a.id + ".zip")
    write_zip(zpath, out, a.diagnose)
    print("front", got["pair"][0], "| rear", got["pair"][1])
    print("checks:", json.dumps(checked))
    print(zpath, os.path.getsize(zpath) // 1024, "KB")
    return 0


if __name__ == "__main__":
    sys.exit(main())
