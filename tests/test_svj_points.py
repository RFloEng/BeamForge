"""A donor suspension module put on the SVJ's points (beamforge/svj_points.py), with made-up donors and SVJs."""

import json
import math
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from beamforge import beamng as bng, scratch, susp_donor, svj_points as P  # noqa: E402
from tests import test_scratch, test_susp_donor  # noqa: E402


def sae(x, y, z):
    """A BeamNG point (front axle y 0, ground z 0) in SAE."""
    return [-y, -x, -z]


def beam(a, b, k=8000000, **extra):
    return [a, b, dict({"beamType": "|NORMAL", "beamSpring": k, "beamDamp": 200}, **extra)]


def units(lower, upper, c):
    """A spring with preload and a compression limit, a damper and a bump stop."""
    return [[lower, upper, {"beamType": "|BOUNDED", "beamSpring": 60000, "beamDamp": 0, "precompressionRange": 0.05,
                            "shortBoundRange": 0.1, "longBoundRange": 1, "beamLimitSpring": 9000, "name": f"spring_{c}"}],
            [lower, upper, {"beamType": "|BOUNDED", "beamSpring": 0, "beamDamp": 4000, "beamDampRebound": 8000, "name": f"damper_{c}"}],
            [lower, upper, {"beamType": "|BOUNDED", "beamSpring": 0, "beamDamp": 0, "beamLimitSpring": 100000,
                            "beamShortBound": 0.08, "beamLongBound": 0.15}]]


def module(AX, sides):
    """The extracted-module dict from each side's (nodes, anchors, beams) given for x > 0 and mirrored."""
    nodes, anchors, beams = {}, {}, []
    for s, c in ((1, "l"), (-1, "r")):
        mine, held, bl = sides(c)
        nodes.update({f"{n}{c}": {"pos": [s * p[0], p[1], p[2]], "kg": 5.0, "props": {}} for n, p in mine.items()})
        anchors.update({f"{n}{c}": {"pos": [s * p[0], p[1], p[2]], "kg": 9.0, "props": {}} for n, p in held.items()})
        beams += bl
    wheels = {f"{AX}{c}": {"node1": f"w1{c.lower()}", "node2": f"w2{c.lower()}", "centre": [s * 0.75, 0.0, 0.3]}
              for s, c in ((1, "L"), (-1, "R"))}
    return {"model": "toy", "axle": AX, "parts": ["toy"], "nodes": nodes, "anchors": anchors, "beams": beams, "anchor_beams": [],
            "slides": [], "rails": {}, "hydros": [], "torsion": [], "torsion_hydros": [], "wheels": wheels, "springs": [],
            "dampers": [], "ext": {}, "notes": [], "wheel_rows": {}, "mass": 1000.0, "share": 0.5}


def wheel_beams(c, hub):
    return [beam(f"{w}{c}", f"{h}{c}", 3000000) for w in ("w1", "w2") for h in hub]


def front_donor():
    """Double wishbone, a tie rod, a rack ahead of the axle, the spring on the lower arm, a helper node on that arm."""
    def side(c):
        nodes = {"h1": [0.66, 0.0, 0.17], "h2": [0.60, 0.01, 0.45], "h3": [0.65, -0.12, 0.28], "w1": [0.82, 0.0, 0.3],
                 "w2": [0.68, 0.0, 0.3], "m": [0.52, 0.0, 0.17], "a": [0.45, 0.03, 0.16], "st2": [0.30, -0.12, 0.28],
                 "st1": [0.20, -0.12, 0.28]}
        held = {"x1": [0.30, -0.15, 0.16], "x2": [0.30, 0.2, 0.16], "x3": [0.35, -0.1, 0.45], "x4": [0.35, 0.15, 0.45],
                "s1": [0.42, 0.0, 0.75]}
        bl = [beam(f"{a}{c}", f"{b}{c}") for a, b in (("h1", "h2"), ("h2", "h3"), ("h3", "h1"), ("h1", "x1"), ("h1", "x2"), ("h2", "x3"),
                                                      ("h2", "x4"), ("h3", "st2"), ("m", "h1"), ("m", "x1"), ("m", "x2"),
                                                      ("a", "h1"), ("a", "x1"), ("a", "x2"))]
        bl += [beam(f"st1{c}", f"{x}{c}") for x in ("x1", "x2", "x3", "x4")]
        bl += wheel_beams(c, ("h1", "h2", "h3")) + units(f"m{c}", f"s1{c}", f"F{c.upper()}")
        return nodes, held, bl
    d = module("F", side)
    d["beams"].append(beam("st2l", "st2r"))
    d["rails"] = {"rack": {"links:": ["st2r", "st2l"]}}
    d["slides"] = [{"id": f"st1{c}", "railName": "rack", "spring": 9000000} for c in "lr"]
    d["hydros"] = [["st2l", "st1r", {"beamSpring": 9000000, "beamDamp": 20, "factor": -0.1, "steeringWheelLock": 400}],
                   ["st2r", "st1l", {"beamSpring": 9000000, "beamDamp": 20, "factor": 0.1, "steeringWheelLock": 400}]]
    return d


def rear_donor():
    """A strut with three links: two of the inner points are one point on the SVJ, and two outer ones."""
    def side(c):
        nodes = {"h1": [0.68, 0.13, 0.22], "h2": [0.68, -0.14, 0.22], "h3": [0.60, -0.04, 0.17], "h5": [0.62, 0.0, 0.40],
                 "w1": [0.82, 0.0, 0.3], "w2": [0.68, 0.0, 0.3], "i1": [0.20, 0.13, 0.22], "i2": [0.20, -0.14, 0.22]}
        held = {"i3": [0.20, -0.50, 0.20], "t": [0.55, 0.0, 0.85], "y1": [0.10, 0.2, 0.4], "y2": [0.30, -0.2, 0.1]}
        bl = [beam(f"{a}{c}", f"{b}{c}") for a, b in (("h1", "h2"), ("h2", "h3"), ("h3", "h1"), ("h1", "h5"), ("h2", "h5"), ("h3", "h5"),
                                                      ("h1", "i1"), ("h2", "i2"), ("h3", "i3"))]
        bl += [beam(f"{i}{c}", f"{y}{c}", 5000000) for i in ("i1", "i2") for y in ("y1", "y2", "i3")]
        bl += wheel_beams(c, ("h1", "h2", "h3", "h5")) + units(f"h5{c}", f"t{c}", f"R{c.upper()}")
        return nodes, held, bl
    d = module("R", side)
    d["rails"] = {f"strut{c}": {"links:": [f"h5{c}", f"t{c}"]} for c in "lr"}
    return d


def svj():
    susp = {}
    for c, s in (("FL", 1), ("FR", -1), ("RL", 1), ("RR", -1)):
        def p(x, y, z, s_=s, c_=c):
            return sae(s_ * x, y + (2.4 if c_[0] == "R" else 0.0), z)
        if c[0] == "F":
            hard = {"wheel_center": p(0.72, 0, 0.3), "lower_ball_joint": p(0.62, 0.0, 0.19), "upper_ball_joint": p(0.57, 0.02, 0.46),
                    "steering_tie_rod_end": p(0.61, -0.11, 0.30)}
            links = [{"name": "upper_wishbone", "inboard_points": [p(0.36, -0.1, 0.43), p(0.36, 0.14, 0.43)],
                      "outboard_ref": "hardpoints.upper_ball_joint"},
                     {"name": "lower_wishbone", "inboard_points": [p(0.26, -0.17, 0.18), p(0.26, 0.18, 0.18), p(0.45, 0.0, 0.17)],
                      "outboard_ref": "hardpoints.lower_ball_joint"},
                     {"name": "steering_tie_rod", "inboard_points": [p(0.30, -0.11, 0.29)],
                      "outboard_ref": "hardpoints.steering_tie_rod_end"}]
            spring = {"rate": 40000.0, "inboard_mount": p(0.42, 0.0, 0.70), "outboard_mount": p(0.50, 0.0, 0.19)}
        else:
            hard = {"wheel_center": p(0.74, 0, 0.3), "strut_lower": p(0.60, 0.0, 0.38), "lower_ball_joint": p(0.62, -0.12, 0.18),
                    "toe_link_outer": p(0.62, 0.12, 0.18)}
            links = [{"name": "strut", "type": "strut", "inboard_points": [p(0.52, 0.0, 0.82)], "outboard_ref": "hardpoints.strut_lower"},
                     {"name": "lower_control_arm", "inboard_points": [p(0.24, -0.5, 0.18), p(0.24, 0.0, 0.18)],
                      "outboard_ref": "hardpoints.lower_ball_joint"},
                     {"name": "toe_link", "inboard_points": [p(0.24, 0.0, 0.18)], "outboard_ref": "hardpoints.toe_link_outer"}]
            spring = {"rate": 30000.0, "inboard_mount": p(0.52, 0.0, 0.82), "outboard_mount": p(0.60, 0.0, 0.38)}
        susp[c] = {"topology": {"upright": {"hardpoints": hard}, "links": links}, "spring": spring,
                   "damper": {"reference": "wheel", "bump_curve": [[0, 0], [0.1, 300], [0.3, 800]],
                              "rebound_curve": [[0, 0], [0.1, 600], [0.3, 1600]]}}
    return {"suspension": susp, "steering": {"rack_travel": 0.12, "max_steer_angle": 0.55, "lock_to_lock_turns": 3.0}}


def positions(d):
    out = {n: v["pos"] for t in ("nodes", "anchors") for n, v in d[t].items()}
    return out


def svj_at(s, corner, name):
    sp = P.corner_points(s, corner)
    return [sp["wheel"][i] + sp["points"][name][i] for i in range(3)]


class TestFront(unittest.TestCase):
    def setUp(self):
        self.s = svj()
        self.old = front_donor()
        self.d, self.info = P.apply(front_donor(), self.s, "front")
        self.pos = positions(self.d)

    def assertAt(self, a, b, places=6):
        for x, y in zip(a, b):
            self.assertAlmostEqual(x, y, places)

    def test_links_on_their_points(self):
        for c, C in (("l", "FL"), ("r", "FR")):
            for node, name in (("h1", "lower_ball_joint"), ("h2", "upper_ball_joint"), ("h3", "steering_tie_rod_end"),
                               ("x1", "lower_wishbone.0"), ("x2", "lower_wishbone.1"), ("x3", "upper_wishbone.0"),
                               ("x4", "upper_wishbone.1"), ("st2", "steering_tie_rod.0")):
                self.assertAt(self.pos[node + c], svj_at(self.s, C, name))
            sp = P.corner_points(self.s, C)
            self.assertAt(self.pos["s1" + c], [sp["wheel"][i] + sp["upper"][i] for i in range(3)])
            self.assertAt(self.pos["m" + c], [sp["wheel"][i] + sp["lower"][i] for i in range(3)])
        self.assertIn("al", self.info["helpers"])

    def test_rack_nodes_stay_on_the_rack(self):
        a, b, st1 = self.pos["st2r"], self.pos["st2l"], self.pos["st1l"]
        t = (st1[0] - a[0]) / (b[0] - a[0])
        self.assertTrue(0 < t < 1)
        self.assertAt(st1, [a[i] + (b[i] - a[i]) * t for i in range(3)])
        self.assertAlmostEqual(b[0] - st1[0], 0.10, 6)                      # the same shift as the rail end

    def test_steering_travel_and_sign(self):
        old = {n: v["factor"] for n, _, v in self.old["hydros"]}
        for a, b, v in self.d["hydros"]:
            self.assertGreater(v["factor"] * old[a], 0)
            self.assertAlmostEqual(abs(v["factor"]) * math.dist(self.pos[a], self.pos[b]), self.info["rack"], 5)
            self.assertEqual(v["steeringWheelLock"], 540.0)
        self.assertAlmostEqual(self.info["rack"], 0.06, 3)                   # rack_travel read as lock to lock

        def turns(d, pos):
            model = P._module_model(d, pos)
            return P.steer_angles(model, d, {"wheels": d["wheels"]})
        p0 = positions(self.old)
        p0.update({f"w{i}{c}": [s * x, 0.0, 0.3] for s, c in ((1, "l"), (-1, "r")) for i, x in ((1, 0.82), (2, 0.68))})
        before, after = turns(self.old, p0), turns(self.d, self.info["new"])
        for key in before:
            self.assertGreater(before[key] * after[key], 0, key)

    def test_limiters_keep_the_wheel_travel(self):
        lim = next(x for x in self.info["limits"] if x["name"] is None and x["a"] == "ml")
        row = self.d["beams"][lim["row"]][2]
        _, gap = lim["gaps"]["short"]
        new_gap = row["beamShortBound"] * lim["length"]
        self.assertAlmostEqual(new_gap, gap * lim["ratio"], 4)
        self.assertNotAlmostEqual(lim["ratio"], 1.0, 2)

    def test_a_degenerate_torsion_bar(self):
        d = front_donor()
        for n, x in (("q1l", 0.500), ("q2l", 0.505)):                          # an axis of 5 mm
            d["nodes"][n] = {"pos": [x, 0.0, 0.3], "kg": 1.0, "props": {}}
        d["torsion"] = [["h1l", "q1l", "q2l", "h2l", {"spring": 1000}]]
        with self.assertRaisesRegex(ValueError, "torsion bar h1l-q1l-q2l-h2l is degenerate"):
            P.apply(d, svj(), "front")

    def test_link_count(self):
        s = svj()
        del s["suspension"]["FL"]["topology"]["links"][2]
        with self.assertRaises(ValueError):
            P.apply(front_donor(), s, "front")


class TestRear(unittest.TestCase):
    def test_shared_points(self):
        s = svj()
        d, info = P.apply(rear_donor(), s, "rear")
        pos = positions(d)
        for c, C in (("l", "RL"), ("r", "RR")):
            self.assertNotIn("i2" + c, d["nodes"])
            self.assertEqual(d["nodes"]["i1" + c]["kg"], 10.0)
            for node, name in (("i1", "lower_control_arm.1"), ("i3", "lower_control_arm.0"), ("h1", "toe_link_outer")):
                for x, y in zip(pos[node + c], svj_at(s, C, name)):
                    self.assertAlmostEqual(x, y, 6)
            outers = [n for n in ("h2", "h3") if n + c in info["targets"]]
            self.assertEqual(len(outers), 1)                                  # one takes both links, the other stays
            self.assertIn(frozenset((outers[0] + c, "i1" + c)), {frozenset(b[:2]) for b in d["beams"]})
        text = json.dumps([d["beams"], d["anchor_beams"], d["rails"], d["slides"], d["torsion"], d["hydros"], d["wheel_rows"]])
        self.assertNotIn('"i2l"', text)
        self.assertNotIn('"i2r"', text)
        pairs = [(frozenset(b[:2]), b[2]["beamType"]) for b in d["beams"] if "i1l" in b[:2]]
        self.assertEqual(len(pairs), len(set(pairs)))
        self.assertTrue(all(b[0] != b[1] for b in d["beams"]))


class TestOnACar(unittest.TestCase):
    def test_placed_sprung_and_checked(self):
        s = svj()
        car = scratch._Car()
        for k in ("o1", "o2", "i1x", "i2x"):
            car.kg[k], car.ks[k], car.cs[k] = 4.5, 0.0, 0.0
        d, info = P.apply(front_donor(), s, "front")
        centres = {c: P.corner_points(s, c)["wheel"] for c in ("FL", "FR")}
        placed = susp_donor.place(car, d, {c: {"centre": v} for c, v in centres.items()}, {"FL": ("o1", "i1x"), "FR": ("o2", "i2x")})
        P.place_info(placed, d, info, 0)
        P.set_units(car, placed, s)
        got = P.set_preload(car, placed, 250.0, 20.0)
        for c in ("FL", "FR"):
            self.assertAlmostEqual(got[c]["wheel_rate"], 40000, delta=50)
            self.assertTrue(180 < got[c]["sprung_kg"] < 235)
            row = car.beams[placed["beam_at"][info["units"][c]["spring"]["row"]]][2]
            self.assertAlmostEqual(row["precompressionRange"] * row["beamSpring"] * got[c]["motion_ratio"],
                                   got[c]["sprung_kg"] * 9.81, delta=15)
        out = P.check(car, placed, centres, None)
        for c in ("FL", "FR"):
            self.assertLess(out[c]["point_error_mm"], 1.0)
            self.assertIn("toe_per_10mm", out[c])
        car.nodes[placed["map"]["h1l"]][2] += 0.003
        with self.assertRaises(ValueError):
            P.check(car, placed, centres, None)


class TestUnchanged(unittest.TestCase):
    def test_off_is_the_same_build(self):
        bng.reset()
        bng.add_files(json.dumps(test_susp_donor.donor_vehicle()))
        bng.add_files(json.dumps(test_scratch.DONORS))
        parts, wheels = test_scratch.sketch()
        car = {"id": "bf_test_off", "sketch": {"parts": [p for p in parts if p["name"] == "frame"], "opts": {}}, "wheels": wheels,
               "layout": "RWD", "suspension_donor": {"front": {"model": "toyd"}, "rear": {"model": "toyd"}},
               "engine": {"source": {"model": "toy", "part": "toy_engine"}},
               "gearbox": {"source": {"model": "toy", "part": "toy_transmission_5M", "device": "gearbox"}},
               "rim": {"front": {"model": "common", "part": "steel_13x5_F"}, "rear": {"model": "common", "part": "steel_13x5_R"}}}
        plain = scratch.build(json.dumps(car))
        off = dict(car, svj=svj(), suspension_donor={"front": {"model": "toyd", "svj_points": False}, "rear": {"model": "toyd"}})
        self.assertEqual(plain, scratch.build(json.dumps(off)))


if __name__ == "__main__":
    unittest.main()
