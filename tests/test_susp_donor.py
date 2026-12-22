"""A suspension module copied from another vehicle (beamforge/susp_donor.py), with made-up donors."""

import json
import math
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from beamforge import beamng as bng, scratch, stability, susp_donor  # noqa: E402
from tests import test_scratch  # noqa: E402


def donor():
    """A made-up front axle: a hub and a lower arm a side, a spring-damper, the body's two nodes it hangs on, a rim of two nodes."""
    nodes, beams, hydros = {}, [], []
    for s, c in ((1, "l"), (-1, "r")):
        nodes[f"h1{c}"] = {"pos": [s * 0.62, 0.0, 0.15], "kg": 5.0, "props": {}}
        nodes[f"h2{c}"] = {"pos": [s * 0.60, 0.0, 0.45], "kg": 5.0, "props": {}}
        nodes[f"h3{c}"] = {"pos": [s * 0.62, -0.12, 0.28], "kg": 5.0, "props": {}}
        for a, b in ((f"h1{c}", f"h2{c}"), (f"h2{c}", f"h3{c}"), (f"h3{c}", f"h1{c}")):
            beams.append([a, b, {"beamSpring": 3000000, "beamDamp": 100, "beamDeform": 60000, "beamStrength": "FLT_MAX"}])
        for rim in (f"w1{c}", f"w2{c}"):
            for h in (f"h1{c}", f"h2{c}", f"h3{c}"):
                beams.append([rim, h, {"beamSpring": 2000000, "beamDamp": 80, "beamDeform": 90000, "beamStrength": "FLT_MAX"}])
        beams.append([f"h1{c}", f"b1{c}", {"beamSpring": 1500000, "beamDamp": 100}])             # the lower arm, to the body
        beams.append([f"h2{c}", f"b2{c}", {"beamSpring": 60000, "beamDamp": 0, "name": f"spring_F{c}", "precompressionRange": 0.03}])
        beams.append([f"h1{c}", f"b2{c}", {"beamSpring": 0, "beamDamp": 4000, "beamDampRebound": 8000, "name": f"damper_F{c}"}])
        hydros.append([f"h3{c}", f"b1{c}", {"factor": 0.2, "steeringWheelLock": 400}])
    wheels = {"FL": {"node1": "w2l", "node2": "w1l", "centre": [0.725, 0.0, 0.3]},
              "FR": {"node1": "w2r", "node2": "w1r", "centre": [-0.725, 0.0, 0.3]}}
    ext = {"b1l": [0.35, 0.1, 0.2], "b2l": [0.4, 0.0, 0.8], "b1r": [-0.35, 0.1, 0.2], "b2r": [-0.4, 0.0, 0.8]}
    return {"model": "toy", "axle": "F", "parts": ["toy_suspension_F"], "nodes": nodes, "beams": beams, "slides": [], "rails": {},
            "hydros": hydros, "torsion": [], "ext": ext,
            "anchors": {n: {"pos": p, "kg": 7.0, "props": {}} for n, p in ext.items()},
            "anchor_beams": [["b1l", "b2l", {"beamSpring": 800000, "beamDamp": 50}], ["b1r", "b2r", {"beamSpring": 800000, "beamDamp": 50}]], "wheels": wheels, "notes": [], "mass": 1000.0, "share": 0.55,
            "springs": [i for i, b in enumerate(beams) if str(b[2].get("name", "")).startswith("spring_")],
            "dampers": [i for i, b in enumerate(beams) if str(b[2].get("name", "")).startswith("damper_")],
            "wheel_rows": {"FL": {"torqueCoupling": "h1l", "torqueArm": "h2l", "nodeArm": "h1l", "wheelDir": -1},
                           "FR": {"torqueCoupling": "h1r", "torqueArm": "h2r", "nodeArm": "h1r", "wheelDir": 1}}}


BEAM = {"beamSpring": 1500000, "beamDamp": 60, "beamDeform": 60000, "beamStrength": "FLT_MAX"}


def donor_vehicle():
    """A made-up donor car, both axles alike: a module (hub, links, spring) in the suspension slot, and in the body the
    nodes it hangs on. b3 is tied to the module only from the body's side (the spring is written there); a seat and a
    one-way support reach the module too, and are not its anchors."""
    body_nodes = [["id", "posX", "posY", "posZ"], {"nodeWeight": 6}]
    body_beams = [["id1:", "id2:"], {"beamType": "|NORMAL", **BEAM}]
    parts = {}
    for ax, y in (("F", 0.0), ("R", 2.5)):
        nodes = [["id", "posX", "posY", "posZ"], {"nodeWeight": 5}]
        beams = [["id1:", "id2:"], {"beamType": "|NORMAL", **BEAM}]
        wheels = [["name", "hubGroup", "group", "node1:", "node2:", "nodeS", "nodeArm:", "wheelDir"], {"radius": 0.3}]
        for s, c in ((1, "l"), (-1, "r")):
            p = ax.lower() + c
            body = {"b1": [0.35, y + 0.15, 0.2], "b2": [0.35, y - 0.25, 0.2], "b3": [0.35, y, 0.75], "b4": [0.35, y + 0.2, 0.55]}
            body_nodes += [[f"{n}{p}", s * q[0], q[1], q[2]] for n, q in body.items()]
            nodes += [[f"h1{p}", s * 0.62, y, 0.15], [f"h2{p}", s * 0.60, y, 0.45], [f"h3{p}", s * 0.62, y - 0.12, 0.28],
                      [f"w1{p}", s * 0.68, y, 0.3], [f"w2{p}", s * 0.82, y, 0.3]]
            h = [f"h1{p}", f"h2{p}", f"h3{p}"]
            beams += [[h[0], h[1]], [h[1], h[2]], [h[2], h[0]], [f"w1{p}", f"w2{p}"]] + [[w, n] for w in (f"w1{p}", f"w2{p}") for n in h]
            beams += [[h[0], f"b1{p}"], [h[0], f"b2{p}"], [h[1], f"b4{p}"], [h[1], f"b1{p}"], [h[2], f"b2{p}"]]
            beams += [[h[0], f"bump{p}", {"beamType": "|SUPPORT"}]]
            body_beams += [[f"b3{p}", h[1], {"beamType": "|BOUNDED", "beamSpring": 40000, "beamDamp": 0, "name": f"spring_{ax}{c.upper()}",
                                             "precompressionRange": 0.05}]]
            body_beams += [[f"{a}{p}", f"{b}{p}"] for a, b in (("b1", "b2"), ("b1", "b3"), ("b2", "b3"), ("b1", "b4"), ("b3", "b4"), ("b2", "b4"))]
            body_nodes += [[f"bump{p}", s * 0.3, y + 0.4, 0.4]]
            wheels.append([f"{ax}{c.upper()}", f"wheel_{ax}{c.upper()}", f"tire_{ax}{c.upper()}", f"w2{p}", f"w1{p}", 9999, f"h1{p}",
                           -1, {"torqueCoupling:": f"h1{p}", "torqueArm:": f"h2{p}"}])
        a = ax.lower()
        box = [["id1:", "id2:", "id3:", "id4:"], {"spring": 1000, "damp": 1}, [f"h1{a}l", f"h2{a}l", f"h3{a}l", f"b1{a}l", {"factor": 0.3}]]
        parts[f"toyd_suspension_{ax}"] = {"slotType": f"toyd_suspension_{ax}", "nodes": nodes, "beams": beams, "pressureWheels": wheels,
                                          "torsionHydros": box}
    parts["toyd_seat"] = {"slotType": "toyd_seat", "nodes": [["id", "posX", "posY", "posZ"], ["seat1", 0.2, 1.0, 0.4]],
                          "beams": [["id1:", "id2:"], {**BEAM}, ["seat1", "h1fl"]]}
    parts["toyd_body"] = {"slotType": "main", "slots": [["type", "default", "description"], ["toyd_suspension_F", "toyd_suspension_F", ""],
                                                        ["toyd_suspension_R", "toyd_suspension_R", ""], ["toyd_seat", "toyd_seat", ""]],
                          "nodes": body_nodes, "beams": body_beams}
    return {"vehicles/toyd/toyd.jbeam": json.dumps(parts), "vehicles/toyd/info.json": json.dumps({"default_pc": "base"}),
            "vehicles/toyd/base.pc": json.dumps({"format": 2, "parts": {}, "vars": {}})}


class TestAnchors(unittest.TestCase):
    def setUp(self):
        bng.reset()
        bng.add_files(json.dumps(donor_vehicle()))

    def test_the_interface_both_ways(self):
        d = susp_donor.extract("toyd", "F")
        self.assertIn("b3fl", d["anchors"])                     # the strut mount, tied only from the body's side
        self.assertNotIn("b3fl", d["ext"])
        self.assertEqual(sorted(d["anchors"]), sorted(f"b{i}f{c}" for i in (1, 2, 3, 4) for c in "lr"))
        self.assertEqual(d["anchors"]["b3fl"]["kg"], 6.0)
        self.assertNotIn("seat1", d["anchors"])
        self.assertFalse(any(n.startswith("bump") for n in d["anchors"]))
        pairs = {frozenset(b[:2]) for b in d["anchor_beams"]}
        self.assertIn(frozenset(("b3fl", "h2fl")), pairs)       # the spring, from the body's part
        self.assertIn(frozenset(("b1fl", "b3fl")), pairs)       # the body's own beams among the anchors

    def test_anchors_become_nodes_and_clashes_are_renamed(self):
        d = susp_donor.extract("toyd", "F")
        car = scratch._Car()
        car.node("b1fl", [0, 0, 0], 1.0)
        wheels = {"FL": {"centre": [0.80, 0.1, 0.3]}, "FR": {"centre": [-0.80, 0.1, 0.3]}}
        placed = susp_donor.place(car, d, wheels, {"FL": ("o1", "i1"), "FR": ("o2", "i2")}, reserved={"b2fl"})
        self.assertEqual(placed["map"]["b1fl"], "b1fl_f")
        self.assertEqual(placed["map"]["b2fl"], "b2fl_f")
        self.assertEqual(car.kg[placed["map"]["b3fl"]], 6.0)    # the donor's weight
        self.assertFalse(any(n.startswith("bfp_") for n in car.nodes))
        self.assertAlmostEqual(car.nodes[placed["map"]["b3fl"]][1], 0.1)

    def test_a_car_from_two_modules(self):
        bng.add_files(json.dumps(test_scratch.DONORS))
        parts, wheels = test_scratch.sketch()
        frame = [p for p in parts if p["name"] == "frame"]
        car = {"id": "bf_test_modules", "sketch": {"parts": frame, "opts": {}}, "wheels": wheels, "layout": "RWD",
               "suspension_donor": {"front": {"model": "toyd"}, "rear": {"model": "toyd"}},
               "engine": {"source": {"model": "toy", "part": "toy_engine"}},
               "gearbox": {"source": {"model": "toy", "part": "toy_transmission_5M", "device": "gearbox"}},
               "rim": {"front": {"model": "common", "part": "steel_13x5_F"}, "rear": {"model": "common", "part": "steel_13x5_R"}}}
        out = json.loads(scratch.build(json.dumps(car)))
        self.assertLessEqual(out["counts"]["lambda"], stability.TARGET + 0.005)
        self.assertEqual((out["counts"]["free_motions"], out["counts"]["zero_beams"]), (0, 0))
        bng.add_files(json.dumps(out["files"]))
        c = json.loads(bng.configure("bf_test_modules", "base"))
        self.assertLess(stability.of_vehicle("bf_test_modules", c)["lambda"], stability.LIMIT)
        body = json.loads(out["files"]["vehicles/bf_test_modules/bf_test_modules.jbeam"])["bf_test_modules_body"]
        self.assertEqual([r[:4] for r in body["torsionHydros"][1:]], [[f"h1{a}l", f"h2{a}l", f"h3{a}l", f"b1{a}l"] for a in "fr"])
        N = c["geometry"]["nodes"]
        ref, *others = json.loads(out["files"]["vehicles/bf_test_modules/bf_test_modules.jbeam"])["bf_test_modules_body"]["refNodes"][1]
        for n, axis in zip(others, (1, 0, 2)):
            d = [N[n][i] - N[ref][i] for i in range(3)]
            self.assertLess(math.degrees(math.acos(d[axis] / math.hypot(*d))), scratch.REF_ANGLE + 0.1)


class TestPlace(unittest.TestCase):
    def car(self):
        car = scratch._Car()
        for k in ("o1", "o2", "i1", "i2"):                    # the new rim's axle nodes (not in the car's nodes: the rim part's)
            car.kg[k], car.ks[k], car.cs[k] = 4.5, 0.0, 0.0
        return car

    def test_corner_moves_to_its_wheel_with_its_anchors(self):
        car = self.car()
        wheels = {"FL": {"centre": [0.70, 0.5, 0.29]}, "FR": {"centre": [-0.70, 0.5, 0.29]}}
        placed = susp_donor.place(car, donor(), wheels, {"FL": ("o1", "i1"), "FR": ("o2", "i2")})
        m = placed["map"]
        self.assertEqual(m["w2l"], "o1")                                   # the donor's rim nodes are the new rim's
        self.assertEqual(m["w1r"], "i2")
        self.assertEqual([round(x, 3) for x in car.nodes["h1l"]], [0.595, 0.5, 0.14])      # the corner moved with its wheel
        self.assertEqual([round(x, 3) for x in car.nodes[m["b1l"]]], [0.325, 0.6, 0.19])  # and its anchors with it
        self.assertEqual(len(placed["anchors"]), 4)
        self.assertTrue(any({b[0], b[1]} == {m["b1l"], m["b2l"]} for b in car.beams))
        self.assertEqual(len(placed["springs"]), 2)
        self.assertEqual(len(placed["dampers"]), 2)
        self.assertEqual(placed["hydros"][0][2]["factor"], 0.2)           # the donor's numbers as they were
        beam = next(b for b in car.beams if b[0] == "h1l" and b[1] == "h2l")
        self.assertEqual(beam[2]["beamSpring"], 3000000)

    def test_springs_scaled_to_the_car_weight(self):
        car = self.car()
        wheels = {"FL": {"centre": [0.70, 0.5, 0.29]}, "FR": {"centre": [-0.70, 0.5, 0.29]}}
        placed = susp_donor.place(car, donor(), wheels, {"FL": ("o1", "i1"), "FR": ("o2", "i2")})
        k0 = car.beams[placed["springs"][0]][2]["beamSpring"]
        w = {"FL": {"centre": [0.7, 0.0, 0.3]}, "FR": {"centre": [-0.7, 0.0, 0.3]}, "RL": {"centre": [0.7, 2.5, 0.3]}, "RR": {"centre": [-0.7, 2.5, 0.3]}}
        scratch._donor_parts(car, {"F": donor()}, {"F": placed}, w, {})
        k1 = car.beams[placed["springs"][0]][2]["beamSpring"]
        self.assertNotEqual(k0, k1)                                       # times this car's corner weight over the donor's


if __name__ == "__main__":
    unittest.main()
