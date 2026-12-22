"""What a second kind of car asked of the general code: a strut whose foot is beside the lower ball joint, a unit's own
spring rate, steering about a strut top, square reference nodes, a long cabin's stations and a heavy car's mass."""

import math
import re
import sys
import unittest
from pathlib import Path
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from beamforge import hull, massfit, scratch, stability, suspension, svj_points as P, values  # noqa: E402
from tests import test_hull  # noqa: E402


def sae(x, y, z):
    return [-y, -x, -z]


def beam(a, b, k=8000000, **extra):
    return [a, b, dict({"beamType": "|NORMAL", "beamSpring": k, "beamDamp": 100}, **extra)]


def strut_module():
    """A strut sliding on the line from the lower ball joint h1 to its top t; h4 the slider, s a helper tied to the hub only."""
    nodes, anchors, beams, rails, slides = {}, {}, [], {}, []
    for s, c in ((1, "l"), (-1, "r")):
        for n, p in {"h1": [0.66, 0, 0.19], "h3": [0.66, -0.14, 0.22], "h4": [0.62, 0, 0.6], "h5": [0.70, 0.15, 0.33],
                     "s": [0.63, 0, 0.37], "w1": [0.85, 0, 0.3], "w2": [0.68, 0, 0.3]}.items():
            nodes[n + c] = {"pos": [s * p[0], p[1], p[2]], "kg": 5.0, "props": {}}
        for n, p in {"t": [0.57, 0, 0.82], "a": [0.39, -0.3, 0.2], "b": [0.39, 0.1, 0.2], "r": [0.35, -0.12, 0.24]}.items():
            anchors[n + c] = {"pos": [s * p[0], p[1], p[2]], "kg": 8.0, "props": {}}
        hub = ("h1", "h3", "h4", "h5")
        beams += [beam(a + c, b + c) for i, a in enumerate(hub) for b in hub[i + 1:]]
        beams += [beam(w + c, h + c) for w in ("w1", "w2") for h in hub]
        beams += [beam(f"s{c}", h + c, 1500000) for h in ("h3", "h4", "h5")]
        beams += [beam(f"h1{c}", f"a{c}"), beam(f"h1{c}", f"b{c}"), beam(f"h3{c}", f"r{c}")]
        beams += [[f"h4{c}", f"t{c}", {"beamType": "|BOUNDED", "beamSpring": 30000, "precompressionRange": 0.1}],
                  [f"h1{c}", f"t{c}", {"beamType": "|BOUNDED", "beamSpring": 0, "beamDamp": 4000, "beamDampRebound": 6000}]]
        rails[f"strut{c}"] = {"links:": [f"h1{c}", f"t{c}"]}
        slides.append({"id": f"h4{c}", "railName": f"strut{c}"})
    wheels = {f"F{c.upper()}": {"node1": f"w1{c}", "node2": f"w2{c}", "centre": [s * 0.75, 0.0, 0.3]} for s, c in ((1, "l"), (-1, "r"))}
    return {"nodes": nodes, "anchors": anchors, "beams": beams, "anchor_beams": [], "rails": rails, "slides": slides, "wheels": wheels}


def strut_svj(foot):
    susp = {}
    for c, s in (("FL", 1), ("FR", -1)):
        susp[c] = {"topology": {"upright": {"hardpoints": {"wheel_center": sae(s * 0.75, 0, 0.3), "lower_ball_joint": sae(s * 0.68, 0, 0.19),
                                                          "strut_lower": sae(s * foot, 0, 0.19)}},
                                "links": [{"name": "strut", "type": "strut", "inboard_points": [sae(s * 0.53, 0, 0.85)],
                                           "outboard_ref": "hardpoints.strut_lower"}]},
                   "spring": {"rate": 30000.0}}
    return {"suspension": susp}


class TestStrut(unittest.TestCase):
    def test_a_node_tied_to_the_hub_alone_is_no_link_end(self):
        d = strut_module()
        every = {n: v["pos"] for t in ("nodes", "anchors") for n, v in d[t].items()}
        links = P.find_links(d, every)[0]
        self.assertIn(("h1l", "al"), links)
        self.assertNotIn("sl", [i for _, i in links])

    def test_a_foot_beside_the_ball_joint_gets_its_own_node(self):
        d = strut_module()
        every = {n: v["pos"] for t in ("nodes", "anchors") for n, v in d[t].items()}
        notes = []
        P._strut_feet(d, every, strut_svj(0.59), notes)
        self.assertEqual(d["rails"]["strutl"]["links:"], ["bfstrutfl", "tl"])
        self.assertIn(("bfstrutfl", "tl"), [(a, b) for a, b, v in d["beams"] if v.get("beamDampRebound")])
        self.assertGreaterEqual(sum(1 for a, b, _ in d["beams"] if a == "bfstrutfl" and b != "tl"), 3)
        self.assertIn(("h1l", "al"), [(a, b) for a, b, _ in d["beams"]])          # the ball joint keeps its links
        self.assertEqual(len(notes), 2)

    def test_a_foot_at_the_ball_joint_is_left(self):
        d = strut_module()
        every = {n: v["pos"] for t in ("nodes", "anchors") for n, v in d[t].items()}
        P._strut_feet(d, every, strut_svj(0.67), [])
        self.assertNotIn("bfstrutfl", d["nodes"])

    def test_steering_turns_about_the_strut_top(self):
        sp = {"points": {"lower_ball_joint": [-0.07, 0, -0.11], "tie.0": [-0.4, -0.12, -0.06], "tip": [-0.06, -0.12, -0.06]},
              "links": [("tie_rod", "tie.0", "tip")], "upper": [-0.2, 0.04, 0.55]}
        each, _ = P.rack_travel({"steering": {"rack_travel": 0.1, "max_steer_angle": 0.5}}, sp)
        self.assertTrue(0.03 < each < 0.08)

    def test_a_unit_s_own_rate_goes_to_the_wheel_by_the_ratio_squared(self):
        susp = {"FL": {"spring": {"rate": 40000.0, "x_rate_reference": "element"}, "damper": {"reference": "damper"}}}
        wheel = {"wheel_rate": 40000.0, "bump": 5000, "bump_fast": 5000, "rebound": 6000, "rebound_fast": 6000, "split": 0.3}
        with mock.patch.object(suspension, "study_svj", return_value={"corners": {"front": {"static": {"motion_ratio": 0.9}}}}):
            got = P._at_the_wheel({"suspension": susp}, "front", wheel)
        self.assertAlmostEqual(got["wheel_rate"], 40000 * 0.81)
        self.assertAlmostEqual(got["bump"], 5000 * 0.81)
        self.assertEqual(P._at_the_wheel({"suspension": {"FL": {"spring": {"rate": 1.0}}}}, "front", wheel), {})


class TestCheck(unittest.TestCase):
    def test_a_corner_that_moves_unlike_the_svj_s_is_an_error(self):
        info = {"new": [], "wheels": {}, "rim_pos": {}, "data": {"hydros": []}, "targets": {}, "corner_of": {}, "limits": []}
        info["wheels"] = {"FL": {"centre": [0.75, 0, 0.3], "node1": "a", "node2": "b"}}
        info["rim_pos"] = {"a": [0.85, 0, 0.3], "b": [0.68, 0, 0.3]}
        model = mock.Mock()
        model.slopes.return_value = ("lo", "hi")
        model.solve.return_value = {}
        curve = [-20 + 5 * i for i in range(9)]
        study = {"corners": {"front": {"curves": {"travel_mm": curve, "toe_deg": [0.0] * 9,
                                                  "camber_deg": [-0.0227 * t for t in curve]}}}}
        pl = {"svj": info, "axle": "F", "map": {}}
        for camber, fails in ((-0.228, False), (-0.323, True)):
            with mock.patch.object(P, "_module_model", return_value=model), \
                 mock.patch.object(P, "camber_toe", side_effect=lambda q, *_: (0.0, 0.0) if q == "lo" else (camber, 0.0)):
                if fails:
                    with self.assertRaisesRegex(ValueError, "camber"):
                        P.check(mock.Mock(), pl, {"FL": [0.75, 0, 0.3]}, study)
                else:
                    self.assertTrue(P.check(mock.Mock(), pl, {"FL": [0.75, 0, 0.3]}, study)["FL"]["camber_ok"])


class TestMergedNodes(unittest.TestCase):
    def test_two_nodes_made_one_leave_one_beam_for_each_pair(self):
        unit = {"beamType": "|NORMAL", "beamSpring": 40000, "precompressionRange": 0.1}
        d = {"beams": [beam("h", "a", 5000000), beam("g", "a", 9000000), ["g", "a", dict(unit)], beam("g", "h"),
                       beam("b", "c"), beam("b", "c"), ["h", "a", {"beamType": "|BOUNDED", "beamSpring": 0}]],
             "anchor_beams": [], "springs": [2], "dampers": []}
        self.assertEqual(P._merge_beams(d, {"g": "h"}), 1)
        plain = [v for a, b, v in d["beams"] if {a, b} == {"h", "a"} and v["beamType"] == "|NORMAL" and v["beamSpring"] > 100000]
        self.assertEqual([v["beamSpring"] for v in plain], [9000000])              # the stiffest, not the sum
        self.assertEqual(d["beams"][d["springs"][0]][2], unit)                     # the unit stays, still indexed
        self.assertEqual(len([1 for a, b, _ in d["beams"] if {a, b} == {"b", "c"}]), 2)   # the donor's own pair
        self.assertEqual(len([1 for _, _, v in d["beams"] if v["beamType"] == "|BOUNDED"]), 1)


class TestSteeringTurns(unittest.TestCase):
    def test_under_a_turn_is_no_steering_wheel(self):
        notes = []
        self.assertIsNone(P._wheel_turns({"steering": {"lock_to_lock": 2.0}}, notes))
        self.assertIn("under one turn", notes[0])
        self.assertEqual(P._wheel_turns({"steering": {"lock_to_lock_turns": 2.5}}, []), 2.5)
        with mock.patch.object(values, "steering_base", return_value=([("p", 1, 450)], None)):
            self.assertEqual(values.steering_changes("m", {}, {"steering": {"lock_to_lock": 2.0}}, {"steering": True}), {})


class TestNodeLimit(unittest.TestCase):
    def test_slides_and_torsion_bars_count(self):
        pos = {"a": [0, 0, 0], "b": [1, 0, 0], "n": [0.5, 0, 0]}
        kg = {"a": 20.0, "b": 20.0, "n": 1.0}
        rows = stability.slide(pos, "n", ["a", "b"], 8000000)
        self.assertEqual(len(rows), 2)
        self.assertGreater(stability.of_structure(pos, kg, [], extra=rows)["lambda"], 1.9)
        pos = {"a": [0.3, 0, 0], "b": [0, 0, 0], "c": [0, 1, 0], "d": [0.3, 1, 0]}
        rows = stability.torsion_bar(pos, list("abcd"), 90000)
        self.assertGreater(stability.of_structure(pos, dict.fromkeys(pos, 2.0), [], extra=rows)["lambda"], 0.1)

    def car(self, k):
        """A light node held by three stiff beams to heavy ones."""
        car = scratch._Car()
        car.node("n", [0.5, 0, 0.5], 3.0)
        for i, p in enumerate(([0.2, 0, 0.5], [0.5, 0.3, 0.5], [0.5, 0, 0.2])):
            car.node(f"h{i}", p, 200.0)
            car.beam("n", f"h{i}", {"beamType": "|NORMAL", "beamSpring": k, "beamDamp": 20}, donor=True)
        placed = {"F": {"springs": [], "dampers": [], "anchors": ["h0", "h1", "h2"], "map": {"n": "n"}}}
        return car, placed

    def test_a_suspension_node_over_its_limit_has_its_beams_lowered(self):
        car, placed = self.car(43000000)                                           # 3.6: under the car's 4, over the node's
        self.assertGreater(stability.of_structure(car.nodes, car.kg, [tuple(b) for b in car.beams])["lambda"], 3.5)
        scratch._limit_nodes(car, {}, [], placed, {})
        self.assertLessEqual(scratch._lambda(car, {}, [], 3.0)["lambda"], scratch.NODE_LAMBDA + 0.01)
        self.assertEqual(car.kg["n"], 3.0)
        self.assertIn("lowered", car.notes[-1])

    def test_one_under_it_is_left(self):
        car, placed = self.car(20000000)
        scratch._limit_nodes(car, {}, [], placed, {})
        self.assertEqual({v["beamSpring"] for _, _, v in car.beams}, {20000000})


def tyre(x, y, z=0.31, radius=0.32, width=0.2, sides=24):
    """A wheel's mesh: a closed drum along x."""
    out = []
    ring = [[(x + side * width / 2, y + radius * math.cos(a), z + radius * math.sin(a)) for side in (-1, 1)]
            for a in (2 * math.pi * i / sides for i in range(sides))]
    for (a, b), (c, d) in zip(ring, ring[1:] + ring[:1]):
        out += [[a, b, d], [a, d, c], [(x - width / 2, y, z), a, c], [(x + width / 2, y, z), b, d]]
    return out


WHEELS = {c: {"centre": [s * 0.72, y, 0.31]} for c, s, y in (("FL", 1, 0.0), ("FR", -1, 0.0), ("RL", 1, 2.2), ("RR", -1, 2.2))}
RUBBER = {"F": (0.32, 0.2), "R": (0.32, 0.2)}


@unittest.skipIf(test_hull.numpy is None, "needs numpy")
class TestBodyOnly(unittest.TestCase):
    def mesh(self):
        np = test_hull.numpy
        wheels = [t for w in WHEELS.values() for t in tyre(w["centre"][0], w["centre"][1])]
        return np.concatenate([np.asarray(test_hull.shell(), dtype=float), np.asarray(wheels, dtype=float)])

    def test_what_lies_inside_a_wheel_is_no_body(self):
        kept, gone = scratch._outside_wheels(self.mesh(), WHEELS, RUBBER)
        self.assertEqual(len(kept), len(test_hull.shell()))
        self.assertEqual(gone, 4 * 24 * 4)

    def test_no_floor_node_under_the_typical_floor(self):
        np = test_hull.numpy
        body = np.asarray(test_hull.shell(), dtype=float)
        floor = float(body[:, :, 2].min())
        flap = []                                             # a mud flap behind the front wheels, far under the floor
        for x in (-0.75, -0.55, 0.55, 0.75):
            for i in range(20):
                a, b = 0.005 * i, 0.005 * (i + 1)
                flap += [[(x, -0.03, 0.02 + a), (x + 0.05, 0.0, 0.02 + a), (x, 0.03, 0.02 + b)],
                         [(x + 0.05, 0.03, 0.02 + b), (x + 0.05, -0.03, 0.02 + b), (x, 0.0, 0.02 + a)]]
        shape = hull.build(np.concatenate([body, np.asarray(flap, dtype=float)]), 0.0, 2.2, test_hull.envelope())
        low = min(p[2] for p in shape["nodes"].values())
        self.assertGreaterEqual(low, floor - hull.FLOOR_DROP)
        self.assertTrue(any("under the typical floor" in n for n in shape["notes"]))

    def test_the_running_gear_and_flaps_are_left_out_by_name(self):
        out = re.compile(scratch.NOT_CHASSIS, re.I)
        for name in ("e_wheel_gravel_rb", "e_wheelgrunk_lf", "e_wheelhang_rf", "e_wheelstag_lf", "e_mudflap_lr", "SVJ::wheel::wheel_fl"):
            self.assertTrue(out.search(name), name)
        for name in ("e_body", "e_bumper_f", "SVJ::body::chassis", "wheelarch_l", "rear_wheel_arch"):
            self.assertFalse(out.search(name), name)


class TestSelfContact(unittest.TestCase):
    def car(self):
        car = scratch._Car()
        for n, p in {"a": (0, 0, 0.3), "b": (1, 0, 0.3), "c": (0, 1, 0.3)}.items():
            car.node(n, p, 10.0, selfCollision=True)
        car.node("near", (0.3, 0.3, 0.2936), 10.0, selfCollision=True, collision=True)       # 6.4 mm behind the triangle
        car.node("far", (0.3, 0.3, 0.2), 10.0, selfCollision=True)
        return car

    def test_a_node_resting_behind_a_skin_triangle_leaves_self_collision(self):
        car = self.car()
        scratch._no_self_contact(car, [["a", "b", "c"]])
        self.assertIs(car.props["near"]["selfCollision"], False)
        self.assertIs(car.props["near"]["collision"], True)
        self.assertEqual([car.props[n]["selfCollision"] for n in ("a", "b", "c", "far")], [True] * 4)
        self.assertIn("near 6 mm", car.notes[-1])

    def test_a_node_near_the_ground_is_an_error(self):
        car = self.car()
        self.assertEqual(scratch._clear_of_ground(car)[1], "far")
        car.node("drag", (0, 0, 0.03), 5.0)
        with self.assertRaisesRegex(ValueError, "drag 30 mm"):
            scratch._clear_of_ground(car)


class TestSidewaysHold(unittest.TestCase):
    def car(self):
        """Two mirrored sides of a frame and a node behind the right side's, tied to it only."""
        car = scratch._Car()
        for s, c in ((1, "l"), (-1, "r")):
            for n, (y, z) in {"a": (0.0, 0.2), "b": (0.9, 0.22), "u": (0.0, 0.45)}.items():
                car.node(n + c, (s * 0.31, y, z), 20.0)
        car.node("back", (-0.31, 0.4, 0.2), 4.0)
        for n in ("ar", "br", "ur"):
            car.beam("back", n, {"beamSpring": 500000, "beamDamp": 20})
        return car

    def test_spread(self):
        nodes = {"o": [0, 0, 0], "x": [1, 0, 0], "y": [0, 2, 0], "z": [0, 0, 3], "d": [1, 1, 0]}
        self.assertAlmostEqual(scratch._spread(nodes, "o", ["x", "y", "z"]), 1.0)
        self.assertAlmostEqual(scratch._spread(nodes, "o", ["x", "y", "d"]), 0.0, places=6)

    def test_a_node_in_one_plane_with_its_partners_is_tied_across(self):
        car = self.car()
        self.assertLess(scratch._spread(car.nodes, "back", scratch._partners(car, "back")), 0.01)
        scratch._hold_sideways(car, "back", list(car.nodes))
        held = scratch._partners(car, "back")
        self.assertGreaterEqual(scratch._spread(car.nodes, "back", held), scratch.MIN_SPREAD)
        self.assertEqual(sum(1 for n in held if car.nodes[n][0] > 0), 2)

    def test_nothing_out_of_the_plane_is_an_error(self):
        car = self.car()
        for n in ("al", "bl", "ul"):
            del car.nodes[n]
        with self.assertRaisesRegex(ValueError, "one plane"):
            scratch._hold_sideways(car, "back", list(car.nodes))

    def test_a_new_reference_node_is_held_sideways(self):
        car = self.car()
        car.beams = [b for b in car.beams if "back" not in b[:2]]
        for t in (car.nodes, car.kg, car.props, car.ks, car.cs):
            del t["back"]
        right = [n for n in car.nodes if n.endswith("r")]
        ids = list(car.nodes)
        for i, a in enumerate(ids):
            for b in ids[i + 1:]:
                car.beam(a, b, {"beamSpring": 500000, "beamDamp": 20})
        with mock.patch.object(scratch.chassis, "mount", return_value=[("bfrefb", n) for n in right]):
            new = scratch._new_ref(car, "ar", 1, ids, None)
        self.assertGreaterEqual(scratch._spread(car.nodes, new, scratch._partners(car, new)), scratch.MIN_SPREAD)


class TestRefNodes(unittest.TestCase):
    def car(self):
        """A mirrored frame that narrows to the back: no node lies straight behind another within half a degree."""
        car = scratch._Car()
        for i, (y, x) in enumerate(((0.0, 0.5), (1.0, 0.42), (2.0, 0.36))):
            for s, c in ((1, "l"), (-1, "r")):
                car.node(f"lo{i}{c}", [s * x, y, 0.2], 20.0)
                car.node(f"hi{i}{c}", [s * x, y, 0.8], 20.0)
        ids = list(car.nodes)
        for a, i in enumerate(ids):
            for j in ids[a + 1:]:
                car.beam(i, j, {"beamSpring": 500000, "beamDamp": 20})
        return car, ids

    def test_square_with_left_the_mirror(self):
        car, ids = self.car()
        loose = scratch._ref_nodes(car, ids)[1]
        self.assertGreater(scratch._off_axis(car, loose[0], loose[1], 1), 0.5)
        car, ids = self.car()
        ref, back, left, up = scratch._ref_nodes(car, ids, square=True)[1]
        for n, axis in ((back, 1), (left, 0), (up, 2)):
            self.assertLessEqual(scratch._off_axis(car, ref, n, axis), scratch.REF_SQUARE)
        p, q = car.nodes[ref], car.nodes[left]
        self.assertEqual(q, [-p[0], p[1], p[2]])
        self.assertLess(p[0], 0)
        self.assertGreaterEqual(sum(1 for a, b, _ in car.beams if back in (a, b)), 3)


class TestHeavy(unittest.TestCase):
    def test_added_mass_is_shared_alike_and_the_height_aimed_at(self):
        free = {f"n{i}": ([0.4 * (-1) ** i, 0.5 * i, 0.2 + 0.8 * (i % 3 == 0)], 2.0 if i else 30.0) for i in range(9)}
        floor = {n: 1.0 for n in free}
        kg = massfit.share(free, [], floor, 238.0, 2.0)
        self.assertLess(max(kg.values()), 80.0)
        kg = massfit.share(free, [], floor, 238.0, 2.0, cg_z=0.55)
        _, c, _ = massfit.totals([(free[n][0], k) for n, k in kg.items()])
        self.assertAlmostEqual(c[2], 0.55, delta=0.02)


@unittest.skipIf(test_hull.numpy is None, "needs numpy")
class TestLongCabin(unittest.TestCase):
    def test_no_stations_further_apart_than_the_span(self):
        ys = hull.stations(test_hull.shell(), 0.0, 2.2)
        self.assertLessEqual(max(b - a for a, b in zip(ys, ys[1:])), hull.SPAN + 1e-9)


if __name__ == "__main__":
    unittest.main()
