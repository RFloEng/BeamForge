"""The donors of an archetype car chosen from its SVJ (beamforge/donor_choice.py), with made-up modules and SVJs."""

import copy
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from beamforge import donor_choice as D, svj_points as P  # noqa: E402
from tests import test_svj_points as toy  # noqa: E402


def measured(model, ok=True, axle="front", reason="", **figures):
    f = dict({"strain_p95": 0.1, "move_p95": 0.05, "load_ratio": 1.0, "softened": 0.0, "rack_flip": False}, **figures)
    return {"model": model, "axle": axle, "ok": ok, "reason": reason, "figures": f}


class TestMeasure(unittest.TestCase):
    def test_a_module_that_goes_on(self):
        got = D.measure("toy", toy.svj(), "front", toy.front_donor())
        self.assertTrue(got["ok"], got["reason"])
        for k in ("lambda_applied", "lambda_limited", "move_p95", "strain_median", "strain_p95", "track_ratio", "softened", "free_motions"):
            self.assertIn(k, got["figures"])
        self.assertEqual(got["figures"]["free_motions"], 0)

    def test_the_data_is_not_changed(self):
        data, s = toy.front_donor(), toy.svj()
        was, asked = copy.deepcopy(data), copy.deepcopy(s)
        D.measure("toy", s, "front", data)
        self.assertEqual(data, was)
        self.assertEqual(s, asked)

    def test_a_rejected_module_says_why(self):
        data = toy.front_donor()
        data["torsion_hydros"] = [["a", "b", "c", "d", {}]]
        got = D.measure("boxed", toy.svj(), "front", data)
        self.assertFalse(got["ok"])
        self.assertIn("steering box", got["reason"])

    def test_tie_rods_that_cross_keep_the_rack_in_place(self):
        s = toy.svj()
        a, b = (s["suspension"][c]["topology"]["links"][-1]["inboard_points"] for c in ("FL", "FR"))
        a[0], b[0] = b[0], a[0]                                   # each tie rod's inner joint on the other side
        d, info = P.apply(toy.front_donor(), s, "front")
        self.assertTrue(any("cross the centre line" in n for n in info["notes"]))
        pos = toy.positions(d)
        self.assertGreater(pos["st2l"][0], 0)                     # the rack's ends stay on their own sides
        self.assertLess(pos["st2r"][0], 0)
        ties = {(x, y) for x, y, _ in d["beams"]}
        self.assertTrue(("h3l", "st2r") in ties and ("h3r", "st2l") in ties)


class TestRank(unittest.TestCase):
    def test_cheapest_first_and_the_rejected_apart(self):
        got = D.choose([measured("far", move_p95=0.4), measured("near"), measured("no", ok=False, reason="other links")])
        self.assertEqual(got["best"]["model"], "near")
        self.assertEqual([m["model"] for m in got["rest"]], ["far"])
        self.assertEqual([m["reason"] for m in got["rejected"]], ["other links"])
        self.assertAlmostEqual(got["best"]["cost"], sum(got["best"]["terms"].values()))

    def test_the_rack_on_the_other_side_costs(self):
        self.assertGreater(sum(D.cost(measured("a", rack_flip=True)["figures"]).values()),
                           sum(D.cost(measured("a")["figures"]).values()))

    def test_no_donor_at_all(self):
        got = D.choose([measured("no", ok=False, reason="does not go on")])
        self.assertIsNone(got["best"])
        self.assertEqual(got["rest"], [])
        built = D.build_first([], [measured("r")], lambda f, r: self.fail("nothing to build"))
        self.assertIsNone(built["pair"])


class TestBuildFirst(unittest.TestCase):
    def ranked(self, *names):
        return D.rank([measured(n, strain_p95=i / 10) for i, n in enumerate(names)])[0]

    def test_the_next_pair_when_one_fails(self):
        tried = []

        def build(front, rear):
            tried.append((front, rear))
            if len(tried) < 3:
                raise ValueError("drags on the ground")
            return "car"
        got = D.build_first(self.ranked("a", "b"), self.ranked("c", "d"), build)
        self.assertEqual(got["result"], "car")
        self.assertEqual(tried[0], ("a", "c"))
        self.assertEqual(got["pair"], tried[2])
        self.assertEqual([f[:2] for f in got["failures"]], tried[:2])
        self.assertEqual(got["failures"][0][2], "drags on the ground")

    def test_gives_up_after_four(self):
        tried = []

        def build(front, rear):
            tried.append((front, rear))
            raise ValueError("no")
        got = D.build_first(self.ranked("a", "b", "c"), self.ranked("d", "e"), build)
        self.assertIsNone(got["pair"])
        self.assertEqual(len(tried), 4)


def catalogue():
    tyre = {"model": "common", "part": "t_F", "axle": "front", "slot": "tire_F_15", "radius": 0.30, "tireWidth": 0.2, "use": "sport"}
    rim = {"model": "common", "part": "r_F", "tyre_slot": "tire_F_15", "width_in": 7.0}

    def engine(part, cyl, torque):
        return {"model": "m", "part": part, "kind": "combustion", "fuel": "gasoline", "cylinders": cyl, "peak_torque": torque}

    return {"engines": [engine("flat", "B4", 200.0), engine("vee", "V6", 210.0)],
            "gearboxes": [{"model": "m", "part": "box", "device": "gearbox", "type": "manual", "gears": 5}],
            "tyres": [tyre, dict(tyre, part="t_R", axle="rear", slot="tire_R_15")],
            "rims": [rim, dict(rim, part="r_R", tyre_slot="tire_R_15")],
            "axis": {("flat", "box"): ("behind", True), ("vee", "box"): ("behind", True)}}


def car_svj():
    s = toy.svj()
    s["powertrain"] = {"layout": "MR", "engine": {"layout": {"cylinders": 6, "arrangement": "V"}, "max_rpm": 8000,
                                                  "torque_curve": [[1000, 150], [5000, 220]]},
                       "gearbox": {"type": "manual", "ratios": [3.0, 2.0, 1.5, 1.2, 1.0]},
                       "differentials": [{"location": "rear", "final_drive": 3.4, "type": "open"}]}
    s["chassis"] = {"wheelbase": 2.4, "mass_total": 900, "center_of_gravity": [-1.3, 0, -0.45]}
    return s


class TestIdle(unittest.TestCase):
    WEAK = [[0, 0], [750, 15], [1000, 65], [1250, 110], [3000, 260], [6000, 220]]     # 40 % of the peak at 1217 rpm

    def parts(self, donor_idle=900, **engine):
        s, cat = car_svj(), catalogue()
        s["powertrain"]["engine"].update(engine)
        for e in cat["engines"]:
            e["idle_rpm"] = donor_idle
        return D.parts_for(s, cat)

    def test_a_weak_low_end_raises_it(self):
        got, notes = self.parts(torque_curve=self.WEAK)
        self.assertEqual(got["engine"]["idle_rpm"], 1250)
        self.assertTrue(any("1250 assumed" in n for n in notes))

    def test_the_svj_idle_is_kept(self):
        got, _ = self.parts(torque_curve=self.WEAK, idle_rpm=800)
        self.assertEqual(got["engine"]["idle_rpm"], 800)

    def test_the_donor_idle_high_enough(self):
        got, notes = self.parts(donor_idle=1300, torque_curve=self.WEAK)
        self.assertNotIn("idle_rpm", got["engine"])
        self.assertTrue(any("idle_rpm: not in the SVJ; the donor" in n for n in notes))

    def test_never_near_max_rpm(self):
        self.assertEqual(D.idle_for([[1000, 10], [6000, 300]], 900, 8000), 2000)

    def test_no_curve(self):
        s = car_svj()
        del s["powertrain"]["engine"]["torque_curve"]
        with self.assertRaises(ValueError):
            D.parts_for(s, catalogue())


class TestParts(unittest.TestCase):
    def test_from_the_svj_and_the_catalogue(self):
        got, notes = D.parts_for(car_svj(), catalogue())
        self.assertEqual(got["engine"]["source"]["part"], "vee")
        self.assertEqual(got["layout"], "RWD")
        self.assertEqual(got["final_drive"], 3.4)
        self.assertEqual(got["tyre"]["rear"]["part"], "t_R")
        self.assertEqual(got["rim"]["front"]["part"], "r_F")
        self.assertLess(got["engine"]["position"][0], -1.0)        # ahead of the rear axle
        self.assertTrue(any("engine position" in n and "assumed" in n for n in notes))
        self.assertTrue(any("tyre radius" in n for n in notes))    # the toy SVJ states no tyres

    def test_what_is_missing_is_noted(self):
        s = car_svj()
        del s["powertrain"]["engine"]["layout"], s["powertrain"]["differentials"], s["steering"]
        got, notes = D.parts_for(s, catalogue())
        text = " | ".join(notes)
        for word in ("cylinders", "final drive", "differentials", "steering lock", "turns"):
            self.assertIn(word, text)
        self.assertEqual(got["steering"], {"lock_deg": D.LOCK_DEG, "turns": D.TURNS})



if __name__ == "__main__":
    unittest.main()
