"""The chassis that joins two modules and the free motions of a structure (beamforge/chassis.py); no beam without
stiffness and square reference nodes (beamforge/scratch.py)."""

import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from beamforge import chassis, scratch, stability  # noqa: E402


def box(prefix, y, names="abcdefgh"):
    return {prefix + n: [x, y + dy, z] for n, (x, dy, z) in
            zip(names, [(x, dy, z) for x in (-0.4, 0.4) for dy in (0.0, 0.5) for z in (0.2, 0.6)])}


class TestFree(unittest.TestCase):
    def test_a_node_held_by_two_beams_is_free(self):
        pos = {"a": [0, 0, 0], "b": [1, 0, 0], "c": [0, 1, 0], "d": [0, 0, 1], "e": [1, 1, 1]}
        pairs = [("a", "b"), ("a", "c"), ("a", "d"), ("b", "c"), ("b", "d"), ("c", "d"), ("e", "b"), ("e", "c")]
        free, movers = chassis.free_motions(pos, list(pos), [chassis.along(pos, a, b) for a, b in pairs])
        self.assertEqual(free, 1)
        self.assertEqual(movers[0], "e")
        add = chassis.complete(pos, list(pos), [chassis.along(pos, a, b) for a, b in pairs], [("e", "a"), ("e", "d")])
        self.assertEqual(add, [("e", "a")])                               # one beam, the first that holds

    def test_a_slide_and_a_weld_hold(self):
        pos = {"a": [0, 0, 0], "b": [1, 0, 0], "c": [0, 1, 0], "d": [0, 0, 1], "s": [0.5, 0, 0], "w": [0, 0, 1]}
        base = [chassis.along(pos, a, b) for a, b in [("a", "b"), ("a", "c"), ("a", "d"), ("b", "c"), ("b", "d"), ("c", "d")]]
        free, _ = chassis.free_motions(pos, list(pos), base + chassis.across(pos, "s", "a", "b") + chassis.welded(pos, "w", "d"))
        self.assertEqual(free, 1)                                         # the slider along its rail, nothing else

    def test_two_modules_and_a_frame_become_one_body(self):
        front, rear, cabin = box("f", -0.2), box("r", 2.0), box("k", 0.8)
        pos = {**front, **rear, **cabin}
        new = chassis.join(pos, [list(front), list(rear)], list(cabin), [])
        cond = [chassis.along(pos, a, b) for a, b in new]
        self.assertEqual(chassis.free_motions(pos, list(pos), cond)[0], 0)
        self.assertTrue(all(((pos[a][0] - pos[b][0]) ** 2 + (pos[a][1] - pos[b][1]) ** 2 + (pos[a][2] - pos[b][2]) ** 2) ** 0.5
                            >= chassis.MIN_BEAM for a, b in new))
        self.assertFalse(any({a[0], b[0]} == {"f", "r"} for a, b in new if a[0] != b[0]) and len(new) == 0)


class TestCar(unittest.TestCase):
    def test_no_beam_without_stiffness(self):
        car = scratch._Car()
        for n, p in box("n", 0.0).items():
            car.node(n, p, 0.5)
        car.ks["na"] = car.ks["nb"] = 1e9                                  # no room left at these nodes
        car.beam("na", "nb")
        car.beam("na", "nc", {"beamSpring": 0, "beamDamp": 900, "beamDeform": 5000})
        self.assertGreaterEqual(min(v["beamSpring"] for _, _, v in car.beams), scratch.MIN_K)
        self.assertEqual(car.beams[1][2]["beamDeform"], 5000)
        self.assertLessEqual(car.beams[1][2]["beamDamp"], scratch.STRUCT_DAMP)
        self.assertGreater(car.kg["na"], 0.5)                              # made heavier instead
        self.assertEqual(scratch._zero_beams(car), [])
        car.beam("nc", "nd", {"beamSpring": 0, "beamDamp": 4000}, donor=True)          # a donor's damper: as it is
        car.beam("nd", "ne", {"beamSpring": 0, "beamDamp": 0}, donor=True)
        self.assertEqual(scratch._zero_beams(car), [("nd", "ne")])

    def test_over_the_limit_only_the_generated_beams_give(self):
        car = scratch._Car()
        for n, p in box("n", 0.0).items():
            car.node(n, p, 1.0)
        car.beam("na", "nc", {"beamSpring": 2000000, "beamDamp": 0}, donor=True)
        car.beam("na", "ne", {"beamSpring": 9000000, "beamDamp": 100})
        scratch._settle(car, {}, [])
        self.assertLessEqual(stability.of_structure(*scratch._whole(car, {}, []))["lambda"], stability.TARGET)
        self.assertEqual(car.beams[0][2]["beamSpring"], 2000000)
        self.assertLess(car.beams[1][2]["beamSpring"], 9000000)

    def test_reference_nodes_are_square(self):
        car = scratch._Car()
        for n, p in box("n", 0.0).items():
            car.node(n, p, 5.0)
        rows = scratch._ref_nodes(car, list(car.nodes))
        ref, back, left, up = rows[1]
        self.assertEqual(ref, "na")                                        # low, on the right side
        self.assertEqual((back, left, up), ("nc", "ne", "nb"))
        self.assertEqual(len(car.nodes), 8)

    def test_reference_nodes_added_where_none_is_square(self):
        car = scratch._Car()
        for n, p in {"a": [-0.4, 0.0, 0.2], "b": [0.4, 0.5, 0.0], "c": [0.1, 1.0, 0.9], "d": [0.0, 1.5, 0.3]}.items():
            car.node(n, p, 5.0)
        rows = scratch._ref_nodes(car, list(car.nodes))
        ref, *others = rows[1]
        for n, axis in zip(others, (1, 0, 2)):
            self.assertLessEqual(scratch._off_axis(car, ref, n, axis), scratch.REF_ANGLE)
        self.assertTrue(any(n.startswith("bfref") for n in others))
        new = next(n for n in others if n.startswith("bfref"))
        self.assertGreaterEqual(sum(1 for a, b, _ in car.beams if new in (a, b)), 3)


if __name__ == "__main__":
    unittest.main()
