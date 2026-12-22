"""The whole-structure limit of the physics step (beamforge/stability.py) on structures with a known answer."""

import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from beamforge import stability  # noqa: E402

NODES = {"a": [0.0, 0.0, 0.0], "b": [1.0, 0.0, 0.0]}
KG = {"a": 2.0, "b": 2.0}


class TestLambda(unittest.TestCase):
    def one(self, values, nodes=NODES, kg=KG):
        return stability.of_structure(nodes, kg, [("a", "b", values)])["lambda"]

    def test_two_masses_and_a_spring(self):
        # k dt^2 (1/ma + 1/mb) = 4e6 * 2.5e-7 * 1 = 1
        self.assertAlmostEqual(self.one({"beamSpring": 4e6, "beamDamp": 0}), 1.0, places=3)
        # and the damping counts against the limit: 2 c dt (1/ma + 1/mb) = 2 * 1000 / 2000 = 1
        self.assertAlmostEqual(self.one({"beamSpring": 4e6, "beamDamp": 1000}), 2.0, places=3)

    def test_what_is_not_counted(self):
        v = {"beamSpring": 4e6, "beamDamp": 1000}
        self.assertAlmostEqual(self.one(dict(v, dampCutoffHz=500)), 1.0, places=3)
        self.assertEqual(self.one(dict(v, beamType="|BOUNDED")), 0.0)
        self.assertAlmostEqual(self.one(dict(v, beamType="|NORMAL")), 2.0, places=3)

    def test_modes_over_the_limit_and_their_nodes(self):
        nodes = dict(NODES, c=[5.0, 0.0, 0.0], d=[6.0, 0.0, 0.0])
        kg = dict(KG, c=1.0, d=1.0)
        r = stability.of_structure(nodes, kg, [("a", "b", {"beamSpring": 4e6}), ("c", "d", {"beamSpring": 9e6})])
        self.assertAlmostEqual(r["lambda"], 4.5, places=3)
        self.assertEqual(r["over"], 1)
        self.assertEqual(sorted(n for n, _ in r["modes"][0]["nodes"][:2]), ["c", "d"])
        self.assertIn("WARNING", stability.text(r))

    def test_a_long_chain(self):
        # n masses in a line, ends free: the largest eigenvalue is 4 k dt^2 / m * sin^2((n - 1) pi / 2n)
        import math
        n = 60
        nodes = {f"n{i}": [0.1 * i, 0.0, 0.0] for i in range(n)}
        r = stability.of_structure(nodes, {k: 1.0 for k in nodes}, [(f"n{i}", f"n{i + 1}", {"beamSpring": 2e6}) for i in range(n - 1)])
        self.assertAlmostEqual(r["lambda"], 4 * 0.5 * math.sin((n - 1) * math.pi / (2 * n)) ** 2, delta=0.01)


if __name__ == "__main__":
    unittest.main()
