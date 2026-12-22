"""The chassis cut from a body mesh (beamforge/hull.py), the mass shared among its nodes (massfit.py), static alignment
(alignment.py), and builds that do not depend on the hash seed (chassis.py)."""

import json
import math
import os
import subprocess
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from beamforge import alignment, hull, massfit, svj_points  # noqa: E402

try:
    import numpy  # noqa: F401
except ImportError:
    numpy = None


def shell():
    """The triangles of a closed body: cross sections along y, a low nose and tail and a cabin."""
    def ring(y):
        top = 0.65 if y < 0.6 else 1.2 if 0.9 < y < 1.8 else 0.8
        return [[0.0, y, 0.15], [0.8, y, 0.15], [0.9, y, 0.5], [0.62, y, top], [0.0, y, top], [-0.62, y, top],
                [-0.9, y, 0.5], [-0.8, y, 0.15]]
    ys = [-0.7 + 0.15 * i for i in range(25)]
    tris = []
    for a, b in zip(ys, ys[1:]):
        p, q = ring(a), ring(b)
        for i in range(8):
            j = (i + 1) % 8
            tris += [[p[i], q[i], q[j]], [p[i], q[j], p[j]]]
    return tris


def envelope():
    wheels = [([s * 0.75, y, 0.3], [1.0, 0.0, 0.0], 0.3, 0.22) for s in (1, -1) for y in (0.0, 2.2)]
    return hull.Envelope(wheels, [("arm", [0.4, 0.0, 0.3]), ("arm", [-0.4, 0.0, 0.3])])


@unittest.skipIf(numpy is None, "needs numpy")
class TestHull(unittest.TestCase):
    def test_symmetric_inside_and_clear(self):
        env = envelope()
        shape = hull.build(shell(), 0.0, 2.2, env)
        nodes = shape["nodes"]
        self.assertTrue(20 <= len(nodes) <= 60)
        for n, p in nodes.items():
            m = nodes[hull.mirrored(n)]
            self.assertEqual([m[0], m[1], m[2]], [-p[0], p[1], p[2]])
            self.assertGreaterEqual(env.clearance(p)[0], 0.0, n)
            self.assertTrue(abs(p[0]) < 0.9 and 0.15 <= p[2] <= 1.2 and -0.7 <= p[1] <= 2.9, (n, p))
        tris, pairs = hull.skin(shape, nodes, {}, env)
        self.assertTrue(tris and pairs)
        for a, b in pairs:
            self.assertGreaterEqual(env.segment(nodes[a], nodes[b])[0], -1e-9, (a, b))
        for t in tris:                                      # facing out: the roof's triangles up
            p = [nodes[n] for n in t]
            if all(q[2] > 1.0 for q in p):
                u, v = [p[1][i] - p[0][i] for i in range(3)], [p[2][i] - p[0][i] for i in range(3)]
                self.assertGreater(u[0] * v[1] - u[1] * v[0], 0.0, t)

    def test_segment_through_a_wheel_is_seen(self):
        env = envelope()
        self.assertLess(env.segment([1.3, 0.0, 0.3], [0.2, 0.0, 0.3])[0], 0.0)
        self.assertLess(env.segment([0.4, -1.0, 0.33], [0.4, 1.0, 0.33])[0], 0.0)      # by the moving node


class TestTorsion(unittest.TestCase):
    def test_braces_stiffen(self):
        pos = {n: [x, y, z] for n, (x, y, z) in zip("abcdefgh", [(x, y, z) for y in (0.0, 1.0) for x in (0.4, -0.4) for z in (0.2, 0.6)])}
        ids = list(pos)
        every = [(a, b, 1e6) for i, a in enumerate(ids) for b in ids[i + 1:]]
        some = [x for x in every if (x[0], x[1]) not in (("a", "g"), ("b", "h"), ("c", "e"), ("d", "f"))]
        front, rear = ("b", "d"), ("f", "h")
        self.assertGreater(hull.torsion(pos, every, front, rear), hull.torsion(pos, some, front, rear))
        new = hull.braces(pos, some, front, rear, [("a", "g"), ("b", "h")], 1)
        self.assertEqual(len(new), 1)


class TestMass(unittest.TestCase):
    def test_total_centre_floors_and_inertia(self):
        free = {f"n{i}": ([0.5 * (-1) ** i, 0.4 * i, 0.3], 10.0) for i in range(8)}
        floor = {n: 2.0 for n in free}
        fixed = [([0.7, 0.0, 0.3], 20.0), ([-0.7, 0.0, 0.3], 20.0)]
        for inertia in (None, {"Ixx": 20.0, "Iyy": 60.0, "Izz": 70.0}):
            kg = massfit.share(free, fixed, floor, 120.0, 1.3, inertia)
            points = [(free[n][0], k) for n, k in kg.items()] + fixed
            m, c, got = massfit.totals(points)
            self.assertAlmostEqual(m, 120.0, places=3)
            self.assertAlmostEqual(c[1], 1.3, places=3)
            self.assertGreaterEqual(min(kg.values()), 2.0 - 1e-9)
            if inertia:
                self.assertLess(abs(got["Iyy"] - 60.0), abs(plain["Iyy"] - 60.0) + 1e-6)
            else:
                plain = got

    def test_a_total_under_the_floors_keeps_them(self):
        free = {"a": ([0.0, 0.0, 0.0], 5.0), "b": ([0.0, 1.0, 0.0], 5.0)}
        kg = massfit.share(free, [], {"a": 4.0, "b": 4.0}, 6.0, 0.5)
        self.assertEqual(kg, {"a": 4.0, "b": 4.0})

    def test_wheel_mass_as_the_game_builds_it(self):
        rim = {"pressureWheels": [{"numRays": 16, "hubNodeWeight": 0.42, "hasTire": False}]}
        tyre = {"pressureWheels": [{"hasTire": True, "nodeWeight": 0.15}]}
        self.assertAlmostEqual(massfit.wheel_mass(rim, tyre), 32 * (0.42 + 0.15))


class TestAlignment(unittest.TestCase):
    def test_rest_is_the_asked_angle(self):
        pos = {"o": [0.85, 0.0, 0.3], "i": [0.7, 0.0, 0.3], "a": [0.65, 0.0, 0.15], "b": [0.65, 0.12, 0.42],
               "c": [0.65, -0.12, 0.42], "d": [0.6, 0.0, 0.3]}
        stiff = {"beamType": "|NORMAL", "beamSpring": 8e6}
        beams = [(w, h, stiff) for w in ("o", "i") for h in "abcd"]
        bars = [["o", "d", "a", "b", {"spring": 250000}]]
        camber, toe = -0.037, 0.002
        targets = alignment.turned(pos, "o", "i", camber, toe)
        self.assertAlmostEqual(math.dist(targets["o"], targets["i"]), 0.15)
        new, bars2 = alignment.aimed(pos, targets, beams, bars)
        at = alignment.equilibrium(pos, ["o", "i"], new + [("o", "i", stiff)], bars2)
        got = svj_points.camber_toe(at, "o", "i")
        self.assertAlmostEqual(got[0], math.degrees(camber), delta=0.01)
        self.assertAlmostEqual(got[1], math.degrees(toe), delta=0.01)
        self.assertIn("precompressionAngle", bars2[0][4])
        self.assertNotIn("precompressionAngle", bars[0][4])          # the donor's row is not changed

    def test_a_support_keeps_its_own_precompression(self):
        pos = {"o": [1.0, 0.0, 0.0], "i": [0.8, 0.0, 0.0], "a": [0.5, 0.0, -0.3]}
        beams = [("o", "a", {"beamType": "|SUPPORT", "beamPrecompression": 0.8})]
        new, _ = alignment.aimed(pos, {"o": [1.0, 0.0, 0.0]}, beams, [])
        self.assertAlmostEqual(new[0][2]["beamPrecompression"], 0.8)


class TestSeed(unittest.TestCase):
    def test_the_joining_beams_do_not_depend_on_the_hash_seed(self):
        code = (
            "import json; from beamforge import chassis\n"
            "pos = {}\n"
            "for k, y in (('f', 0.0), ('r', 2.0), ('c', 1.0)):\n"
            "    for i, (x, dy, z) in enumerate((x, dy, z) for x in (-0.4, 0.4) for dy in (0.0, 0.4) for z in (0.2, 0.6)):\n"
            "        pos[f'{k}{i}'] = [x, y + dy, z]\n"
            "g = [[n for n in pos if n[0] == k] for k in 'fr']\n"
            "held = [(a, b) for ids in g for a in ids for b in ids if a < b]\n"
            "print(json.dumps(chassis.join(pos, g, [n for n in pos if n[0] == 'c'], held)))\n")
        out = {subprocess.run([sys.executable, "-c", code], cwd=ROOT, capture_output=True, text=True, check=True,
                              env=dict(os.environ, PYTHONHASHSEED=str(seed))).stdout for seed in (0, 1, 3, 7)}
        self.assertEqual(len(out), 1)
        self.assertTrue(json.loads(out.pop()))


if __name__ == "__main__":
    unittest.main()
