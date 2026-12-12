"""tools/stiffness_view: the node and beam comparison (a made-up base and car, no game files)."""

import json
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "tools"))

import stiffness_view as sv  # noqa: E402
from beamforge import beamng, checks  # noqa: E402


def files(model, k_ab, extra=()):
    part = {"slotType": "main", "information": {"name": model},
            "nodes": [["id", "posX", "posY", "posZ"], {"nodeWeight": 2.0}, ["a", 0, 0, 0], ["b", 1, 0, 0], ["c", 0, 1, 0]],
            "beams": [["id1:", "id2:"], {"beamSpring": k_ab}, ["a", "b"], {"beamSpring": 1000000}, ["b", "c"], *extra]}
    return {f"vehicles/{model}/{model}.jbeam": json.dumps({model: part})}


class TestAnalyse(unittest.TestCase):
    def run_pair(self, k_new, extra=()):
        beamng.reset()
        beamng.add_files(json.dumps(files("base", 1000000)))
        beamng.add_files(json.dumps(files("car", k_new, extra)))
        base, new = json.loads(beamng.configure("base")), json.loads(beamng.configure("car"))
        return sv.analyse("base", base, "car", new), new

    def test_beam_ratios_and_new_beams(self):
        data, _ = self.run_pair(2000000, [["a", "c"]])
        self.assertEqual({(a, b): r for a, b, r in data["beams"]}, {("a", "b"): 2.0, ("a", "c"): None, ("b", "c"): 1.0})

    def test_a_node_at_its_base_limit_has_no_room(self):
        data, _ = self.run_pair(2000000)
        self.assertTrue(data["nodes"]["b"]["full"])
        self.assertEqual(data["nodes"]["b"]["room"], 0.0)

    def test_a_softer_car_has_room(self):
        data, _ = self.run_pair(100000)
        self.assertFalse(data["nodes"]["a"]["full"])
        self.assertGreater(data["nodes"]["a"]["room"], 0)

    def test_red_nodes_are_the_checks_stiff_nodes(self):
        data, new = self.run_pair(100000000)
        self.assertEqual(sv.beyond(data), {"a", "b"})
        self.assertIn(f"{len(sv.beyond(data))} nodes stiffer", checks.stiff_nodes("car", new)[0])


if __name__ == "__main__":
    unittest.main()
