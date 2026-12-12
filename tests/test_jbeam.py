"""The lenient jbeam reader and its safe expression evaluator."""

import math
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from beamforge import jbeam  # noqa: E402


class TestJBeamParser(unittest.TestCase):
    def test_comments_and_optional_commas(self):
        doc = jbeam.parse('{"a": [1 2, 3,], /* c */ "b": {"x": "y",} // end\n "c": -1.5e3}')
        self.assertEqual(doc, {"a": [1, 2, 3], "b": {"x": "y"}, "c": -1500.0})

    def test_leading_plus_sign(self):
        self.assertEqual(jbeam.parse('[+0.5, +2, -1, 1e+3]'), [0.5, 2, -1, 1000.0])

    def test_stray_closing_brace_at_the_end(self):
        self.assertEqual(jbeam.parse('{"a": {"b": 1,},\n}\n}\n'), {"a": {"b": 1}})   # as some mods ship, and the game loads
        with self.assertRaises(jbeam.JBeamError):
            jbeam.parse('{"a": 1} {"b": 2}')

    def test_hostile_and_non_numeric_values_are_unresolved(self):
        with self.assertRaises(jbeam.UnresolvedValue):
            jbeam.resolve("$=9**9**9**9", {})                       # would hang eval()
        with self.assertRaises(jbeam.UnresolvedValue):
            jbeam.to_float("abc", {})
        with self.assertRaises(jbeam.UnresolvedValue):
            jbeam.resolve("$=$k*2", {"$k": "soft"})

    def test_table_properties_and_inline_override(self):
        rows = [["id", "posX"], {"nodeWeight": 2}, ["a", 0], ["b", 1, {"nodeWeight": 5}], ["c", 2]]
        recs = jbeam.expand_table(rows)
        self.assertEqual([r["nodeWeight"] for r in recs], [2, 5, 2])

    def test_variables(self):
        self.assertEqual(jbeam.resolve("$k", {"$k": 3}), 3)
        self.assertAlmostEqual(jbeam.resolve("$=$k*2+1", {"$k": 3}), 7.0)
        self.assertTrue(math.isinf(jbeam.to_float("FLT_MAX", {})))
        with self.assertRaises(jbeam.UnresolvedValue):
            jbeam.resolve("$=os.system('x')", {})


class TestModifierLeaks(unittest.TestCase):
    PARENT = [["id1:", "id2:"], {"beamSpring": 1000, "beamDamp": 5}, ["a", "b"]]
    CHILD = [["id1:", "id2:"], ["c", "d"], {"beamSpring": 20}, ["e", "f"]]

    def test_a_parents_modifiers_reach_the_child(self):
        out = jbeam.modifier_leaks([("p", self.PARENT), ("c", self.CHILD)])
        self.assertEqual([(p, g["id1"]) for p, _, g in out], [("c", "c"), ("c", "e")])
        _, alone, game = out[0]
        self.assertNotIn("beamSpring", alone)
        self.assertEqual((game["beamSpring"], game["beamDamp"]), (1000, 5))
        self.assertEqual((out[1][2]["beamSpring"], out[1][2]["beamDamp"]), (20, 5))

    def test_a_part_that_sets_its_own_values_does_not_differ(self):
        child = [["id1:", "id2:"], {"beamSpring": 1, "beamDamp": 1}, ["c", "d"]]
        self.assertEqual(jbeam.modifier_leaks([("p", self.PARENT), ("c", child)]), [])


if __name__ == "__main__":
    unittest.main()
