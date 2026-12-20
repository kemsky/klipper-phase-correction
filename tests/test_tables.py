# Unit tests for phase_correction/tables.py (no klippy, no numpy):
#   python3 -m unittest tests/test_tables.py
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from _pc import load  # noqa: E402

tables = load("tables")

HS = [1, 2, 4, 8]
FP = {"step_dist": 0.0125, "mres": 2}


class Err(Exception):
    pass


def store():
    s = tables.TableStore(["x", "y"], HS, error=Err)
    s.pushed = []
    s.push = s.pushed.append
    return s


class TableStoreTest(unittest.TestCase):
    def test_replace_pushes_once_and_keeps_provenance(self):
        s = store()
        s.provenance["x"] = {"fingerprint": FP}
        s.replace("x", {1: {4: [(20.0, 0.01, 0.5)]}})
        self.assertEqual(s.pushed, ["x"])
        self.assertEqual(s.tables["x"][1][4], [(20.0, 0.01, 0.5)])
        self.assertEqual(s.tables["x"][0][4], [])
        self.assertEqual(s.provenance["x"], {"fingerprint": FP})
        self.assertTrue(s.has("x"))
        self.assertFalse(s.has("y"))

    def test_bad_table_changes_nothing(self):
        s = store()
        s.replace("x", {0: {1: [(20.0, 0.01, 0.0)]}}, {"fingerprint": FP})
        before = s.snapshot()
        s.pushed.clear()
        for bad in ({0: {1: [(20.0, 1.0, 0.0)]}},         # over the limit
                    {0: {1: [(40.0, 0.01, 0.0), (20.0, 0.01, 0.0)]}}):
            with self.assertRaises(Err):
                s.replace("x", bad, None)
        self.assertEqual(s.snapshot(), before)
        self.assertEqual(s.pushed, [])

    def test_set_by_hand_marks_provenance(self):
        s = store()
        s.replace("x", {}, {"fingerprint": FP})
        s.set_by_hand("x", (0, 1), 2, [(0.0, 0.01, 1.0)])
        self.assertIsNone(s.provenance["x"]["fingerprint"])
        self.assertEqual(s.tables["x"][0][2], s.tables["x"][1][2])

    def test_set_constant_and_clear(self):
        s = store()
        s.set_constant("x", {4: 0.01j})
        p = s.tables["x"][0][4][0]
        self.assertAlmostEqual(p[1], 0.01)
        self.assertAlmostEqual(p[2], 1.5707963, places=6)
        self.assertEqual(s.tables["x"][1][1], [])
        s.clear("x")
        self.assertFalse(s.has())
        self.assertIsNone(s.provenance["x"])

    def test_snapshot_restore(self):
        s = store()
        s.replace("x", {1: {1: [(20.0, 0.01, 0.0)]}}, {"fingerprint": FP})
        snap = s.snapshot()
        s.set_constant("x", {1: 0.02})
        s.clear("y")
        s.restore(snap)
        self.assertEqual(s.snapshot(), snap)
        # the snapshot is a copy, not a view
        s.tables["x"][1][1].append((30.0, 0.01, 0.0))
        self.assertEqual(len(snap["x"][0][1][1]), 1)

    def test_adopt(self):
        s = store()
        s.replace("x", {}, {"fingerprint": None, "model": "table"})
        s.adopt("x", FP, "now")
        self.assertEqual(s.provenance["x"], {"fingerprint": FP,
                                             "model": "table",
                                             "adopted": "now"})


if __name__ == "__main__":
    unittest.main()
