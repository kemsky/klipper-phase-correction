# Unit tests for phase_correction/profiles.py (no klippy needed):
#   python3 -m unittest tests/test_profiles.py
import math
import os
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from _pc import load  # noqa: E402

profiles = load("profiles")
PE = profiles.ProfileError
NAMES = ["stepper_x", "stepper_y"]
HS = [1, 2, 4, 8]


def good(tables=None, fp=None, version=2):
    t = tables or {"pos": {"1": [[20, 0.01, 0.5], [40, 0.02, 0.6]]},
                   "neg": {"1": [[20, 0.01, 0.4]]}}
    return {"version": version, "saved": "2026-12-03 10:00:00",
            "steppers": {"stepper_x": {"tables": t,
                                       "fingerprint": fp or {"mres": 2}}}}


class ValidatePoints(unittest.TestCase):
    def test_ok(self):
        self.assertEqual(profiles.validate_points([[1, 0.01, 0.2]]),
                         [(1.0, 0.01, 0.2)])
        # a table of the 16-point format and a full one
        self.assertEqual(profiles.NSPD, 32)
        for n in (16, 32):
            pts = [[i, 0.001, 0] for i in range(n)]
            self.assertEqual(profiles.validate_points(pts),
                             [(float(i), 0.001, 0.0) for i in range(n)])

    def test_rejects(self):
        bad = [
            [[1, float("nan"), 0]], [[1, 0.01, float("inf")]],
            [[2, 0.01, 0], [1, 0.01, 0]], [[1, 0.01, 0], [1, 0.02, 0]],
            [[-1, 0.01, 0]], [[1, -0.01, 0]], [[1, 0.01]], [["1", 0.01, 0]],
            [[1, True, 0]], "x", [[i, 0.001, 0] for i in range(33)],
        ]
        for pts in bad:
            with self.assertRaises(PE, msg=repr(pts)[:60]):
                profiles.validate_points(pts)


class Parse(unittest.TestCase):
    def test_good(self):
        st, warn = profiles.parse(good(), NAMES, HS)
        self.assertEqual(st["stepper_x"]["tables"][1][1][1],
                         (40.0, 0.02, 0.6))
        self.assertEqual(st["stepper_x"]["fingerprint"], {"mres": 2})
        self.assertFalse(profiles.has_tables(st["stepper_y"]["tables"]))
        self.assertIsNone(st["stepper_y"]["fingerprint"])
        self.assertEqual(warn, [])

    def test_newer_version(self):
        with self.assertRaises(PE):
            profiles.parse(good(version=99), NAMES, HS)

    def test_present_non_object_entry(self):
        # audit: a present null / [] / false entry is not "no tables"
        for bad in (None, [], False):
            d = good()
            d["steppers"]["stepper_y"] = bad
            with self.assertRaises(PE):
                profiles.parse(d, NAMES, HS)

    def test_huge_integer(self):
        d = good({"pos": {"1": [[20, 10 ** 400, 0.5]]}, "neg": {}})
        with self.assertRaises(PE):
            profiles.parse(d, NAMES, HS)

    def test_empty_fingerprint_is_missing(self):
        d = good()
        d["steppers"]["stepper_x"]["fingerprint"] = {}
        st, _ = profiles.parse(d, NAMES, HS)
        self.assertIsNone(st["stepper_x"]["fingerprint"])

    def test_limits(self):
        t = {"pos": {"1": [[20, 0.15, 0]], "2": [[20, 0.1, 0]]}}
        with self.assertRaises(PE):
            profiles.parse(good(t), NAMES, HS)
        t = {"pos": {"8": [[20, 0.12, 0]]}}   # 8*0.12 > 0.9
        with self.assertRaises(PE):
            profiles.parse(good(t), NAMES, HS)

    def test_bad_point_anywhere_rejects_whole_file(self):
        d = good()
        d["steppers"]["stepper_y"] = {"tables": {
            "neg": {"2": [[10, 0.01, float("nan")]]}}}
        with self.assertRaises(PE):
            profiles.parse(d, NAMES, HS)

    def test_unconfigured_harmonic_warns(self):
        t = {"pos": {"3": [[20, 0.01, 0]]}}
        _, warn = profiles.parse(good(t), NAMES, HS)
        self.assertTrue(any("H3" in w for w in warn))

    def test_pre_release_formats(self):
        for d in ({"tables": {"stepper_x": {"pos": {"2": [[30, 0.01, 1]]}}}},
                  good(version=1), dict(good(), version=None)):
            with self.assertRaises(PE):
                profiles.parse(d, NAMES, HS)

    def test_not_an_object(self):
        for d in ([], {"steppers": []}, {"steppers": {"stepper_x": 3}}):
            with self.assertRaises(PE):
                profiles.parse(d, NAMES, HS)


    def test_rejects_reports_and_foreign_files(self):
        for d in ({"type": "verify", "rows": [], "summary": {}},
                  {"type": "calibration", "tables": {}},
                  {"something": 1}):
            with self.assertRaises(PE):
                profiles.parse(d, NAMES, HS)

    def test_rejects_calibration_report_with_steppers(self):
        # a calibration report has "steppers" too, with "1-pos" table keys
        rep = {"type": "calibration", "steppers": {"stepper_x": {
            "tables": {"1-pos": [[20, 0.01, 0]]}, "report": []}}}
        with self.assertRaises(PE):
            profiles.parse(rep, NAMES, HS)
        rep.pop("type")
        with self.assertRaises(PE):      # unknown table keys
            profiles.parse(rep, NAMES, HS)

    def test_bad_fingerprint_values(self):
        d = good()
        d["steppers"]["stepper_x"]["fingerprint"] = {"run_current": [1]}
        with self.assertRaises(PE):
            profiles.parse(d, NAMES, HS)

    def test_no_configured_stepper_in_file(self):
        d = good()
        d["steppers"] = {"stepper_z": d["steppers"]["stepper_x"]}
        with self.assertRaises(PE):
            profiles.parse(d, NAMES, HS)

    def test_present_flag(self):
        st, _ = profiles.parse(good(), NAMES, HS)
        self.assertTrue(st["stepper_x"]["present"])
        self.assertFalse(st["stepper_y"]["present"])


class RoundTrip(unittest.TestCase):
    def test_build_write_read(self):
        st, _ = profiles.parse(good(), NAMES, HS)
        tables = {n: st[n]["tables"] for n in NAMES}
        prov = {"stepper_x": {"fingerprint": {"mres": 2},
                              "calibrated": "2026-12-03 10:00:00"},
                "stepper_y": None}
        data = profiles.build(NAMES, HS, tables, prov, {"calibration": "s"})
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "sub", "profile.json")
            profiles.write_atomic(path, data)
            back = profiles.read(path)
        st2, _ = profiles.parse(back, NAMES, HS)
        self.assertEqual(st2["stepper_x"]["tables"], tables["stepper_x"])
        self.assertEqual(st2["stepper_x"]["fingerprint"], {"mres": 2})
        self.assertIsNone(st2["stepper_y"]["fingerprint"])

    def test_write_rejects_nan(self):
        with tempfile.TemporaryDirectory() as d:
            with self.assertRaises(PE):
                profiles.write_atomic(os.path.join(d, "p.json"),
                                      {"x": math.nan})
            self.assertEqual(os.listdir(d), [])

    def test_read_errors(self):
        with tempfile.TemporaryDirectory() as d:
            p = os.path.join(d, "p.json")
            with open(p, "w") as f:
                f.write("{broken")
            with self.assertRaises(PE):
                profiles.read(p)
            with self.assertRaises(PE):
                profiles.read(os.path.join(d, "missing.json"))


class Fingerprint(unittest.TestCase):
    def test_diff(self):
        saved = {"mres": 2, "run_current": 1.29}
        self.assertEqual(profiles.fingerprint_diff(
            saved, {"mres": 2, "run_current": 1.30, "shaft": 1}), [])
        self.assertEqual(profiles.fingerprint_diff(
            saved, {"mres": 3, "run_current": 1.29}), ["mres 2->3"])
        self.assertEqual(len(profiles.fingerprint_diff(
            saved, {"mres": 2, "run_current": 1.0})), 1)
        # no wave table recorded = the stock table
        self.assertEqual(profiles.fingerprint_diff(
            {"mres": 2}, {"mres": 2, "wavetable": "default"}), [])
        self.assertEqual(len(profiles.fingerprint_diff(
            {"mres": 2}, {"mres": 2, "wavetable": "custom-1234abcd"})), 1)
        # a key the calibrating version recorded but cannot be read now
        self.assertEqual(profiles.fingerprint_diff(
            {"shaft": 0}, {}), ["shaft 0->None"])
        # a non-numeric current is a difference, not a crash
        self.assertEqual(len(profiles.fingerprint_diff(
            {"run_current": "1.2"}, {"run_current": 1.2})), 1)



class TablesId(unittest.TestCase):
    T = {1: {1: [(20.0, 0.01, 0.5), (40.0, 0.02, 0.6)], 2: []},
         0: {1: [(20.0, 0.01, 0.4)], 2: []}}

    def test_none_without_tables(self):
        self.assertIsNone(profiles.tables_id(profiles.empty_tables([1, 2]),
                                             [1, 2]))

    def test_stable_through_a_profile_file(self):
        # the id after save + read + parse equals the id in memory
        a = profiles.tables_id(self.T, [1, 2])
        data = profiles.build(["stepper_x"], [1, 2], {"stepper_x": self.T},
                              {"stepper_x": {"fingerprint": {"mres": 2}}})
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "profile.json")
            profiles.write_atomic(path, data)
            parsed, _ = profiles.parse(profiles.read(path), ["stepper_x"],
                                       [1, 2])
        self.assertEqual(profiles.tables_id(parsed["stepper_x"]["tables"],
                                            [1, 2]), a)
        # lists instead of tuples, ints instead of floats, other key order
        t2 = {0: {2: [], 1: [[20, 0.01, 0.4]]},
              1: {2: [], 1: [[20, 0.01, 0.5], [40, 0.02, 0.6]]}}
        self.assertEqual(profiles.tables_id(t2, [2, 1]), a)

    def test_changes_with_the_tables(self):
        t = {d: {h: list(p) for h, p in v.items()} for d, v in self.T.items()}
        t[1][1] = [(20.0, 0.01, 0.5), (40.0, 0.021, 0.6)]
        self.assertNotEqual(profiles.tables_id(t, [1, 2]),
                            profiles.tables_id(self.T, [1, 2]))


    def test_id_with_harmonics_left_out(self):
        # a profile made with H8, loaded with harmonics 1, 2, 4: the id of
        # the tables in use changes
        t = {d: {1: [(20.0, 0.01, 0.5)], 2: [], 4: [],
                 8: [(20.0, 0.001, 0.2)]} for d in (0, 1)}
        data = profiles.build(["stepper_x", "stepper_y"], [1, 2, 4, 8],
                              {"stepper_x": t,
                               "stepper_y": profiles.empty_tables(
                                   [1, 2, 4, 8])}, {})
        old = profiles.tables_id(t, [1, 2, 4, 8])
        parsed, _ = profiles.parse(data, ["stepper_x", "stepper_y"],
                                   [1, 2, 4])
        self.assertNotEqual(profiles.tables_id(parsed["stepper_x"]["tables"],
                                               [1, 2, 4]), old)
        # nothing left out: the id of the profile's tables
        parsed, _ = profiles.parse(data, ["stepper_x", "stepper_y"],
                                   [1, 2, 4, 8])
        self.assertEqual(profiles.tables_id(parsed["stepper_x"]["tables"],
                                            [1, 2, 4, 8]), old)

class SpeedSlope(unittest.TestCase):
    def tabs(self, pts):
        t = profiles.empty_tables([1, 2])
        t[0][1] = t[1][1] = pts
        return t

    def test_calibrated_tables_pass(self):
        # 150 degrees between 78 and 97.5 mm/s at 0.03 rad (issue #7)
        profiles.check_limits(self.tabs(
            [(78.0, 0.03, 0.0), (97.5, 0.03, 2.6)]), [1, 2])

    def test_steep_table_refused(self):
        # half a turn within 0.01 mm/s: while accelerating the shift would
        # run backwards faster than the motor moves (audit)
        with self.assertRaises(profiles.ProfileError):
            profiles.check_limits(self.tabs(
                [(40.0, 0.04, 1.57), (40.01, 0.04, -1.57)]), [1, 2])
        with self.assertRaises(profiles.ProfileError):
            profiles.parse({"version": profiles.PROFILE_VERSION,
                            "steppers": {"stepper_x": {"tables": {"pos": {
                                "1": [[40, 0.0, 0], [40.1, 0.05, 0]]}}}}},
                           ["stepper_x"], [1, 2])

    def test_slope_of_one_harmonic(self):
        self.assertAlmostEqual(profiles.speed_slope(
            [(20.0, 0.01, 0.0), (30.0, 0.02, 1.0), (60.0, 0.02, 1.0)]),
            (0.01 + 0.02 * 1.0) / 10.0)
        self.assertEqual(profiles.speed_slope([(20.0, 0.01, 0.0)]), 0.0)


class Previous(unittest.TestCase):
    def test_path(self):
        self.assertEqual(profiles.previous_path("/a/profile.json"),
                         "/a/profile.prev.json")
        self.assertEqual(profiles.previous_path("/a/prof"),
                         "/a/prof.prev.json")

    def test_backup_only_when_tables_change(self):
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "profile.json")
            prev = profiles.previous_path(path)
            # nothing there yet: nothing to keep
            self.assertFalse(profiles.backup_previous(path, good()))
            profiles.write_atomic(path, good())
            # same tables (e.g. SAVE again, other time): backup untouched
            same = dict(good(), saved="2026-12-04 10:00:00")
            self.assertFalse(profiles.backup_previous(path, same))
            self.assertFalse(os.path.exists(prev))
            other = good({"pos": {"1": [[20, 0.02, 0.5]]}, "neg": {}})
            self.assertTrue(profiles.backup_previous(path, other))
            self.assertEqual(profiles.read(prev), good())

    def test_backup_of_a_broken_file(self):
        # audit: a profile that is valid JSON but no object (a list) must
        # not break the SAVE that repairs it
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "profile.json")
            profiles.write_atomic(path, [1, 2])
            self.assertFalse(profiles.backup_previous(path, good()))

    def test_swap(self):
        cur, new = good(), good({"pos": {"1": [[20, 0.02, 0.5]]}, "neg": {}})
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "profile.json")
            prev = profiles.previous_path(path)
            profiles.write_atomic(path, cur)
            profiles.write_atomic(prev, new)
            profiles.swap_files(path, prev, cur, new)
            self.assertEqual(profiles.read(path), new)
            self.assertEqual(profiles.read(prev), cur)
            self.assertEqual(sorted(os.listdir(d)),
                             ["profile.json", "profile.prev.json"])
            # no current file: the previous one moves in
            os.remove(path)
            profiles.swap_files(path, prev, None, cur)
            self.assertEqual(profiles.read(path), cur)
            self.assertFalse(os.path.exists(prev))

    def test_swap_failure_changes_nothing(self):
        # audit #11: a failure in the middle (here: moving the current
        # profile to the previous one) undoes the first write
        cur, new = good(), good({"pos": {"1": [[20, 0.02, 0.5]]}, "neg": {}})
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "profile.json")
            prev = profiles.previous_path(path)
            profiles.write_atomic(path, cur)
            profiles.write_atomic(prev, new)
            real = profiles.os.replace

            def replace(a, b):
                if a.endswith(".swap"):
                    raise OSError("disk full")
                return real(a, b)
            profiles.os.replace = replace
            try:
                with self.assertRaises(profiles.ProfileError):
                    profiles.swap_files(path, prev, cur, new)
            finally:
                profiles.os.replace = real
            self.assertEqual(profiles.read(path), cur)
            self.assertEqual(profiles.read(prev), new)
            self.assertEqual(sorted(os.listdir(d)),
                             ["profile.json", "profile.prev.json"])


if __name__ == "__main__":
    unittest.main()
