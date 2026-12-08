"""Offline regression: exact archived inputs, historical outcomes, differential controls."""
import json
import unittest
import zipfile

from archive_replay import ROOT, run


class ArchiveReplayTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.report = run()
        cls.cases = {case["sdk_line"]: case for case in cls.report["cases"]}

    def test_artifact_and_request_coverage(self):
        golden = ROOT / "artifacts/amp-fidelity/archived-composite-replay.json"
        self.assertEqual(self.report, json.loads(golden.read_bytes()))
        archives = sorted((ROOT / "logs").glob("*.zip"))
        for path in archives:
            with zipfile.ZipFile(path) as z:
                self.assertEqual(set(self.report["inventory"][path.name]), set(z.namelist()))
                if "sdk.jsonl" not in z.namelist():
                    continue
                sdk = list(map(json.loads, z.read("sdk.jsonl").splitlines()))
                exact = {i: row["request"] for i, row in enumerate(sdk, 1)
                         if len((row["request"] or {}).get("waypoints", [])) > 1}
                self.assertEqual(exact, {i: c["request"] for i, c in self.cases.items()})

    def test_pins_and_archive_outcomes(self):
        self.assertEqual(len(self.cases), 12)
        self.assertTrue(all(f["tcp_position_error_mm_at_logged_q"] == [0., 28.5]
                            for f in self.report["fit"]))
        for i in [77, 81, 92, 95, 104, 106]:
            c = self.cases[i]
            with self.subTest(line=i):
                self.assertIn("col:obj3-left_finger", c["recorded"])
                self.assertEqual(c["primitive"]["composite"], "post-close contact")
                self.assertEqual(c["primitive"]["legacy_lift"]["first_contact"]["pairs"],
                                 ["obj3/left_finger", "obj3/right_finger"])
                self.assertIsNone(c["primitive"]["split_approach"]["first_contact"])
                self.assertEqual(c["primitive"]["split"], "conditional bilateral lift")
                self.assertIsNone(c["primitive"]["split_lift"]["first_contact"])
                self.assertIsNotNone(c["primitive"]["split_lift_if_closed_empty_world_unchanged"]["first_contact"])
        for i, gap in [(85, -20.), (87, -10.), (90, 0.), (98, -5.)]:
            c = self.cases[i]
            with self.subTest(line=i):
                self.assertIn("table-right_finger", c["recorded"])
                self.assertEqual(c["primitive"]["split"], "approach blocked")
                self.assertEqual(c["primitive"]["split_approach"]["first_contact"]["pairs"],
                                 ["table/left_finger", "table/right_finger"])
                self.assertAlmostEqual(c["primitive"]["approach"]["min_finger_table_mm"], gap, places=2)
        for i in [74, 109]:
            c = self.cases[i]
            self.assertEqual(c["primitive"]["composite"], "timing")
            self.assertNotIn("approach", c["primitive"])
            self.assertAlmostEqual(c["primitive"]["min_duration_s"], c["recorded_min_s"], places=5)

    def test_counterfactuals_not_holds(self):
        self.assertEqual(self.cases[77]["request"], self.cases[81]["request"])
        self.assertTrue(self.cases[77]["target_semantically_visible"])
        self.assertFalse(self.cases[81]["target_semantically_visible"])
        self.assertEqual(self.cases[77]["target_aabb"], self.cases[81]["target_aabb"])
        self.assertLess(self.cases[95]["primitive"]["target_top_above_lowest_open_finger_at_close_mm"], 1.)
        self.assertEqual(self.cases[90]["pgc_same_tcp"]["split"], "conditional bilateral lift")
        self.assertEqual(self.cases[95]["pgc_same_tcp"]["composite"], "sampler refused")
        self.assertEqual(self.cases[106]["pgc_same_tcp"]["split"], "no bilateral contact; lift not checked")
        self.assertEqual(self.cases[98]["route"], "api/plan/execute")
        self.assertEqual(self.cases[98]["status"], 400)
        self.assertEqual(self.report["archived_evaluation"], "not_evaluated")
        self.assertEqual(self.report["archived_held_states"], {"OPEN": 1771, "UNKNOWN": 3660})
        self.assertEqual([d["line"] for d in self.report["archived_dispatches"]], [57, 66])


if __name__ == "__main__":
    unittest.main()
