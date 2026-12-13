import csv
import unittest

from coursework import (CONFIRMATION_SEEDS, FORMATION_SEEDS, ROOT, density_view_cases, rule_window_cases,
                        time_step_matched_cases)


def load(name):
    with (ROOT / "docs" / "experiments" / f"{name}.csv").open(encoding="utf-8") as file:
        return list(csv.DictReader(file))


class CourseworkReviewTests(unittest.TestCase):
    def test_density_view_extends_the_same_starts(self):
        baseline = {int(r["seed"]): r for r in load("density")
                    if int(r["agents"]) == 80 and float(r["spawn_m"]) == 6}
        cases = list(density_view_cases())
        self.assertEqual(len(set(cases)), 24)
        rows = load("density-view")
        for case, row in zip(cases, rows, strict=True):
            old = baseline[case.seed]
            for key in ("agents", "spawn_m", "seed", "speed_m_s", "separation", "alignment", "cohesion"):
                self.assertEqual(float(old[key]), getattr(case, key))
                self.assertEqual(row[key], old[key])
            self.assertEqual(float(row["view_m"]), case.view_m)
            self.assertEqual(int(row["horizon_s"]), 300)
            if case.view_m == 3:
                for key in ("survivors", "largest_component"):
                    self.assertEqual(row[key + "_60_s"], old[key])
                time = row["formed_80_s"]
                self.assertEqual(time if time and float(time) <= 60 else "", old["formed_80_s"])
        for view, early, final in ((3, 6, 11), (6, 2, 12)):
            runs = [r for r in rows if float(r["view_m"]) == view]
            self.assertCountEqual([int(r["seed"]) for r in runs], FORMATION_SEEDS)
            self.assertEqual(sum(float(r["formed_80_s"]) <= 60 for r in runs), early)
            self.assertTrue(all(float(r["formed_80_s"]) <= 300 for r in runs))
            self.assertEqual(sum(int(r["stable_80_at_300_s"]) for r in runs), final)

    def test_rule_windows_replay_original_cases(self):
        original = [row for row in load("rules") if int(row["seed"]) in FORMATION_SEEDS]
        replay = load("rule-windows")
        self.assertEqual(len(replay), 48)
        for case, before, after in zip(rule_window_cases(), original, replay, strict=True):
            self.assertEqual({key: after[key] for key in before}, before)
            self.assertEqual(case.checkpoints_s, (60,))
            self.assertEqual(int(after["seed"]), case.seed)
            if after["stable_80_at_60_s"] == "1":
                self.assertTrue(after["formed_80_s"])
                self.assertGreaterEqual(int(after["largest_component"]), 64)
        no_separation = [r for r in replay if r["separation"] == "0"]
        self.assertEqual(sum(bool(r["formed_80_s"]) for r in no_separation), 4)
        self.assertTrue(all(r["stable_80_at_60_s"] == "0" for r in no_separation))

    def test_matched_turn_controls(self):
        cases = list(time_step_matched_cases())
        self.assertEqual(len(set(cases)), 72)
        controls = {(r["spawn_m"], r["seed"], r["dt_s"]): r
                    for r in load("time-step-confirmation") if r["dt_s"] != "0.05"}
        new = {(r["spawn_m"], r["seed"]): r for r in load("time-step-matched")}
        self.assertEqual(set(new), {(spawn, str(seed)) for spawn in ("3", "30")
                                    for seed in CONFIRMATION_SEEDS})
        pairs = load("time-step-matched-pairs")
        self.assertEqual(len(pairs), 48)
        for pair in pairs:
            key = pair["spawn_m"], pair["seed"]
            ref = controls.pop((*key, pair["reference_dt_s"]))
            row = new[key]
            for name in ("agents", "view_m", "speed_m_s", "separation", "alignment",
                         "cohesion", "horizon_s"):
                self.assertEqual(row[name], ref[name])
            self.assertEqual((row["dt_s"], row["horizon_s"]), ("0.025", "300"))
            self.assertAlmostEqual((1 - float(row["turn_response"])) ** 40, 0.9 ** 10)
            self.assertEqual(int(pair["stable_80_at_end_delta"]),
                             int(row["stable_80_at_300_s"]) - int(ref["stable_80_at_300_s"]))
            self.assertAlmostEqual(float(pair["survival_delta_pp"]),
                                   100 * (int(row["survivors"]) - int(ref["survivors"])) / 80)
        self.assertFalse(controls)
