import csv
import unittest
from collections import defaultdict

from coursework_followup import ROOT, SEEDS, free_cases, free_summary, gather_pairs, gather_summary


def load_rows(name):
    with (ROOT / "docs" / "experiments" / f"followup-{name}.csv").open(encoding="utf-8") as file:
        return [{key: value if key in ("map", "model") else float(value) if value else None
                 for key, value in row.items()} for row in csv.DictReader(file)]


class FollowupTests(unittest.TestCase):
    def test_free_formation_and_matched_distance(self):
        rows = load_rows("free")
        self.assertEqual(free_summary(rows), load_rows("free-summary"))
        for case, row in zip(free_cases(), rows, strict=True):
            for key, value in case._asdict().items():
                if value is not None and key != "checkpoints_s":
                    self.assertEqual(value, row[key])
            self.assertEqual(row["formed_80_at_end"], row["stable_80_at_300_s"])
            self.assertEqual(row["contacts"] == 0, row["survivors"] >= .95 * row["agents"])
            if row["formed_80_s"] is None:
                self.assertEqual(row["survivors"], 24)
                self.assertGreater(row["polarization"], .99)
                self.assertIn(row["largest_component"], range(15, 20))
        success = {(r["spawn_m"], r["speed_m_s"], r["seed"]):
                   r[f'stable_80_at_{round(60 / r["speed_m_s"])}_s'] for r in rows}
        for radius, expected in [(5, (11, 1, 0, 0)), (12, (7, 1, 1, 3))]:
            pairs = [(success[radius, .2, seed], success[radius, .6, seed]) for seed in SEEDS]
            self.assertEqual(tuple(pairs.count(k) for k in [(1, 1), (1, 0), (0, 1), (0, 0)]), expected)

    def test_gather_histories_and_paired_differences(self):
        histories = defaultdict(list)
        for r in load_rows("components"):
            sizes = histories[r["map"], r["command_weight"], r["seed"]]
            self.assertEqual(len(sizes) + 1, r["first_step"])
            sizes.extend([r["component_size"]] * int(r["last_step"] - r["first_step"] + 1))
        rows = load_rows("gather")
        self.assertEqual(len(rows), 192)
        for r in rows:
            self.assertEqual((r["arrived"], r["wall_contacts"], r["agent_contacts"]), (20, 0, 0))
            if r["map"] == "narrow-gate":
                self.assertEqual(r["gate_crossers"], 20)
            sizes = histories.pop((r["map"], r["command_weight"], r["seed"]))
            self.assertEqual(len(sizes), 600)
            self.assertEqual(min(sizes), r["min_component"])
            self.assertIn(round(20 * r["largest_at_midpoint"]), sizes)
            self.assertEqual(sizes[-1], 20)
            self.assertEqual(sizes[-1], 20 * r["largest_final"])
            below = sum(size < 16 for size in sizes)
            self.assertEqual(below, r["steps_below_16"])
            self.assertEqual(below / 10, r["time_below_16_s"])
        self.assertFalse(histories)
        reports = list(gather_summary(rows))
        self.assertEqual(reports, load_rows("gather-summary"))
        self.assertEqual(sum(r["ever_below_16"] for r in reports), 51)
        self.assertEqual(sum(r["missed_at_both_checks"] for r in reports), 7)
        pairs = list(gather_pairs(rows[::-1]))
        self.assertEqual(pairs, load_rows("pairs"))
        self.assertEqual(sum(p["inside_delta"] > 0 for p in pairs), 48)
        self.assertEqual(sum(p["time_to_90_delta_s"] < 0 for p in pairs), 35)
