import unittest
import json
import numpy as np
from swarm_analysis.metrics import frame_metrics, route_distances, update_formation

class MetricsTests(unittest.TestCase):
    def test_relative_close_approaches_use_mean_pair_radius(self):
        groups = [{"uid": uid, "config": {"body_radius": radius}, "command": {"type": "flock"}}
                  for uid, radius in [(0, .1), (1, .2)]]
        agents = [{"uid": uid, "group_uid": uid, "position": position,
                   "velocity": [1, 0], "state": "moving"}
                  for uid, position in [(0, [0, 0]), (1, [.45, 0])]]
        pairs = {}
        row = frame_metrics({"groups": groups, "agents": agents, "steps": 0, "time": 0}, close_pairs=pairs)[0]
        self.assertAlmostEqual(row["min_gap_in_mean_radii"], 1)
        self.assertEqual([row[f"close_pairs_le_{key}r"] for key in ("0_5", "1", "2")], [0, 1, 1])
        self.assertEqual(pairs[1], {(0, 1)})
        agents[1]["state"] = "terminated"
        self.assertEqual(frame_metrics({"groups": groups, "agents": agents, "steps": 1, "time": 1})[0]["close_pairs_le_1r"], 0)

    def test_formation_uses_living_members_and_requires_sustained_state(self):
        group = {"command": "flock", "formation_start": None,
                 "time_to_formation": None, "survival_at_formation": None}
        row = {"n": 100, "terminated": .3, "polarization": .9,
               "largest_component_fraction": .85, "moving_vectors": 65}
        for time in (0, 1):
            update_formation(group, dict(row, time=time), 1)
        update_formation(group, dict(row, time=2, polarization=.2), 1)
        for time in (3, 4, 5, 6):
            update_formation(group, dict(row, time=time), 1)
        self.assertEqual(group["time_to_formation"], 6)
        self.assertAlmostEqual(group["survival_at_formation"], .7)
        sparse = {"command": "flock", "formation_start": None,
                  "time_to_formation": None, "survival_at_formation": None}
        update_formation(sparse, dict(row, time=3), 5)
        self.assertIsNone(sparse["time_to_formation"])

    def test_initial_population_thresholds_use_the_number_in_the_component(self):
        row = {"n": 100, "terminated": .3, "polarization": .9,
               "largest_component_fraction": 1.0, "moving_vectors": 70}
        for threshold, connected, expected in ((.8, 1, None), (.7, 1, 3), (.7, 69/70, None)):
            group = {"command": "flock", "formation_start": None, "time_to_formation": None}
            for time in range(4):
                update_formation(group, dict(row, time=time, largest_component_fraction=connected),
                                 1, initial_fraction=threshold)
            self.assertEqual(group["time_to_formation"], expected)

    def test_formation_duration_covers_left_intervals_and_resets_after_breakup(self):
        group = {"command": "flock", "formation_start": None, "time_to_formation": None}
        row = {"n": 10, "terminated": 0, "largest_component_fraction": 1, "moving_vectors": 10}
        for time in range(8):
            update_formation(group, dict(row, time=time, polarization=0 if time == 2 else 1),
                             1, initial_fraction=.8)
        self.assertEqual(group["time_to_formation"], 6)
        self.assertEqual(group["condition_longest_s"], 4)
        self.assertEqual(group["condition_total_s"], 6)

    def test_components_elongation_and_route_occupancy(self):
        group = {"uid": 0, "config": {"body_radius": .1},
                 "command": {"type": "route", "points": [[0, 0], [5, 0]], "radius": .5}}
        positions = [[0, 0], [.5, 0], [4, .25], [4, 1.5]]
        agents = [{"uid": i, "group_uid": 0, "position": p, "velocity": [1, 0], "state": "moving"} for i, p in enumerate(positions)]
        frame = {"groups": [group], "agents": agents, "steps": 0, "time": 0}
        row = frame_metrics(frame, link_distance=1.0)[0]
        self.assertEqual((row["component_count"], row["largest_component_fraction"]), (3, .5))
        self.assertEqual(row["route_inside_fraction"], .75)
        self.assertGreater(row["elongation"], 1)
        self.assertEqual(frame_metrics(frame, link_distance=4.0)[0]["component_count"], 1)
        skipped = frame_metrics(frame, pair_limit=1)[0]
        self.assertEqual(json.loads(skipped["undefined_reasons"])["largest_component_fraction"], "pair_limit")
        self.assertIsNone(skipped["close_pairs_le_1r"])
        self.assertEqual(json.loads(skipped["undefined_reasons"])["close_pairs_le_1r"], "pair_limit")
        frame['agents'] = agents[:2]
        self.assertIsNone(frame_metrics(frame)[0]['elongation'])
        self.assertEqual(json.loads(frame_metrics(frame)[0]['undefined_reasons'])['elongation'], 'degenerate_transverse_spread')
        frame['agents'] = agents[:1]
        self.assertEqual(frame_metrics(frame)[0]['largest_component_fraction'], 1)
        frame['agents'][0]['state'] = 'terminated'
        self.assertIsNone(frame_metrics(frame)[0]['largest_component_fraction'])

    def test_known_geometry_and_polarization(self):
        group={"uid":0,"config":{"body_radius":.1},"command":{"type":"flock"}}
        agents=[{"uid":i,"group_uid":0,"position":[x,0],"velocity":[v,0],"state":"moving"} for i,(x,v) in enumerate([(-1,1),(1,-1)])]
        row=frame_metrics({"groups":[group],"agents":agents,"steps":0,"time":0})[0]
        self.assertEqual(row["spread"],1); self.assertEqual(row["nearest_neighbor"],2); self.assertEqual(row["polarization"],0)
        self.assertAlmostEqual(row["min_body_gap"],1.8)
        self.assertEqual(route_distances(np.array([[1.,1.]]),[[0,0],[2,0]])[0],1)
        for a in agents: a["velocity"]=[0,0]
        self.assertIsNone(frame_metrics({"groups":[group],"agents":agents,"steps":0,"time":0})[0]["polarization"])

if __name__ == '__main__': unittest.main()
