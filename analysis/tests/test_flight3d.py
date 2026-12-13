import json
from pathlib import Path
import tempfile
import unittest

from swarm_analysis.flight3d import read_trace, report
from swarm_analysis.reader import InvalidOutput


class Flight3DTests(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.trace = Path(folder.name) / "trace.jsonl"
        self.data = dict(model="boids-3d-v1", dimension=3, schema_version=1,
                         seed=42, steps=0, horizon=0, dt=0.1, time=0, floor=0, ceiling=10,
                         radius=0.1, speed=1, view=2, avoid=1, contacts=[],
                         command=dict(type="gather", center=[1, 0, 2], radius=1),
                         agents=[dict(uid=0, position=[0, 0, 2], velocity=[1, 0, 0],
                                      clearance=1.9, state="moving")])

    def write(self):
        self.trace.write_text(json.dumps(self.data)+"\n", encoding="utf-8")

    def test_reject_2d_bad_vectors_truncation_and_nonfinite_coordinates(self):
        for change in (dict(model="boids-2d-v14"), dict(horizon=3), dict(dimension=2)):
            self.trace.write_text(json.dumps(self.data | change)+"\n", encoding="utf-8")
            with self.assertRaises(InvalidOutput):
                read_trace(self.trace)
        for pos in ([1, 2], [1, 2, float("nan")]):
            self.data["agents"][0]["position"] = pos
            self.write()
            with self.assertRaises(InvalidOutput):
                read_trace(self.trace)

    def test_report_and_no_overwrite(self):
        self.write()
        output = self.trace.parent / "report"
        report(self.trace, output)
        self.assertIn("У сфері 1/1", (output / "report.md").read_text(encoding="utf-8"))
        self.assertTrue((output / "projections.png").is_file())
        self.assertTrue((output / "agents.csv").is_file())
        with self.assertRaises(FileExistsError):
            report(self.trace, output)

    def test_surface_stop_is_distinct_from_inside_count(self):
        self.data["enclosed_goal"] = True
        self.data["command"]["radius"] = 0.2
        self.data["agents"][0]["state"] = "arrived"
        self.write()
        output = self.trace.parent / "exterior"
        report(self.trace, output)
        text = (output / "report.md").read_text(encoding="utf-8")
        self.assertIn("У сфері 0/1", text)
        self.assertIn("Зупинились зовні 1/1", text)
