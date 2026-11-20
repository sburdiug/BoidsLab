"""Reproduce the open-field Gather coursework experiments."""

import argparse
import hashlib
import math
import os
import subprocess
from pathlib import Path
from tempfile import TemporaryDirectory
from typing import NamedTuple

from coursework import ROOT, write_csv
from swarm_analysis.metrics import arrival_thresholds, frame_metrics
from swarm_analysis.reader import iter_run, strict_json


DT = 0.1
ARRIVAL_THRESHOLDS = (50, 90, 100)
CONFIG = {"speed": 1, "turn_response": 0.1, "neighbor_radius": 1,
          "separation_radius": 0.3, "body_radius": 0.1, "separation_weight": 10,
          "alignment_weight": 1, "cohesion_weight": 3, "obstacle_clearance": 0.15,
          "obstacle_weight": 1, "route_centering": 0.25, "route_cohesion": 1}


class GatherCase(NamedTuple):
    agents: int
    seed: int
    distance_m: float = 8
    target_radius_m: float = 1
    command_weight: float = 15
    horizon_s: int = 100


def gather_trial(case, binary, output):
    start, target = -case.distance_m / 2, case.distance_m / 2
    steps = round(case.horizon_s / DT)
    config = {**CONFIG, "command_weight": case.command_weight}
    flags = [value for key, number in config.items() for value in ("--" + key.replace("_", "-"), str(number))]
    args = ["--steps", str(steps), "--dt", str(DT), "--group", str(start), "0",
            str(case.agents), "1", str(case.seed), "boids", *flags,
            "--gather", str(target), "0", str(case.target_radius_m)]
    with TemporaryDirectory(dir=output) as temporary:
        folder = Path(temporary)
        with (folder / "stdout.json").open("wb") as stdout:
            subprocess.run([str(binary), *args, "--trace", str(folder / "trace.jsonl")],
                           stdout=stdout, check=True, timeout=120)
        events = strict_json((folder / "stdout.json").read_text(encoding="utf-8"))["events"]
        frames = iter_run(folder, expected_steps=steps, trace_every=1)
        initial = next(frames)
        (group,) = initial["groups"]
        assert initial["model"] == "boids-2d-v14" and initial["moving"] == case.agents, case
        assert initial["scene"] == {"rectangle": None, "rectangles": [], "wind": [], "noise": []}, case
        assert group["spawn"] == {"count": case.agents, "center": [start, 0], "radius": 1, "seed": case.seed}, case
        assert group["command"] == {"type": "gather", "center": [target, 0], "radius": case.target_radius_m}, case
        assert all(group["config"][key] == value for key, value in {**config, "dt": DT}.items()), case

        observed_threshold_steps = {}
        for frame in frames:
            for threshold in ARRIVAL_THRESHOLDS:
                if 100 * frame["arrived"] >= threshold * case.agents:
                    observed_threshold_steps.setdefault(threshold, frame["steps"])
        living = case.agents - frame["terminated"]
        inside = sum(agent["state"] != "terminated" and math.dist(agent["position"], (target, 0)) <= case.target_radius_m
                     for agent in frame["agents"])
        (metrics,) = frame_metrics(frame)
        assert inside == round((metrics["inside_fraction"] or 0) * case.agents), case
        assert frame["arrived"] == round(metrics["arrived"] * case.agents), case
        arrivals = {}
        for threshold in ARRIVAL_THRESHOLDS:
            step = arrival_thresholds(initial, events, fraction=threshold / 100).get(group["uid"])
            assert step == observed_threshold_steps.get(threshold), (case, threshold)
            arrivals[f"time_to_{threshold}_arrived_s"] = None if step is None else round(step * DT, 9)
        return {**case._asdict(), "dt_s": DT, **config, "start_radius_m": 1,
                "survivors": living, "arrived": frame["arrived"], "inside_target": inside,
                "arrival_fraction": frame["arrived"] / case.agents, "inside_target_fraction": inside / case.agents,
                "contacts": sum(event["type"] == "agent_contact" for event in events), **arrivals}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--binary", type=Path,
                        default=ROOT / "target" / "release" / ("simulation.exe" if os.name == "nt" else "simulation"))
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    binary = args.binary.resolve(strict=True)
    binary_hash = hashlib.sha256(binary.read_bytes()).hexdigest()
    args.output.mkdir(parents=True)
    cases = (GatherCase(1, 7), *(GatherCase(20, seed) for seed in (7, 42, 99)))
    rows = [gather_trial(case, binary, args.output) for case in cases]
    assert hashlib.sha256(binary.read_bytes()).hexdigest() == binary_hash, "Simulator changed during the run."
    write_csv(args.output / "gather-control.csv", rows)
    (args.output / "binary-sha256.txt").write_text(binary_hash + "\n", encoding="ascii")
    print(f"{len(rows)}/{len(cases)} validated trials")


if __name__ == "__main__":
    main()
