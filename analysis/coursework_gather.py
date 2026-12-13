"""Reproduce the open-field Gather coursework experiments."""

import argparse
import hashlib
import itertools
import math
import os
import subprocess
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from tempfile import TemporaryDirectory
from typing import NamedTuple

from coursework import ROOT, SEEDS, save_figure, write_csv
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
    start = -4
    target = start + case.distance_m
    midpoint = (start + target) / 2
    grid = case.horizon_s == 200
    checkpoints = (100, 200) if grid else (case.horizon_s,)
    checkpoint_steps = {round(time / DT) for time in checkpoints}
    capture = grid and (case.distance_m, case.target_radius_m, case.seed) == (16, 1.5, 42)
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
        snapshots = []
        track = []
        if capture:
            track.append((initial["time"], initial["arrived"], [agent["position"] for agent in initial["agents"]]))
        halfway = {"midpoint_s": None, "largest_at_midpoint": None, "largest_at_midpoint_fraction": None}
        for frame in frames:
            for threshold in ARRIVAL_THRESHOLDS:
                if 100 * frame["arrived"] >= threshold * case.agents:
                    observed_threshold_steps.setdefault(threshold, frame["steps"])
            if frame["steps"] in checkpoint_steps:
                snapshots.append(frame)
            if grid and halfway["midpoint_s"] is None:
                living_x = [agent["position"][0] for agent in frame["agents"] if agent["state"] != "terminated"]
                if living_x and sum(living_x) / len(living_x) >= midpoint:
                    (metrics,) = frame_metrics(frame, link_distance=1)
                    fraction = metrics["largest_component_initial_fraction"]
                    halfway.update(midpoint_s=round(frame["time"], 9),
                                   largest_at_midpoint=round(fraction * case.agents),
                                   largest_at_midpoint_fraction=fraction)
            if capture:
                track.append((frame["time"], frame["arrived"], [agent["position"] for agent in frame["agents"]]))
        assert len(snapshots) == len(checkpoints)
        arrivals = {}
        for threshold in ARRIVAL_THRESHOLDS:
            step = arrival_thresholds(initial, events, fraction=threshold / 100).get(group["uid"])
            assert step == observed_threshold_steps.get(threshold), (case, threshold)
            arrivals[f"time_to_{threshold}_arrived_s"] = None if step is None else round(step * DT, 9)
        rows = []
        for time, frame in zip(checkpoints, snapshots, strict=True):
            living = case.agents - frame["terminated"]
            inside = sum(agent["state"] != "terminated" and math.dist(agent["position"], (target, 0)) <= case.target_radius_m
                         for agent in frame["agents"])
            (metrics,) = frame_metrics(frame)
            assert inside == round((metrics["inside_fraction"] or 0) * case.agents), case
            assert frame["arrived"] == round(metrics["arrived"] * case.agents), case
            row = {**case._asdict(), "horizon_s": time, "dt_s": DT, **config, "start_radius_m": 1,
                   "survivors": living, "arrived": frame["arrived"], "inside_target": inside,
                   "arrival_fraction": frame["arrived"] / case.agents, "inside_target_fraction": inside / case.agents,
                   "contacts": sum(event["type"] == "agent_contact" and event["step"] <= frame["steps"]
                                   for event in events)}
            row.update({key: value if value is not None and value <= time else None for key, value in arrivals.items()})
            if grid:
                crossed = halfway["midpoint_s"] is not None and halfway["midpoint_s"] <= time
                row.update({key: value if crossed else None for key, value in halfway.items()})
            rows.append(row)
        start_state = [(agent["uid"], agent["position"], agent["velocity"]) for agent in initial["agents"]]
        return rows, start_state, track


def grid_figure(path, tracks):
    import matplotlib.pyplot as plt
    import numpy as np
    from matplotlib.patches import Circle

    fig, (first, second, arrival_ax) = plt.subplots(1, 3, figsize=(12, 3.5), layout="constrained")
    last_change = 0
    for ax, (case, track), color in zip((first, second), tracks, ("#007d72", "#2563a3"), strict=True):
        times, arrived, positions = zip(*track)
        coords = np.array(positions)
        for xy in coords.transpose(1, 0, 2):
            ax.plot(*xy.T, color=color, alpha=.48, lw=.8)
        ax.scatter(*coords[-1].T, color=color, s=11, zorder=3)
        for x, radius in ((-4, 1), (case.distance_m - 4, case.target_radius_m)):
            ax.add_patch(Circle((x, 0), radius, fill=False, edgecolor="#525862", ls="--"))
        ax.set(title=f"Вага команди {case.command_weight:g}", xlabel="x, м", aspect="equal",
               xlim=(-5.5, 14), ylim=(-2.8, 2.8))
        arrival_ax.step(times, arrived, where="post", color=color, lw=1.6, label=f"Вага {case.command_weight:g}")
        if arrived[-1] < case.agents:
            last_change = case.horizon_s
        else:
            last_change = max(last_change, times[arrived.index(case.agents)])
    first.set_ylabel("y, м")
    arrival_ax.set(title="Прибуття в часі", xlabel="Час, с", ylabel="Агентів у стані Arrived",
                   xlim=(0, min(case.horizon_s, last_change + 3)), ylim=(0, 21), yticks=(0, 5, 10, 15, 20))
    arrival_ax.grid(axis="y", alpha=.2)
    arrival_ax.legend(loc="upper left")
    fig.suptitle("Gather у відкритому просторі · 16 м · цільовий радіус 1,5 м · seed 42")
    save_figure(fig, path, dpi=180)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("study", nargs="?", choices=("control", "grid"), default="control")
    parser.add_argument("--binary", type=Path,
                        default=ROOT / "target" / "release" / ("simulation.exe" if os.name == "nt" else "simulation"))
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    binary = args.binary.resolve(strict=True)
    binary_hash = hashlib.sha256(binary.read_bytes()).hexdigest()
    args.output.mkdir(parents=True)
    if args.study == "control":
        cases = (GatherCase(1, 7), *(GatherCase(20, seed) for seed in (7, 42, 99)))
    else:
        cases = tuple(GatherCase(20, seed, distance, radius, weight, 200) for distance, radius, weight, seed in
                      itertools.product((8, 16), (0.5, 1.5), (5, 15), SEEDS))
        assert len(cases) == len(set(cases)) == 48
    rows = []
    starts = {}
    tracks = []
    with ProcessPoolExecutor(max_workers=min(len(cases), 6)) as pool:
        results = pool.map(gather_trial, cases, itertools.repeat(binary), itertools.repeat(args.output))
        for case, (checkpoints, start, track) in zip(cases, results, strict=True):
            assert starts.setdefault((case.agents, case.seed), start) == start, case
            rows.extend(checkpoints)
            if track:
                tracks.append((case, track))
    assert hashlib.sha256(binary.read_bytes()).hexdigest() == binary_hash, "Simulator changed during the run."
    write_csv(args.output / f"gather-{args.study}.csv", rows)
    if args.study == "grid":
        grid_figure(args.output / "coursework-gather.png", tracks)
    (args.output / "binary-sha256.txt").write_text(binary_hash + "\n", encoding="ascii")
    print(f"{len(cases)} validated trials · {len(rows)} checkpoints")


if __name__ == "__main__":
    main()
