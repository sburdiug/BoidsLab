"""Run paired Gather trials on the open-field and obstacle pilot maps."""

import argparse
import hashlib
import itertools
import math
import os
import subprocess
from pathlib import Path
from tempfile import TemporaryDirectory

from coursework import ROOT, SEEDS, adjacency, save_figure, write_csv
from coursework_gather import ARRIVAL_THRESHOLDS, CONFIG, DT
from swarm_analysis.metrics import arrival_thresholds, connected_components, frame_metrics
from swarm_analysis.reader import iter_run, strict_json


MAPS = {"open": 0, "rotated-block": 1, "staggered-blocks": 2, "narrow-gate": 2}
START = (-4, 0)
TARGET = (12, 0)
TARGET_RADIUS = 1.5
POPULATION = 20
HORIZON = 60
LINK_DISTANCE = 1
FIGURE_SEED = 42


def run_trial(binary, folder, scene, seed, weight, *, command_weight=15, component_sizes=None):
    steps = round(HORIZON / DT)
    config = {**CONFIG, "command_weight": command_weight, "obstacle_weight": weight}
    flags = [value for key, number in config.items()
             for value in ("--" + key.replace("_", "-"), str(number))]
    preset = ROOT / "analysis" / "experiments" / "obstacles" / f"{scene}.swarm"
    args = ["--scene", preset, "--steps", str(steps), "--dt", str(DT), "--group",
            *map(str, (*START, POPULATION, 1, seed)), "boids", *flags,
            "--gather", *map(str, (*TARGET, TARGET_RADIUS)), "--trace", folder / "trace.jsonl"]
    with (folder / "stdout.json").open("wb") as stdout:
        subprocess.run([binary, *args], stdout=stdout, check=True, timeout=120,
                       env={**os.environ, "BOIDSLAB_LOG": "off"})

    events = strict_json((folder / "stdout.json").read_text(encoding="utf-8"))["events"]
    frames = iter_run(folder, expected_steps=steps, trace_every=1)
    initial = next(frames)
    (group,) = initial["groups"]
    scene_data = initial["scene"]
    assert initial["model"] == "boids-2d-v14" and initial["moving"] == POPULATION
    assert len(scene_data["rectangles"]) == MAPS[scene] and not (scene_data["wind"] or scene_data["noise"])
    assert group["spawn"] == {"count": POPULATION, "center": list(START), "radius": 1, "seed": seed}
    assert group["command"] == {"type": "gather", "center": list(TARGET), "radius": TARGET_RADIUS}
    assert all(group["config"][key] == value for key, value in {**config, "dt": DT}.items())
    capture = seed == FIGURE_SEED and scene != "open"
    tracks = [[a["position"] for a in initial["agents"]]] if capture else []
    arrivals = {}
    midpoint = None
    gate_crossers = set()
    previous = initial
    for frame in frames:
        for threshold in ARRIVAL_THRESHOLDS:
            if frame["arrived"] * 100 >= threshold * POPULATION:
                arrivals.setdefault(threshold, frame["steps"])
        living = [a for a in frame["agents"] if a["state"] != "terminated"]
        if component_sizes is not None:
            links = adjacency([a["position"] for a in living], LINK_DISTANCE)
            component_sizes.append(max(map(len, connected_components(links)), default=0))
        if midpoint is None and living and sum(a["position"][0] for a in living) / len(living) >= 4:
            (metrics,) = frame_metrics(frame, link_distance=LINK_DISTANCE)
            midpoint = metrics["largest_component_initial_fraction"]
            if component_sizes is not None:
                assert component_sizes[-1] == round(midpoint * POPULATION)
        if scene == "narrow-gate":
            for old, new in zip(previous["agents"], frame["agents"], strict=True):
                x0, y0 = old["position"]
                x1, y1 = new["position"]
                if new["state"] != "terminated" and x0 < 4 <= x1:
                    y = y0 + (y1 - y0) * (4 - x0) / (x1 - x0)
                    # The 0.8 m opening leaves 0.3 m on either side of the centre for a body.
                    if abs(y) <= 0.4 - config["body_radius"]:
                        gate_crossers.add(new["uid"])
        if capture:
            tracks.append([a["position"] for a in frame["agents"]])
        previous = frame

    contacts = [event for event in events if event["type"] in ("obstacle_contact", "agent_contact")]
    victims = {uid for event in contacts for uid in event["agent_uids"]}
    assert victims == {a["uid"] for a in previous["agents"] if a["state"] == "terminated"}
    (final,) = frame_metrics(previous, link_distance=LINK_DISTANCE)
    row = {"map": scene, "seed": seed, "model": initial["model"], "agents": POPULATION,
           "dt_s": DT, "horizon_s": HORIZON, "link_distance_m": LINK_DISTANCE, **config,
           "arrived": previous["arrived"], "survived": POPULATION - previous["terminated"],
           "inside_target": round(final["inside_fraction"] * POPULATION) if final["inside_fraction"] else 0,
           "beyond_obstacles": sum(a["state"] != "terminated" and a["position"][0] >= 8
                                   for a in previous["agents"]),
           "gate_crossers": len(gate_crossers) if scene == "narrow-gate" else None,
           "wall_contacts": sum(e["type"] == "obstacle_contact" for e in contacts),
           "agent_contacts": sum(e["type"] == "agent_contact" for e in contacts),
           "first_contact_s": round(contacts[0]["time"], 9) if contacts else None,
           "largest_at_midpoint": midpoint, "largest_final": final["largest_component_initial_fraction"]}
    for threshold in ARRIVAL_THRESHOLDS:
        step = arrival_thresholds(initial, events, fraction=threshold / 100).get(group["uid"])
        assert step == arrivals.get(threshold), (scene, seed, weight, threshold)
        row[f"time_to_{threshold}_arrived_s"] = None if step is None else round(step * DT, 9)
    start = [(a["uid"], a["position"], a["velocity"]) for a in initial["agents"]]
    return row, start, (tracks, scene_data["rectangles"], previous["agents"])


def plot_tracks(path, cases):
    import matplotlib.pyplot as plt
    import numpy as np
    from matplotlib.patches import Circle, Rectangle

    fig, axes = plt.subplots(2, 3, figsize=(13.2, 6), sharex=True, sharey=True, layout="constrained")
    titles = {"rotated-block": "Повернутий блок", "staggered-blocks": "Два зміщені блоки",
              "narrow-gate": "Вузький прохід"}
    for (scene, weight), (case, shapes, agents) in cases.items():
        ax = axes[1 - weight, list(MAPS).index(scene) - 1]
        for shape in shapes:
            x, y = shape["center"]
            w, h = shape["width"], shape["height"]
            ax.add_patch(Rectangle((x - w / 2, y - h / 2), w, h, angle=shape["angle_degrees"],
                                   rotation_point="center", color="#39465a", zorder=2))
        for center, radius in ((START, 1), (TARGET, TARGET_RADIUS)):
            ax.add_patch(Circle(center, radius, fill=False, linestyle="--", color="#52647c", linewidth=1))
        color = "#007d72" if weight else "#ad461f"
        for line, agent in zip(np.asarray(case).transpose(1, 0, 2), agents, strict=True):
            dead = agent["state"] == "terminated"
            ax.plot(*line.T, color=color, alpha=.42, linewidth=.85)
            ax.scatter(*line[-1], color="#af301b" if dead else color, marker="x" if dead else "o",
                       s=16 if dead else 7, linewidths=1, zorder=3)
        avoidance = "увімкнено" if weight else "вимкнено"
        ax.set_title(f"{titles[scene]} · обхід {avoidance}")
        ax.set_aspect("equal")
        ax.set_xlim(-5.5, 14)
        ax.grid(alpha=.2)
        ax.label_outer()
    fig.supxlabel("x, м · пунктирні круги позначають старт і ціль")
    fig.supylabel("y, м")
    fig.suptitle(f"Рух до цілі · {POPULATION} агентів · початкове число генератора {FIGURE_SEED} · "
                 "хрестики позначають контакти")
    save_figure(fig, path, dpi=180)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--binary", type=Path, default=ROOT / "target" / "release" /
                        ("simulation.exe" if os.name == "nt" else "simulation"))
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    binary = args.binary.resolve(strict=True)
    binary_hash = hashlib.sha256(binary.read_bytes()).hexdigest()
    args.output.mkdir(parents=True)
    rows, starts, tracks = [], {}, {}
    for scene, weight, seed in itertools.product(MAPS, (1, 0), SEEDS):
        with TemporaryDirectory(dir=args.output) as temporary:
            row, start, track = run_trial(binary, Path(temporary), scene, seed, weight)
        assert starts.setdefault(seed, start) == start, (scene, seed, weight)
        rows.append(row)
        if track[0]:
            tracks[scene, weight] = track
    assert len(rows) == 48 and hashlib.sha256(binary.read_bytes()).hexdigest() == binary_hash
    results = {(row["map"], row["seed"], row["obstacle_weight"]): row for row in rows}
    for seed in SEEDS:
        on, off = (results["open", seed, weight] for weight in (1, 0))
        assert on == {**off, "obstacle_weight": 1}, seed
    write_csv(args.output / "obstacle-pilot.csv", rows)
    plot_tracks(args.output / "obstacle-pilot.png", tracks)
    (args.output / "binary-sha256.txt").write_text(binary_hash + "\n", encoding="ascii")
    print(f"{len(rows)} paired trials validated")


if __name__ == "__main__":
    main()
