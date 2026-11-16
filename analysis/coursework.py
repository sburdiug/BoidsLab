"""Reproduce the Free Boids coursework experiments using the simulation CLI."""

import argparse
import csv
import hashlib
import itertools
import os
import subprocess
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from statistics import median
from tempfile import TemporaryDirectory
from typing import NamedTuple

import numpy as np

from swarm_analysis.metrics import connected_components, frame_metrics, update_formation
from swarm_analysis.reader import iter_run, strict_json


DT = 0.1
STEPS = 600
BODY = 0.1
SEPARATION = 0.3
TURN = 0.1
LINK = 1.0
THRESHOLDS = (70, 80, 90)
SEEDS = (7, 42, 99, 123, 2026, 31415)
PROFILES = ((20, 3, 0.25), (20, 3, 1), (20, 1, 1))
DENSE_VIEWS = (1, 2, 3, 4)
DENSE_SPEEDS = (0.1, 0.15, 0.25, 0.5, 1, 2)
ROOT = Path(__file__).resolve().parents[1]


class Case(NamedTuple):
    agents: int
    spawn_m: float
    view_m: float
    speed_m_s: float
    separation: float
    alignment: float
    cohesion: float
    seed: int


def view_speed_cases():
    for view, speed, weights, seed in itertools.product(DENSE_VIEWS, DENSE_SPEEDS, PROFILES, SEEDS):
        yield Case(80, 3, view, speed, *weights, seed)
    for view, weights, seed in itertools.product((4, 6, 10, 16), PROFILES, SEEDS):
        yield Case(100, 20, view, 0.5, *weights, seed)


def adjacency(positions, radius):
    points = np.asarray(positions).reshape(-1, 2)
    links = np.linalg.norm(points[:, None] - points[None, :], axis=2) <= radius
    np.fill_diagonal(links, False)
    return links


def trial(case, binary, output):
    config = {"dt": DT, "body_radius": BODY, "separation_radius": SEPARATION, "turn_response": TURN,
              "neighbor_radius": case.view_m, "speed": case.speed_m_s,
              "separation_weight": case.separation, "alignment_weight": case.alignment,
              "cohesion_weight": case.cohesion}
    flags = [value for key, number in config.items() if key != "dt"
             for value in ("--" + key.replace("_", "-"), str(number))]
    args = ["--steps", str(STEPS), "--dt", str(DT), "--group", "0", "0",
            str(case.agents), str(case.spawn_m), str(case.seed), "boids", *flags]
    with TemporaryDirectory(dir=output) as directory:
        folder = Path(directory)
        with (folder / "stdout.json").open("wb") as stdout:
            subprocess.run([str(binary), *args, "--trace", str(folder / "trace.jsonl")],
                           stdout=stdout, check=True, timeout=120)
        return measure(case, config, folder)


def measure(case, config, folder):
    formation = {threshold: {"command": "flock", "formation_start": None, "time_to_formation": None}
                 for threshold in THRESHOLDS}
    best_aligned_component = 0
    peak_polarization = 0.0
    for frame in iter_run(folder, expected_steps=STEPS, trace_every=1):
        if frame["steps"] == 0:
            (group,) = frame["groups"]
            assert all(group["config"][key] == value for key, value in config.items()), case
            assert group["spawn"] == {"count": case.agents, "center": [0, 0],
                                      "radius": case.spawn_m, "seed": case.seed}, case
            assert group["command"] == {"type": "flock"} and frame["model"] == "boids-2d-v14", case
            assert frame["scene"] == {"rectangle": None, "rectangles": [], "wind": [], "noise": []}, case
            assert frame["moving"] == case.agents, case
            initial = [(a["uid"], a["position"], np.array(a["velocity"]) / case.speed_m_s)
                       for a in frame["agents"]]
            links = adjacency([position for _, position, _ in initial], case.view_m)
            seen = int(links.any(axis=1).sum())
            view_component = max(map(len, connected_components(links)))

        (row,) = frame_metrics(frame, link_distance=LINK)
        living = case.agents - frame["terminated"]
        largest = round(living * (row["largest_component_fraction"] or 0))
        polarization = row["polarization"]
        if polarization is not None:
            peak_polarization = max(peak_polarization, polarization)
            if polarization >= 0.8 and row["moving_vectors"] >= 0.8 * living:
                best_aligned_component = max(best_aligned_component, largest)
        for threshold, state in formation.items():
            update_formation(state, row, 1, initial_fraction=threshold / 100)

    raw = strict_json((folder / "stdout.json").read_text(encoding="utf-8"))
    result = {**case._asdict(), "initial_with_neighbors": seen, "initial_view_component": view_component,
              "peak_polarization": peak_polarization, "peak_aligned_component": best_aligned_component,
              "survivors": living, "largest_component": largest, "polarization": polarization,
              "contacts": sum(event["type"] == "agent_contact" for event in raw["events"])}
    for threshold, state in formation.items():
        time = state["time_to_formation"]
        result[f"formed_{threshold}_s"] = None if time is None else round(time, 9)
    return result, initial


def run_cases(cases, binary, output):
    cases = list(cases)
    assert cases and len(cases) == len(set(cases))
    starts = {}
    rows = []
    with ProcessPoolExecutor(max_workers=min(10, len(cases))) as pool:
        for count, (row, initial) in enumerate(
                pool.map(trial, cases, itertools.repeat(binary), itertools.repeat(output)), 1):
            key = (row["agents"], row["spawn_m"], row["seed"])
            previous = starts.setdefault(key, initial)
            assert [(uid, p) for uid, p, _ in initial] == [(uid, p) for uid, p, _ in previous], key
            np.testing.assert_allclose([h for _, _, h in initial], [h for _, _, h in previous],
                                       rtol=0, atol=1e-12, err_msg=str(key))
            assert all(0 <= row[f"formed_{t}_s"] <= STEPS * DT
                       for t in THRESHOLDS if row[f"formed_{t}_s"] is not None), row
            times = [float("inf") if row[f"formed_{t}_s"] is None else row[f"formed_{t}_s"] for t in THRESHOLDS]
            assert times == sorted(times), row
            rows.append(row)
            if count % 36 == 0 or count == len(cases):
                print(f"{count}/{len(cases)} validated trials", flush=True)
    return rows


def write_csv(path, rows):
    with path.open("w", encoding="utf-8", newline="") as target:
        writer = csv.DictWriter(target, fieldnames=rows[0].keys(), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def view_speed_figure(path, rows):
    import matplotlib.pyplot as plt

    counts = {key: [] for key in itertools.product(PROFILES, DENSE_VIEWS, DENSE_SPEEDS)}
    for row in rows:
        if row["agents"] == 80:
            key = ((row["separation"], row["alignment"], row["cohesion"]), row["view_m"], row["speed_m_s"])
            counts[key].append(row["formed_80_s"])
    fig, axes = plt.subplots(1, len(PROFILES), figsize=(13, 3.5), layout="constrained", sharey=True)
    for ax, weights in zip(axes, PROFILES):
        matrix = [[counts[weights, view, speed] for speed in DENSE_SPEEDS] for view in DENSE_VIEWS]
        rates = [[sum(t is not None for t in times) / len(times) for times in line] for line in matrix]
        image = ax.imshow(rates, vmin=0, vmax=1, cmap="YlGnBu", origin="lower")
        for y, line in enumerate(matrix):
            for x, times in enumerate(line):
                formed = [time for time in times if time is not None]
                label = f"{len(formed)}/{len(times)}"
                if formed:
                    label += f"\n{median(formed):.1f} с".replace(".", ",")
                ax.text(x, y, label, ha="center", va="center",
                        color="white" if rates[y][x] > 0.6 else "#172530", fontsize=9)
        ax.set_title("Ваги " + " / ".join(str(weight).replace(".", ",") for weight in weights))
        ax.set(xticks=range(len(DENSE_SPEEDS)), xticklabels=[str(speed).replace(".", ",") for speed in DENSE_SPEEDS],
               xlabel="Швидкість, м/с", yticks=range(len(DENSE_VIEWS)), yticklabels=DENSE_VIEWS)
    axes[0].set_ylabel("Радіус огляду, м")
    fig.colorbar(image, ax=axes, label="Частка сформованих роїв", shrink=0.85)
    fig.savefig(path, dpi=165)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("study", choices=("view-speed",))
    parser.add_argument("--binary", type=Path,
                        default=ROOT / "target" / "release" / ("simulation.exe" if os.name == "nt" else "simulation"))
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--seed", type=int, choices=SEEDS, help="Reproduce the matched slice for a single seed.")
    args = parser.parse_args()
    binary = args.binary.resolve(strict=True)
    args.output.mkdir(parents=True)
    cases = [case for case in view_speed_cases() if args.seed is None or case.seed == args.seed]
    binary_hash = hashlib.sha256(binary.read_bytes()).hexdigest()
    rows = run_cases(cases, binary, args.output)
    assert hashlib.sha256(binary.read_bytes()).hexdigest() == binary_hash, "Simulator changed during the run."
    write_csv(args.output / "view-speed.csv", rows)
    view_speed_figure(args.output / "coursework-view-speed.png", rows)
    (args.output / "binary-sha256.txt").write_text(binary_hash + "\n", encoding="ascii")


if __name__ == "__main__":
    main()
