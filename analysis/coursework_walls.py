"""Compare Gather at touching obstacles before and after the wall fix."""
import argparse
import itertools
import json
import math
import os
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory

from coursework import save_figure, write_csv

PATHS = {
    "single": [(4, -3), (4, 3)],
    "split": [(4, -3 + i / 4) for i in range(25)],
    "bend": [(4.4, -3), (4, -1), (4.2, 0.2), (4, 1.5), (4.4, 3)],
    "corner": [(3, -3), (4, -3), (4, 3)],
    "jitter": [(4 + 0.025 * math.sin(i * 1.7), -3 + i / 4) for i in range(25)],
}
PLOTS = {"split": "Пряма з 24 частин", "bend": "Ламана стіна", "corner": "Г-подібна стіна"}


def scene_text(points):
    lines = ["SWARM_SCENE_V1"]
    for (x, y), (a, b) in itertools.pairwise(points):
        length = math.hypot(a - x, b - y) + 0.2
        angle = math.atan2(b - y, a - x)
        lines.append(f"obstacle {(x + a)/2} {(y + b)/2} 0.2 {length} {angle}")
    return "\n".join(lines) + "\n"


def plot(output, traces):
    import matplotlib.pyplot as plt
    from matplotlib.patches import Circle
    import numpy as np

    fig, axes = plt.subplots(2, 3, figsize=(14, 5.8), sharex=True, sharey=True, layout="constrained")
    for col, (name, title) in enumerate(PLOTS.items()):
        for row, (version, label, color) in enumerate([
            ("before", "До", "#ad481d"), ("after", "Після", "#00776e")
        ]):
            ax = axes[row, col]
            frames = traces[name, version]
            tracks = np.array([[a["position"] for a in f["agents"]] for f in frames])
            ax.plot(tracks[:, :, 0], tracks[:, :, 1], color=color, alpha=0.46, linewidth=0.8)
            ax.scatter(*tracks[-1].T, s=12, color=color, edgecolors="white", linewidths=0.35, zorder=4)
            ax.plot(*zip(*PATHS[name]), color="#25334a", linewidth=3, solid_capstyle="projecting")
            for center, radius in [((-4, 0), 1), ((12, 0), 1.5)]:
                ax.add_patch(Circle(center, radius, fill=False, linestyle="--", edgecolor="#64748b"))
            ax.set(xlim=(-6, 14), ylim=(-5, 5), aspect="equal")
            ax.set_xticks([-4, 0, 4, 8, 12])
            ax.set_yticks([-4, 0, 4])
            ax.grid(alpha=0.14)
            ax.set_title(f"{title}   ·   {frames[-1]['arrived']}/20", color=color, weight="bold")
            if not col:
                ax.set_ylabel(label + "  ·  y, м")
            if row:
                ax.set_xlabel("x, м")
    fig.suptitle("Збір за 60 с   ·   зерно 42   ·   точками позначено кінцеві положення", fontsize=15)
    save_figure(fig, output / "walls.png", dpi=160)
    plt.close(fig)


def trial(binary, scene, n, seed, center, goal, show=False):
    with TemporaryDirectory() as folder:
        trace = Path(folder) / "trace.jsonl"
        args = [binary, "--scene", scene, "--steps", "600", "--dt", "0.1",
                "--group", *map(str, center), str(n), "1", str(seed), "boids",
                "--gather", *map(str, goal), "1.5", "--trace", trace,
                "--trace-every", "1" if show else "600"]
        result = json.loads(subprocess.check_output(
            args, timeout=60, env={**os.environ, "BOIDSLAB_LOG": "off"}))
        with trace.open(encoding="utf-8") as file:
            frames = [json.loads(line) for line in file]
    start = [(a["position"], a["velocity"]) for a in frames[0]["agents"]]
    assert len(start) == n and frames[0]["steps"] == 0
    assert result["steps"] == frames[-1]["steps"] == 600
    assert all(result[key] == frames[-1][key] for key in ("arrived", "terminated"))
    return start, result, frames


def freehand_trials(versions, output):
    scene = Path(__file__).parent / "experiments/walls/freehand.swarm"
    rows, starts = [], {}
    for goal, seed in itertools.product([(1.5, 2.2), (1, 3), (1, 0), (2, -2)], (42, 7, 619)):
        row = dict(goal_x=goal[0], goal_y=goal[1], seed=seed)
        for version, binary in versions:
            start, result, _ = trial(binary, scene, 20, seed, (-7, 2.2), goal)
            assert starts.setdefault(seed, start) == start
            for key in ("arrived", "terminated"):
                row[f"{version}_{key}"] = result[key]
            for kind in ("agent_contact", "obstacle_contact"):
                row[f"{version}_{kind}s"] = sum(e["type"] == kind for e in result["events"])
        rows.append(row)
    write_csv(output / "freehand.csv", rows)
    print(f"{len(rows)} paired freehand trials verified")


def compare(before, after, output):
    output.mkdir(parents=True, exist_ok=True)
    versions = (("before", before), ("after", after))
    rows, traces, starts = [], {}, {}
    for name, points in PATHS.items():
        scene = output / f"{name}.swarm"
        scene.write_text(scene_text(points), encoding="utf-8")
        for n, seed in itertools.product((1, 20), (42, 7, 619)):
            row = {"agents": n, "seed": seed, "wall": name}
            for version, binary in versions:
                show = name in PLOTS and n == 20 and seed == 42
                start, result, frames = trial(binary, scene, n, seed, (-4, 0), (12, 0), show)
                assert starts.setdefault((seed, n), start) == start
                assert len(frames[0]["scene"]["rectangles"]) == len(points) - 1
                for key in ("arrived", "terminated"):
                    row[f"{version}_{key}"] = result[key]
                if show:
                    assert len(frames) == 601
                    traces[name, version] = frames
            rows.append(row)
    write_csv(output / "walls.csv", rows)
    plot(output, traces)
    print(f"{len(rows)} paired wall trials verified")
    freehand_trials(versions, output)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ("before", "after", "output"):
        parser.add_argument("--" + key, type=Path, required=True)
    compare(**vars(parser.parse_args()))
