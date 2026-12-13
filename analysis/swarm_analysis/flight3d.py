"""Validate simulation3d JSONL and report XYZ trajectories without projecting away contacts."""
import argparse
import csv
import math
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle
import numpy as np

from .reader import InvalidOutput, natural, strict_json


def vector(value):
    return isinstance(value, list) and len(value) == 3 and all(type(x) in (int, float) for x in value)


def read_trace(path):
    previous = None
    frames = []
    lost = set()
    with Path(path).open(encoding="utf-8") as source:
        for i, line in enumerate(source):
            try:
                f = strict_json(line)
                if (f["model"], f["dimension"], f["schema_version"]) != ("boids-3d-v1", 3, 1):
                    raise InvalidOutput("expected boids-3d-v1")
                if (not line.endswith("\n") or f["steps"] != i or not natural(f["horizon"])
                        or f["dt"] <= 0 or not math.isclose(f["time"], i * f["dt"], abs_tol=1e-10)):
                    raise InvalidOutput("incomplete frame or invalid time")
                agents = f["agents"]
                ids = [a["uid"] for a in agents]
                if not ids or not all(map(natural, ids)) or len(set(ids)) != len(ids):
                    raise InvalidOutput("invalid agent IDs")
                enclosed = f.get("enclosed_goal", False)
                if type(enclosed) is not bool or (enclosed and f["command"]["type"] == "free"):
                    raise InvalidOutput("invalid enclosed goal")
                signature = ids, enclosed, [f[k] for k in ("seed", "horizon", "dt", "floor", "ceiling", "radius",
                                                  "speed", "view", "avoid", "command")]
                if previous is not None and previous != signature:
                    raise InvalidOutput("unexpected change in static scene")
                previous = signature
                cmd = f["command"]
                if cmd["type"] == "gather":
                    if not vector(cmd["center"]) or cmd["radius"] <= 0:
                        raise InvalidOutput("invalid gathering sphere")
                elif cmd["type"] == "route":
                    if len(cmd["points"]) < 2 or not all(map(vector, cmd["points"])) or cmd["width"] <= 0:
                        raise InvalidOutput("invalid route")
                elif cmd["type"] != "free":
                    raise InvalidOutput("unsupported command")
                for event in f["contacts"]:
                    if not i or not (i-1)*f["dt"]-1e-8 <= event["time"] <= f["time"]+1e-8:
                        raise InvalidOutput("invalid contact time")
                    lost.add(event["uid"])
                    if event["other"] is not None:
                        lost.add(event["other"])
                for a in agents:
                    if not vector(a["position"]) or not vector(a["velocity"]):
                        raise InvalidOutput("expected XYZ position and velocity")
                    if a["state"] not in ("moving", "arrived", "terminated") or type(a["clearance"]) not in (int, float):
                        raise InvalidOutput("invalid state or clearance")
                if lost != {a["uid"] for a in agents if a["state"] == "terminated"}:
                    raise InvalidOutput("contacts disagree with terminated agents")
                frames.append(f)
            except (KeyError, TypeError, ValueError, OverflowError) as exc:
                raise InvalidOutput(f"line {i+1} — {exc}") from exc
    if not frames or len(frames) != frames[-1]["horizon"] + 1:
        raise InvalidOutput("trace ends before or after horizon")
    return frames


def report(path, output):
    frames = read_trace(path)
    last = frames[-1]
    command = last["command"]
    times = [f["time"] for f in frames]
    positions = np.array([[a["position"] for a in f["agents"]] for f in frames])
    paths = np.linalg.norm(np.diff(positions, axis=0), axis=2).sum(axis=0)
    contacts = sum(len(f["contacts"]) for f in frames)
    arrived = sum(a["state"] == "arrived" for a in last["agents"])
    settled = "Зупинились зовні" if last.get("enclosed_goal") else "Прибули"
    n = len(last["agents"])
    inside = ""
    if command["type"] == "gather":
        count = sum(a["state"] != "terminated" and math.dist(a["position"], command["center"]) <= command["radius"]
                    for a in last["agents"])
        inside = f"У сфері {count}/{n}     •     "
    output = Path(output)
    output.mkdir(parents=True, exist_ok=False)
    with (output / "agents.csv").open("x", encoding="utf-8", newline="") as out:
        rows = csv.writer(out)
        rows.writerow(["uid", "state", "path_m", "min_z_m", "max_z_m", "min_sampled_clearance_m"])
        for j, a in enumerate(last["agents"]):
            z = positions[:, j, 2]
            rows.writerow([a["uid"], a["state"], paths[j], min(z), max(z),
                           min(f["agents"][j]["clearance"] for f in frames)])

    fig, axes = plt.subplots(2, 2, figsize=(12, 8))
    fig.subplots_adjust(left=.075, right=.97, top=.82, bottom=.12, hspace=.45, wspace=.23)
    fig.text(.075, .93, "BoidsLab   /   3D", fontsize=20, weight="bold", color="#163447")
    fig.text(.075, .875, f'{command["type"].upper()}     •     seed {last["seed"]}     •     {times[-1]:g} с'
             f'     •     {settled} {arrived}/{n}     •     {inside}Контактів {contacts}     •     Макс. Z {positions[:, :, 2].max():.2f} м',
             color="#33576d", fontsize=12)
    for ax in axes.flat:
        ax.spines[["top", "right"]].set_visible(False)
        ax.spines[["bottom", "left"]].set_color("#93adba")
        ax.tick_params(colors="#33576d")
        ax.grid(alpha=.22)
        ax.set_axisbelow(True)
    for ax, (x, y) in zip(axes.flat, [(0, 1), (0, 2), (1, 2)]):
        if command["type"] != "free":
            if command["type"] == "route":
                points = np.asarray(command["points"])
                ax.plot(points[:, x], points[:, y], "--", color="#cd8722", lw=1.5)
                target, radius = points[-1], command["width"]/2
            else:
                target, radius = command["center"], command["radius"]
            ax.add_patch(Circle((target[x], target[y]), radius, fc="#fff3d4", ec="#ce8c2f", lw=1.2))
        ax.plot(positions[:, :, x], positions[:, :, y], color="#216681", alpha=.52, lw=1.1)
        ax.scatter(positions[0, :, x], positions[0, :, y], s=18, c="#203345", zorder=3)
        ax.scatter(positions[-1, :, x], positions[-1, :, y], s=20, zorder=3,
                   c=["#c64050" if a["state"] == "terminated" else "#008f72" for a in last["agents"]])
        ax.set(xlabel="XYZ"[x]+" (м)", ylabel="XYZ"[y]+" (м)")
        ax.set_aspect("equal", adjustable="datalim")
        ax.margins(.13)
    ax = axes[1, 1]
    for j in range(n):
        end = next((i+1 for i, f in enumerate(frames) if f["agents"][j]["state"] == "terminated"), len(times))
        ax.plot(times[:end], positions[:end, j, 2], color="#147e74", alpha=.57, lw=1.1,
                marker="." if end == 1 else None)
    ax.set(xlabel="Час (с)", ylabel="Висота Z (м)")
    fig.text(.075, .032, "Темні точки — старт, зелені — кінець, червоні — зіткнення. Контакти визначено в 3D.",
             color="#33576d", fontsize=10)
    fig.savefig(output / "projections.png", dpi=140)
    plt.close(fig)
    (output / "report.md").write_text(
        f'# BoidsLab 3D · {command["type"]}\n\nДжерело `{Path(path).name}`, seed {last["seed"]}, '
        f'{last["steps"]} кроків по {last["dt"]} с.\n\n'
        f'{inside}{settled} {arrived}/{n}. Вибули {sum(a["state"] == "terminated" for a in last["agents"])}/{n}. '
        f'Контактів {contacts}. Середній шлях на одного агента зі стартової групи — {paths.mean():.3f} м.\n\n'
        '![Проєкції траєкторій та висота](projections.png)\n\n'
        '[Показники агентів](agents.csv). Мінімальний зазор виміряно в записаних кадрах. '
        'Контакти враховано протягом усього кроку.\n', encoding="utf-8")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trace", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    try:
        report(args.trace, args.output)
    except (OSError, InvalidOutput) as error:
        parser.error(str(error))
