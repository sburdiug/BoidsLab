"""Repeat the four Free Boids settings and test Gather weights on paired starts."""

import argparse
import hashlib
import itertools
import os
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from statistics import mean, median
from tempfile import TemporaryDirectory

from coursework import (
    OPERATING_REGION_SEEDS, ROOT, operating_region_cases, operating_region_summary,
    run_cases, save_figure, write_csv,
)
from coursework_obstacles import DT, HORIZON, MAPS, POPULATION, run_trial


SEEDS = range(610001, 610013)
TIMES = (60, 100, 150, 300)
WEIGHTS = (5, 10, 15, 20)


def free_cases():
    for case in operating_region_cases():
        if case.seed == OPERATING_REGION_SEEDS[0]:
            for seed in SEEDS:
                yield case._replace(seed=seed, checkpoints_s=TIMES)


def gather_trial(binary, output, case):
    scene, weight, seed = case
    sizes = []
    with TemporaryDirectory(dir=output) as folder:
        row, start, _ = run_trial(binary, Path(folder), scene, seed, 1, command_weight=weight,
                                  component_sizes=sizes)
    assert len(sizes) == round(HORIZON / DT)
    assert sizes[-1] == round(row["largest_final"] * POPULATION)
    row["min_component"] = min(sizes)
    row["steps_below_16"] = sum(size < 16 for size in sizes)
    row["time_below_16_s"] = round(row["steps_below_16"] * DT, 9)
    return row, start, sizes


def gather_cases(binary, output):
    rows, starts, histories = [], {}, []
    cases = itertools.product(MAPS, WEIGHTS, SEEDS)
    with ProcessPoolExecutor(max_workers=10) as pool:
        for row, start, sizes in pool.map(gather_trial, itertools.repeat(binary), itertools.repeat(output), cases):
            seed = row["seed"]
            assert starts.setdefault(seed, start) == start, seed
            rows.append(row)
            first = 1
            for size, steps in itertools.groupby(sizes):
                last = first + len(list(steps)) - 1
                histories.append({"map": row["map"], "command_weight": row["command_weight"], "seed": seed,
                                  "first_step": first, "last_step": last, "component_size": size})
                first = last + 1
            if len(rows) % 48 == 0:
                print(f"{len(rows)}/192 validated Gather trials", flush=True)
    write_csv(output / "followup-components.csv", histories)
    return rows


def free_summary(rows):
    reports = list(operating_region_summary(rows))
    assert len(reports) == 4
    for report in reports:
        trials = [r for r in rows if (r["spawn_m"], r["speed_m_s"]) == (report["spawn_m"], report["speed_m_s"])]
        assert {r["seed"] for r in trials} == set(SEEDS)
        for t in TIMES:
            key = f"stable_80_at_{t}_s"
            report[key] = sum(r[key] for r in trials)
    return reports


def gather_summary(rows):
    for (scene, weight), group in itertools.groupby(rows, key=lambda r: (r["map"], r["command_weight"])):
        trials = list(group)
        assert sorted(r["seed"] for r in trials) == list(SEEDS)
        t90 = [r["time_to_90_arrived_s"] for r in trials if r["time_to_90_arrived_s"] is not None]
        dips = [r for r in trials if r["min_component"] < 16]
        missed = [r for r in dips if r["largest_at_midpoint"] is not None
                  and min(r["largest_at_midpoint"], r["largest_final"]) >= .8]
        yield {
            "map": scene, "command_weight": weight, "trials": len(trials),
            "inside_fraction": mean(r["inside_target"] for r in trials) / POPULATION,
            "arrived_fraction": mean(r["arrived"] for r in trials) / POPULATION,
            "reached_90": len(t90), "median_time_to_90_s": round(median(t90), 9) if t90 else None,
            "agent_contacts": sum(r["agent_contacts"] for r in trials),
            "wall_contacts": sum(r["wall_contacts"] for r in trials),
            "min_component": min(r["min_component"] for r in trials),
            "ever_below_16": len(dips), "missed_at_both_checks": len(missed),
            "median_time_below_16_s": median(r["time_below_16_s"] for r in trials),
        }


def gather_pairs(rows):
    lookup = {(r["map"], r["command_weight"], r["seed"]): r for r in rows}
    assert len(lookup) == len(rows)
    for scene, seed in itertools.product(MAPS, SEEDS):
        a, b = (lookup[scene, w, seed] for w in (5, 15))
        t1, t2 = a["time_to_90_arrived_s"], b["time_to_90_arrived_s"]
        yield {"map": scene, "seed": seed, "inside_delta": b["inside_target"] - a["inside_target"],
               "time_to_90_delta_s": round(t2 - t1, 9) if None not in (t1, t2) else None,
               "time_below_16_delta_s": round(b["time_below_16_s"] - a["time_below_16_s"], 9)}


def plot_results(path, free, gather):
    import matplotlib.pyplot as plt
    from matplotlib.colors import LinearSegmentedColormap

    fig, axes = plt.subplots(1, 3, figsize=(12, 3.2), layout="constrained")
    maps = ["Відкрите поле", "Повернутий блок", "Два зміщені блоки", "Вузький прохід"]
    labels = [f'{r["spawn_m"]} м · {r["speed_m_s"]} м/с'.replace(".", ",") for r in free]
    panels = [
        ("Критерій формування\nв останні 3 с, із 12 прогонів", labels, TIMES, "Час перевірки, с",
         [r[f"stable_80_at_{t}_s"] for r in free for t in TIMES], 12, "#153c6b"),
        ("Центри в цільовому крузі\nна 60-й секунді, %", maps, WEIGHTS, "Вага команди",
         [100 * r["inside_fraction"] for r in gather], 100, "#00685f"),
        ("Найбільша компонента хоча б\nраз менша за 16, із 12 прогонів", [], WEIGHTS, "Вага команди",
         [r["ever_below_16"] for r in gather], 12, "#963917"),
    ]
    for ax, (title, names, ticks, label, values, vmax, color) in zip(axes, panels, strict=True):
        cmap = LinearSegmentedColormap.from_list("scale", ["#edf2f6", color])
        ax.imshow([values[i:i+4] for i in range(0, 16, 4)], cmap=cmap, vmin=0, vmax=vmax, aspect="auto")
        ax.set_title(title, fontsize=11, pad=9, weight="bold", color="#1e3348")
        ax.set_xticks(range(4), ticks)
        ax.set_yticks(range(len(names)), names)
        ax.set_xlabel(label)
        ax.tick_params(length=0, pad=6)
        ax.spines[:].set_visible(False)
        for i, value in enumerate(values):
            text = f"{value:.2f}".replace(".", ",") if vmax == 100 else str(value)
            ax.text(i % 4, i // 4, text, va="center", ha="center", weight="bold",
                    color="white" if value >= .61 * vmax else "#122338")
    save_figure(fig, path, dpi=180)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--binary", type=Path, default=ROOT / "target" / "release" /
                        ("simulation.exe" if os.name == "nt" else "simulation"))
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    binary = args.binary.resolve(strict=True)
    digest = hashlib.sha256(binary.read_bytes()).hexdigest()
    output = args.output
    output.mkdir(parents=True)
    os.environ["BOIDSLAB_LOG"] = "off"
    free, _ = run_cases(free_cases(), binary, output)
    assert len(free) == 48
    write_csv(output / "followup-free.csv", free)
    gather = gather_cases(binary, output)
    assert len(gather) == 192 and hashlib.sha256(binary.read_bytes()).hexdigest() == digest
    write_csv(output / "followup-gather.csv", gather)
    (output / "binary-sha256.txt").write_text(digest + "\n", encoding="ascii")
    free_report = free_summary(free)
    gather_report = list(gather_summary(gather))
    write_csv(output / "followup-free-summary.csv", free_report)
    write_csv(output / "followup-gather-summary.csv", gather_report)
    write_csv(output / "followup-pairs.csv", list(gather_pairs(gather)))
    plot_results(output / "followup.png", free_report, gather_report)


if __name__ == "__main__":
    main()
