"""Reproduce the Free Boids coursework experiments using the simulation CLI."""

import argparse
import csv
import hashlib
import itertools
import math
import os
import subprocess
from concurrent.futures import ProcessPoolExecutor
from contextlib import nullcontext
from pathlib import Path
from statistics import mean, median
from tempfile import TemporaryDirectory
from typing import NamedTuple

import numpy as np

from swarm_analysis.metrics import (
    FORMATION_CONNECTED, FORMATION_POLARIZATION, FORMATION_SECONDS, PROXIMITY_MULTIPLIERS,
    connected_components, frame_metrics, update_formation,
)
from swarm_analysis.reader import iter_run, strict_json


DT = 0.1
STEPS = 600
LONG_CHECKPOINTS = (60, 120, 180, 300)
BODY = 0.1
SEPARATION = 0.3
TURN = 0.1
LINK = 1.0
THRESHOLDS = (70, 80, 90)
SEEDS = (7, 42, 99, 123, 2026, 31415)
FORMATION_SEEDS = (101, 223, 271, 619, 777, 941, 1777, 3037, 4096, 8191, 16180, 65521)
VALIDATION_SEEDS = (46127, 89387, 110503, 174721, 247247, 312319, 391271, 432451,
                    553303, 627449, 751567, 994733)
TRANSFER_SEEDS = (17011, 27011, 37003, 47017)
CONFIRMATION_SEEDS = (810001, 810013, 810029, 810041, 810053, 810067,
                      810079, 810091, 810109, 810121, 810137, 810149)
OPERATING_REGION_SEEDS = (1010003, 1010011, 1010027, 1010033, 1010049, 1010063,
                          1010081, 1010093, 1010101, 1010119, 1010131, 1010147)
TRANSFER_PROFILES = ((20, 3, 1), (4, 2, 0.75), (10, 1, 3))
TRANSFER_SPEEDS = (0.2, 0.6)
TRANSFER_TURNS = (0.05, 0.20)
VALIDATION_CELLS = ((3, .5, .1, 1), (3, 3, .1, 1), (30, 15, 1, 1),
                    (30, 30, 1, 1), (30, 30, 1, .25))
SNAPSHOT_SECONDS = (0, 1, 3, 5, 6, 60)
SNAPSHOT_STEPS = {round(t / DT) for t in SNAPSHOT_SECONDS}
PROFILES = ((20, 3, 0.25), (20, 3, 1), (20, 1, 1))
VIEW_SPEED_PROFILES = ((20, 3, 1), (20, 1, 3), (10, 1, 3), (10, 3, 3), (10, 3, 1))
REFERENCE = (80, 3, 3, 0.1, 20, 3, 1)
DENSE_VIEWS = (1, 2, 3, 4)
DENSE_SPEEDS = (0.1, 0.15, 0.25, 0.5, 1, 2)
RULE_WEIGHTS = ((0, 5, 10, 20), (0, 1, 3), (0, 1, 3, 6))
REFINED_WEIGHTS = ((0, 1, 2, 3, 4, 5, 10, 20), (1, 2, 3), (0, 0.25, 0.5, 0.75, 1, 1.5, 2, 3))
SCALED_REFERENCE = ((10, 1.5, 0.5), (40, 6, 2))
SEPARATION_RADII = (0.25, SEPARATION, 0.35, 0.4, 0.5, 0.6, REFERENCE[2])
POPULATIONS = (10, 20, 40, 80, 120)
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
    separation_radius_m: float | None = None
    scaled_link_m: float | None = None
    horizon_s: int | None = None
    dt_s: float | None = None
    link_m: float | None = None
    snapshots_s: tuple | None = None
    turn_response: float | None = None
    checkpoints_s: tuple[int, ...] | None = None


def view_speed_cases():
    for view, speed, weights, seed in itertools.product(DENSE_VIEWS, DENSE_SPEEDS, PROFILES, SEEDS):
        yield Case(80, 3, view, speed, *weights, seed)
    for view, weights, seed in itertools.product((4, 6, 10, 16), PROFILES, SEEDS):
        yield Case(100, 20, view, 0.5, *weights, seed)


def view_speed_profile_cases():
    for weights, view, speed, seed in itertools.product(VIEW_SPEED_PROFILES, DENSE_VIEWS, DENSE_SPEEDS, SEEDS):
        yield Case(*REFERENCE[:2], view, speed, *weights, seed)


def view_formation_cases():
    profiles = dict.fromkeys((*VIEW_SPEED_PROFILES, *PROFILES))
    for weights, seed in itertools.product(profiles, SEEDS):
        yield Case(*REFERENCE[:2], 0.5, REFERENCE[3], *weights, seed)
    for view, seed in itertools.product((1.5, REFERENCE[2]), SEEDS):
        yield Case(*REFERENCE[:2], view, *REFERENCE[3:], seed)


def scale_cases():
    for spawn, view_ratio, speed, seed in itertools.product(
            (3, 20, 30, 100), (1/6, 0.5, 1), (0.1, 0.5, 1, 2), SEEDS):
        yield Case(REFERENCE[0], spawn, spawn * view_ratio, speed, *REFERENCE[4:], seed,
                   scaled_link_m=spawn / 3)


def formation_time_cases():
    for spawn, speeds in ((3, (0.1, 1)), (30, (1, 2))):
        for ratio, speed, cohesion, seed in itertools.product((1/6, 0.5, 1), speeds, (0.25, 1), SEEDS):
            yield Case(REFERENCE[0], spawn, spawn * ratio, speed, 20, 3, cohesion, seed,
                       horizon_s=LONG_CHECKPOINTS[-1])


def formation_cases():
    for speed, seed in itertools.product((REFERENCE[3], 0.15), FORMATION_SEEDS):
        yield Case(*REFERENCE[:3], speed, *REFERENCE[4:], seed)


def story_cases():
    for spawn, view, speed, seed, horizon, times in (
            (3, 0.5, 0.1, 99, 60, (0, 3, 6, 60)),
            (3, 1.5, 0.1, 99, 60, (0, 3, 11.2, 60)),
            (30, 15, 1, 42, 300, (0, 60, 94.3, 300)),
            (3, 3, 0.15, 619, 60, (0, 1, 5.4, 60))):
        yield Case(80, spawn, view, speed, *REFERENCE[4:], seed, horizon_s=horizon, snapshots_s=times)


def paired_cases():
    for speed in (0.1, 0.15):
        yield Case(*REFERENCE[:3], speed, *REFERENCE[4:], 619, horizon_s=60,
                   snapshots_s=(0, 1, 6, 60))


def validation_cases():
    assert set(VALIDATION_SEEDS).isdisjoint((*SEEDS, *FORMATION_SEEDS))
    for (spawn, view, speed, cohesion), seed in itertools.product(VALIDATION_CELLS, VALIDATION_SEEDS):
        yield Case(80, spawn, view, speed, 20, 3, cohesion, seed, horizon_s=300)


def parameter_transfer_cases():
    assert len(set(TRANSFER_SEEDS)) == 4
    assert set(TRANSFER_SEEDS).isdisjoint((*SEEDS, *FORMATION_SEEDS, *VALIDATION_SEEDS))
    cases = [
        Case(agents, spawn, 0.75 * spawn, speed, *weights, seed, horizon_s=150, link_m=LINK,
             turn_response=turn)
        for agents, spawn, speed, turn, weights, seed in itertools.product(
            (24, 48), (5, 12), TRANSFER_SPEEDS, TRANSFER_TURNS, TRANSFER_PROFILES, TRANSFER_SEEDS)
    ]
    assert len(cases) == len(set(cases)) == 192
    return cases


def parameter_transfer_long_cases():
    cases = [case._replace(horizon_s=300, checkpoints_s=(150, 300))
             for case in parameter_transfer_cases()
             if case.agents == 24 and case.turn_response == 0.20
             and (case.separation, case.alignment, case.cohesion) == TRANSFER_PROFILES[0]]
    assert len(cases) == 16
    return cases


def parameter_transfer_confirmation_cases():
    templates = (case for case in parameter_transfer_cases()
                 if (case.agents, case.spawn_m, case.speed_m_s, case.seed) == (48, 12, 0.6, TRANSFER_SEEDS[0])
                 and (case.separation, case.alignment, case.cohesion) in TRANSFER_PROFILES[:2])
    for case, dt, seed in itertools.product(templates, (DT, 0.025), CONFIRMATION_SEEDS):
        yield case._replace(seed=seed, dt_s=dt)


def operating_region_cases():
    assert len(set(OPERATING_REGION_SEEDS)) == 12
    assert set(OPERATING_REGION_SEEDS).isdisjoint(
        (*SEEDS, *FORMATION_SEEDS, *VALIDATION_SEEDS, *TRANSFER_SEEDS, *CONFIRMATION_SEEDS))
    templates = (case for case in parameter_transfer_long_cases() if case.seed == TRANSFER_SEEDS[0])
    for template, seed in itertools.product(templates, OPERATING_REGION_SEEDS):
        yield template._replace(seed=seed, dt_s=DT, separation_radius_m=SEPARATION, checkpoints_s=(300,))


def time_step_cases():
    for (spawn, view, speed, horizon), dt, seed in itertools.product(
            ((3, 3, 0.1, 60), (3, 3, 0.15, 60), (30, 15, 1, 180)),
            (0.1, 0.05, 0.025), SEEDS[:3]):
        yield Case(80, spawn, view, speed, *REFERENCE[4:], seed, horizon_s=horizon, dt_s=dt)


def time_step_long_cases():
    for case in time_step_cases():
        if case.horizon_s == 180:
            yield case._replace(horizon_s=300, checkpoints_s=(60, 180, 300))


def second_matched_turn(dt):
    return 1 - (1 - TURN) ** (dt / DT)


def turn_mode(dt, turn):
    if dt == DT:
        return "shared"
    return "fixed-per-step" if turn == TURN else "second-matched"


def turn_response_cases():
    for case in time_step_cases():
        if case.speed_m_s == REFERENCE[3]:
            continue
        case = case._replace(turn_response=TURN, checkpoints_s=(case.horizon_s,))
        yield case
        if case.dt_s != DT:
            yield case._replace(turn_response=second_matched_turn(case.dt_s))


def time_step_confirmation_cases():
    assert len(set(CONFIRMATION_SEEDS)) == 12
    assert set(CONFIRMATION_SEEDS).isdisjoint((*SEEDS, *FORMATION_SEEDS, *VALIDATION_SEEDS, *TRANSFER_SEEDS))
    modes = (case for case in turn_response_cases()
             if case.seed == SEEDS[0] and (case.dt_s != 0.025 or case.turn_response == TURN))
    for case, seed in itertools.product(modes, CONFIRMATION_SEEDS):
        yield case._replace(seed=seed, horizon_s=300, checkpoints_s=(300,))


def time_step_matched_cases():
    # Replay the two controls so run_cases checks all three initial states together.
    for case in time_step_confirmation_cases():
        if case.dt_s == DT:
            yield case
        elif case.dt_s == 0.025:
            yield case
            yield case._replace(turn_response=second_matched_turn(case.dt_s))


def time_step_anchor_cases():
    wide_cases = (case for case in validation_cases() if case.spawn_m == 30)
    for case in itertools.chain(formation_cases(), wide_cases):
        horizon = case.horizon_s or 60
        yield case._replace(dt_s=0.025, turn_response=TURN, horizon_s=horizon, checkpoints_s=(horizon,))


def time_step_speed_cases():
    for case in separation_radius_cases():
        if (case.speed_m_s, case.separation, case.separation_radius_m) == (0.25, 20, SEPARATION):
            for dt in (DT, 0.025):
                yield case._replace(dt_s=dt, turn_response=TURN, horizon_s=60, checkpoints_s=(60,))


def link_sensitivity_cases():
    for (spawn, view, speed), link, seed in itertools.product(
            ((3, 3, 0.1), (30, 15, 1)), (0.5, 1, 2), SEEDS[:3]):
        yield Case(80, spawn, view, speed, *REFERENCE[4:], seed, horizon_s=180, link_m=link)


def rule_cases():
    for (view, speed), weights, seed in itertools.product(
            ((4, 1), REFERENCE[2:4]), itertools.product(*RULE_WEIGHTS), SEEDS):
        yield Case(*REFERENCE[:2], view, speed, *weights, seed)
    for weights, seed in itertools.product(((20, 3, 1), (0, 3, 1), (20, 0, 1), (20, 3, 0)), FORMATION_SEEDS):
        yield Case(*REFERENCE[:4], *weights, seed)


def rule_window_cases():
    # Repeat only the matched rule ablations from table 8, recording the final window.
    for case in rule_cases():
        if case.seed in FORMATION_SEEDS:
            yield case._replace(horizon_s=60, checkpoints_s=(60,))


def refinement_cases():
    profiles = itertools.chain(itertools.product(*REFINED_WEIGHTS), SCALED_REFERENCE)
    for weights, seed in itertools.product(profiles, SEEDS):
        yield Case(*REFERENCE[:4], *weights, seed)


def separation_radius_cases():
    for speed, seed in itertools.product((REFERENCE[3], 0.25), FORMATION_SEEDS):
        scene = (*REFERENCE[:3], speed)
        yield Case(*scene, 0, 3, 1, seed, SEPARATION)
        for radius, weight in itertools.product(SEPARATION_RADII, (5, 20)):
            yield Case(*scene, weight, 3, 1, seed, radius)


def density_cases():
    for n in POPULATIONS:
        radii = dict.fromkeys((3, 3 * math.sqrt(n / 20)))
        for radius, seed in itertools.product(radii, FORMATION_SEEDS):
            yield Case(n, radius, *REFERENCE[2:], seed)


def density_view_cases():
    for case in density_cases():
        if case.agents == 80 and case.spawn_m == 6:
            for view in (case.view_m, case.spawn_m):
                yield case._replace(view_m=view, horizon_s=300, checkpoints_s=(60, 300))


def adjacency(positions, radius):
    points = np.asarray(positions).reshape(-1, 2)
    links = np.linalg.norm(points[:, None] - points[None, :], axis=2) <= radius
    np.fill_diagonal(links, False)
    return links


def trial(case, binary, output, capture=False, proximity=False, compare_living=False, keep_trace=False):
    separation_radius = SEPARATION if case.separation_radius_m is None else case.separation_radius_m
    dt = DT if case.dt_s is None else case.dt_s
    turn_response = TURN if case.turn_response is None else case.turn_response
    config = {"dt": dt, "body_radius": BODY, "separation_radius": separation_radius, "turn_response": turn_response,
              "neighbor_radius": case.view_m, "speed": case.speed_m_s,
              "separation_weight": case.separation, "alignment_weight": case.alignment,
              "cohesion_weight": case.cohesion}
    flags = [value for key, number in config.items() if key != "dt"
             for value in ("--" + key.replace("_", "-"), str(number))]
    steps = round((case.horizon_s or STEPS * DT) / dt)
    args = ["--steps", str(steps), "--dt", str(dt), "--group", "0", "0",
            str(case.agents), str(case.spawn_m), str(case.seed), "boids", *flags]
    if keep_trace:
        folder = output / f"speed-{case.speed_m_s:g}"
        folder.mkdir()
        directory_context = nullcontext(folder)
    else:
        directory_context = TemporaryDirectory(dir=output)
    with directory_context as directory:
        folder = Path(directory)
        with (folder / "stdout.json").open("wb") as stdout:
            subprocess.run([str(binary), *args, "--trace", str(folder / "trace.jsonl")],
                           stdout=stdout, check=True, timeout=120)
        return measure(case, config, folder, steps, capture, proximity, compare_living)


def measure(case, config, folder, steps, capture, proximity, compare_living):
    formation = {threshold: {"command": "flock", "formation_start": None, "time_to_formation": None}
                 for threshold in THRESHOLDS}
    living_formation = {"command": "flock", "formation_start": None, "time_to_formation": None}
    largest_at_living_formation = None
    best_aligned_component = 0
    peak_polarization = 0.0
    curve = []
    snapshots = []
    previous_pairs = {factor: set() for factor in PROXIMITY_MULTIPLIERS}
    episodes = dict.fromkeys(PROXIMITY_MULTIPLIERS, 0)
    checkpoints = {}
    checkpoint_times = case.checkpoints_s
    if checkpoint_times is None:
        checkpoint_times = LONG_CHECKPOINTS if case.horizon_s == LONG_CHECKPOINTS[-1] else ()
    checkpoint_steps = {round(time / config["dt"]): time for time in checkpoint_times}
    snapshot_steps = (SNAPSHOT_STEPS if case.snapshots_s is None
                      else {round(t / config["dt"]) for t in case.snapshots_s})
    for frame in iter_run(folder, expected_steps=steps, trace_every=1):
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

        close_pairs = {} if proximity else None
        (row,) = frame_metrics(frame, link_distance=case.link_m or LINK, close_pairs=close_pairs)
        if close_pairs is not None:
            for factor, pairs in close_pairs.items():
                assert pairs is not None, f"Proximity pair limit exceeded: {case}"
                episodes[factor] += len(pairs - previous_pairs[factor])
            previous_pairs = close_pairs
        living = case.agents - frame["terminated"]
        largest = round(living * (row["largest_component_fraction"] or 0))
        polarization = row["polarization"]
        if polarization is not None:
            peak_polarization = max(peak_polarization, polarization)
            if polarization >= FORMATION_POLARIZATION and row["moving_vectors"] >= FORMATION_CONNECTED * living:
                best_aligned_component = max(best_aligned_component, largest)
        for threshold, state in formation.items():
            update_formation(state, row, 1, initial_fraction=threshold / 100)
        if frame["steps"] in checkpoint_steps:
            time = checkpoint_steps[frame["steps"]]
            assert math.isclose(frame["time"], time, rel_tol=0, abs_tol=1e-8), case
            start = formation[80]["formation_start"]
            checkpoints[f"survivors_{time}_s"] = living
            checkpoints[f"largest_component_{time}_s"] = largest
            checkpoints[f"stable_80_at_{time}_s"] = int(
                start is not None and frame["time"] - start + 1e-9 >= FORMATION_SECONDS)
        if compare_living and living_formation["time_to_formation"] is None:
            update_formation(living_formation, row, 1)
            if living_formation["time_to_formation"] is not None:
                largest_at_living_formation = largest
        if capture:
            curve.append({"time_s": round(frame["time"], 9), "survivors": living, "largest_component": largest,
                          "polarization": polarization, "components": row["component_count"] or 0,
                          "moving_vectors": row["moving_vectors"]})
            if frame["steps"] in snapshot_steps:
                snapshots.append(frame["agents"])

    raw = strict_json((folder / "stdout.json").read_text(encoding="utf-8"))
    parameters = {key: value for key, value in case._asdict().items()
                  if value is not None and key not in ("snapshots_s", "checkpoints_s")}
    result = {**parameters, "initial_with_neighbors": seen, "initial_view_component": view_component,
              "peak_polarization": peak_polarization, "peak_aligned_component": best_aligned_component,
              "survivors": living, "largest_component": largest, "polarization": polarization,
              "contacts": sum(event["type"] == "agent_contact" for event in raw["events"])}
    for threshold, state in formation.items():
        time = state["time_to_formation"]
        result[f"formed_{threshold}_s"] = None if time is None else round(time, 9)
    if case.horizon_s is not None:
        assert len(checkpoints) == 3 * len(checkpoint_steps), case
        result.update(checkpoints)
    if checkpoint_steps:
        time = result["formed_80_s"]
        result["formed_80_t_star"] = None if time is None else time * case.speed_m_s / case.spawn_m
    if capture:
        start = formation[80]["formation_start"]
        result["formed_80_at_end"] = int(start is not None and frame["time"] - start + 1e-9 >= FORMATION_SECONDS)
    if case.link_m is not None:
        state = formation[80]
        start = state["formation_start"]
        result.update(largest_component_initial_fraction=row["largest_component_initial_fraction"],
                      largest_component_living_fraction=row["largest_component_fraction"],
                      condition_longest_s=round(state["condition_longest_s"], 9),
                      condition_time_fraction=state["condition_total_s"] / frame["time"],
                      formed_80_at_end=int(start is not None and frame["time"] - start + 1e-9 >= FORMATION_SECONDS))
    if proximity:
        result.update({f"episodes_{factor:g}r": count for factor, count in episodes.items()})
    if case.scaled_link_m is not None:
        live_positions = [a["position"] for a in raw["agents"] if a["state"] != "terminated"]
        components = connected_components(adjacency(live_positions, case.scaled_link_m))
        result["scaled_largest_component"] = max(map(len, components), default=0)
        assert largest <= result["scaled_largest_component"] <= living, case
    if compare_living:
        time = living_formation["time_to_formation"]
        survival = living_formation.get("survival_at_formation")
        result.update(
            formed_80_living_s=None if time is None else round(time, 9),
            survivors_at_living_formation=None if survival is None else round(survival * case.agents),
            largest_at_living_formation=largest_at_living_formation,
            contacts_first_3_s=sum(event["type"] == "agent_contact" and event["time"] <= FORMATION_SECONDS
                                   for event in raw["events"]),
        )
        if result["formed_80_s"] is not None:
            assert result["formed_80_living_s"] <= result["formed_80_s"], case
    return result, initial, curve, snapshots


def run_cases(cases, binary, output, capture=False, proximity=False, compare_living=False, keep_trace=False):
    cases = list(cases)
    assert cases and len(cases) == len(set(cases))
    starts = {}
    rows = []
    traces = {}
    with ProcessPoolExecutor(max_workers=min(10, len(cases))) as pool:
        for count, (row, initial, curve, snapshots) in enumerate(
                pool.map(trial, cases, itertools.repeat(binary), itertools.repeat(output),
                         itertools.repeat(capture), itertools.repeat(proximity),
                         itertools.repeat(compare_living), itertools.repeat(keep_trace)), 1):
            key = (row["agents"], row["spawn_m"], row["seed"])
            previous = starts.setdefault(key, initial)
            assert [(uid, p) for uid, p, _ in initial] == [(uid, p) for uid, p, _ in previous], key
            np.testing.assert_allclose([h for _, _, h in initial], [h for _, _, h in previous],
                                       rtol=0, atol=1e-12, err_msg=str(key))
            horizon = cases[count - 1].horizon_s or STEPS * DT
            assert all(0 <= row[f"formed_{t}_s"] <= horizon
                       for t in THRESHOLDS if row[f"formed_{t}_s"] is not None), row
            times = [float("inf") if row[f"formed_{t}_s"] is None else row[f"formed_{t}_s"] for t in THRESHOLDS]
            assert times == sorted(times), row
            rows.append(row)
            if capture:
                traces[cases[count - 1]] = (curve, snapshots)
            if count % 36 == 0 or count == len(cases):
                print(f"{count}/{len(cases)} validated trials", flush=True)
    return rows, traces


def write_csv(path, rows):
    with path.open("w", encoding="utf-8", newline="") as target:
        fields = dict.fromkeys(key for row in rows for key in row)
        writer = csv.DictWriter(target, fieldnames=fields, lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def save_figure(fig, path, *, dpi):
    from matplotlib.ticker import FuncFormatter, ScalarFormatter

    for ax in fig.axes:
        for axis in (ax.xaxis, ax.yaxis):
            if isinstance(axis.get_major_formatter(), ScalarFormatter):
                axis.set_major_formatter(FuncFormatter(lambda value, _: f"{value:g}".replace(".", ",")))
    fig.savefig(path, dpi=dpi)


def view_formation_figure(path, traces):
    import matplotlib.pyplot as plt

    views = (0.5, 1.5, REFERENCE[2])
    times = (0, 3, 6, 60)
    examples = [traces[Case(*REFERENCE[:2], view, *REFERENCE[3:], 99)] for view in views]
    points = np.array([a["position"] for _, snapshots in examples for frame in snapshots for a in frame])
    lo, hi = points.min(axis=0) - 0.35, points.max(axis=0) + 0.35
    fig, axes = plt.subplots(3, 4, figsize=(11, 8), sharex=True, sharey=True, layout="constrained")
    for i, (view, (curve, snapshots)) in enumerate(zip(views, examples)):
        for j, time in enumerate(times):
            agents = snapshots[SNAPSHOT_SECONDS.index(time)]
            live = np.array([a["position"] for a in agents if a["state"] != "terminated"]).reshape(-1, 2)
            dead = np.array([a["position"] for a in agents if a["state"] == "terminated"]).reshape(-1, 2)
            groups = sorted(connected_components(adjacency(live, LINK)), key=len, reverse=True)
            largest = max(map(len, groups), default=0)
            sample = curve[round(time / DT)]
            assert (len(live), len(groups), largest) == (
                sample["survivors"], sample["components"], sample["largest_component"])
            ax = axes[i, j]
            ax.scatter(*dead.T, s=12, color="#8a9097", marker="x", linewidths=0.65)
            for k, group in reversed(list(enumerate(groups))):
                color = ("#007d72", "#b75a22", "#5865af")[k] if k < 3 else "#b3b8c4"
                ax.scatter(*live[group].T, color=color, s=10)
            ax.text(0.03, 0.96, f"Компонент: {len(groups)}\nНайбільша: {largest}/{len(live)}",
                    transform=ax.transAxes, va="top", fontsize=8,
                    bbox={"facecolor": "white", "edgecolor": "none", "alpha": 0.9})
            ax.set(xlim=(lo[0], hi[0]), ylim=(lo[1], hi[1]), aspect="equal")
            if i == 0:
                ax.set_title(f"{time} с")
            if j == 0:
                ax.set_ylabel(f"Огляд {view:g} м".replace(".", ",") + "\ny, м")
            if i == len(views) - 1:
                ax.set_xlabel("x, м")
    save_figure(fig, path, dpi=165)
    plt.close(fig)


def draw_story_frame(ax, agents, limits, time, sample, marker_scale=1):
    live = [a for a in agents if a["state"] != "terminated"]
    positions = np.array([a["position"] for a in live]).reshape(-1, 2)
    dead = np.array([a["position"] for a in agents if a["state"] == "terminated"]).reshape(-1, 2)
    components = sorted(connected_components(adjacency(positions, LINK)), key=len, reverse=True)
    largest = len(components[0]) if components else 0
    assert (len(live), largest) == (sample["survivors"], sample["largest_component"])
    ax.scatter(*dead.T, marker="x", color="#8a9097", s=9 * marker_scale**2, linewidths=.6)
    for i, members in enumerate(components):
        color = ("#007d72", "#b75a22", "#5865af")[i] if i < 3 else "#a2a8b1"
        points = positions[members]
        velocity = np.array([live[j]["velocity"] for j in members])
        headings = velocity / np.maximum(np.linalg.norm(velocity, axis=1, keepdims=True), 1e-12)
        ax.quiver(*points.T, *headings.T, color=color, angles="xy", scale_units="width",
                  scale=24 / marker_scale, width=.008 * marker_scale)
    ax.set(xlim=limits[0], ylim=limits[1], aspect="equal", xlabel="x, м",
           title=f"{time:g} с · живі {len(live)}, група {largest}".replace(".", ","))
    ax.title.set_fontsize(9)


def story_limits(snapshots):
    points = np.array([a["position"] for frame in snapshots for a in frame])
    lo, hi = points.min(axis=0), points.max(axis=0)
    margin = max(.3, .05 * max(hi - lo))
    return [(a - margin, b + margin) for a, b in zip(lo, hi)]


def draw_story_curves(ax, case, curve, times):
    for key, label, color, linestyle in (
            ("survivors", "Живі", "#2563a3", "--"),
            ("largest_component", "Найбільша компонента", "#007d72", "-"),
            ("polarization", "Поляризація", "#a64c18", "-")):
        ax.plot([r["time_s"] for r in curve],
                [r[key] if key == "polarization" else r[key] / case.agents for r in curve],
                label=label, color=color, ls=linestyle, lw=1.4)
    for time in times:
        ax.axvline(time, color="#767a80", lw=.7, ls=":")
    ax.set(xlabel="Час, с", ylim=(0, 1.04))
    ax.grid(axis="y", alpha=.18)


def story_figures(output, traces):
    import matplotlib.pyplot as plt

    for number, (case, (curve, snapshots)) in enumerate(traces.items(), 1):
        times = case.snapshots_s
        assert len(snapshots) == len(times)
        fig = plt.figure(figsize=(9, 5), layout="constrained")
        grid = fig.add_gridspec(2, 4, height_ratios=(1.8, 1))
        limits = story_limits(snapshots)
        by_time = {r["time_s"]: r for r in curve}
        for j, (time, agents) in enumerate(zip(times, snapshots)):
            ax = fig.add_subplot(grid[0, j])
            draw_story_frame(ax, agents, limits, time, by_time[time])
            if j == 0:
                ax.set_ylabel("y, м")
        early, full = fig.add_subplot(grid[1, 0]), fig.add_subplot(grid[1, 1:])
        for ax, end in ((early, times[1] if times[1] > 10 else 12), (full, case.horizon_s)):
            draw_story_curves(ax, case, curve, times)
            ax.set_xlim(0, end)
        early.set_title("Початок", fontsize=9)
        fig.legend(*full.get_legend_handles_labels(), loc="outside lower center", ncol=3, fontsize=8)
        title = (f"Seed {case.seed} · старт {case.spawn_m:g} м · огляд {case.view_m:g} м · "
                 f"{case.speed_m_s:g} м/с")
        fig.suptitle(title.replace(".", ","), fontsize=12)
        save_figure(fig, output / f"coursework-story-{number}.png", dpi=180)
        plt.close(fig)


def paired_figure(path, traces):
    import matplotlib.pyplot as plt
    from matplotlib.ticker import MaxNLocator

    limits = story_limits([frame for _, snapshots in traces.values() for frame in snapshots])
    fig = plt.figure(figsize=(9, 7), layout="constrained")
    grid = fig.add_gridspec(4, 4, height_ratios=(1.45, 1, 1.45, 1))
    for i, (case, (curve, snapshots)) in enumerate(traces.items()):
        times = case.snapshots_s
        by_time = {r["time_s"]: r for r in curve}
        assert len(times) == len(snapshots)
        for j, (time, agents) in enumerate(zip(times, snapshots)):
            ax = fig.add_subplot(grid[2*i, j])
            draw_story_frame(ax, agents, limits, time, by_time[time], marker_scale=1.6)
            ax.xaxis.set_major_locator(MaxNLocator(nbins=2, prune="both"))
            ax.tick_params(labelsize=8)
            if j == 0:
                ax.set_ylabel("y, м")
        ax = fig.add_subplot(grid[2*i+1, :])
        draw_story_curves(ax, case, curve, times)
        ax.set(xlim=(0, case.horizon_s), title=f"{case.speed_m_s:g} м/с".replace(".", ","))
    fig.suptitle("Два запуски з початку · seed 619 · старт і огляд 3 м", fontsize=12)
    fig.legend(*ax.get_legend_handles_labels(), loc="outside lower center", ncol=3, fontsize=8)
    save_figure(fig, path, dpi=180)
    plt.close(fig)


def check_time_step_history(rows):
    with (ROOT / "docs" / "experiments" / "time-step.csv").open(encoding="utf-8", newline="") as source:
        history = {(float(row["dt_s"]), int(row["seed"])): row for row in csv.DictReader(source)
                   if int(row["horizon_s"]) == 180}
    assert len(rows) == len(history) == 9
    for row in rows:
        key = (row["dt_s"], row["seed"])
        previous = history[key]
        for field in ("survivors", "largest_component"):
            assert row[f"{field}_180_s"] == int(previous[field]), (key, field)
        for threshold in THRESHOLDS:
            field = f"formed_{threshold}_s"
            time = row[field]
            at_180 = time if time is not None and time <= 180 else None
            assert at_180 == (float(previous[field]) if previous[field] else None), (key, field)


def turn_response_pairs(rows):
    keys = ("spawn_m", "view_m", "speed_m_s", "horizon_s", "seed")
    runs = {tuple(row[field] for field in keys) + (row["dt_s"], row["turn_mode"]): row for row in rows}
    assert len(runs) == len(rows)
    for row in rows:
        if row["dt_s"] == DT:
            continue
        key = tuple(row[field] for field in keys)
        references = [runs[key + (DT, "shared")]]
        if row["turn_mode"] == "second-matched":
            references.append(runs[key + (row["dt_s"], "fixed-per-step")])
        for reference in references:
            yield {
                **{field: row[field] for field in keys},
                "dt_s": row["dt_s"], "turn_mode": row["turn_mode"],
                "reference_dt_s": reference["dt_s"], "reference_turn_mode": reference["turn_mode"],
                **time_step_deltas(row, reference),
            }


def parameter_transfer_confirmation_pairs(rows):
    keys = ("agents", "spawn_m", "view_m", "speed_m_s", "dt_s", "turn_response", "horizon_s", "seed")
    pairs = {}
    assert len(rows) == 96
    for row in rows:
        key = tuple(row[field] for field in keys)
        profile = (row["separation"], row["alignment"], row["cohesion"])
        cell = pairs.setdefault(key, {})
        assert profile not in cell
        cell[profile] = row
    for key, cell in pairs.items():
        assert set(cell) == set(TRANSFER_PROFILES[:2])
        reference, candidate = (cell[profile] for profile in TRANSFER_PROFILES[:2])
        comparison = dict(zip(keys, key, strict=True))
        delta = candidate["largest_component"] - reference["largest_component"]
        yield {**comparison, "baseline_largest_component": reference["largest_component"],
               "candidate_largest_component": candidate["largest_component"],
               "largest_component_delta_pp": delta * 100 / comparison["agents"]}


def time_step_deltas(row, reference):
    at_end = f"stable_80_at_{row['horizon_s']}_s"
    time, reference_time = row["formed_80_s"], reference["formed_80_s"]
    return {
        "survival_delta_pp": (row["survivors"] - reference["survivors"]) * 100 / row["agents"],
        "largest_component_delta_pp": (row["largest_component"] - reference["largest_component"]) * 100 / row["agents"],
        "contacts_delta": row["contacts"] - reference["contacts"],
        "formed_80_by_end_delta": int(time is not None) - int(reference_time is not None),
        "stable_80_at_end_delta": row[at_end] - reference[at_end],
        "formed_80_delta_s": None if time is None or reference_time is None else round(time - reference_time, 9),
    }


def compare_time_step_anchors(rows):
    keys = ("agents", "spawn_m", "view_m", "speed_m_s", "separation", "alignment", "cohesion", "seed", "horizon_s")
    baseline = {}
    for name, horizon, end_field in (("formation", 60, "formed_80_at_end"),
                                     ("validation", 300, "stable_80_at_300_s")):
        with (ROOT / "docs" / "experiments" / f"{name}.csv").open(encoding="utf-8", newline="") as source:
            for previous in csv.DictReader(source):
                previous.setdefault("horizon_s", horizon)
                key = tuple(float(previous[field]) for field in keys)
                assert key not in baseline
                at_end = f"stable_80_at_{horizon}_s"
                reference = {field: int(previous[field]) for field in ("survivors", "largest_component", "contacts")}
                reference[at_end] = int(previous[end_field])
                time = previous["formed_80_s"]
                reference["formed_80_s"] = float(time) if time else None
                baseline[key] = reference
    assert len(rows) == 60
    for row in rows:
        reference = baseline[tuple(row[field] for field in keys)]
        row.update(reference_dt_s=DT, reference_turn_response=TURN,
                   **{f"reference_{field}": value for field, value in reference.items()},
                   **time_step_deltas(row, reference))


def check_time_step_speed_history(rows):
    with (ROOT / "docs" / "experiments" / "separation-radius.csv").open(encoding="utf-8", newline="") as source:
        history = {int(row["seed"]): row for row in csv.DictReader(source)
                   if tuple(float(row[key]) for key in ("speed_m_s", "separation", "separation_radius_m"))
                   == (0.25, 20, SEPARATION)}
    assert len(rows) == 2 * len(history) == 24
    for row in rows:
        if row["dt_s"] == DT:
            previous = history[row["seed"]]
            for field in ("survivors", "largest_component", "contacts", *(f"formed_{t}_s" for t in THRESHOLDS)):
                assert row[field] == (float(previous[field]) if previous[field] else None), (row["seed"], field)


def check_turn_response_history(rows):
    with (ROOT / "docs" / "experiments" / "time-step.csv").open(encoding="utf-8", newline="") as source:
        history = {(float(row["spawn_m"]), float(row["speed_m_s"]), float(row["dt_s"]), int(row["seed"])): row
                   for row in csv.DictReader(source)}
    assert len(rows) == 30
    for row in rows:
        dt, turn = row["dt_s"], row["turn_response"]
        if turn == TURN:
            key = (row["spawn_m"], row["speed_m_s"], dt, row["seed"])
            previous = history[key]
            for field in ("survivors", "largest_component", "contacts", *(f"formed_{t}_s" for t in THRESHOLDS)):
                assert row[field] == (float(previous[field]) if previous[field] else None), (key, field)


def turn_response_heading(cases):
    modes = sorted({(case.dt_s, case.turn_response) for case in cases}, reverse=True)
    angles = []
    for dt, turn in modes:
        steps = round(1 / dt)
        mode = turn_mode(dt, turn)
        if mode == "second-matched":
            assert math.isclose((1 - turn) ** steps, (1 - TURN) ** round(1 / DT), rel_tol=1e-12)
        for initial_deg in (10, 120):
            error = math.radians(initial_deg)
            for _ in range(steps):
                # Normalizing the vector mixed toward (1, 0) preserves its angle.
                error = math.atan2((1 - turn) * math.sin(error), (1 - turn) * math.cos(error) + turn)
            assert 0 < math.degrees(error) < initial_deg
            angles.append({"dt_s": dt, "turn_response": turn, "turn_mode": mode,
                           "initial_error_deg": initial_deg, "error_after_1_s_deg": math.degrees(error)})
    return angles


def time_step_long_figure(path, traces):
    import matplotlib.pyplot as plt

    trials = [(case, curve) for case, (curve, _) in traces.items() if case.seed == 99]
    fig, axes = plt.subplots(3, 1, figsize=(9, 6.3), sharex=True, sharey=True, layout="constrained")
    for ax, (case, curve) in zip(axes, trials, strict=True):
        times = [row["time_s"] for row in curve]
        ax.plot(times, [row["largest_component"] for row in curve], color="#007d72", lw=1.6,
                label="Найбільша компонента")
        ax.plot(times, [row["survivors"] for row in curve], color="#2563a3", lw=1.3, ls="--", label="Живі")
        ax.axhline(64, color="#626870", lw=1, ls=":", label="Поріг 80% (64 агенти)")
        ax.axvline(180, color="#626870", lw=0.8, ls=":")
        ax.set(title=f"Крок {case.dt_s:g} с".replace(".", ","), ylabel="Агентів",
               xlim=(0, 300), ylim=(0, 84), xticks=range(0, 301, 60), yticks=(0, 20, 40, 64, 80))
        ax.grid(axis="y", alpha=0.16)
    axes[-1].set_xlabel("Час, с")
    fig.suptitle("Збирання рою за трьох кроків часу · seed 99")
    fig.legend(*axes[0].get_legend_handles_labels(), loc="outside lower center", ncol=3)
    save_figure(fig, path, dpi=180)
    plt.close(fig)


def scale_figure(path, rows):
    import matplotlib.pyplot as plt

    speeds = (0.1, 0.5, 1, 2)
    fig, axes = plt.subplots(2, 2, figsize=(9, 5.6), sharex=True, sharey=True, layout="constrained")
    for ax, spawn in zip(axes.flat, (3, 20, 30, 100)):
        cells = [[r for r in rows if r["spawn_m"] == spawn and r["view_m"] == spawn / 2 and r["speed_m_s"] == speed]
                 for speed in speeds]
        assert all(cells) and len({len(cell) for cell in cells}) == 1
        for key, label, color, marker in (("survivors", "Живі", "#2563a3", "o"),
                                          ("largest_component", "Найбільша компонента", "#007d72", "s")):
            values = [mean(r[key] for r in cell) for cell in cells]
            ax.plot(speeds, values, label=label, color=color, marker=marker)
        ax.set(title=f"Старт {spawn:g} м · огляд {spawn/2:g} м".replace(".", ","), ylim=(0, 85),
               xticks=speeds, xticklabels=[str(v).replace(".", ",") for v in speeds])
        ax.grid(axis="y", alpha=0.2)
    for ax in axes[:, 0]:
        ax.set_ylabel("Агентів на 60 с")
    for ax in axes[-1]:
        ax.set_xlabel("Швидкість, м/с")
    fig.legend(*axes[0, 0].get_legend_handles_labels(), loc="outside lower center", ncol=2)
    save_figure(fig, path, dpi=165)
    plt.close(fig)


def formation_time_figure(path, rows):
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(2, 3, figsize=(12, 6), sharex=True, sharey=True, layout="constrained")
    lines = {}
    for spawn, panels in zip((3, 30), axes):
        for ratio, ax in zip((1/6, 0.5, 1), panels):
            view = spawn * ratio
            cell = [r for r in rows if r["spawn_m"] == spawn and r["view_m"] == view]
            replicates = len({r["seed"] for r in cell})
            assert replicates > 0
            for speed, cohesion in sorted({(r["speed_m_s"], r["cohesion"]) for r in cell}):
                trials = [r for r in cell if (r["speed_m_s"], r["cohesion"]) == (speed, cohesion)]
                assert len(trials) == replicates
                times = sorted(r["formed_80_s"] for r in trials if r["formed_80_s"] is not None)
                count = len(times)
                label = f"{speed:g} м/с · згуртування {cohesion:g}".replace(".", ",")
                color = {0.1: "#007d72", 1: "#2563a3", 2: "#a64c18"}[speed]
                line = ax.step([0, *times, LONG_CHECKPOINTS[-1]], [0, *range(1, count + 1), count],
                               where="post", color=color, ls="-" if cohesion == 1 else "--", lw=1.7)
                lines[label] = line[0]
            ax.axvline(60, ls=":", color="#666a73", lw=1)
            ax.set_title(f"Старт {spawn:g} м · огляд {view:g} м".replace(".", ","))
            ax.set(xticks=(0, *LONG_CHECKPOINTS), ylim=(-0.2, replicates + 0.3),
                   yticks=range(replicates + 1))
            ax.grid(axis="y", alpha=0.18)
        panels[0].set_ylabel("Прогонів із формуванням")
    for ax in axes[-1]:
        ax.set_xlabel("Час, с")
    fig.legend(lines.values(), lines.keys(), loc="outside lower center", ncol=3, fontsize=8)
    save_figure(fig, path, dpi=165)
    plt.close(fig)


def regime_map(path, rows, planned_per_cell):
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(2, 4, figsize=(11.5, 5.4), layout="constrained")
    for i, (spawn, speeds) in enumerate(((3, (0.1, 1)), (30, (1, 2)))):
        for j, cohesion in enumerate((1, 0.25)):
            views = (spawn / 6, spawn / 2, spawn)
            cells = [[
                [r for r in rows if (r["spawn_m"], r["view_m"], r["speed_m_s"], r["cohesion"])
                 == (spawn, view, speed, cohesion)]
                for view in views] for speed in speeds]
            assert all(len(cell) <= planned_per_cell for line in cells for cell in line)
            for offset, key, cmap in ((0, "stable_80_at_300_s", "Blues"), (2, "survivors", "Greens")):
                ax = axes[i, j + offset]
                values = np.array([[mean(r[key] if offset == 0 else r[key] / r["agents"]
                                          for r in cell) if cell else np.nan for cell in line] for line in cells])
                ax.set_facecolor("#d7d7d7")
                im = ax.imshow(values, vmin=0, vmax=1, origin="lower", cmap=cmap, aspect="auto")
                for y, line in enumerate(cells):
                    for x, cell in enumerate(line):
                        label = "—"
                        if cell:
                            if offset == 0:
                                final = sum(r[key] for r in cell)
                                ever = sum(r["formed_80_s"] is not None for r in cell)
                                label = f"{ever} → {final:g} / {len(cell)}"
                            else:
                                label = f"{values[y, x]:.0%}"
                        ax.text(x, y, label, ha="center", va="center", fontsize=9,
                                color="white" if values[y, x] > .65 else "#162235")
                ax.set(xticks=range(len(views)), xticklabels=[f"{v:g}".replace(".", ",") for v in views],
                       yticks=range(len(speeds)), yticklabels=[f"{v:g}".replace(".", ",") for v in speeds],
                       xlabel="Огляд, м", ylabel="Швидкість, м/с" if j == 0 else "")
                ax.set_title(f"Старт {spawn} м · згуртування {cohesion:g}".replace(".", ","), fontsize=9)
                if i == 1 and j == 1:
                    fig.colorbar(im, ax=axes[:, offset:offset+2], orientation="horizontal", shrink=.7,
                                 label="Виконали умову в останні 3 с" if offset == 0 else "Частка живих на 300 с")
    fig.suptitle("Формування й виживаність до 300 с", fontsize=12)
    save_figure(fig, path, dpi=180)
    plt.close(fig)


def wilson(success, count):
    z = 1.959963984540054
    p = success / count
    center = (p + z*z / (2*count)) / (1 + z*z/count)
    half = z * math.sqrt(p*(1-p)/count + z*z/(4*count*count)) / (1 + z*z/count)
    return max(0, center-half), min(1, center+half)


def operating_region_summary(rows):
    for (spawn, speed), group in itertools.groupby(rows, key=lambda row: (row["spawn_m"], row["speed_m_s"])):
        trials = list(group)
        count = len(trials)
        assert len({row["seed"] for row in trials}) == count
        assert all((row["contacts"] == 0) == (row["survivors"] == row["agents"]) for row in trials)
        report = {"spawn_m": spawn, "speed_m_s": speed, "trials": count,
                  "mean_survival": mean(row["survivors"] / row["agents"] for row in trials),
                  "mean_contacts": mean(row["contacts"] for row in trials)}
        endpoints = {
            "zero_contact": sum(row["contacts"] == 0 for row in trials),
            "zero_contact_and_formed": sum(row["contacts"] == 0 and row["stable_80_at_300_s"] for row in trials),
            "high_survival_and_formed": sum(100 * row["survivors"] >= 95 * row["agents"]
                                            and row["stable_80_at_300_s"] for row in trials),
        }
        for endpoint, successes in endpoints.items():
            report[endpoint] = successes
            report[f"{endpoint}_lo95"], report[f"{endpoint}_hi95"] = wilson(successes, count)
        yield report


def validation_outputs(output, rows, binary):
    import matplotlib.pyplot as plt

    fields = ("spawn_m", "view_m", "speed_m_s", "cohesion")
    grouped = {cell: [r for r in rows if tuple(r[k] for k in fields) == cell]
               for cell in VALIDATION_CELLS}
    assert all(len(cell) == len(VALIDATION_SEEDS) for cell in grouped.values())
    assert all({r["seed"] for r in rows} == set(VALIDATION_SEEDS) for rows in grouped.values())
    comparisons = ((0, 1), (2, 3), (3, 4))
    deltas = []
    for base, other in comparisons:
        a, b = (sorted(grouped[VALIDATION_CELLS[i]], key=lambda r: r["seed"]) for i in (base, other))
        for left, right in zip(a, b):
            assert left["seed"] == right["seed"]
            deltas.append(dict(base_cell=base+1, alternative_cell=other+1, seed=left["seed"],
                               **{f"delta_{k}": right[k] - left[k]
                                  for k in ("survivors", "contacts", "stable_80_at_300_s")}))
    write_csv(output / "validation-pairs.csv", deltas)
    fig, ax = plt.subplots(figsize=(8.5, 4.2), layout="constrained")
    for i, (cell, trials) in enumerate(grouped.items()):
        n = len(trials)
        successes = sum(r["stable_80_at_300_s"] for r in trials)
        p = successes / n
        lo, hi = wilson(successes, n)
        ax.errorbar(p, i, xerr=[[max(0, p-lo)], [max(0, hi-p)]], fmt="o",
                    color="#2563a3", capsize=4)
        ax.text(1.04, i, f"{successes:g}/{n}", va="center", fontsize=9)
    ax.set(xlim=(-.05, 1.20), xticks=np.linspace(0, 1, 6), yticks=range(len(grouped)),
           yticklabels=[f"{i+1} · Старт {r:g} м · огляд {v:g} м · згуртування {c:g}".replace(".", ",")
                        for i, (r, v, _, c) in enumerate(grouped)],
           xlabel="Частка виконань за останні 3 с · 95% інтервали Вілсона")
    ax.invert_yaxis()
    ax.grid(axis="x", alpha=.25)
    save_figure(fig, output / "coursework-regime-validation.png", dpi=180)
    plt.close(fig)
    wide = grouped[VALIDATION_CELLS[2]]
    formed = [r for r in wide if r["formed_80_s"] is not None]
    unformed = [r for r in wide if r["formed_80_s"] is None]
    examples = []
    if formed:
        middle = median(r["formed_80_s"] for r in formed)
        examples.append(min(formed, key=lambda r: (abs(r["formed_80_s"] - middle), r["seed"])))
    if unformed:
        examples.append(min(unformed, key=lambda r: (-r["largest_component"], r["seed"])))
    stories = output / "examples"
    stories.mkdir()
    traces = {}
    for r in examples:
        moment = r["formed_80_s"]
        if moment is None or not 60 < moment < 300:
            moment = 120
        case = Case(80, 30, 15, 1, 20, 3, 1, int(r["seed"]), horizon_s=300,
                    snapshots_s=(0, 60, moment, 300))
        reproduced, _, curve, snapshots = trial(case, binary, output, capture=True)
        assert all(reproduced[key] == r[key] for key in
                   ("survivors", "largest_component", "formed_80_s")), case
        traces[case] = curve, snapshots
    story_figures(stories, traces)


def view_speed_figure(path, rows, profiles=PROFILES, metric="formed_80_s"):
    import matplotlib.pyplot as plt

    counts = {key: [] for key in itertools.product(profiles, DENSE_VIEWS, DENSE_SPEEDS)}
    for row in rows:
        if row["agents"] == 80:
            key = ((row["separation"], row["alignment"], row["cohesion"]), row["view_m"], row["speed_m_s"])
            counts[key].append(row[metric])
    columns = 3
    plot_rows = math.ceil(len(profiles) / columns)
    fig, axes = plt.subplots(plot_rows, columns, figsize=(13, 3.5 * plot_rows),
                             layout="constrained", sharey="row", squeeze=False)
    for i, (ax, weights) in enumerate(zip(axes.flat, profiles)):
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
        if i % columns == 0:
            ax.set_ylabel("Радіус огляду, м")
    for ax in list(axes.flat)[len(profiles):]:
        ax.set_visible(False)
    population = "живих агентів" if metric == "formed_80_living_s" else "початкового складу"
    fig.colorbar(image, ax=list(axes.flat)[:len(profiles)],
                 label=f"Частка успіхів за порога 80% {population}", shrink=0.85)
    save_figure(fig, path, dpi=165)
    plt.close(fig)


def formation_figures(output, rows, traces):
    import matplotlib.pyplot as plt
    from matplotlib.ticker import MaxNLocator

    reference = [r for r in rows if r["speed_m_s"] == REFERENCE[3]]
    successes = [r for r in reference if r["formed_80_s"] is not None]
    failures = [r for r in reference if r["formed_80_s"] is None]
    if not failures:
        failures = [r for r in rows if r["formed_80_s"] is None]
    assert successes and failures, "The formation comparison needs a success and a failure."
    success_time = median(r["formed_80_s"] for r in successes)
    failure_peak = median(r["peak_aligned_component"] for r in failures)
    examples = (min(successes, key=lambda r: abs(r["formed_80_s"] - success_time)),
                min(failures, key=lambda r: abs(r["peak_aligned_component"] - failure_peak)))
    curve_rows = []
    fig, axes = plt.subplots(2, 1, figsize=(9, 6), sharex=True, layout="constrained")
    for ax, result in zip(axes, examples):
        case = Case(*(result.get(key) for key in Case._fields))
        curve, _ = traces[case]
        curve_rows.extend({"seed": case.seed, "speed_m_s": case.speed_m_s, **row} for row in curve)
        time = [r["time_s"] for r in curve]
        for key, label, color in (("survivors", "Частка живих", "#2563a3"),
                                  ("largest_component", "Найбільша компонента", "#007d72"),
                                  ("polarization", "Поляризація", "#a64c18")):
            ax.plot(time, [r[key] if key == "polarization" else r[key] / case.agents for r in curve],
                    label=label, color=color, lw=1.65, ls="--" if key == "survivors" else "-",
                    zorder=3 if key == "survivors" else 2)
        ax.axhline(0.8, color="#71717a", ls=":", lw=1)
        form_time = result["formed_80_s"]
        if form_time is not None:
            ax.axvspan(form_time - FORMATION_SECONDS, form_time, color="#007d72", alpha=0.12)
        speed = str(case.speed_m_s).replace(".", ",")
        ax.set(title=f"Seed {case.seed} · {speed} м/с", ylim=(0, 1.035), xlim=(0, STEPS * DT))
        ax.grid(alpha=0.16)
    axes[0].legend(loc="lower right", ncol=3, fontsize=8)
    axes[-1].set_xlabel("Час, с")
    save_figure(fig, output / "coursework-formation-process.png", dpi=165)
    plt.close(fig)

    fig, axes = plt.subplots(2, 6, figsize=(13, 5), layout="constrained")
    for row_axes, result in zip(axes, examples):
        case = Case(*(result.get(key) for key in Case._fields))
        _, snapshots = traces[case]
        points = np.asarray([a["position"] for agents in snapshots for a in agents])
        lo, hi = points.min(axis=0) - 0.3, points.max(axis=0) + 0.3
        for i, (ax, agents, t) in enumerate(zip(row_axes, snapshots, SNAPSHOT_SECONDS)):
            live = np.array([a["position"] for a in agents if a["state"] != "terminated"]).reshape(-1, 2)
            dead = np.array([a["position"] for a in agents if a["state"] == "terminated"]).reshape(-1, 2)
            components = sorted(connected_components(adjacency(live, LINK)), key=len, reverse=True)
            for j, component in enumerate(components):
                color = ("#007d72", "#b75a22")[j] if j < 2 else "#a3a3a3"
                ax.scatter(*live[component].T, s=8, color=color)
            ax.scatter(*dead.T, s=9, color="#737373", marker="x", linewidths=0.65)
            ax.set(title=f"{t} с", xlim=(lo[0], hi[0]), ylim=(lo[1], hi[1]), aspect="equal")
            ax.tick_params(labelsize=7, labelleft=i == 0)
            if i == 0:
                ax.yaxis.set_major_locator(MaxNLocator(nbins=3))
                ax.tick_params(axis="y", left=True, labelleft=True)
                ax.set_ylabel(f"Seed {case.seed} · y, м")
            ax.set_xlabel("x, м", fontsize=8)
    save_figure(fig, output / "coursework-formation-snapshots.png", dpi=165)
    plt.close(fig)
    write_csv(output / "formation-examples.csv", curve_rows)


def rules_figure(path, rows):
    import matplotlib.pyplot as plt

    separations, alignments, cohesions = RULE_WEIGHTS
    grid = {key: [] for key in itertools.product(*RULE_WEIGHTS)}
    for row in rows:
        if row["view_m"] == REFERENCE[2] and row["speed_m_s"] == REFERENCE[3] and row["seed"] in SEEDS:
            grid[row["separation"], row["alignment"], row["cohesion"]].append(row)
    assert all(len(cell) == len(SEEDS) for cell in grid.values())
    fig, axes = plt.subplots(2, 4, figsize=(12.5, 5.5), sharex=True, sharey=True, layout="constrained")
    for top, bottom, separation in zip(*axes, separations):
        cells = [[grid[separation, a, c] for c in cohesions] for a in alignments]
        successes = [[sum(r["formed_80_s"] is not None for r in cell) for cell in line] for line in cells]
        largest = [[mean(r["largest_component"] / r["agents"] for r in cell) for cell in line] for line in cells]
        rate_image = top.imshow(np.array(successes) / len(SEEDS), vmin=0, vmax=1, origin="lower", cmap="YlGnBu")
        size_image = bottom.imshow(largest, vmin=0, vmax=1, origin="lower", cmap="YlGnBu")
        for y, (hits, fractions) in enumerate(zip(successes, largest)):
            for x, (count, fraction) in enumerate(zip(hits, fractions)):
                top.text(x, y, f"{count}/{len(SEEDS)}", ha="center", va="center",
                         color="white" if count / len(SEEDS) > 0.6 else "#172530", fontsize=9)
                bottom.text(x, y, f"{fraction:.0%}", ha="center", va="center",
                            color="white" if fraction > 0.6 else "#172530", fontsize=9)
        top.set_title(f"Розділення {separation}")
        bottom.set(xticks=range(len(cohesions)), xticklabels=cohesions, xlabel="Згуртування",
                   yticks=range(len(alignments)), yticklabels=alignments)
    for ax in axes[:, 0]:
        ax.set_ylabel("Вирівнювання")
    fig.colorbar(rate_image, ax=axes[0], label="Частка сформованих роїв", shrink=0.86)
    fig.colorbar(size_image, ax=axes[1], label="Компонента на 60 с", shrink=0.86)
    save_figure(fig, path, dpi=165)
    plt.close(fig)


def density_figure(path, rows):
    import matplotlib.pyplot as plt

    grids = {
        "Радіус 3 м": [[r for r in rows if r["agents"] == n and r["spawn_m"] == 3] for n in POPULATIONS],
        "Густина 0,707 агента/м²": [
            [r for r in rows if r["agents"] == n and r["spawn_m"] == 3 * math.sqrt(n / 20)] for n in POPULATIONS],
    }
    assert all(len(cell) == len(FORMATION_SEEDS) for grid in grids.values() for cell in grid)
    panels = (("survivors", "Вижили на 60 с, %", 100),
              ("largest_component", "Найбільша компонента на 60 с, %", 100),
              ("contacts", "Контакти на початкового агента", 1),
              *((f"episodes_{factor:g}r", f"Зближення ≤ {factor:g}r на агента".replace(".", ","), 1)
                for factor in PROXIMITY_MULTIPLIERS))
    fig, axes = plt.subplots(2, 3, figsize=(12, 6.2), sharex=True, layout="constrained")
    for ax, (key, title, scale) in zip(axes.flat, panels):
        for (label, grid), color, marker in zip(grids.items(), ("#006d66", "#a64c18"), ("o", "s")):
            values = [mean(r[key] / r["agents"] for r in cell) * scale for cell in grid]
            ax.plot(POPULATIONS, values, color=color, marker=marker, label=label, lw=1.8)
        ax.set(title=title, ylim=(0, 105) if scale == 100 else (0, None), xticks=POPULATIONS)
        ax.grid(axis="y", alpha=0.2)
    for ax in axes[-1]:
        ax.set_xlabel("Початкова чисельність")
    fig.legend(*axes[0, 0].get_legend_handles_labels(), loc="outside lower center", ncol=2)
    save_figure(fig, path, dpi=165)
    plt.close(fig)


def parameter_transfer_figure(path, rows):
    import matplotlib.pyplot as plt

    grouped = {}
    for row in rows:
        weights = (row["separation"], row["alignment"], row["cohesion"])
        key = (row["agents"], row["spawn_m"], row["speed_m_s"], row["turn_response"], weights)
        grouped.setdefault(key, []).append(row)
    seeds = sorted({row["seed"] for row in rows})
    settings = tuple(itertools.product(TRANSFER_SPEEDS, TRANSFER_TURNS))
    cmap = plt.get_cmap("cividis")
    fig, axes = plt.subplots(2, 2, figsize=(9.4, 5.9), sharex=True, sharey=True)
    fig.subplots_adjust(top=0.78, bottom=0.19, left=0.19, right=0.83, wspace=0.16, hspace=0.46)
    for ax, (agents, spawn) in zip(axes.flat, itertools.product((24, 48), (5, 12))):
        values = np.empty((len(settings), len(TRANSFER_PROFILES)))
        for i, (speed, turn) in enumerate(settings):
            for j, weights in enumerate(TRANSFER_PROFILES):
                cell = grouped[(agents, spawn, speed, turn, weights)]
                assert sorted(row["seed"] for row in cell) == seeds
                values[i, j] = mean(row["largest_component_initial_fraction"] for row in cell)
        image = ax.imshow(values, cmap=cmap, vmin=0, vmax=1, aspect="auto")
        ax.set_title(f"N = {agents} · R₀ = {spawn} м", fontsize=11, pad=8)
        ax.set_xticks(range(len(TRANSFER_PROFILES)), ["20 / 3 / 1", "4 / 2 / 0,75", "10 / 1 / 3"])
        ax.set_yticks(range(len(settings)),
                      [f"{speed:.1f}  /  {turn:.2f}".replace(".", ",") for speed, turn in settings])
        ax.tick_params(axis="both", length=0, pad=7)
        for (i, j), fraction in np.ndenumerate(values):
            red, green, blue, _ = cmap(fraction)
            brightness = 0.299 * red + 0.587 * green + 0.114 * blue
            ax.text(j, i, f"{fraction:.1%}".replace(".", ","), ha="center", va="center",
                    color="black" if brightness > 0.46 else "white", fontsize=11)
    fig.suptitle("Найбільша зв’язна компонента через 150 с", y=0.97, fontsize=17, fontweight="bold")
    seed_text = ", ".join(map(str, seeds))
    fig.text(0.5, 0.867, f"Середня частка початкової кількості N · запусків у комірці — {len(seeds)}\n"
             f"Однакові початкові числа генератора для всіх профілів ({seed_text})",
             ha="center", fontsize=10)
    fig.text(0.052, 0.49, "Швидкість (м/с) / коефіцієнт повороту μ", ha="center", va="center",
             rotation=90, fontsize=10)
    fig.text(0.51, 0.10, "Ваги правил (розділення / вирівнювання / згуртування)", ha="center", fontsize=10)
    color_axis = fig.add_axes([0.86, 0.19, 0.022, 0.59])
    colorbar = fig.colorbar(image, cax=color_axis, ticks=np.linspace(0, 1, 5), format="{x:.0%}")
    colorbar.ax.tick_params(labelsize=9)
    save_figure(fig, path, dpi=180)
    plt.close(fig)


def main():
    cases = {"view-speed": view_speed_cases, "view-speed-profiles": view_speed_profile_cases,
             "scale": scale_cases, "view-formation": view_formation_cases, "formation-time": formation_time_cases,
             "formation": formation_cases, "rules": rule_cases, "rule-windows": rule_window_cases,
             "density": density_cases, "refine-rules": refinement_cases, "separation-radius": separation_radius_cases,
             "density-view": density_view_cases,
             "time-step": time_step_cases, "time-step-long": time_step_long_cases,
             "turn-response": turn_response_cases,
             "time-step-confirmation": time_step_confirmation_cases, "time-step-anchors": time_step_anchor_cases,
             "time-step-speed": time_step_speed_cases, "time-step-matched": time_step_matched_cases,
             "link-sensitivity": link_sensitivity_cases,
             "stories": story_cases, "paired": paired_cases, "validation": validation_cases,
             "parameter-transfer": parameter_transfer_cases, "parameter-transfer-long": parameter_transfer_long_cases,
             "parameter-transfer-confirmation": parameter_transfer_confirmation_cases,
             "operating-region": operating_region_cases}
    study_seeds = {"view-speed": SEEDS, "view-speed-profiles": SEEDS, "scale": SEEDS, "rules": SEEDS, "refine-rules": SEEDS,
                   "separation-radius": FORMATION_SEEDS, "formation-time": SEEDS,
                   "parameter-transfer": TRANSFER_SEEDS, "parameter-transfer-long": TRANSFER_SEEDS,
                   "operating-region": OPERATING_REGION_SEEDS}
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("study", choices=cases)
    parser.add_argument("--binary", type=Path,
                        default=ROOT / "target" / "release" / ("simulation.exe" if os.name == "nt" else "simulation"))
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--seed", type=int, help="Reproduce the matched slice for a single seed.")
    args = parser.parse_args()
    if args.seed is not None and args.seed not in study_seeds.get(args.study, ()):
        parser.error(f"--seed {args.seed} is unavailable for {args.study}")
    binary = args.binary.resolve(strict=True)
    args.output.mkdir(parents=True)
    capture = args.study in ("formation", "view-formation", "stories", "paired", "time-step-long")
    binary_hash = hashlib.sha256(binary.read_bytes()).hexdigest()
    if args.study == "turn-response":
        angles = turn_response_heading(turn_response_cases())
        write_csv(args.output / "turn-response-heading.csv", angles)
    rows, traces = run_cases((case for case in cases[args.study]()
                              if args.seed is None or case.seed == args.seed), binary, args.output,
                             capture, proximity=args.study == "density",
                             compare_living=args.study in ("view-speed-profiles", "scale"),
                             keep_trace=args.study == "paired")
    assert hashlib.sha256(binary.read_bytes()).hexdigest() == binary_hash, "Simulator changed during the run."
    if args.study in ("parameter-transfer", "parameter-transfer-long", "parameter-transfer-confirmation"):
        for row in rows:
            row["survival_fraction"] = row["survivors"] / row["agents"]
    if args.study == "parameter-transfer-confirmation":
        write_csv(args.output / "parameter-transfer-confirmation-pairs.csv", list(parameter_transfer_confirmation_pairs(rows)))
    if args.study == "operating-region":
        assert len(rows) == 4 * (len(OPERATING_REGION_SEEDS) if args.seed is None else 1)
        write_csv(args.output / "operating-region-summary.csv", list(operating_region_summary(rows)))
    if args.study == "time-step-long":
        check_time_step_history(rows)
        for row, (curve, _) in zip(rows, traces.values(), strict=True):
            row["components_300_s"] = curve[-1]["components"]
    if args.study == "turn-response":
        check_turn_response_history(rows)
    if args.study in ("turn-response", "time-step-confirmation", "time-step-matched"):
        if args.study == "time-step-confirmation":
            assert len(rows) == 96
        for row in rows:
            row["turn_mode"] = turn_mode(row["dt_s"], row["turn_response"])
        pairs = list(turn_response_pairs(rows))
        if args.study == "time-step-matched":
            # Keep the 24 additional outcomes separate from the 48 existing controls.
            with (ROOT / "docs/experiments/time-step-confirmation.csv").open(encoding="utf-8") as file:
                controls = [r for r in csv.DictReader(file) if float(r["dt_s"]) in (DT, 0.025)]
            replay = [r for r in rows if r["turn_mode"] != "second-matched"]
            assert len(controls) == len(replay) == 48
            for old, new in zip(controls, replay, strict=True):
                assert old == {k: "" if v is None else str(v) for k, v in new.items()}, (old, new)
            rows = [r for r in rows if r["turn_mode"] == "second-matched"]
            pairs = [p for p in pairs if p["turn_mode"] == "second-matched"]
            assert len(rows) == 24 and len(pairs) == 48
        write_csv(args.output / f"{args.study}-pairs.csv", pairs)
    if args.study == "time-step-anchors":
        compare_time_step_anchors(rows)
    if args.study == "time-step-speed":
        check_time_step_speed_history(rows)
    write_csv(args.output / f"{args.study}.csv", rows)
    if args.study == "formation":
        formation_figures(args.output, rows, traces)
    elif args.study == "view-formation":
        view_formation_figure(args.output / "coursework-view-formation.png", traces)
    elif args.study == "stories":
        story_figures(args.output, traces)
    elif args.study == "paired":
        paired_figure(args.output / "coursework-paired.png", traces)
    elif args.study == "time-step-long":
        time_step_long_figure(args.output / "coursework-time-step-long.png", traces)
    elif args.study == "scale":
        scale_figure(args.output / "coursework-scale.png", rows)
    elif args.study == "formation-time":
        formation_time_figure(args.output / "coursework-formation-time.png", rows)
        regime_map(args.output / "coursework-regime-map.png", rows, 1 if args.seed is not None else len(SEEDS))
    elif args.study == "validation":
        validation_outputs(args.output, rows, binary)
    elif args.study == "parameter-transfer":
        parameter_transfer_figure(args.output / "coursework-parameter-transfer.png", rows)
    elif args.study == "view-speed":
        view_speed_figure(args.output / "coursework-view-speed.png", rows)
    elif args.study == "view-speed-profiles":
        view_speed_figure(args.output / "coursework-view-speed-profiles.png", rows, VIEW_SPEED_PROFILES)
        view_speed_figure(args.output / "coursework-view-speed-living.png", rows,
                          VIEW_SPEED_PROFILES, "formed_80_living_s")
    elif args.study == "rules" and args.seed is None:
        rules_figure(args.output / "coursework-rules.png", rows)
    elif args.study == "density":
        density_figure(args.output / "coursework-density.png", rows)
    (args.output / "binary-sha256.txt").write_text(binary_hash + "\n", encoding="ascii")


if __name__ == "__main__":
    main()
