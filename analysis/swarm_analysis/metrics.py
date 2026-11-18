import json
from collections import Counter
from itertools import groupby
import numpy as np


def arrival_thresholds(initial, events, fraction=.9):
    """First completed tick reaching the fraction, including between snapshots."""
    agents = {a["uid"]: a for a in initial["agents"]}
    sizes = Counter(a["group_uid"] for a in agents.values())
    counts = Counter(a["group_uid"] for a in agents.values() if a["state"] == "arrived")
    applicable = {g["uid"] for g in initial["groups"] if g["command"]["type"] in ("gather", "route")}
    result = {uid: 0 for uid in applicable if sizes[uid] and counts[uid] / sizes[uid] >= fraction}
    for step, batch in groupby(events, key=lambda e: e["step"]):
        for event in batch:
            if step and event["type"] == "state_changed":
                uid = agents[event["agent_uids"][0]]["group_uid"]
                counts[uid] += int(event["to"] == "arrived") - int(event["from"] == "arrived")
        for uid in applicable - result.keys():
            if sizes[uid] and counts[uid] / sizes[uid] >= fraction:
                result[uid] = step
    return result


def route_distances(points, route):
    vertices = np.asarray(route, dtype=float)
    best = np.full(len(points), np.inf)
    if len(vertices) == 1:
        return np.linalg.norm(points - vertices[0], axis=1)
    for a, b in zip(vertices, vertices[1:]):
        d = b - a
        n = float(d @ d)
        t = np.zeros(len(points)) if n == 0 else np.clip((points - a) @ d / n, 0, 1)
        best = np.minimum(best, np.linalg.norm(points - (a + t[:, None] * d), axis=1))
    return best


PROXIMITY_MULTIPLIERS = (0.5, 1, 2)
FORMATION_POLARIZATION = 0.8
FORMATION_CONNECTED = 0.8
FORMATION_SECONDS = 3.0


def update_formation(group, row, interval, *, initial_fraction=None):
    """Track sustained flocking, optionally requiring a share of the initial population."""
    if group["command"] != "flock" or interval != 1:
        return
    living = round(row["n"] * (1 - row["terminated"]))
    connected = row["largest_component_fraction"]
    required = FORMATION_CONNECTED
    if connected is not None and initial_fraction is not None:
        connected = round(living * connected) / row["n"]
        required = initial_fraction
    formed = (living >= 2 and row["polarization"] is not None
              and row["polarization"] >= FORMATION_POLARIZATION
              and connected is not None and connected >= required
              and row["moving_vectors"] / living >= FORMATION_CONNECTED)
    start = group["formation_start"]
    previous_time = group.get("formation_previous_time")
    if start is not None and previous_time is not None:
        # Attribute each interval to its left sampled state, including the interval before a breakup.
        group["condition_total_s"] += row["time"] - previous_time
        group["condition_longest_s"] = max(group["condition_longest_s"], row["time"] - start)
    group.setdefault("condition_total_s", 0.0)
    group.setdefault("condition_longest_s", 0.0)
    group["formation_previous_time"] = row["time"]
    group["formation_start"] = (start if start is not None else row["time"]) if formed else None
    if formed and group["time_to_formation"] is None and row["time"] - group["formation_start"] + 1e-9 >= FORMATION_SECONDS:
        group["time_to_formation"] = row["time"]
        group["survival_at_formation"] = living / row["n"]


def connected_components(adjacency):
    unseen = set(range(len(adjacency)))
    components = []
    while unseen:
        stack = [unseen.pop()]
        members = []
        while stack:
            current = stack.pop()
            members.append(current)
            linked = unseen.intersection(np.flatnonzero(adjacency[current]))
            unseen.difference_update(linked)
            stack.extend(linked)
        components.append(members)
    return components


def frame_metrics(frame, pair_limit=2_000_000, link_distance=1.0, close_pairs=None):
    groups = {g["uid"]: g for g in frame["groups"]}
    live = [a for a in frame["agents"] if a["state"] != "terminated"]
    global_gap = None
    relative_gap = None
    counts = {factor: 0 if len(live) < 2 else None for factor in PROXIMITY_MULTIPLIERS}
    if 1 < len(live) and len(live) ** 2 <= pair_limit:
        p = np.array([a["position"] for a in live]); r = np.array([groups[a["group_uid"]]["config"]["body_radius"] for a in live])
        distances = np.linalg.norm(p[:, None] - p[None, :], axis=2) - r[:, None] - r[None, :]
        np.fill_diagonal(distances, np.inf); global_gap = float(distances.min())
        i, j = np.triu_indices(len(live), 1)
        scaled = distances[i, j] / ((r[i] + r[j]) / 2)
        relative_gap = float(scaled.min())
        for factor in PROXIMITY_MULTIPLIERS:
            selected = np.flatnonzero(scaled <= factor)
            counts[factor] = len(selected)
            if close_pairs is not None:
                close_pairs[factor] = {(live[i[k]]["uid"], live[j[k]]["uid"]) for k in selected}
    elif close_pairs is not None:
        close_pairs.update({factor: None if len(live)**2 > pair_limit else set() for factor in PROXIMITY_MULTIPLIERS})
    rows = []
    for uid, group in groups.items():
        agents = [a for a in frame["agents"] if a["group_uid"] == uid]
        alive = [a for a in agents if a["state"] != "terminated"]
        n = len(agents)
        row = {"step": frame["steps"], "time": frame["time"], "group_uid": uid, "n": n,
               **{s: sum(a["state"] == s for a in agents) / n if n else None for s in ("moving", "arrived", "terminated")},
               "centroid_x": None, "centroid_y": None, "spread": None, "polarization": None,
               "moving_vectors": 0, "mean_speed": None, "nearest_neighbor": None, "min_body_gap": global_gap,
               "target_distance": None, "inside_fraction": None, "route_error_median": None, "route_error_max": None, "corridor_excess_max": None,
               "component_count": None, "largest_component_fraction": None, "elongation": None, "route_inside_fraction": None,
               "component_link_distance_m": link_distance}
        row["min_gap_in_mean_radii"] = relative_gap
        for factor, value in counts.items():
            row[f"close_pairs_le_{str(factor).replace('.', '_')}r"] = value
        if alive:
            p = np.array([a["position"] for a in alive]); v = np.array([a["velocity"] for a in alive])
            center = p.mean(axis=0); speed = np.linalg.norm(v, axis=1); moving = speed > 1e-9
            row.update(centroid_x=float(center[0]), centroid_y=float(center[1]), spread=float(np.sqrt(np.mean(np.sum((p-center)**2, axis=1)))), mean_speed=float(speed.mean()), moving_vectors=int(moving.sum()))
            if moving.any(): row["polarization"] = float(np.linalg.norm((v[moving] / speed[moving, None]).mean(axis=0)))
            if len(p) > 1 and len(p)**2 <= pair_limit:
                d = np.linalg.norm(p[:, None] - p[None, :], axis=2); np.fill_diagonal(d, np.inf)
                row["nearest_neighbor"] = float(np.median(d.min(axis=1)))
                components = connected_components(d <= link_distance)
                row.update(component_count=len(components), largest_component_fraction=max(map(len, components))/len(p))
            elif len(p) == 1:
                row.update(component_count=1, largest_component_fraction=1.0)
            if len(p) >= 2:
                eigenvalues = np.linalg.eigvalsh((p-center).T @ (p-center) / len(p))
                if eigenvalues[0] > max(0, eigenvalues[1] * 1e-12):
                    row["elongation"] = float(np.sqrt(eigenvalues[1] / eigenvalues[0]))
            command = group["command"]
            if command["type"] == "gather":
                dist = np.linalg.norm(p - np.array(command["center"]), axis=1)
                row.update(target_distance=float(dist.mean()), inside_fraction=float((dist <= command["radius"]).sum()/n))
            if command["type"] == "route":
                dist = route_distances(p, command["points"])
                row.update(route_error_median=float(np.median(dist)), route_error_max=float(dist.max()), corridor_excess_max=float(np.maximum(0, dist-command["radius"]).max()), route_inside_fraction=float(np.mean(dist <= command["radius"])))
        connected = row["largest_component_fraction"]
        row["largest_component_initial_fraction"] = (
            (0.0 if not alive else round(len(alive) * connected) / n)
            if n and (not alive or connected is not None) else None
        )
        reasons = {}
        for key, value in row.items():
            if value is not None: continue
            if key == "min_body_gap" or key == "min_gap_in_mean_radii" or key.startswith("close_pairs_le_"):
                reasons[key] = "pair_limit" if len(live)**2 > pair_limit else "fewer_than_two_living_agents"
            elif key in ("nearest_neighbor", "component_count", "largest_component_fraction", "largest_component_initial_fraction"):
                reasons[key] = "pair_limit" if len(alive)**2 > pair_limit else "fewer_than_two_living_agents"
            elif key == "elongation": reasons[key] = "fewer_than_two_living_agents" if len(alive) < 2 else "degenerate_transverse_spread"
            elif key in ("target_distance", "inside_fraction") and group["command"]["type"] != "gather": reasons[key] = "not_applicable"
            elif key.startswith("route_") or key == "corridor_excess_max": reasons[key] = "not_applicable" if group["command"]["type"] != "route" else "no_living_agents"
            elif key == "polarization": reasons[key] = "no_moving_living_agents"
            else: reasons[key] = "no_living_agents"
        row["undefined_reasons"] = json.dumps(reasons, sort_keys=True)
        row["min_body_gap_scope"] = "world"
        rows.append(row)
    return rows
