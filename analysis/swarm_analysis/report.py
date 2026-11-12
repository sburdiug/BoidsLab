"""Aggregate valid observations without hiding failed or inapplicable trials."""
import json
import statistics
from pathlib import Path
from .analyzer import write_json
from .plots import alignment_figure, rule_sweep_figure


def report(path):
    path = Path(path)
    runs, combinations = [], {}
    for source in sorted(path.glob("*/metadata.json")):
        run = json.loads(source.read_text(encoding="utf-8"))
        run["directory"] = source.parent.name
        validation_path = source.parent / "validation.json"
        validation = json.loads(validation_path.read_text()) if validation_path.exists() else {}
        run["valid"] = run["status"] == "success" and validation.get("valid") is True and (source.parent / "summary.json").exists()
        run["warnings"] = validation.get("warnings", []) if run["valid"] else []
        runs.append(run)
        key = (run["case"], json.dumps({k: v for k, v in run["params"].items() if k != "seed"}, sort_keys=True),
               run.get("analysis_settings", {}).get("component_radius_m", 1.0), run.get("analysis_version", "unknown"))
        combinations.setdefault(key, []).append(run)
    aggregate = []
    for (case, params, link_radius, analysis_version), items in combinations.items():
        values = []
        models = set()
        for item in items:
            if not item["valid"]:
                continue
            result = json.loads((path / item["directory"] / "summary.json").read_text())
            model = result.get("model") or item.get("model")
            if not model:
                model = json.loads((path / item["directory"] / "stdout.json").read_text(encoding="utf-8"))["model"]
            models.add(model)
            for uid, group in result["groups"].items():
                values.append({"seed": item["params"].get("seed"), "group_uid": uid,
                    "polarization": group["final"]["polarization"], "terminated": group["final"]["terminated"],
                    "spread": group["final"]["spread"], "time_to_90_arrived": group["time_to_90_arrived"],
                    "time_to_90_reason": group["time_to_90_reason"], "time_to_90_interval": group.get("time_to_90_interval"),
                    "minimum_sampled_world_body_gap": group.get("minimum_sampled_world_body_gap"),
                    "largest_component_fraction": group["final"].get("largest_component_fraction"),
                    "component_count": group["final"].get("component_count"), "elongation": group["final"].get("elongation"),
                    "route_inside_fraction": group["final"].get("route_inside_fraction"),
                    "time_to_50_arrived": group.get("time_to_50_arrived"), "time_to_100_arrived": group.get("time_to_100_arrived"),
                    "world_first_contact_time": result.get("first_contact_time"),
                    "world_agent_contacts": result["agent_contacts"], "world_obstacle_contacts": result["obstacle_contacts"]})
                values[-1].update(time_to_formation=group.get("time_to_formation"),
                    formation_reason=group.get("formation_reason", "not_available"),
                    survival_at_formation=group.get("survival_at_formation"),
                    **{f"proximity_episodes_{factor}": result.get("sampled_proximity_episodes", {}).get(str(factor)) for factor in (0.5, 1, 2)})
        if len(models) > 1:
            raise ValueError(f"Cannot aggregate different models for {case}: {sorted(models)}")
        for uid in sorted({v["group_uid"] for v in values}) or [None]:
            samples = [v for v in values if v["group_uid"] == uid]
            applicable = [v for v in samples if v["time_to_90_reason"] != "not_applicable"]
            completed = sum(v["time_to_90_arrived"] is not None for v in applicable)
            item = {"case": case, "group_uid": uid, "model": next(iter(models), None), "analysis_version": analysis_version, "parameters": json.loads(params), "component_radius_m": link_radius, "planned": len(items),
                "valid": sum(i["valid"] for i in items), "failed": sum(not i["valid"] for i in items),
                "applicable_valid": len(applicable), "completed": completed,
                "conditional_completion_rate": completed / len(applicable) if applicable else None,
                "completion_reason": None if applicable else "not_applicable" if samples else "no_group_observations",
                "seed_values": samples, "warnings": sorted({w for i in items for w in i["warnings"]})}
            for percent in (50, 90, 100):
                reached = sum(v[f"time_to_{percent}_arrived"] is not None for v in applicable)
                item[f"completed_{percent}"] = reached
                item[f"conditional_completion_rate_{percent}"] = reached / len(applicable) if applicable else None
            for metric in ("polarization", "terminated", "spread", "minimum_sampled_world_body_gap", "time_to_50_arrived", "time_to_90_arrived", "time_to_100_arrived", "component_count", "largest_component_fraction", "elongation", "route_inside_fraction", "world_first_contact_time", "time_to_formation", "survival_at_formation", "proximity_episodes_0.5", "proximity_episodes_1", "proximity_episodes_2"):
                observed = [v[metric] for v in samples if v[metric] is not None]
                item[metric + "_mean"] = statistics.mean(observed) if observed else None
                item[metric + "_sd"] = statistics.stdev(observed) if len(observed) > 1 else None
            aggregate.append(item)
    write_json(path / "aggregate.json", aggregate)
    def cell(value):
        return str(value).replace("|", "\\|").replace("\n", " ")
    def number(value):
        return "n/a" if value is None else f"{value:.4g}"
    lines = ["# Experiment report", "", "Exploratory simplified-agent results; no calibrated vehicle model or optimal configuration is claimed.", "",
        f"Runs: {len(runs)}; valid: {sum(r['valid'] for r in runs)}; failed/incomplete: {sum(not r['valid'] for r in runs)}.", "",
        "| Case | Parameters | Status | Result |", "| --- | --- | --- | --- |"]
    for run in runs:
        link = f"[Plots]({run['directory']}/plots/dynamics.png)" if run["valid"] else run.get("error", "No validated result")
        lines.append("| " + " | ".join(cell(v) for v in (run["case"], json.dumps(run["params"]), run["status"], link)) + " |")
    lines += ["", "## Safety, task and cohesion across seeds", "",
        "Completion is conditional on valid, applicable group observations. Arrival time averages include completed trials only; compare with failures and completion counts. Spread and termination are final values. Gaps are sampled world minima, repeated per group.", "",
        "| Case / group | Parameters | Planned / valid / failed | Completed / applicable | Completion rate | Terminated mean | Spread mean (m) | Sampled world gap mean (m) | Arrival upper bound mean (s) |",
        "| --- | --- | --- | --- | --- | --- | --- | --- | --- |"]
    for item in aggregate:
        rate = number(item["conditional_completion_rate"]) if item["conditional_completion_rate"] is not None else item["completion_reason"]
        vals = (f"{item['case']} / {item['group_uid']}", json.dumps(item["parameters"]), f"{item['planned']} / {item['valid']} / {item['failed']}",
            f"{item['completed']} / {item['applicable_valid']}", rate, number(item["terminated_mean"]), number(item["spread_mean"]),
            number(item["minimum_sampled_world_body_gap_mean"]), number(item["time_to_90_arrived_mean"]))
        lines.append("| " + " | ".join(cell(v) for v in vals) + " |")
    lines += ["", "## Arrival thresholds", "",
        "First attained at a completed tick, relative to the original group size; terminated agents remain in the denominator. Counts use valid applicable trials. Times in aggregate.json average completed trials only.", "",
        "| Case / group | Parameters | Valid applicable | Reached 50% | Reached 90% | Reached 100% |",
        "| --- | --- | --- | --- | --- | --- |"]
    for item in aggregate:
        vals = (f"{item['case']} / {item['group_uid']}", json.dumps(item["parameters"]), item["applicable_valid"],
                item["completed_50"], item["completed_90"], item["completed_100"])
        lines.append("| " + " | ".join(cell(v) for v in vals) + " |")
    lines += ["", "## Swarm shape and corridor occupancy", "",
        "Final values among living members; the geometric link distance is fixed per comparison and does not represent communication or directed perception. Means omit undefined observations. First world contact time averages only runs with contacts.", "",
        "| Case / group | Parameters | Link (m) | Components mean | Largest component fraction mean | Elongation mean | In corridor fraction mean | First world contact mean (s) |",
        "| --- | --- | --- | --- | --- | --- | --- | --- |"]
    for item in aggregate:
        vals = (f"{item['case']} / {item['group_uid']}", json.dumps(item["parameters"]), item["component_radius_m"],
                number(item["component_count_mean"]), number(item["largest_component_fraction_mean"]), number(item["elongation_mean"]),
                number(item["route_inside_fraction_mean"]), number(item["world_first_contact_time_mean"]))
        lines.append("| " + " | ".join(cell(v) for v in vals) + " |")
    lines += ["", "## Free-flock formation and sampled close approaches", "",
        "Formation: polarization >= 0.8, largest component >= 80% of living agents, and >= 80% of living agents moving, sustained for 3 seconds. Survival is shown separately. Full-step traces are required. Close approaches use surface gap divided by the mean body radius of the pair; counts are sampled pair episodes, not continuous-time incidents or contact events.", "",
        "| Case / group | Parameters | Formed / valid free-flock runs | Mean formation time (s) | Mean survival at formation | Sampled episodes <=0.5r | <=1r | <=2r |",
        "| --- | --- | --- | --- | --- | --- | --- | --- |"]
    for item in aggregate:
        samples = [v for v in item["seed_values"] if v["formation_reason"] != "not_applicable"]
        vals = (f"{item['case']} / {item['group_uid']}", json.dumps(item["parameters"]),
                f"{sum(v['time_to_formation'] is not None for v in samples)} / {len(samples)}",
                number(item["time_to_formation_mean"]), number(item["survival_at_formation_mean"]),
                *(number(item[f"proximity_episodes_{factor}_mean"]) for factor in (0.5, 1, 2)))
        lines.append("| " + " | ".join(cell(v) for v in vals) + " |")
    lines += ["", "Individual seed values, polarization, sample SD and undefined reasons are in aggregate.json and each run's summary/CSV. No confidence intervals are inferred."]
    if alignment_figure(aggregate, path / "alignment.png"):
        lines += ["", "![Alignment sweep](alignment.png)"]
    if rule_sweep_figure(aggregate, path / "rule_sweep.png"):
        lines += ["", "![Rule-weight sweeps](rule_sweep.png)"]
    for run in runs:
        if run["valid"]:
            lines += ["", f"## {run['case']} — {run['params']}", ""]
            lines.extend(f"- Warning: {warning}" for warning in run["warnings"])
            lines += ["", f"![Trajectories]({run['directory']}/plots/trajectory.png)", "", f"![Dynamics]({run['directory']}/plots/dynamics.png)", "", f"![Swarm shape]({run['directory']}/plots/cohesion.png)", "", f"![Formation and proximity]({run['directory']}/plots/formation.png)"]
    lines += ["", "Arrived includes Hold and does not alone prove task success. Sampled distances cannot prove collision freedom. Rust process time includes startup and serialization; analysis and plotting are timed separately."]
    (path / "report.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
