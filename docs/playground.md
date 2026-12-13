# Playground controls and model

`boids-2d-v14` uses one unbounded 2D scene with independent groups, multiple static rectangular obstacles, wind/noise fields and saved polyline corridors. It uses metres, seconds and metres per second. Units are an interpretation of this model, not a calibration to a particular vehicle. The former copter controller is preserved in the `codex/copter-experiment` branch.

## Quick classroom demo

The viewer opens paused in Ukrainian. Switch to **EN** at the bottom right. The language changes immediately and keeps the selected group, scene and step. Use a window with at least 1000 × 688 pixels of client space. **Fit scene** frames agents, targets, objects and paths. **F10** returns to the origin at 100%.

1. Open **Examples**. Choose goal weight **5**, leave avoidance on and select **Open field**. The map loads paused with 20 agents, seed 42, a 16 m trip and a 1.5 m target radius. Press **F5** to run. Use **4×** to speed up playback.
2. Pause and change the weight to **15**. Select **Open field** again. When a scene is in use, click the same button a second time to replace it. Moving away or pressing **Esc** cancels confirmation. Changing the options alone only prepares the next map.
3. Compare the counters at 200 s of model time. Both runs show **Arrived 20/20**. **Inside** goes from **5/20** to **20/20**. An agent can stop just outside the circle.
4. Choose **Narrow gate** at weight 15. Compare the same start with and without avoidance. At 60 s the two runs have 20 and 12 arrivals respectively. The other maps are **Rotated block** and **Staggered blocks**. These numbers apply to this seed. See the [runs on 12 further starts](experiments/followup.uk.md).

The **Examples** tab also contains paired Free Boids runs at seed 619. Choose **A** for 0.10 m/s or **B** for 0.15 m/s. Built-in examples continue past 60 and 200 s. An experiment opened from **Preset → Experiment** pauses at its recorded step. Press **F5** to continue or **F6** for one more step. **New scene** clears the experiment. Confirm replacement only if you are done with the scene.

## Groups and commands

The canvas starts empty. Enter the count, seed and spawn radius in **Group** and press **Add [A]**. Click the starting center. New groups start as Free Boids. You can also add groups during playback. Select a group with **Prev** or **Next**, by clicking an agent in **Inspect**, or by cycling agents with **F11**. Commands apply to the selected group.

Pause with **F5** to edit the selection.

- **Flight** and **Swarm** have sliders and exact numeric fields. Double-click a value to replace it. **Apply profile** changes behavior from the current state. **Revert profile** restores the group's saved profile in the editor. Set the shared time step before placing the first group.
- **Group → Respawn** applies the count, seed, radius and profile at the original center. It keeps the command and interaction policies. The replacement gets a new UID and the last group index. Other agents keep their positions and the clock keeps its value. A rejected edit leaves the previous simulation intact.
- **Delete** removes the selected group and clears the selection. Later indices shift down. Choose the next group before issuing another command.

Each pair of groups has an independent directed policy. React enables social and avoidance responses; Avoid retains avoidance without social alignment/cohesion; Ignore disables perception and planned response. Own group always Reacts. Actual contact terminates both regardless of policies. Identical configuration profiles have identical colors; use group IDs to distinguish them. A profile hash uses FNV-1a64 with the `boids-profile-v2` tag and the ordered little-endian f64 behavior fields in `Config::profile_hash`, excluding shared `dt`, seed, spawn, command and interaction policy; signed zero is normalized. Collisions in hash or RGB are possible; alpha is 255.

Choose a group and one command:

- **Fly [V]**: drag from start to end. The end is the target area; the start indicates direction, not a compulsory waypoint.
- **Gather [G]** draws a preferred gathering area. See [Gather](#gather).
- **Follow [L]**: hold the mouse over the canvas to update the soft target; release keeps the last target.
- **Spread [B]**: click to use Neighbor gap or drag to measure a local spacing. Valid range is `2.6 * body_radius <= gap <= neighbor_radius`. Only React neighbors add spacing pressure. There is no target perimeter.
- **Hover** stops the selected group; **Free Boids** resumes uncommanded flocking.
- **Route [P]**: click vertices, set full Route width, press Enter or **Save / assign** in Swarm. Backspace removes a vertex; Esc cancels. Save without a selected group and use **Assign path** later, or save while selected to assign immediately. A saved path survives replacing the group's current command.

Once a gesture is complete the tool returns to Inspect; the command stays active. Paused groups can be commanded before advancing with Run or Step. Arrived agents remain living and collidable; a new command reactivates them. Terminated agents remain markers and no longer obstruct others.

Each living agent has a circular outline showing its actual collision radius at the current zoom. Its directional icon keeps a fixed screen size for visibility. Select an agent to see its body radius in metres in the inspector; zoom in if the outline is too small to distinguish.

## Gather

Select a group and choose **Gather [G]**. Set **Target radius (m)** and click the desired center, or drag from the center to the edge of the circle. Use **Run** or **Step** to advance. A ring marks each `Arrived` agent. For the selected Gather group, **Arrived** counts agents that have parked and **Inside** counts living centers at most one target radius from the center. Both use the original group size as the denominator.

**Why motion can look angular.** In Gather the direction can change in one model step. The viewer draws the motion between stored positions along a straight segment. Each segment can have a different direction, especially when several agents compete for space. The playback multiplier changes how quickly the viewer traverses the same trajectory. In the open field example with weight 15 and seed 42, the first three displacement vectors of agent UID 12 turn by +113.1° and then −60.4°. To check this, compare the headings of the first three segments in the weight 15 trace below. These are turns in the model's x–y plane.

The circle is a preferred area. When choosing a new parking position, an agent outside the circle considers the center first. An agent whose body fits inside the circle can stay where it is if there is enough clearance. The core checks clearance to visible neighbors and, with avoidance enabled, to visible obstacles. It penalizes paths blocked by parked agents and can reuse a temporary target while that target is available. An agent that has been nearly stationary for at least 0.3 s and is still in the `Moving` state reassesses its target on the next step. A new command also clears the temporary target. If already near the area and blocked by parked agents, an agent can ask to stop where it is when there is physical clearance. The resulting group can extend beyond the circle.

The core limits the requested speed by the distance to the agent's temporary target divided by the time step. With obstacle avoidance enabled, the nearest visible wall blocking the path can supply a detour waypoint. A local check can change the heading or speed. When the separation weight is positive, up to three further passes check the proposed velocities against each other and may replace a request with another heading, a lower speed, or a stop. The checks use local perception, so contacts and jams are possible.

The core can mark an agent `Arrived` after at least 0.3 s with ground speed at most 0.001 times the configured speed, subject to clearance, proximity to the area and the ability to hold position against wind. An agent is considered close if its center is within the target radius plus its body radius, or if an `Arrived` group member within its view radius is closer to the target center. A parked agent remains alive and can be involved in a contact.

`task_observation.inside_preferred_area` records whether the agent's true center is inside or on the target circle. A moving agent can be inside it, and an `Arrived` agent can be outside. The flag is computed for every agent. To reproduce the coursework's fraction inside the circle, count only agents with the flag set and `state` other than `terminated`, then divide by the initial group size.

### Reproduce a Gather run

From the repository root in PowerShell, run the two open-field cases from the coursework. Both start 20 agents at `(-4, 0)` with a 1 m spawn radius and seed 42. The target at `(12, 0)` is 16 m away and has a 1.5 m radius. The default profile uses separation, alignment and cohesion weights of 10, 1 and 3 and a 0.1 s time step. The commands change only the command weight. Choose fresh paths for `--trace` when repeating the example.

```powershell
New-Item -ItemType Directory -Force work | Out-Null
cargo run --release --locked --bin simulation -- --steps 1000 --group -4 0 20 1 42 boids --command-weight 5 --gather 12 0 1.5 --trace work/gather-w5.jsonl
cargo run --release --locked --bin simulation -- --steps 1000 --group -4 0 20 1 42 boids --command-weight 15 --gather 12 0 1.5 --trace work/gather-w15.jsonl
```

| Command weight | `Arrived` at 100 s | Living centers inside or on the circle at 100 s | Contacts through 100 s |
| ---: | ---: | ---: | ---: |
| 5 | 20/20 | 5/20 | 0 |
| 15 | 20/20 | 20/20 | 0 |

Read `arrived` and the per-agent fields from the final snapshot. For the contact count, look for `agent_contact` and `obstacle_contact` in the CLI summary's full `events` list or across all JSONL snapshots. [Coursework data](experiments/gather-grid.csv)

Run the Gather regression tests with `cargo test --locked --test gather`.

For a short diagnostic run, set `BOIDSLAB_LOG=trace` before launching the CLI or viewer. The core writes `gather_target` for target selection and reuse, `obstacle_detour` for the chosen waypoint, `reconcile` for adjustments to velocity proposals, and `agent_commit` for the resulting state to stderr. [Core logging](logging.md) · [Paired obstacle runs](experiments/obstacle-pilot.uk.md)

## Objects and field controls

Pause and choose **Scene → Draw wall**. Set **Thickness (m)**, drag with the left mouse button and release to place the wall. **Hold Shift until you release the mouse** for a straight line. Freehand drawing smooths small deviations and keeps bends. **Esc** or leaving the canvas cancels the stroke.

A stroke needs at least 6 pixels. It can contain up to 4096 pointer samples and 128 segments after simplification. Each segment remains editable in the saved scene. If a segment touches a living agent or blocks an active target, the viewer rejects the entire stroke.

For **Rectangle [O]**, drag the horizontal width and release, click a height, then rotate and click to commit. Repeat to add more. Inspect an existing rectangle to resize it using exact fields or drag its round rotation handle. Obstacle editing is atomic; the final pose cannot touch a living agent or active target. Intermediate poses during rotation are not simulated. **Clear objects** removes every rectangle and all wind/noise fields.

Wind and noise fields can be added independently. Click for typed dimensions or drag from center, then rotate and click. Width and length are metres, speed m/s and noise sigma metres; angles are degrees in UI/CLI and radians in Rust APIs. Inspect to edit or rotate an existing field. Alt-click cycles objects without selecting agents. Multiple wind vectors add. Measurement noise affects observed positions but physical contacts and field membership use true coordinates.

Restart keeps the committed scene, paths, current profiles and policies, and regenerates each group at its original spawn center and seed. Groups inserted at different times into overlapping areas may not fit simultaneously at restart; restart then fails atomically and keeps the current scene. Explicit-agent groups have no seed recipe and cannot use seeded restart. There is no replay viewer yet.

## Scene presets

The **Preset → Environment** tab saves obstacles, wind zones, noise zones and saved paths, without groups, profiles, simulation time or agent states. Enter a filename and choose **Save new**; existing files are never overwritten. Use a different filename to save another revision. Pending object previews and uncommitted path drafts are not included. Relative filenames are resolved from the application's working directory; absolute filenames are also accepted.

Pause and choose **Load** to replace the current environment and saved-path library. Existing groups, their profiles, states, selected group, active commands and active routes remain. The saved path selection and object-edit previews are cleared after a successful load. A new obstacle touching a living body, active gathering target or active route point rejects the entire load, preserving the prior scene and event history. Loading can be repeated with different groups or changed parameters. Loading is also available after Stop.

The UTF-8 file is a versioned, line-oriented text format, independent of the JSONL trace format. Its header is `SWARM_SCENE_V1`. Each following nonempty line is `obstacle x y width length angle`, `wind x y width length angle vx vy speed`, `noise x y width length angle sigma`, or `path radius x1 y1 ...`; angles are radians, all lengths metres, and wind velocity and speed m/s. Invalid entries, unsupported versions and nonfinite/invalid values are rejected. Avoid editing files while they are being loaded.

In CLI, `--scene PATH` loads the same preset before adding command-line obstacles and fields or spawning groups. For example: `cargo run --release --bin simulation -- --scene scene.swarm --group 0 0 10 2 42 boids --speed 2 --steps 200`. Saved paths are available in the output but do not automatically become group commands. JSON events contain `paths_replaced` when loading a preset; it records the replacement path library.

## Core model

For each moving Free Boids agent, the engine computes a vector away from neighbors inside the separation radius, a mean neighbor direction, and a vector toward visible React neighbors. Each nonzero vector is normalized, multiplied by its rule weight and added. A direction command contributes a separately weighted vector. `turn_response` mixes the normalized request with the current direction per step; the result is normalized to the configured airspeed. The heading coefficient is per step, so changing `dt` changes the turn rate. Separation uses both React and Avoid neighbors; alignment/cohesion use only React. No physical forces, mass, acceleration or jerk are modeled.

Touching or overlapping rectangles form one wall for steering. When the nearest surface is within view, the planner can use the whole connected outline. It chooses the nearest wall blocking the intended path and looks for a detour via exposed corners. Separate walls keep their gaps. Physical contact is still checked against each rectangle. [Before and after trajectories](figures/walls.png)

Obstacle weight blends the original and detour directions from 0 to 1 and saturates at 1. Physical collisions remain active at weight 0. For controlled commands, a one-step check of visible neighbors and walls may reduce speed or change direction. Jams and collisions remain possible, especially with several obstacles.

Gather and route-end parking use local free-space candidates. For a region with radius `R` and `N` living group members, the preferred spacing is `max(separation_radius, 2.6 * body_radius, min(0.8 * R * sqrt(pi/N), 0.9 * neighbor_radius))`, increased when respecting a larger neighboring body requires more clearance.

Route progress is per agent. A route is the union of segment bands and round joins/end caps; the stored radius is half the user-facing width. Centering nudges targets toward the axis. Cohesion can slow leaders based on visible React followers. Agents can leave the corridor to avoid objects or through wind; no hard boundary or formation slots exist.

Gather, Spread and Route add local target guidance to the same three Boids rules. The controller checks nearby obstacles when obstacle weight is positive and tests candidate velocities against visible neighbors when separation weight is positive. For moving agents in these commands, positive separation weight also enables up to three passes of velocity reconciliation. Groups marked Ignore are excluded from local perception. Physical contacts are still checked separately. Instantaneous changes in velocity are a simplification of the educational 2D model.

Wind adds to ground velocity sampled at the step start: `ground_velocity = air_velocity + wind`; `position_next = position + ground_velocity * dt`. Controlled motion can compensate wind up to its airspeed limit. Noise is zero-mean Gaussian position error per axis, deterministic from group seed, local agent index, step and field index. Reading data does not consume randomness. Field membership and collisions use true position; noisy perception may differ from the UI's true-position neighbor lines. A failed numerical step preserves the previous state and clock.

## CLI and output

```powershell
cargo run --release --bin simulation -- --steps 400 --rectangle 4 0 2 3 --obstacle-angle 30 --rectangle 8 2 1 2 --obstacle-angle -15 --group -3 0 10 1 42 boids --gather 12 0 1 --group -3 5 8 1 99 boids --interaction 0 1 avoid --interaction 1 0 ignore --trace run-001.jsonl
```

`--rectangle X Y WIDTH_X HEIGHT_Y` and `--square X Y SIDE` may be repeated. `--obstacle-angle DEG` applies to the preceding shape; it may also precede the first shape. `--wind-rect X Y WIDTH LENGTH ANGLE_DEG SPEED` and `--noise-rect X Y WIDTH LENGTH ANGLE_DEG SIGMA` may be repeated. Rectangle Rust APIs use radians and `Rectangle::new(center, width, length)` where length runs along angle zero; CLI obstacle X/Y dimensions correspond to length/width before rotation.

`--group X Y COUNT RADIUS SEED boids` starts a group. Profile/command/route options after it configure that group up to the next group; profile values carry forward, commands reset. All groups share `dt`. Without explicit groups, the original `--agents` invocation remains available; `--empty` starts without agents. Run `--help` for the complete option list.

Stdout is a single v14 JSON object. `--trace` creates a new file only, containing an initial snapshot, every Nth completed step (configured by `--trace-every`) and the final snapshot. It never overwrites a file. `units` names SI units; `groups` contains IDs, seed recipes, profiles, commands, colors and interaction overrides; `paths` contains saved geometry; `agents` includes `group_id`, true/measured position, ground/air/wind velocities, state and waypoint index; `scene.rectangles` contains all obstacles and `scene.rectangle` mirrors the first for compatibility. `events` contains sequence, step and time for scene, group, profile, interaction, command and state changes. An event appears once across JSONL frames; stdout summary contains the full history. State events are reported at step precision. Long recordings use memory/disk and an I/O failure may leave an incomplete line.

```python
import json
with open("run-001.jsonl", encoding="utf-8") as source:
    for line in source:
        frame = json.loads(line)
        # Analyze frame["units"], frame["groups"], frame["agents"], frame["events"].
```

[Ukrainian version](playground.uk.md).

## Export schema 2

v14 changes controlled parking behavior but retains this schema 2 export contract; compare the model field before combining results.

JSON uses `schema_version: 2`. Agent and group `uid` values remain stable across removal within a run; Restart starts a new run. `id` and `group_id` remain current indices. Events carry `agent_uids` and `group_uids`; `agent_contact` and `obstacle_contact` contain the substep contact time. Simultaneous contacts can produce multiple events. Use per-group settings from `groups`; legacy global fields are under `legacy`. `event_scope` distinguishes the full summary history from incremental JSONL events. `--trace-every N` writes the initial and final snapshot and every Nth step while retaining intermediate events. For Gather and Route, `task_observation` gives the true center's distance to the final target and whether the center lies within its preferred area. See the [Gather measurements](#gather) for the distinction between state and position.
