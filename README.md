# BoidsLab

[Українська версія](README.uk.md)

A fixed-step Boids simulation with a 2D playground, an experimental 3D mode and headless experiments. This is a research prototype. The 2D model remains `boids-2d-v14`, JSON schema 2.

The project lets you build scenes, control multiple groups and study how their behavior changes with the parameters. A Python analysis tool runs repeatable CLI experiments and generates plots and reports.

## What you can do

- Create independent groups and adjust separation, alignment, cohesion, speed, perception and body size.
- Guide a group toward a soft gathering area, along a wide route corridor, or let it move freely using Boids rules.
- Add several rotated rectangular obstacles, wind and measurement-noise regions; save and reload environment presets.
- Set directed interactions between groups and record physical contacts, including when groups ignore one another.
- Run headless scenarios with a fixed seed and analyze recorded positions and events in Python.

The coursework report covers the mathematical model, experiments, and reproduction commands in Ukrainian. [Coursework report](docs/coursework.uk.md)

## Getting started

Install the [Rust toolchain](https://www.rust-lang.org/tools/install) with Cargo. The viewer is an optional Cargo feature. The analysis workflow additionally requires Python 3.11 or newer, NumPy and Matplotlib; installation instructions are below.

From the project directory:

```powershell
cargo run --release --features viewer --bin viewer
cargo run --release --bin simulation -- --agents 10 --steps 600 --seed 42
cargo run --release --bin simulation -- --help
```

The first command opens the interactive playground. The second runs a simulation without a window and prints a JSON summary. The first build downloads the required Rust dependencies.

## Experimental 3D

Select **3D · Experimental** next to the language switch and press **F5**. The first scene uses the [Blender plain](assets/plain.blend) with four blocks. Switching pauses playback and keeps both scenes in memory. Right drag orbits, middle drag pans and the wheel zooms. Set **Placement Z** in metres or use Shift + wheel before each click. Choose **Route**, place points at different altitudes and press Enter. Click an agent to inspect its XYZ velocity, clearance and avoidance correction. F9 toggles its view sphere.

Export a triangulated Wavefront OBJ from Blender with Y up and −Z forward. In **Terrain**, drop the OBJ or enter its path, choose Y or Z up, set metres per file unit and confirm **Import OBJ** twice while paused. A successful import opens an empty 3D scene, ready to click a spawn center. Select **Gather** and click a destination. Imported surfaces affect steering and collisions. The loader reads geometry only, up to 32 MiB and 250,000 triangles. Use single terrain sheets and closed solid obstacles. The simulation has a floor and a ceiling. Horizontal motion can continue beyond the mesh.

To surround a solid, set **Placement Z** to 1.2 m and **Target radius** to 0.35 m. Use **Top view**, press **G** over the scene and click inside the center block. The orange diamond marks the hidden goal. Agents brake and spread over available exterior positions. Short sight or high speed can cause impacts. Route endpoints also accept hidden goals.

For a reproducible 20 s example, use the commands below from the repository root with the Python analysis dependencies installed. Choose new output paths for each run. See the [3D guide in Ukrainian](docs/flight3d.uk.md).

```powershell
cargo run --release --features flight3d --bin simulation3d -- --obj assets/plain.obj --steps 400 --trace demo3d.jsonl
cd analysis
python -m swarm_analysis.flight3d ../demo3d.jsonl ../report3d
```

## 2D playground

The viewer opens paused in Ukrainian. Switch to English with **УКР / EN** in the bottom right. Start with **Examples** to compare four Gather maps, goal weights 5 and 15, and avoidance on or off. Built-in examples keep running past 60 and 200 seconds. Use **Fit scene** to see both the start and the goal. The [classroom demo](docs/playground.md#quick-classroom-demo) walks through the counters and the [additional 240 runs](docs/experiments/followup.uk.md).

Choose **Group → Add [A]** and click the field. Select a group via **Prev**, **Next** or an agent click. On pause, use **Flight** or **Swarm** to apply a profile, **Group → Respawn** to change the population, or **Delete** to remove the group. **Scene → Draw wall** draws a freehand obstacle. Hold **Shift** until mouse release for a straight wall.

Controls include **Fly**, **Gather**, **Spread**, **Follow**, **Hover**, and **Free Boids**. A completed gesture returns to Inspect while the selected command remains active. In **Scene**, construct rectangles by dragging their width, clicking their height, then rotating and clicking; add multiple independently editable obstacles, wind and position-noise fields. A Route is a wide polyline corridor: click vertices and press Enter to save and assign, or save without a group and assign later. See [playground controls and data](docs/playground.md).

Use **Preset → Environment** to save the environment and saved paths to a new file and load them later into the same or another scene. Groups, their parameters and current commands are not part of the preset. Pause before loading; an obstacle conflicting with a living agent or active target rejects the entire load. Saving never overwrites an existing file: choose another filename. Relative paths use the program's working directory; absolute paths are also supported.

Per directed pair of groups, **React** applies social behavior and avoidance, **Avoid** applies avoidance only, and **Ignore** disables perception. Physical contact still terminates both agents even when they ignore each other. Identical behavior profiles share a color; IDs and the selection outline distinguish groups. Restart recreates seeded groups from their original spawn recipes, preserving current scene objects, saved paths, profiles and policies. Overlapping recipes or an obstacle can make restart fail; the previous scene is retained.

## Model and units

Distances and positions are in **metres**, time and `dt` in **seconds**, velocity and wind in **metres per second**. The grid shows metres per cell. A single unobstructed agent at 2 m/s travels 2 m in one simulated second. A speed of 1 m/s is 3.6 km/h. The numbers are illustrative and can be replaced with research parameters; units do not calibrate the model to a physical aircraft.

The default physical body radius is **0.10 m** (diameter **0.20 m**). The white body circle uses this world-space radius; the direction glyph is a screen marker. Explicit smaller or larger radii remain valid. Existing saved experiment outputs are not converted.

In Free Boids, each agent considers neighbors inside its omnidirectional view radius. Separation, alignment and cohesion produce direction vectors, which are normalized and added with independently configurable weights. A direction command adds a weighted direction. The resulting heading is blended with the previous heading using `turn_response` per simulation step and normalized to the configured airspeed. With no requested direction, it retains its heading. This is an agent-based model, not a force/mass model. The turn coefficient is per step, so changing `dt` without adjusting it changes turning behavior.

Obstacles are visible when the nearest rectangle surface enters the view radius. Steering treats touching rectangles as one wall and uses its outer corners for a [detour](docs/figures/walls.png). Obstacle weight 0 disables planning; between 0 and 1 it blends the detour, and values above 1 have the same effect as 1. Collision geometry is independent of that weight. A nearby obstacle off the path does not hide a wall ahead. This detour is an extension to the baseline rules and does not guarantee collision-free motion.

Gather, Spread and Route extend the same agent model with temporary local targets. They can slow or stop agents. The target circle is a soft density guide, not a rigid boundary or mandatory circular formation. For these controlled commands, a local candidate check and a bounded three-pass reconciliation examine visible neighbors and walls before committing the step. They respect directed interaction policies, but add behavior beyond classical Free Boids; they are not a complete path planner or a safety guarantee. Obstacles, noise, density, high speed and limited perception can still cause collisions or jams. There are no acceleration, braking, jerk, rotor or yaw dynamics in this branch; the previous model is preserved in `copter-experiment`.

In [Gather](docs/playground.md#gather), an agent can park outside the target circle. A blocked path or a full settling interval without arrival triggers a new parking choice. See the [two runs with seed 42](docs/playground.md#reproduce-a-gather-run) and the [investigation of persistent motion](docs/arrival-investigation.md).

Wind is a kinematic ground-velocity offset, not an aerodynamic force. Overlapping winds add; stronger wind can overcome a stationary agent. Noise is Gaussian position error, used by local perception. Physical contacts use true positions and swept disk/rectangle geometry through the whole step. Terminated agents remain markers and no longer obstruct others.

## CLI and analysis

```powershell
cargo run --release --bin simulation -- --steps 400 --rectangle 4 0 2 3 --obstacle-angle 30 --rectangle 8 2 1 2 --obstacle-angle -15 --group -3 0 10 1 42 boids --gather 12 0 1 --group -3 5 8 1 99 boids --interaction 0 1 avoid --interaction 1 0 ignore --trace run-001.jsonl
```

`--rectangle` and `--square` are repeatable; an angle following a shape applies to that shape. Group profile/command flags after `--group` apply until the next group declaration. Profiles carry forward, commands reset. `--empty` starts without agents. Without explicit groups, `--agents` retains the single-group CLI. See `--help` for options.

Run one environment with different groups, for example `cargo run --release --bin simulation -- --scene scene.swarm --group 0 0 10 2 42 boids --speed 2 --steps 200`. Explicit CLI rectangles and fields are added to the loaded environment.

Stdout contains a JSON summary with full event history. `--trace` creates a new JSONL file with the initial and final frames and every `--trace-every N` steps (default 1). Frames carry incremental events, including contacts between saved snapshots. Use agent and group `uid` values for identity because storage indices can change. Group parameters live in `groups`. The `legacy` field retains the former single-group view. See the [export contract](docs/playground.md#export-schema-2) and the [Python analyzer](analysis/README.md).

The CLI and viewer can write detailed core diagnostics to stderr. See the [core logging guide](docs/logging.md). The [obstacle experiment](docs/experiments/obstacle-pilot.uk.md) provides four reusable maps, paired results and trajectory plots.

### Run a first experiment

Build the headless simulator, install the Python analysis package, and run the small control suite. In PowerShell on Windows:

```powershell
cargo build --release --bin simulation
cd analysis
python -m pip install -e .
python -m swarm_analysis run experiments/smoke.json --binary ../target/release/simulation.exe --output ../work/analysis/smoke --timeout 60
```

On other platforms, use the corresponding executable path, typically `../target/release/simulation`. Choose a new output directory for each suite; the runner does not overwrite an existing one. Open `work/analysis/smoke/report.md` from the project root to inspect the results.

The suite stores raw JSON and traces, per-frame CSV metrics, trajectory and dynamics plots, and an aggregated report. Metrics include contacts, agent states, arrival thresholds, speed, polarization, spread, connectivity and route occupancy. A successful process does not necessarily mean the task was completed or that no collision occurred. See the [analysis guide](analysis/README.md) for the experiment format, additional commands and metric definitions.

## Verification and limits

```powershell
cargo test --all-features --locked --offline
cargo clippy --all-targets --all-features --locked --offline -- -D warnings
cargo fmt --check
```

The tests cover fixed-step motion in SI units, the individual Boids rules, deterministic seeding, directed group policies, multi-obstacle editing and contacts, preset roundtrips, routes, noise/wind, gathering, wall perception and JSON output. To test the Python analyzer, run `python -m unittest discover -s tests` from `analysis/` after installing its dependencies.

The same seed may produce different results across platforms. The viewer has no artificial agent-count cap, but dense scenes and pairwise spawn checks can be expensive. The [core benchmarks](docs/performance.md) measure simulation time with rendering excluded. The analyzer supports static CLI scenes and limits pairwise metric calculations. The [research roadmap](docs/research-roadmap-2d-3d.md) describes further experiments.

[Ukrainian version](README.uk.md) · [Architecture](docs/architecture.md) · [Playground details](docs/playground.md)
