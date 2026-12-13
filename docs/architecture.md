# Code map

The CLI and viewer share the fixed-step core. UI state and rendering stay outside the library. The public API lives in `rust_playground::simulation`. See [Playground scenes](playground.md) for the current model, `boids-2d-v14`.

## Simulation core

All paths below are relative to `src/`.

| File | Responsibility |
| --- | --- |
| `simulation.rs` | Public reexports, simulation state and read-only accessors |
| `simulation/config.rs`, `simulation/agent.rs`, `simulation/error.rs` | Parameters and validation, agent state, public errors |
| `simulation/spawn.rs` | Construction and seeded initial placement |
| `simulation/groups.rs` | Group indices (shift on deletion), directed perception policies, group data and color |
| `simulation/profiles.rs` | Profile hash, atomic profile edits and seeded scene restart |
| `simulation/events.rs` | Step-indexed scene, command and lifecycle event history |
| `simulation/logging.rs` | Optional core diagnostics to stderr, configured through `BOIDSLAB_LOG` |
| `simulation/scene_preset.rs` | Versioned environment presets and atomic application |
| `simulation/commands.rs` | Commands and transitions between movement modes |
| `simulation/step.rs` | Atomic fixed step, controlled-velocity reconciliation, contacts and commit |
| `simulation/boids.rs` | Weighted Boids steering and local avoidance |
| `simulation/dispersion.rs` | Local repulsion towards the requested neighbor gap |
| `simulation/parking.rs` | Temporary local goals for gathering and final route parking |
| `simulation/geometry.rs` | Rotated rectangles/squares, exact shape queries and detours |
| `simulation/fields.rs` | Wind and measurement-noise zone definitions |
| `simulation/environment.rs` | Scene edits, wind sampling and deterministic observations |
| `simulation/route.rs` | Corridor geometry, progress, center bias and local speed cohesion |
| `simulation/collision.rs` | Swept contacts, chronological termination and arrival detection |
| `simulation/spatial.rs`, `simulation/math.rs` | Spatial buckets and shared vector operations |
| `playback.rs` | Playback state, interpolation and bounded wall-time catch-up |

`Simulation::new` takes the positions and headings of moving agents. It creates group 0 with fresh identifiers and clears any parking target or route progress inherited from another scene. `Simulation::step` reads one previous snapshot and commits only after all calculations succeed.

### Following a Gather step

1. `commands.rs` validates the target and resets local destinations. `parking.rs` checks the cached point against visible neighbors, the path and obstacles. An agent still moving after the settling interval chooses again. This lets it leave a temporary spot when another group vacates the center.
2. `boids.rs` proposes a velocity. `step.rs` reconciles moving agents’ requests in up to three passes when separation is enabled. `collision.rs` evaluates arrival and physical contacts. The [Gather guide](playground.md#gather) explains the independent geometric count.
3. With only Hold or Gather groups, no wind or noise zones, no moving agents and zero air velocities and drift, the clock can advance without rebuilding the grids. Detailed logs retain observations for parked Gather scenes and the per-agent commit records. Each step checks the conditions again.

## Applications

| File | Responsibility |
| --- | --- |
| `bin/simulation.rs` | Build/run the model, manage the trace file and report errors |
| `bin/simulation/options.rs` | Help text, argument parsing and CLI validation |
| `bin/simulation/output.rs` | JSON snapshot serialization |
| `bin/viewer.rs` | Window entry point and asynchronous frame loop |
| `bin/viewer/mod.rs` | Application state, initialization and frame orchestration |
| `bin/viewer/input.rs` | Keyboard/mouse input, picking, drawing and placement gestures |
| `bin/viewer/camera.rs` | Coordinates and zoom calculations |
| `bin/viewer/controls.rs` | Playback controls, live commands and restart |
| `bin/viewer/settings.rs` | Editable model settings, scene properties panel and validation |
| `bin/viewer/objects.rs` | Scene-object editing, selection and rotation helpers |
| `bin/viewer/groups.rs` | Group selection/spawn/profile UI and saved-path assignment |
| `bin/viewer/placement.rs` | Rectangle width/height/rotation stages and field placement |
| `bin/viewer/presets.rs` | Preset filename, save and load controls |
| `bin/viewer/glyphs.rs` | Agent shape and movement-direction rendering |
| `bin/viewer/canvas.rs` | Grid, agents, fields, obstacles, corridors and previews |
| `bin/viewer/inspectors.rs` | Agent/object information, notices and footer |
| `bin/viewer/theme.rs` | Window configuration, skin and shared widgets |
| `bin/viewer/tests.rs` | Viewer settings, coordinate, zoom and marker checks |

Each frame handles input and the playback, settings and command controls. The viewer then updates the markers, draws the canvas and overlays, and advances playback. A window below the minimum size pauses playback before processing the frame.

## Historical v8 refactor verification

The split was checked with the existing 73 tests, formatting and Clippy. Eleven saved CLI cases retained identical stdout, stderr and exit codes; a scene combining a rotated obstacle, wind, noise and a bent corridor retained all 601 JSONL frames byte for byte. A 1000-agent, 20-step release benchmark retained state fingerprint `7d6ea305a929cb3d`. These comparisons apply to the same local numerical environment; they do not establish cross-platform bitwise equality or a performance guarantee.

[Ukrainian version](architecture.uk.md).
