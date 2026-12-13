# BoidsLab core logging

[Українська версія](logging.uk.md) · [Getting started](../README.md) · [Viewer controls](playground.md)

Set `BOIDSLAB_LOG` before starting the CLI or viewer. Both use the same Rust simulation core and write diagnostics to standard error. The process reads the setting when the core first logs.

| Value | What appears in the log |
| --- | --- |
| `off` (default) | Core logging is disabled. |
| `events` | World creation and restart, group and profile changes, commands and routes, directed interactions, scene changes, contacts, agent state transitions and failed steps. |
| `debug` | Everything in `events`, plus step boundaries and each selected obstacle detour. |
| `trace` | Everything in `debug`, plus per-agent initial and committed states, perception and wind, visible neighbors, weighted Boids and command vectors, local Gather targets, route speed adjustments, obstacle queries and local velocity checks. |

Use the lowercase values shown above. Unset or unrecognized values disable logging. Trace output can grow quickly with the number of agents and steps. Start with `events` for a long session or `trace` for a short run that reproduces the behavior of interest.

## Save and inspect a CLI run

Run the following in PowerShell from the repository root. Choose a new trace filename for each run. Shell redirection with `>` or `2>` replaces the destination file if it already exists.

```powershell
cargo build --release --locked --bin simulation
New-Item -ItemType Directory -Force work/logs | Out-Null
$env:BOIDSLAB_LOG = 'trace'
./target/release/simulation.exe --scene analysis/experiments/obstacles/rotated-block.swarm --group -4 0 1 1 42 boids --gather 12 0 1.5 --steps 300 --trace work/logs/obstacle.trace.jsonl > work/logs/obstacle.summary.json 2> work/logs/obstacle.core.log
Remove-Item Env:BOIDSLAB_LOG
```

```powershell
Select-String -Path work/logs/obstacle.core.log -Pattern 'obstacle_detour|ObstacleContact|StateChanged|step_failed' | Select-Object -First 12
```

The JSON summary still goes to stdout. The optional `--trace` file holds simulation snapshots and events for the analyzer and plots. The core log is human-readable diagnostic text, and its fields can evolve independently of the JSON export schema.

## Record a viewer session

```powershell
cargo build --release --locked --features viewer --bin viewer
New-Item -ItemType Directory -Force work/logs | Out-Null
$env:BOIDSLAB_LOG = 'debug'
./target/release/viewer.exe 2> work/logs/viewer.core.log
Remove-Item Env:BOIDSLAB_LOG
```

In the viewer, load a map through **Preset**, add a group, assign **Gather**, then run playback. The same file can be followed from a second PowerShell session with `Get-Content work/logs/viewer.core.log -Tail 30 -Wait`. On Linux and macOS, omit `.exe` and prefix the launch command with `BOIDSLAB_LOG=debug` or `BOIDSLAB_LOG=trace`.

## Read a detour

1. Find `obstacle_detour` and note `world`, `from_step`, `agent_uid` and `obstacle`. The waypoint is the local steering target around the selected rectangle. The obstacle index refers to the current scene.
2. At `trace` level, match those fields to `obstacle_query`, `steer_request`, `candidate_rejected` and `steer_selected`. A query reports the distance to the rectangle surface and, when visible, whether the projected path crosses the enlarged obstacle. A local velocity check may rotate or slow the request. `reconcile` shows later adjustments against other agents’ proposed velocities.
3. A step starting at `from_step=N` commits as `step=N+1`. Check `agent_commit` for the resulting position and state. `AgentContact` and `ObstacleContact` are physical contacts, with the time within the completed step. `step_failed` reports the last valid step if the attempted update fails.

`world` identifies a simulation within the process. A successful restart creates a new world and references the previous one. Agent and group UIDs are stable within a world. Positions and distances are in metres, simulation time in seconds and velocities in metres per second. See the [paired obstacle experiments](experiments/obstacle-pilot.uk.md) for trajectory examples and runnable maps.
