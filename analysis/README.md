# Swarm analysis

Runs the Rust simulator and produces per-frame CSV metrics, per-run plots, seed summaries and a Markdown report. Model physics remain in Rust. Requires Python 3.11+, NumPy and Matplotlib. Tested with Python 3.12.10, NumPy 2.5.3, Matplotlib 3.11.1 on Windows.

From the repository root in PowerShell:

```powershell
cargo build --release --locked --bin simulation
cd analysis
python -m pip install -e .
python -m unittest discover -s tests
python -m swarm_analysis run experiments/smoke.json --binary ../target/release/simulation.exe --output ../work/analysis/smoke --timeout 60
python -m swarm_analysis run experiments/first_experiments.json --binary ../target/release/simulation.exe --output ../work/analysis/first --timeout 60
python -m swarm_analysis run experiments/formation_rules.json --binary ../target/release/simulation.exe --output ../work/analysis/formation-rules --timeout 120
```

Choose a new output directory on each run: existing folders are not overwritten. The Rust executable must be built before running; the tool never rebuilds it automatically. On other operating systems use the appropriate executable name. Open `report.md` from the suite folder. Each run keeps `metadata.json`, raw `stdout.json`, `stderr.txt`, `trace.jsonl`, validation, metrics CSV, summary and plots. `aggregate.json` holds per-seed values and summary statistics. A preset can be included in a manifest as a `scene` path relative to the manifest; its contents are copied before running.

To recompute derived files from a run, or rebuild a suite report:

```powershell
python -m swarm_analysis analyze ../work/analysis/first/RUN_DIRECTORY
python -m swarm_analysis report ../work/analysis/first
```

Experiment descriptions use JSON. See `experiments/first_experiments.json`: each case lists Rust CLI tokens and a grid. `${name}` is substituted only as a whole token; grids expand in sorted key order. `--scene`, `--trace` and `--trace-every` are managed by the runner. `--group` parameters belong to that group; specify profiles explicitly to avoid inheritance. Successful and failed runs are listed separately; a suite with failures exits nonzero.

## Coursework checks

Run these commands from the repository root with the analysis environment active. Use a fresh output directory for each run.

```powershell
cargo build --release --locked --bin simulation
python analysis/coursework.py density-view --output work/density-view
python analysis/coursework.py rule-windows --output work/rule-windows
python analysis/coursework.py time-step-matched --output work/time-step-matched
```

`density-view` extends the 12 [density study](../docs/experiments/density.csv) starts with 80 agents in a 6 m radius to 300 s. Each start runs with 3 m and 6 m vision. Compare `formed_80_s` with the 60 s and 300 s deadlines, then check `stable_80_at_60_s` and `stable_80_at_300_s` for the final three seconds of each interval. The first minute at 3 m reuses the original conditions.

`rule-windows` replays the 48 rule ablations. Compare `formed_80_s` (first confirmation) with `stable_80_at_60_s` (criterion met over the final three seconds).

`time-step-matched` runs two scenes on 12 fixed starts each. It replays 48 controls from [the previous study](../docs/experiments/time-step-confirmation.csv) and checks the initial positions and headings within each triple. It saves only the 24 additional outcomes at a 0.025 s step with the turn response matched approximately per second. The 48 paired differences subtract each control from its matched outcome. Replays use the same starts and do not increase the sample size.

## Interpretation and current limits

- `arrived` includes Hold and is not by itself evidence of successful navigation. Target-circle membership is descriptive; the simulated region is soft.
- A contact event is not necessarily a unique collision incident when contacts are simultaneous. Body gaps from snapshots cannot guarantee absence of swept collisions.
- The analysis supports schema 2 / `boids-2d-v13` and `boids-2d-v14`, fixed groups and static commands. Each trace must use one model version. Reports reject aggregation of both models in one parameter combination. Use runner `--trace-every N` to save every Nth step; initial/final frames and all intervening events remain mandatory. UIDs are scoped to one run.
- Validation and CSV calculation stream every recorded frame. Plot storage is capped at 1,000 frames and approximately 100,000 agent observations (at least initial/final frames). Plot lines connect saved points; they do not reconstruct unsampled motion. The final JSON summary and its full event history still live in memory. Pair distances remain quadratic, with calculations skipped when the living population squared exceeds 2,000,000; CSV reasons and report warnings expose every omission. This is not yet validated for very large populations.
- Cross-platform bitwise reproducibility is not promised. A supplied binary's source revision cannot be verified from its hash; its origin is marked unknown.
- Reports retain planned, valid, failed/incomplete and completed counts, even for all-failed combinations. Completion rate uses valid applicable observations only: Free Boids/Hold are null, valid unfinished arrival tasks are zero. Reports show termination, RMS spread, sampled world body gap, arrival time and polarization; they do not select an optimal setting. `process_seconds` includes initialization and output, `analysis_seconds` covers validation/metrics, and `plotting_seconds` covers per-run figures. Suite report rendering is separate. None is GUI FPS or core-only timing.


## Output interpretation (analysis version 3)

New experiment profiles use a **0.10 m radius / 0.20 m diameter**. Historical files are preserved; rerun into a new directory to compare body sizes. Reanalysis never changes simulator output or its physical settings.

CSV includes run hash, case, swept parameters, analysis version and SI units. Distances (`spread`, `nearest_neighbor`, `min_body_gap`, target/route errors) are metres; speed is m/s; time is seconds; state fractions and polarization are dimensionless. `nearest_neighbor` is the median of each living agent's nearest living neighbor **within its group**. `min_body_gap` is the minimum living-body gap **across the world**, repeated on group rows. It excludes terminated markers and is not a swept-contact test. `undefined_reasons` explains blank cells. Exact observed contact-event counts are reported separately and are world-level, not per-group counts.

`time_to_50_arrived`, `time_to_90_arrived` and `time_to_100_arrived` are the first completed simulation ticks with at least 50%, 90% and 100% of the original group arrived. It is reconstructed from all validated state-change events, including transitions between snapshots. Each corresponding `time_to_*_interval` brackets the tick with the previous tick (or [0,0] initially); it does not invent a substep arrival instant. It measures first attainment, not sustained completion. Time averages use completed trials only. Sampled minima and geometric plots still depend on trace frequency.

`invalid_output` means validation failed; `analysis_failed` means metrics/plotting failed after input validation; process timeout/failure, setup failure, interruption and unstarted trials remain distinct. Reanalysis first invalidates previous summaries/CSV/figures. Suite reports link results only when metadata and validation agree. Metadata is checked for the requested horizon and process outcome; manually supplied traces without metadata produce an explicit verification warning. Sparse standalone traces must include metadata declaring their interval.

A sample streaming check on Windows (20 stationary agents, 1,200 versus 3,600 steps) read 8.24 versus 24.71 MB of trace data; Python-traced peaks were 18.14 versus 27.05 MB with 601 versus 901 plot frames. Instrumented analysis took 2.21 versus 6.57 s. Two 200-agent, 100-step stationary cases with spawn radii 3 m and 30 m used approximately 25 MB and 1.5 s each. These are local diagnostic measurements with plotting mocked and allocation tracing enabled, not process RSS, engine benchmarks, active-swarm scaling limits or a reason to choose a spatial index yet.

## Українська вижимка

Типовий радіус — 0,10 м, діаметр — 0,20 м; старі результати зберігають свій розмір. Аналізатор потоково перевіряє записи, підтримує `--trace-every` та зберігає всі події. Для графіків кількість точок обмежена; мінімальні відстані між кадрами невідомі. Прибуття відновлюється за подіями з точністю до кроку моделі.

Час Rust, обробки та графіків вимірюється окремо. Free Boids не отримує хибні 0% прибуття: метрика не застосовується. Невдалі запуски, незавершені задачі й пропущені метрики видимі у звіті. Повторний невдалий аналіз не залишає старий успішний підсумок. Велика кількість агентів, довгі активні сценарії та 3D потребують окремої перевірки.


## Swarm geometry and route tracking

Analysis version 3 adds a geometric connectivity graph for each group of living agents. Two agents are connected when their center-to-center distance is at most `component_radius_m` (default **1 m**); connected components include indirect chains. `component_count` and `largest_component_fraction` describe fragmentation at that chosen distance. The link distance is independent of view radius, collision size, radio range and directed group policies. Keep it fixed when comparing scenarios. Pass `--component-radius 2.0` to `run`, or to `analyze` to reprocess one run. The value is stored in metadata, summary and every CSV row; changing it changes the analysis, not the Rust simulation. A radius must be positive and finite. Pair-limit omissions are reported as undefined.

`elongation` is the square root of the ratio of principal covariance eigenvalues for living positions; 1 is equally spread along both axes. It is undefined for fewer than two living agents or zero/negligible transverse spread, with a reason in the CSV. This is a geometric snapshot, not a physical formation or a route-relative width. `route_inside_fraction` is the fraction of living agents within the radius of any route segment. It is undefined outside route commands or with no survivors; it measures proximity, not correct waypoint progression and may be misleading at self-intersections. The `cohesion.png` figure shows these quantities through sampled time. The report includes mean first world contact time only among runs where a contact occurred, alongside counts in the seed data.

Arrival threshold times are first attainments, not proof that the swarm stayed assembled. The report includes counts at all three thresholds, applicable valid trials and the seed-level timings; deaths remain in the original-population denominator. Non-arrival commands are not applicable. See the [gather investigation](../docs/arrival-investigation.md) for a reproducible example of why these distinctions matter.

## Formation and relative close approaches (analysis version 4)

`formation_rules.json` studies the first two coursework questions: emergence from random disk positions and headings, and the separate effects of separation, alignment and cohesion. It has a fixed 20-agent scene, three matched seeds, a 60-second horizon and one changed weight at a time. These are exploratory pilot runs, not an optimal-parameter search. Its new `formation.png` plot displays the two formation signals and close-pair counts.

For Free Boids, `time_to_formation` is the end of the first 3-second interval during which moving-agent polarization is at least 0.8, the largest geometric component contains at least 80% of **living** group members, and at least 80% of living members move. At least two living agents are required. A failed intermediate frame resets the interval. `survival_at_formation` separately records the fraction of the original group still alive. Formations are undefined for non-flock commands or sparse traces (`--trace-every > 1`), and a missing result at the horizon is not a zero-second formation. The link distance is the recorded `component_radius_m`; hold it fixed for comparisons. These thresholds are provisional operational definitions, not biological or engineering standards.

Close-approach thresholds are dimensionless: `(center distance - radius_i - radius_j) / ((radius_i + radius_j) / 2) <= 0.5, 1, 2`. For equal 0.10 m radii these correspond to surface gaps of 0.05, 0.10 and 0.20 m; if radii differ the mean of the two radii is used. Per-frame `close_pairs_le_*r` counts living UID pairs across the entire world. `sampled_proximity_episodes` counts a pair once when it first enters a threshold and again only after an observed exit and re-entry. These are sampled episodes: between-frame excursions can be missed, and sparse traces can split or join episodes incorrectly. Swept contact events remain the collision evidence. Pair-limit omissions are null with a warning. World counts repeat on group CSV rows; do not sum those rows across groups.

### Українською

Час формування визначається за узгодженістю напрямків і найбільшою зв'язною групою серед **живих** агентів протягом 3 секунд; виживання показується окремо. Пороги 0,8 і 3 с — попередні робочі визначення. Небезпечні зближення вимірюються через зазор між тілами, поділений на середній радіус пари, з порогами 0,5, 1 і 2. На графіку видно кількість близьких пар; епізоди рахуються за збереженими кадрами й можуть пропускати події між ними. Фізичні зіткнення визначаються окремими подіями.

## Українська вижимка: нові показники

Run the bundled A/B recipes from `analysis/`:

```powershell
python -m swarm_analysis run experiments/paired-recipes.json --binary ../target/release/simulation.exe --output ../work/analysis/paired-recipes --timeout 60
```

Recipe cases use a manifest-relative `experiment` path with empty `args` and `grid`. Each result keeps the copied recipe, expected horizon, recipe and binary hashes, analysis version, and Git revision and dirty state when available. The launcher records the binary hash with origin marked unknown. Analysis settings, including the graph link radius, remain in the runner metadata.

The general analyzer evaluates formation against 80% of the living population. By that criterion Demo B forms at 5.4 s. The coursework command `python analysis/coursework.py paired` uses 80% of the initial population for its headline result. Demo B finishes with 60 of the initial 80 agents and does not meet that criterion.

Analysis version 5 adds `largest_component_initial_fraction` to the frame CSV. The existing `largest_component_fraction` uses the living count. With no survivors, the first is zero for a nonempty starting group and the second is undefined.

For complete Free Boids traces, the analysis summary reports `formed_at_end`, `condition_longest_s` and `condition_time_fraction`. They use the existing living-population criterion. The duration measures use the condition before the 3-second confirmation and assign each interval to its left frame. Coursework `link-sensitivity` reports these duration measures for 80% of the **initial** composition, and labels both component fractions in its CSV.

Додано кількість геометричних компонентів, частку найбільшого компонента, витягнутість рою та частку живих агентів у коридорі маршруту. Радіус зв'язку для аналізу задається окремо через `--component-radius`, типово 1 м; він не змінює фізику. Час прибуття обчислюється для 50%, 90% та 100% початкової групи за подіями. Усі показники мають обмеження, описані вище.
