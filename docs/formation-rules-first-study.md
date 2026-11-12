# First Boids formation study

This pilot addresses the first two questions in the coursework topic:
formation from random initial positions and headings, and the effects of
separation, alignment and cohesion. It uses the current 2D Free Boids model,
not a calibrated UAV controller. The [experiment manifest](../analysis/experiments/formation_rules.json)
defines 27 runs: 20 agents in a 3 m spawn disk, 0.10 m body radius, 1 m view
radius, 0.1 s step, 60 s horizon, and matched seeds 7, 42 and 99. One rule
weight varies at a time; the others stay at the baseline (10, 1, 3).

The operational formation criterion is provisional: for 3 continuous model
seconds, polarization >= 0.8, the largest geometric component contains >= 80%
of **living** members, and >= 80% of living members move. It requires at least
two living agents. Survival relative to the original population is reported
separately. The 1 m component-link distance is an analysis choice, not a
physical connection or the pairwise collision radius.

All 27 runs completed and analyzed. **None met this formation criterion** within
60 s. In the three baseline runs there were 6, 9 and 6 agent-contact events;
the mean final largest-component fraction among survivors was 0.25. This is
an observed result of this setup and criterion, not proof that Free Boids
cannot form a swarm. Terminal polarization alone is misleading because many
agents have already been terminated or separated. Local outputs in
`work/analysis/formation-rules-v1/` contain every seed value, a report and a
comparison plot; the `work` directory is intentionally untracked.

The close-approach analysis tests surface gaps of 0.5, 1 and 2 times the mean
radius of each living pair. With equal 0.10 m radii these are 0.05, 0.10 and
0.20 m gaps. It counts observed pairs per frame and sampled entry episodes
across frames; neither proves continuous-time clearance. Actual contacts use
the simulator's swept collision events. Mixed body radii use the same
dimensionless rule, so no centimetre threshold is hardcoded into the analysis.

Before interpreting relative weights as a generally useful configuration,
repeat the pilot with an initial density/view distance that permits sustained
contact among neighbors, more seeds, and a sensitivity check of the provisional
formation and proximity thresholds. Do not silently tune the thresholds to
declare the current runs successful. Body size, group size and two-group
encounters are separate future experiments.

Reproduce from `analysis/` after building the release CLI:

```powershell
python -m swarm_analysis run experiments/formation_rules.json --binary ../target/release/simulation.exe --output ../work/analysis/formation-rules-new --timeout 120
```

## Коротко українською

Перший дослід перевіряє формування рою з випадкових позицій і напрямків та
окремий вплив трьох правил Boids. У 27 запусках із трьома seed жодна група не
відповідала попередньому критерію формування протягом 60 с. Частка найбільшої
групи рахується **серед живих**, а виживання — окремо від початкової кількості.
Зближення нормалізовано за середнім радіусом пари; пороги 0,5, 1 і 2 радіуси
можна порівнювати для агентів різного розміру. Це результат пілотної сцени,
а не висновок про неможливість формування чи оптимальні ваги.
