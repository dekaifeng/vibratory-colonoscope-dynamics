# Vibratory Colonoscope Dynamics

A one-dimensional coupled-oscillator simulation for studying inertial vibration
propulsion of a capsule/endoscope surrogate under asymmetric, velocity-dependent
friction. The model couples a rigid body and an internal driven mass through a
linear spring-damper and compliant stroke stops, then evaluates operating points
across parameter sweeps, spatially varying folded courses, and curvature-driven
planar centerlines.

## Capabilities

- Coupled body and internal-oscillator ODE model integrated with SciPy (`solve_ivp`).
- Direction-dependent regularized Stribeck friction and compliant end-stop contact.
- Frequency–amplitude design-space sweep with stroke-margin selection and +/-20% friction sensitivity analysis.
- Folded-course resistance surrogate comparing fixed excitation against load-aware amplitude scheduling across 24 paired scenarios.
- Planar harmonic-heading centerline whose local curvature drives axial resistance, with separate training and frozen validation scenario sets.
- Stick-slip regime and bifurcation sweep across excitation frequency and friction asymmetry, paired with an online extremum-seeking frequency-tracking controller (`AdaptiveExcitation`) evaluated under mid-run friction drift.

## Nominal Operating Point and Design Space

Sweeping 99 frequency–amplitude combinations and enforcing a 5% margin on the
4.00 mm internal-mass stroke limit selects **30 Hz, 0.40 N** as the nominal
operating point:

| Metric | Value |
|---|---:|
| Selected excitation | 30 Hz, 0.40 N |
| Average forward speed (post-transient) | **29.06 mm/s** |
| Net progress in 4 s | **115.63 mm** |
| Peak internal-mass travel | 3.50 mm |
| Stroke limit | 4.00 mm |
| Mean mechanical input power | 31.55 mW |
| Comparative transport efficiency | 8.06% |

![Nominal response](results/figures/nominal_response.png)

When static and Coulomb friction levels are scaled by +/-20%, the selected point
maintains forward motion at **28.6–29.3 mm/s** without exceeding the stroke limit.

![Design-space sweep](results/figures/design_space.png)

## Folded-Course Robustness

To test behavior under spatially varying resistance, the nominal 30 Hz, 0.40 N
excitation is evaluated across 24 paired courses that vary baseline friction,
distributed curvature drag, and three Gaussian fold profiles. A load-aware
policy keeps the 30 Hz carrier continuous and ramps force amplitude smoothly up
to 0.48 N in high-load regions:

| Strategy | Passes | Pass rate | Median final progress | Median input energy | Worst stroke |
|---|---:|---:|---:|---:|---:|
| Fixed 0.40 N | 6/24 | 25.0% | 146.73 mm | 215.12 mJ | 3.52 mm |
| Load-aware 0.40–0.48 N | 20/24 | **83.3%** | **154.23 mm** | 238.00 mJ | 3.52 mm |

Load-aware scheduling raises target completion from 25.0% to 83.3% at the cost
of 10.6% higher median mechanical input energy, with all trials staying within
the 4 mm stroke limit. Full details are in [docs/course_study.md](docs/course_study.md)
and trial-level data in [`results/course/monte_carlo_trials.csv`](results/course/monte_carlo_trials.csv).

![Folded-course strategy comparison](results/course/figures/strategy_comparison.png)

## Planar Centerline and Controller Optimization

Extending the course to a harmonic-heading planar centerline derives distributed
resistance directly from local path curvature while keeping the 1D axial
oscillator dynamics unchanged. Six load-aware candidates were ranked on 6
training scenarios (`seed=20260814`), and the selected controller (0.48 N peak
boost, 0.025–0.070 N load ramp) was frozen before evaluation on 16 independent
validation scenarios (`seed=20260914`):

| Validation strategy | Passes | Pass rate | Median final progress | Median input energy | Worst stroke |
|---|---:|---:|---:|---:|---:|
| Fixed 0.40 N | 0/16 | 0.0% | 134.50 mm | 214.08 mJ | 3.35 mm |
| Optimized 0.40–0.48 N | **4/16** | **25.0%** | **147.19 mm** | 254.46 mJ | 3.95 mm |

The tuned controller adds 12.69 mm of median progress for 18.9% more median
input energy, though its worst-case stroke (3.947 mm) leaves only a 0.053 mm
margin below the 4.00 mm limit. See [docs/geometry_optimization.md](docs/geometry_optimization.md)
for the tuning protocol and candidate table.

![Planar centerline traversal](results/geometry/figures/centerline_traversal.png)

## Stick-Slip Regime Map and Adaptive Frequency Tracking

Sweeping 285 combinations of excitation frequency (`10–46 Hz`) and friction
asymmetry ratio (`0.6–2.0`) at `0.25 N` maps four steady-state locomotion
regimes: **backward slip** (`81` points, `-80.15` to `-1.42 mm/s`), **stalled**
(`18` points, `-0.21` to `0.88 mm/s`), stroke-safe **periodic forward
progression** (`120` points, `1.64` to `29.68 mm/s`), and **high-speed
vibro-impact stick-slip** (`66` points, `1.12` to `80.83 mm/s`, crossing the
4.00 mm end-stop boundary near `23–24 Hz`).

To handle off-resonance startup and mid-run friction shifts without reading the
local environment resistance directly, `AdaptiveExcitation` measures realized
displacement rate and peak oscillator stroke over `0.25 s` windows and adjusts
excitation frequency online within `[26, 48] Hz` using stroke-safe backoff.
Across 12 paired drifting-friction courses (`1.6–2.2x` mid-course friction surge
followed by `0.7–0.9x` low-friction recovery, `7 s` horizon, `150 mm` target):

| Strategy | Passes | Pass rate | Median progress | Median speed | Worst stroke | Median energy | Median peak wall force |
|---|---:|---:|---:|---:|---:|---:|---:|
| Fixed 40 Hz (0.40 N) | 0/12 | 0.0% | 92.74 mm | 13.25 mm/s | 2.26 mm | 137.53 mJ | 0.318 N |
| Load-aware 40 Hz (0.40–0.48 N) | 0/12 | 0.0% | 97.21 mm | 13.89 mm/s | 2.26 mm | 147.96 mJ | 0.320 N |
| Adaptive frequency tracker (0.40 N) | **12/12** | **100.0%** | **165.19 mm** | **23.60 mm/s** | 2.77 mm | 253.93 mJ | 0.333 N |

Online frequency tracking raises median progression speed by 78.1% over fixed
detuned excitation while staying well within the 4.00 mm stroke limit (2.77 mm
worst stroke), at the cost of 84.6% higher median input energy and 4.6% higher
median peak wall force. Full sweep and trial tables are saved in
[`results/regime_map.csv`](results/regime_map.csv) and
[`results/adaptive_benchmark_summary.csv`](results/adaptive_benchmark_summary.csv).

![Stick-slip regime map and online adaptive frequency tracking](results/regime_map_and_adaptive.png)

## Quick Start

```bash
python3 -m venv .venv
. .venv/bin/activate
python -m pip install -e '.[dev]'
scripts/verify.sh
```

To regenerate the CSV outputs and figures individually:

```bash
vibro-colonoscope-study --output-dir results
vibro-colonoscope-course-study --output-dir results/course
vibro-colonoscope-geometry-study --output-dir results/geometry
vibro-colonoscope-regime-study --output-dir results --trials 12
```

## Documentation and References

- [Dynamics model and metrics](docs/model.md)
- [Folded-course robustness study](docs/course_study.md)
- [Planar centerline and controller optimization](docs/geometry_optimization.md)
- Motivating literature on vibro-driven gastrointestinal locomotion:
  - [Large-intestine multibody study (PMC12657589)](https://pmc.ncbi.nlm.nih.gov/articles/PMC12657589/)
  - [Small-intestine finite-element study (IJMecSci 2021)](https://doi.org/10.1016/j.ijmecsci.2021.106621)

## Limitations

- Reduced-order 1D rigid-body dynamics along arc length; transverse contact, wall pressure, lumen deformation, tether drag, and fluid effects are not modeled.
- Friction and course parameters are synthetic illustrative values rather than measurements fitted to biological tissue.
- Regularized Stribeck friction approximates stick–slip smoothly rather than enforcing exact zero-velocity static complementarity.
- The load-aware controller reads the simulated local resistance directly without a state or force observer.
