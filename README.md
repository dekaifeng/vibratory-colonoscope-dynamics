# Vibratory Colonoscope Dynamics

Study vibration-driven propulsion, control tradeoffs and constraint margins.
[Reproduce](#reproduce) · [numerical and margin checks](docs/constraint_margin.md).

## Project timeline and provenance

| Milestone | Date | Scope |
|---|---|---|
| Research and innovation experience | Apr 2024 | I worked on a provincial student innovation project concerning an undriven vibrating colonoscope mechanism. |
| Public implementation and extension | Aug 2026 | I independently built and released the reduced-order simulation, parameter studies, robust-control comparison, tests, and documentation. |

The repository develops the engineering problem I worked on in 2024 into a documented public simulation; its code, parameter studies, tests, and result artifacts were independently implemented for this release.

A reproducible one-dimensional digital prototype for studying inertial
vibration propulsion under asymmetric, velocity-dependent friction. The model
represents a smooth endoscope/capsule surrogate containing a driven internal
mass, coupled spring-damper, and compliant travel stops.

> **My contribution and validation boundary:** I implemented the nonlinear 1D
> dynamics, friction and contact models, parameter sweeps, robustness studies,
> load-aware control comparison, planar-centerline extension, tests, and figures
> in this public version. It uses illustrative and synthetic parameters and is
> evaluated in simulation; hardware, anatomical, animal, human, clinical, and
> safety validation are outside the repository scope.

## Scope

- Coupled body and internal-oscillator dynamics integrated with SciPy.
- Direction-dependent regularized Stribeck friction.
- Compliant stroke-limit contact and actuator power calculation.
- Frequency-amplitude design sweep and +/-20% friction robustness study.
- CSV results, publication-ready figures, tests, and GitHub Actions.
- A Phase 2 folded-course surrogate with spatially varying curvature and fold
  loads, paired uncertainty scenarios, and fixed-versus-load-aware excitation.
- A Phase 3 planar centerline whose curvature drives resistance, plus explicit
  controller training and independent frozen-validation scenario sets.

## Representative synthetic result

| Metric | Result |
|---|---:|
| Selected excitation | 30 Hz, 0.40 N |
| Average forward speed after transient | **29.06 mm/s** |
| Net progress in 4 s | **115.63 mm** |
| Peak internal-mass travel | 3.50 mm |
| Stroke limit | 4.00 mm |
| Mean mechanical input power | 31.55 mW |
| Comparative transport efficiency | 8.06% |

![Nominal response](results/figures/nominal_response.png)

The parameter sweep covers 99 frequency-amplitude combinations. Selection uses
a 5% design margin on the internal-mass stroke. The selected feasible point
remains forward-moving at approximately **28.6-29.3 mm/s** when all static
and Coulomb friction levels are varied by +/-20%.

![Design-space sweep](results/figures/design_space.png)

## Phase 2: folded-course robustness

The selected 30 Hz, 0.40 N point was evaluated on 24 deterministic paired
courses. Each course varies baseline friction, distributed curvature drag, and
three fold profiles. A load-aware policy retains a continuous 30 Hz sinusoid
and raises amplitude smoothly to at most 0.48 N in high-load regions.

| Strategy | Passes | Pass rate | Median final progress | Median input energy | Worst stroke |
|---|---:|---:|---:|---:|---:|
| Fixed 0.40 N | 6/24 | 25.0% | 146.73 mm | 215.12 mJ | 3.52 mm |
| Load-aware 0.40-0.48 N | 20/24 | **83.3%** | **154.23 mm** | 238.00 mJ | 3.52 mm |

The improvement costs about 10.6% more median mechanical input energy. No
trial exceeded the 4 mm stroke constraint. These are synthetic, paired-model
results—not evidence of anatomical, animal, human, or clinical performance.

![Folded-course strategy comparison](results/course/figures/strategy_comparison.png)

The full method and pass criterion are in the
[folded-course study note](docs/course_study.md); trial-level values are in
[`results/course/monte_carlo_trials.csv`](results/course/monte_carlo_trials.csv).

## Phase 3: centerline-aware optimization

A harmonic heading model now creates an explicit planar centerline. Its local
curvature contributes to resistance along arc-length progress, while the Phase
1 coupled oscillator and friction dynamics remain unchanged. Six controller
candidates were ranked on six training scenarios; the selected parameters were
then frozen before evaluation on 16 scenarios from a different seed.

| Frozen validation strategy | Passes | Pass rate | Median final progress | Median input energy | Worst stroke |
|---|---:|---:|---:|---:|---:|
| Fixed 0.40 N | 0/16 | 0.0% | 134.50 mm | 214.08 mJ | 3.35 mm |
| Optimized 0.40-0.48 N | **4/16** | **25.0%** | **147.19 mm** | 254.46 mJ | 3.95 mm |

![Planar centerline traversal](results/geometry/figures/centerline_traversal.png)

The controller gains 12.69 mm of median progress but uses about 18.9% more
median mechanical input energy. Its worst simulated stroke is 3.947 mm, only
0.053 mm below the nominal limit, so this result is not presented as a
hardware-ready controller. See the [optimization protocol and limitations](docs/geometry_optimization.md).

The tuning code now accepts an explicit minimum training stroke margin and
rejects the study if every candidate is infeasible. Validation summaries include
95% Wilson intervals and minimum observed stroke margins. The historical 4/16
pass rate has a 95% interval of approximately 10.2–49.5%, under the synthetic
scenario sampling assumptions. Historical controller and trial tables remain unchanged.

The project is motivated by published work showing that friction modelling and
excitation parameters are central to vibro-driven gastrointestinal robot
locomotion. See the open-access [large-intestine multibody study](https://pmc.ncbi.nlm.nih.gov/articles/PMC12657589/)
and [small-intestine finite-element study](https://doi.org/10.1016/j.ijmecsci.2021.106621).
The equations and metric definitions are documented in [the model note](docs/model.md).

## Reproduce

```bash
python3 -m venv .venv
. .venv/bin/activate
python -m pip install -e '.[dev]'
scripts/verify.sh
vibro-colonoscope-study --output-dir results
vibro-colonoscope-course-study --output-dir results/course
vibro-colonoscope-geometry-study --output-dir results/geometry
```

## Model limits

- Synthetic one-dimensional rigid-body model, not an anatomical simulation.
- Friction parameters are illustrative and not fitted to human or animal data.
- Regularized Stribeck friction approximates stick-slip but does not enforce an
  exact static-friction complementarity constraint.
- The Phase 2 curvature/fold course is a one-dimensional resistance profile,
  not geometric anatomy or deformable tissue.
- Phase 3 visualizes a planar centerline, but dynamics remain one-dimensional
  along arc length; it does not solve transverse contact or tissue mechanics.
- No contact pressure, tether, fluid, hardware, animal, human, clinical, or
  safety validation.
- The repository is an engineering simulation and does not make medical-device
  or clinical-performance claims.
