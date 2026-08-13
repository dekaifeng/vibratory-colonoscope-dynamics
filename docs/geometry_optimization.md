# Planar centerline and controller optimization

Phase 3 introduces a planar centerline so that distributed resistance can be
derived from explicit path curvature rather than a prescribed sinusoidal load.
Progress `s` is still a one-dimensional arc-length state. The centerline is
defined by a harmonic heading angle, and Cartesian coordinates are obtained by
integrating its unit tangent:

```text
theta(s) = sum A_i sin(2 pi s / lambda_i + phi_i)
kappa(s) = d theta / ds
dx/ds = cos(theta),  dy/ds = sin(theta)
```

The added resistance magnitude combines baseline drag, absolute curvature,
and smooth localized fold loads:

```text
L(s) = L_base + K_kappa |kappa(s)| + sum L_fold,i(s)
```

This provides interpretable geometry and a path-colored load visualization.
It does not model transverse motion, wall contact, lumen diameter, tissue
deformation, pressure, self-contact, or three-dimensional anatomy.

## Train/frozen-validation protocol

Six load-aware policies form a small predefined grid:

- boost amplitude: 0.44, 0.46, or 0.48 N;
- boost onset: 0.025 or 0.040 N;
- full boost occurs 0.045 N above onset;
- base excitation remains 0.40 N at 30 Hz.

Candidate selection uses six scenarios generated with seed `20260814`.
Candidates that violate the 4 mm stroke constraint are rejected; remaining
candidates are ranked by pass rate, final progress, then lower energy. The
selected parameters are frozen before evaluation on 16 independently generated
scenarios using seed `20260914`. Both strategies see the exact same validation
scenario in each pair.

The selected policy uses 0.48 N maximum amplitude, with a 0.025-0.070 N load
transition. On the frozen set, it completes 4/16 courses versus 0/16 for the
fixed 0.40 N policy. Median final progress rises from 134.50 to 147.19 mm, while
median mechanical input energy rises from 214.08 to 254.46 mJ. Worst internal
stroke is 3.947 mm, leaving only 0.053 mm to the nominal limit. This narrow
simulation margin makes the policy unsuitable for direct hardware transfer.

The sample sizes are engineering regression sets, not a basis for statistical,
biological, safety, or clinical claims. The optimization is deterministic and
reproducible but only valid for the documented synthetic parameter ranges.
