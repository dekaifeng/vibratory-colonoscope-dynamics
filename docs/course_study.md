# Folded-course study

This study adds a one-dimensional spatially varying course to test whether the
nominal operating point remains effective under position-dependent resistance.

## Environment

The baseline asymmetric Stribeck contact law remains unchanged. An additional
force combines a sinusoidally varying curvature term with three localized
Gaussian fold loads:

```text
F_environment(x, x_dot) = L(x) tanh(x_dot / v_regularization)
```

The direction term makes the added force oppose instantaneous motion. Smooth
profiles keep the ordinary differential equation numerically tractable while
creating repeatable high-load regions. Default fold centers are 50, 100, and
145 mm; their locations are visual landmarks in a reduced-order course, not
anatomical measurements.

## Excitation strategies

- **Fixed:** the nominal point, 30 Hz and 0.40 N, is held throughout.
- **Load-aware:** frequency and phase remain continuous while amplitude rises
  smoothly from 0.40 N to at most 0.48 N as local load increases.

The load-aware strategy reads the simulated load profile directly; designing a
load observer is left for future work.

## Paired scenario protocol

The deterministic generator uses seed `20260813`. Each of 24 scenarios varies
baseline friction, distributed curvature drag, and every fold's location,
width, and peak load. Both strategies run on the exact same scenario instance.
A trial passes when the body reaches 150 mm within 7 seconds and the internal
mass never exceeds the 4 mm stroke limit.

The study reports target completion, crossing time, final progress, maximum
backward slip, mechanical input energy, amplitude boost duty, and stroke. A
missing crossing time is written as `NaN` for trials that do not reach the
150 mm target within 7 s.
