# Dynamics model

The surrogate has a body mass `M` at axial coordinate `x` and an internal mass
`m` at relative coordinate `r = x_m - x`. A sinusoidal internal actuator force
`u(t)` acts on the oscillator and has an equal/opposite reaction on the body.
With spring-damper coupling `F_c` and environmental resistance `F_f`,

```text
M x_ddot       = -u + F_c - F_f
m (x_ddot+r_ddot) = u - F_c
```

`F_c` contains the linear suspension and compliant end stops outside the
specified stroke. `F_f` is a smooth direction-dependent Stribeck model with
static, Coulomb, viscous, and low-velocity regularization terms. Higher reverse
than forward friction breaks symmetry and permits net inertial locomotion.

The default parameters are illustrative engineering values chosen to exercise
the model and design workflow rather than biological tissue measurements. Exact
zero-velocity sticking, tissue deformation, contact pressure, and tether drag
are outside the scope of this 1D model.

## Reported quantities

- Average speed is calculated after discarding the initial transient.
- Input power is the mean absolute actuator mechanical power.
- Transport efficiency compares an equivalent Coulomb-resistance power with
  actuator input power and is a comparative simulation metric, not total
  electromechanical efficiency.
- A point is infeasible when oscillator travel anywhere in the full trajectory,
  including startup, exceeds the nominal stroke. Infeasible cells are blanked
  in the design-space figure.
- Automatic operating-point selection applies an additional 5% design margin
  and maximizes average forward speed among those candidates. The exact limit
  is still reported separately for every simulated point.

## Course and centerline extensions

The coupled body/oscillator equations and nominal parameters are shared across
all studies. The folded-course study adds a position-dependent resistance term
and replaces the constant-amplitude sinusoid with an excitation-policy
interface (see [course_study.md](course_study.md)). The centerline study derives
the distributed resistance component from the absolute curvature of a planar
harmonic-heading path while keeping the body on a single arc-length degree of
freedom (see [geometry_optimization.md](geometry_optimization.md)).
