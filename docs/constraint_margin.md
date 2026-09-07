# Constraint margin and numerical sensitivity

Controller tuning previously could select a candidate even when every candidate
violated the stroke constraint: the infeasible sentinel score still exceeded
the initial best score. It now raises an error when no feasible candidate exists.
An optional minimum training stroke margin excludes near-limit candidates:

```bash
vibro-colonoscope-geometry-study --output-dir tmp/margin-study \
  --minimum-stroke-margin-mm 0.2 --validation-trials 32 --validation-seed 20261014
```

The 0.2 mm threshold is 5% of the illustrative 4 mm stroke limit. Default zero
retains the original selection criterion for reproduction. Training feasibility
does not guarantee validation feasibility; inspect held-out stroke margins and
pass-rate intervals. Do not tune again on those held-out results.

Recheck the historical worst-stroke validation row without retuning its controller:

```bash
python -m vibro_colonoscope.numerical_check --output tmp/numerical-check
```

The retained numerical check uses trial 3, validation seed 20260914:

| Settings | Sample rate | Peak stroke | Margin |
|---|---:|---:|---:|
| Original tolerance/step | 600 Hz | 3.947142 mm | 0.052858 mm |
| 10x tighter tolerance, half max step | 600 Hz | 3.947142 mm | 0.052858 mm |
| Same tighter integration, denser output | 2400 Hz | 3.949752 mm | 0.050248 mm |

Integration changes are small in this case, but the sampled peak rises with
denser output. The remaining margin is small; output sampling is not a proof
of continuous-time constraint satisfaction. Mechanical input energy also changes
from 257.62 to 261.61 mJ with denser sampling, so precision claims should account
for metric discretization. The JSON stores exact integration settings and results.

Wilson intervals quantify uncertainty under the declared synthetic scenario
sampling, not anatomical or device reliability. For 4 successes in 16 trials,
the interval is about 10.2–49.5%; zero successes do not imply a zero upper bound.

## Independent margin study

The command above was run with six training scenarios and 32 new validation
scenarios (seed 20261014), without retuning on validation. The adaptive policy
passed 4/32 courses (12.5%, Wilson interval 5.0–28.1%); fixed excitation passed
0/32. The adaptive policy's minimum observed stroke margin was 0.199422 mm,
slightly below its 0.2 mm training requirement. Thus the margin requirement
does not transfer perfectly to held-out scenarios, even though the nominal
4 mm limit was not crossed. This does not establish robust feasibility.

`results/geometry_margin/` retains candidate scores, selected parameters and seeds,
all held-out trials, and a summary with explicit margin-violation counts.
