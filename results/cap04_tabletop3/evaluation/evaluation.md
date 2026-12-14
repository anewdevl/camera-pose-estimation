# cap04_tabletop3: evaluation of the default pipeline

Written by `scripts/evaluate.py`. **No reference here is ground truth**: `pi3x_k`,
`vggt` and `mapanything_*` are poses predicted by 3D models on about every 10th frame
(pseudo ground truth), `arkit` is the phone's own visual-inertial odometry.

All `cm` values are RMSE in centimetres. A trajectory is aligned onto the reference and
the error is measured in the reference's frame. Pi3X and VGGT have no metric scale, so
their frame is made metric with one factor per reference and segment: the Sim3 scale
that maps that reference onto ARKit (last column of the full table; 1 for metric
references). The factor does not depend on what is compared with the reference. So
Pi3X and VGGT are independent of ARKit in the shape of the path, not in its scale, and
for a reference that breaks (VGGT on hard) the factor is as unreliable as the
reference. `scripts/run_pipeline.py` prints the same numbers.

## Headline

Rule: Pi3X (`pi3x_k`) when present, else the first pseudo-GT, else ARKit. Pi3X was
fixed as primary in the project plan before the cross-reference table below existed.
"Floor" is the same metric between the headline reference and ARKit: two references
that are both meant to be the truth differ by that much, so a smaller error of ours
cannot be told from reference error.

| segment | headline reference | ATE cm | RPE step cm / deg | RPE 1 s cm / deg | floor: reference vs ARKit, ATE cm | floor RPE step cm / deg | ATE vs ARKit SE3 cm | ATE vs ARKit Sim3 cm (scale) |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| full | pi3x_k | 1.67 | 0.39 / 0.459 | 0.72 / 0.903 | 0.59 | 0.32 / 0.377 | 1.69 | 1.65 (0.9851) |

## Our trajectory against every reference

| segment | reference | alignment | frames | ATE cm | RPE step cm | RPE step deg | RPE 1 s cm | RPE 1 s deg | Sim3 scale (ours -> reference) | metric factor of the reference |
|---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| full | **pi3x_k** | sim3 | 60 | 1.67 | 0.39 | 0.459 | 0.72 | 0.903 | 4.1128 | 0.2392 |
| full | mapanything_k | sim3 | 60 | 12.10 | 5.11 | 1.381 | 8.99 | 2.331 | 4.4186 | 1.0000 |
| full | mapanything_kd | sim3 | 60 | 3.47 | 1.73 | 3.125 | 2.87 | 4.838 | 1.0600 | 1.0000 |
| full | vggt | sim3 | 60 | 1.68 | 0.49 | 0.488 | 0.83 | 1.006 | 1.9456 | 0.5056 |
| full | arkit | se3 | 640 | 1.69 | 0.14 | 0.097 | 0.69 | 0.581 | 1.0000 | 1.0000 |
| full | arkit | sim3 | 640 | 1.65 | 0.14 | 0.097 | 0.72 | 0.581 | 0.9851 | 1.0000 |

## How far the references agree with each other (the noise floor)

Sim3 ATE (cm) between every pair of trajectories on their common frames; `ours` is
included for comparison. A reference is corroborated on a segment when it agrees
with other, independently produced trajectories; a reference that is far from all
the others while those agree among themselves is the one that is off.

### full: ATE (cm)

| | pi3x_k | mapanything_k | mapanything_kd | vggt | arkit | ours |
|---|---:|---:|---:|---:|---:|---:|
| pi3x_k | - | 8.03 | 2.70 | 0.60 | 0.59 | 1.67 |
| mapanything_k | 8.03 | - | 2.84 | 1.90 | 1.72 | 12.10 |
| mapanything_kd | 2.70 | 2.84 | - | 2.61 | 2.65 | 3.47 |
| vggt | 0.60 | 1.90 | 2.61 | - | 0.76 | 1.68 |
| arkit | 0.59 | 1.72 | 2.65 | 0.76 | - | 1.65 |
| ours | 1.67 | 12.10 | 3.47 | 1.68 | 1.65 | - |

### full: RPE over one reference step, rotation (deg)

| | pi3x_k | mapanything_k | mapanything_kd | vggt | arkit | ours |
|---|---:|---:|---:|---:|---:|---:|
| pi3x_k | - | 1.439 | 3.137 | 0.597 | 0.377 | 0.459 |
| mapanything_k | 1.439 | - | 3.349 | 1.311 | 1.401 | 1.381 |
| mapanything_kd | 3.137 | 3.349 | - | 3.111 | 3.141 | 3.125 |
| vggt | 0.597 | 1.311 | 3.111 | - | 0.479 | 0.488 |
| arkit | 0.377 | 1.401 | 3.141 | 0.479 | - | 0.097 |
| ours | 0.459 | 1.381 | 3.125 | 0.488 | 0.097 | - |

## Where each pseudo-GT departs from ARKit, step by step

No alignment: the relative motion between neighbouring pseudo-GT samples is compared
with ARKit's. "Length off" counts steps whose length, relative to ARKit's, differs
from the segment's median ratio by more than 1.5x. ARKit is the phone's visual-inertial
odometry; its rotation is the most trustworthy quantity available here, but it is still a
reference. Figures: `reference_agreement_<segment>.png`.

| segment | reference | steps | rotation diff median deg | max deg | at frames | steps with length off by > 1.5x | first such step |
|---|---|---:|---:|---:|---|---:|---|
| full | pi3x_k | 59 | 0.28 | 0.87 | 347-357 | 3 | 0-11 |
| full | mapanything_k | 59 | 1.07 | 3.87 | 455-466 | 7 | 0-11 |
| full | mapanything_kd | 59 | 1.18 | 12.88 | 401-412 | 17 | 0-11 |
| full | vggt | 59 | 0.46 | 0.97 | 487-498 | 2 | 0-11 |

## Figures

- `overlay_full.png`, `error_over_time_full.png`, `reference_agreement_full.png`
