# cap03_tabletop2: evaluation of the default pipeline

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
| full | pi3x_k | 4.43 | 0.61 / 1.728 | 1.54 / 4.416 | 0.28 | 0.16 / 0.342 | 5.40 | 4.31 (0.8244) |

## Our trajectory against every reference

| segment | reference | alignment | frames | ATE cm | RPE step cm | RPE step deg | RPE 1 s cm | RPE 1 s deg | Sim3 scale (ours -> reference) | metric factor of the reference |
|---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| full | **pi3x_k** | sim3 | 60 | 4.43 | 0.61 | 1.728 | 1.54 | 4.416 | 6.6406 | 0.1237 |
| full | mapanything_k | sim3 | 60 | 33.77 | 5.87 | 1.966 | 13.93 | 4.978 | 5.9792 | 1.0000 |
| full | mapanything_kd | sim3 | 60 | 6.49 | 1.55 | 3.387 | 3.03 | 6.442 | 0.9236 | 1.0000 |
| full | vggt | sim3 | 60 | 4.40 | 0.63 | 1.602 | 1.52 | 4.100 | 2.6569 | 0.3093 |
| full | arkit | se3 | 624 | 5.40 | 0.17 | 0.325 | 1.12 | 4.238 | 1.0000 | 1.0000 |
| full | arkit | sim3 | 624 | 4.31 | 0.15 | 0.325 | 1.47 | 4.238 | 0.8244 | 1.0000 |

## How far the references agree with each other (the noise floor)

Sim3 ATE (cm) between every pair of trajectories on their common frames; `ours` is
included for comparison. A reference is corroborated on a segment when it agrees
with other, independently produced trajectories; a reference that is far from all
the others while those agree among themselves is the one that is off.

### full: ATE (cm)

| | pi3x_k | mapanything_k | mapanything_kd | vggt | arkit | ours |
|---|---:|---:|---:|---:|---:|---:|
| pi3x_k | - | 8.14 | 2.55 | 0.36 | 0.28 | 4.43 |
| mapanything_k | 8.14 | - | 1.92 | 1.27 | 1.11 | 33.77 |
| mapanything_kd | 2.55 | 1.92 | - | 2.34 | 2.24 | 6.49 |
| vggt | 0.36 | 1.27 | 2.34 | - | 0.38 | 4.40 |
| arkit | 0.28 | 1.11 | 2.24 | 0.38 | - | 4.31 |
| ours | 4.43 | 33.77 | 6.49 | 4.40 | 4.31 | - |

### full: RPE over one reference step, rotation (deg)

| | pi3x_k | mapanything_k | mapanything_kd | vggt | arkit | ours |
|---|---:|---:|---:|---:|---:|---:|
| pi3x_k | - | 1.037 | 2.872 | 0.545 | 0.342 | 1.728 |
| mapanything_k | 1.037 | - | 2.857 | 1.063 | 0.974 | 1.966 |
| mapanything_kd | 2.872 | 2.857 | - | 2.879 | 2.848 | 3.387 |
| vggt | 0.545 | 1.063 | 2.879 | - | 0.468 | 1.602 |
| arkit | 0.342 | 0.974 | 2.848 | 0.468 | - | 0.325 |
| ours | 1.728 | 1.966 | 3.387 | 1.602 | 0.325 | - |

## Where each pseudo-GT departs from ARKit, step by step

No alignment: the relative motion between neighbouring pseudo-GT samples is compared
with ARKit's. "Length off" counts steps whose length, relative to ARKit's, differs
from the segment's median ratio by more than 1.5x. ARKit is the phone's visual-inertial
odometry; its rotation is the most trustworthy quantity available here, but it is still a
reference. Figures: `reference_agreement_<segment>.png`.

| segment | reference | steps | rotation diff median deg | max deg | at frames | steps with length off by > 1.5x | first such step |
|---|---|---:|---:|---:|---|---:|---|
| full | pi3x_k | 59 | 0.27 | 0.93 | 253-264 | 1 | 0-11 |
| full | mapanything_k | 59 | 0.69 | 2.70 | 401-412 | 7 | 0-11 |
| full | mapanything_kd | 59 | 1.33 | 10.43 | 380-391 | 14 | 0-11 |
| full | vggt | 59 | 0.38 | 1.04 | 412-422 | 1 | 21-32 |

## Figures

- `overlay_full.png`, `error_over_time_full.png`, `reference_agreement_full.png`
