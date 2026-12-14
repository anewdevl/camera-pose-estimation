# cap02_tabletop1: evaluation of the default pipeline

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
| full | pi3x_k | 5.60 | 0.92 / 2.872 | 1.53 / 5.162 | 0.42 | 0.23 / 0.649 | 7.26 | 5.37 (0.6924) |

## Our trajectory against every reference

| segment | reference | alignment | frames | ATE cm | RPE step cm | RPE step deg | RPE 1 s cm | RPE 1 s deg | Sim3 scale (ours -> reference) | metric factor of the reference |
|---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| full | **pi3x_k** | sim3 | 60 | 5.60 | 0.92 | 2.872 | 1.53 | 5.162 | 7.8376 | 0.0874 |
| full | mapanything_k | sim3 | 60 | 63.44 | 42.62 | 31.850 | 59.41 | 37.258 | 4.2995 | 1.0000 |
| full | mapanything_kd | sim3 | 60 | 3.17 | 2.17 | 7.454 | 3.10 | 14.252 | 0.1978 | 1.0000 |
| full | vggt | sim3 | 60 | 5.51 | 0.99 | 2.714 | 1.58 | 4.831 | 3.1777 | 0.2164 |
| full | arkit | se3 | 846 | 7.26 | 0.18 | 0.387 | 1.21 | 5.215 | 1.0000 | 1.0000 |
| full | arkit | sim3 | 846 | 5.37 | 0.14 | 0.387 | 1.57 | 5.215 | 0.6924 | 1.0000 |

## How far the references agree with each other (the noise floor)

Sim3 ATE (cm) between every pair of trajectories on their common frames; `ours` is
included for comparison. A reference is corroborated on a segment when it agrees
with other, independently produced trajectories; a reference that is far from all
the others while those agree among themselves is the one that is off.

### full: ATE (cm)

| | pi3x_k | mapanything_k | mapanything_kd | vggt | arkit | ours |
|---|---:|---:|---:|---:|---:|---:|
| pi3x_k | - | 55.21 | 3.22 | 0.47 | 0.42 | 5.60 |
| mapanything_k | 55.21 | - | 3.43 | 7.18 | 7.17 | 63.44 |
| mapanything_kd | 3.22 | 3.43 | - | 8.76 | 8.82 | 3.17 |
| vggt | 0.47 | 7.18 | 8.76 | - | 0.52 | 5.51 |
| arkit | 0.42 | 7.17 | 8.82 | 0.52 | - | 5.37 |
| ours | 5.60 | 63.44 | 3.17 | 5.51 | 5.37 | - |

### full: RPE over one reference step, rotation (deg)

| | pi3x_k | mapanything_k | mapanything_kd | vggt | arkit | ours |
|---|---:|---:|---:|---:|---:|---:|
| pi3x_k | - | 31.816 | 9.107 | 1.025 | 0.649 | 2.872 |
| mapanything_k | 31.816 | - | 32.843 | 31.812 | 31.819 | 31.850 |
| mapanything_kd | 9.107 | 32.843 | - | 9.059 | 9.059 | 7.454 |
| vggt | 1.025 | 31.812 | 9.059 | - | 0.772 | 2.714 |
| arkit | 0.649 | 31.819 | 9.059 | 0.772 | - | 0.387 |
| ours | 2.872 | 31.850 | 7.454 | 2.714 | 0.387 | - |

## Where each pseudo-GT departs from ARKit, step by step

No alignment: the relative motion between neighbouring pseudo-GT samples is compared
with ARKit's. "Length off" counts steps whose length, relative to ARKit's, differs
from the segment's median ratio by more than 1.5x. ARKit is the phone's visual-inertial
odometry; its rotation is the most trustworthy quantity available here, but it is still a
reference. Figures: `reference_agreement_<segment>.png`.

| segment | reference | steps | rotation diff median deg | max deg | at frames | steps with length off by > 1.5x | first such step |
|---|---|---:|---:|---:|---|---:|---|
| full | pi3x_k | 59 | 0.49 | 1.50 | 315-329 | 1 | 573-587 |
| full | mapanything_k | 59 | 1.75 | 159.92 | 344-358 | 23 | 86-100 |
| full | mapanything_kd | 59 | 5.84 | 23.71 | 458-473 | 18 | 0-14 |
| full | vggt | 59 | 0.36 | 3.52 | 315-329 | 7 | 0-14 |

## Figures

- `overlay_full.png`, `error_over_time_full.png`, `reference_agreement_full.png`
