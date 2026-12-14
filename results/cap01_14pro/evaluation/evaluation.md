# cap01_14pro: evaluation of the default pipeline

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
| easy | pi3x_k | 4.39 | 1.59 / 0.331 | 2.84 / 0.811 | 2.81 | 1.47 / 0.124 | 2.48 | 2.11 (1.0118) |
| medium | pi3x_k | 3.31 | 1.42 / 0.470 | 2.75 / 0.977 | 0.88 | 0.48 / 0.138 | 3.71 | 3.67 (1.0072) |
| hard | pi3x_k | 3.86 | 2.28 / 0.455 | 3.40 / 0.825 | 2.13 | 1.56 / 0.260 | 8.65 | 2.74 (1.0804) |

## Our trajectory against every reference

| segment | reference | alignment | frames | ATE cm | RPE step cm | RPE step deg | RPE 1 s cm | RPE 1 s deg | Sim3 scale (ours -> reference) | metric factor of the reference |
|---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| easy | **pi3x_k** | sim3 | 45 | 4.39 | 1.59 | 0.331 | 2.84 | 0.811 | 0.8204 | 1.2330 |
| easy | mapanything_k | sim3 | 45 | 7.79 | 6.04 | 0.692 | 8.39 | 1.171 | 0.8649 | 1.0000 |
| easy | mapanything_kd | sim3 | 45 | 10.42 | 8.31 | 0.689 | 9.97 | 1.155 | 0.9493 | 1.0000 |
| easy | vggt | sim3 | 45 | 7.15 | 4.00 | 0.353 | 6.61 | 0.803 | 0.1259 | 8.0143 |
| easy | arkit | se3 | 450 | 2.48 | 0.33 | 0.125 | 1.42 | 0.764 | 1.0000 | 1.0000 |
| easy | arkit | sim3 | 450 | 2.11 | 0.33 | 0.125 | 1.38 | 0.764 | 1.0118 | 1.0000 |
| medium | **pi3x_k** | sim3 | 45 | 3.31 | 1.42 | 0.470 | 2.75 | 0.977 | 0.9049 | 1.1136 |
| medium | mapanything_k | sim3 | 45 | 7.09 | 5.67 | 1.229 | 8.10 | 2.191 | 0.9968 | 1.0000 |
| medium | mapanything_kd | sim3 | 45 | 6.05 | 3.69 | 1.137 | 5.89 | 2.265 | 1.1103 | 1.0000 |
| medium | vggt | sim3 | 45 | 3.38 | 1.57 | 0.496 | 3.10 | 1.046 | 0.3489 | 2.8872 |
| medium | arkit | se3 | 450 | 3.71 | 0.56 | 0.185 | 2.83 | 1.024 | 1.0000 | 1.0000 |
| medium | arkit | sim3 | 450 | 3.67 | 0.56 | 0.185 | 2.87 | 1.024 | 1.0072 | 1.0000 |
| hard | **pi3x_k** | sim3 | 45 | 3.86 | 2.28 | 0.455 | 3.40 | 0.825 | 0.9128 | 1.1828 |
| hard | mapanything_k | sim3 | 45 | 31.78 | 25.86 | 1.763 | 42.10 | 2.684 | 0.9569 | 1.0000 |
| hard | mapanything_kd | sim3 | 45 | 45.53 | 59.73 | 1.512 | 55.47 | 2.348 | 1.1399 | 1.0000 |
| hard | vggt | sim3 | 45 | 42.03 | 13.92 | 0.746 | 33.23 | 1.337 | 0.0773 | 2.3240 |
| hard | arkit | se3 | 450 | 8.65 | 0.60 | 0.157 | 3.09 | 0.829 | 1.0000 | 1.0000 |
| hard | arkit | sim3 | 450 | 2.74 | 0.65 | 0.157 | 2.59 | 0.829 | 1.0804 | 1.0000 |

## How far the references agree with each other (the noise floor)

Sim3 ATE (cm) between every pair of trajectories on their common frames; `ours` is
included for comparison. A reference is corroborated on a segment when it agrees
with other, independently produced trajectories; a reference that is far from all
the others while those agree among themselves is the one that is off.

### easy: ATE (cm)

| | pi3x_k | mapanything_k | mapanything_kd | vggt | arkit | ours |
|---|---:|---:|---:|---:|---:|---:|
| pi3x_k | - | 8.67 | 11.22 | 4.39 | 2.81 | 4.39 |
| mapanything_k | 8.67 | - | 5.63 | 11.27 | 9.51 | 7.79 |
| mapanything_kd | 11.22 | 5.63 | - | 12.23 | 11.51 | 10.42 |
| vggt | 4.39 | 11.27 | 12.23 | - | 5.98 | 7.15 |
| arkit | 2.81 | 9.51 | 11.51 | 5.98 | - | 2.11 |
| ours | 4.39 | 7.79 | 10.42 | 7.15 | 2.11 | - |

### easy: RPE over one reference step, rotation (deg)

| | pi3x_k | mapanything_k | mapanything_kd | vggt | arkit | ours |
|---|---:|---:|---:|---:|---:|---:|
| pi3x_k | - | 0.646 | 0.671 | 0.194 | 0.124 | 0.331 |
| mapanything_k | 0.646 | - | 0.345 | 0.681 | 0.633 | 0.692 |
| mapanything_kd | 0.671 | 0.345 | - | 0.693 | 0.661 | 0.689 |
| vggt | 0.194 | 0.681 | 0.693 | - | 0.204 | 0.353 |
| arkit | 0.124 | 0.633 | 0.661 | 0.204 | - | 0.125 |
| ours | 0.331 | 0.692 | 0.689 | 0.353 | 0.125 | - |

### medium: ATE (cm)

| | pi3x_k | mapanything_k | mapanything_kd | vggt | arkit | ours |
|---|---:|---:|---:|---:|---:|---:|
| pi3x_k | - | 6.36 | 5.74 | 1.15 | 0.88 | 3.31 |
| mapanything_k | 6.36 | - | 3.56 | 6.79 | 6.20 | 7.09 |
| mapanything_kd | 5.74 | 3.56 | - | 5.68 | 5.05 | 6.05 |
| vggt | 1.15 | 6.79 | 5.68 | - | 1.73 | 3.38 |
| arkit | 0.88 | 6.20 | 5.05 | 1.73 | - | 3.67 |
| ours | 3.31 | 7.09 | 6.05 | 3.38 | 3.67 | - |

### medium: RPE over one reference step, rotation (deg)

| | pi3x_k | mapanything_k | mapanything_kd | vggt | arkit | ours |
|---|---:|---:|---:|---:|---:|---:|
| pi3x_k | - | 1.147 | 1.070 | 0.174 | 0.138 | 0.470 |
| mapanything_k | 1.147 | - | 0.488 | 1.205 | 1.177 | 1.229 |
| mapanything_kd | 1.070 | 0.488 | - | 1.127 | 1.108 | 1.137 |
| vggt | 0.174 | 1.205 | 1.127 | - | 0.188 | 0.496 |
| arkit | 0.138 | 1.177 | 1.108 | 0.188 | - | 0.185 |
| ours | 0.470 | 1.229 | 1.137 | 0.496 | 0.185 | - |

### hard: ATE (cm)

| | pi3x_k | mapanything_k | mapanything_kd | vggt | arkit | ours |
|---|---:|---:|---:|---:|---:|---:|
| pi3x_k | - | 30.70 | 44.72 | 41.75 | 2.13 | 3.86 |
| mapanything_k | 30.70 | - | 27.25 | 40.90 | 33.35 | 31.78 |
| mapanything_kd | 44.72 | 27.25 | - | 41.43 | 39.58 | 45.53 |
| vggt | 41.75 | 40.90 | 41.43 | - | 102.73 | 42.03 |
| arkit | 2.13 | 33.35 | 39.58 | 102.73 | - | 2.74 |
| ours | 3.86 | 31.78 | 45.53 | 42.03 | 2.74 | - |

### hard: RPE over one reference step, rotation (deg)

| | pi3x_k | mapanything_k | mapanything_kd | vggt | arkit | ours |
|---|---:|---:|---:|---:|---:|---:|
| pi3x_k | - | 1.565 | 1.339 | 0.739 | 0.260 | 0.455 |
| mapanything_k | 1.565 | - | 0.633 | 1.884 | 1.650 | 1.763 |
| mapanything_kd | 1.339 | 0.633 | - | 1.613 | 1.389 | 1.512 |
| vggt | 0.739 | 1.884 | 1.613 | - | 0.747 | 0.746 |
| arkit | 0.260 | 1.650 | 1.389 | 0.747 | - | 0.157 |
| ours | 0.455 | 1.763 | 1.512 | 0.746 | 0.157 | - |

## Where each pseudo-GT departs from ARKit, step by step

No alignment: the relative motion between neighbouring pseudo-GT samples is compared
with ARKit's. "Length off" counts steps whose length, relative to ARKit's, differs
from the segment's median ratio by more than 1.5x. ARKit is the phone's visual-inertial
odometry; its rotation is the most trustworthy quantity available here, but it is still a
reference. Figures: `reference_agreement_<segment>.png`.

| segment | reference | steps | rotation diff median deg | max deg | at frames | steps with length off by > 1.5x | first such step |
|---|---|---:|---:|---:|---|---:|---|
| easy | pi3x_k | 44 | 0.11 | 0.24 | 2444-2454 | 0 | - |
| easy | mapanything_k | 44 | 0.52 | 1.53 | 2658-2668 | 17 | 2372-2383 |
| easy | mapanything_kd | 44 | 0.56 | 1.32 | 2658-2668 | 22 | 2291-2301 |
| easy | vggt | 44 | 0.19 | 0.44 | 2679-2689 | 11 | 2250-2260 |
| medium | pi3x_k | 44 | 0.10 | 0.27 | 1840-1851 | 0 | - |
| medium | mapanything_k | 44 | 0.95 | 2.66 | 1932-1942 | 13 | 1687-1697 |
| medium | mapanything_kd | 44 | 0.74 | 2.23 | 1646-1657 | 9 | 1687-1697 |
| medium | vggt | 44 | 0.17 | 0.30 | 1912-1922 | 1 | 1769-1779 |
| hard | pi3x_k | 44 | 0.17 | 1.02 | 3804-3814 | 1 | 3804-3814 |
| hard | mapanything_k | 44 | 1.12 | 6.43 | 3804-3814 | 24 | 3508-3518 |
| hard | mapanything_kd | 44 | 0.86 | 4.08 | 3804-3814 | 17 | 3569-3579 |
| hard | vggt | 44 | 0.38 | 1.93 | 3589-3600 | 14 | 3579-3589 |

## Figures

- `overlay_easy.png`, `error_over_time_easy.png`, `reference_agreement_easy.png`
- `overlay_medium.png`, `error_over_time_medium.png`, `reference_agreement_medium.png`
- `overlay_hard.png`, `error_over_time_hard.png`, `reference_agreement_hard.png`
