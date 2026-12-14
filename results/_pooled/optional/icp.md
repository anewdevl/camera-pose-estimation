# ICP refinement: pooled over cap01_14pro, cap02_tabletop1, cap03_tabletop2, cap04_tabletop3

Written by `scripts/pool_optional.py` from `results/<capture>/optional/icp.csv`; the per-capture `icp.md` files explain the variants.

**The references are not ground truth.** The pseudo-GT is the Pi3X model's poses on sampled frames (compared after Sim3 alignment; its unit comes from ARKit); ARKit is the phone's own visual-inertial odometry. Lower is better. With this few segments read the per-segment values and the wins / losses; no significance is claimed.

Pooled over 6 segments. `n` is the number of segments that have the variant and the reference; W/L/T counts segments where the variant is better / worse / tied with `default` (the default pipeline without ICP). Ties are decided after rounding both values to two decimals, also for degree columns, which are printed with three. Means are over the segments a variant has, so compare means only between variants with the same `n`.

| variant | ATE vs primary pseudo-GT, Sim3 (cm): n | mean | median | W/L/T | ATE vs ARKit, SE3 (cm): n | mean | median | W/L/T | RPE step vs pseudo-GT (cm): n | mean | median | W/L/T | RPE step vs pseudo-GT (deg): n | mean | median | W/L/T |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| default | 6 | 3.88 | 4.13 | reference | 6 | 4.86 | 4.55 | reference | 6 | 1.20 | 1.17 | reference | 6 | 1.05 | 0.46 | reference |
| default+icp | 6 | 2.74 | 2.79 | 5/1/0 | 6 | 2.84 | 3.00 | 5/1/0 | 6 | 1.24 | 1.30 | 3/3/0 | 6 | 1.07 | 0.65 | 3/3/0 |

## ATE vs the primary pseudo-GT (Pi3X), Sim3, cm

| variant | cap01_14pro/easy | cap01_14pro/medium | cap01_14pro/hard | cap02_tabletop1/full | cap03_tabletop2/full | cap04_tabletop3/full | mean | W/L/T vs default |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| default | 4.39 | 3.31 | 3.86 | 5.60 | 4.43 | 1.67 | 3.88 | reference |
| default+icp | 3.03 | 1.90 | 3.79 | 2.56 | 3.01 | 2.16 | 2.74 | 5/1/0 |

## ATE vs ARKit, SE3, cm (a wrong trajectory size counts)

| variant | cap01_14pro/easy | cap01_14pro/medium | cap01_14pro/hard | cap02_tabletop1/full | cap03_tabletop2/full | cap04_tabletop3/full | mean | W/L/T vs default |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| default | 2.48 | 3.71 | 8.65 | 7.26 | 5.40 | 1.69 | 4.86 | reference |
| default+icp | 1.61 | 2.13 | 3.87 | 3.43 | 3.09 | 2.91 | 2.84 | 5/1/0 |

## ATE vs ARKit, Sim3, cm (size fitted away)

| variant | cap01_14pro/easy | cap01_14pro/medium | cap01_14pro/hard | cap02_tabletop1/full | cap03_tabletop2/full | cap04_tabletop3/full | mean | W/L/T vs default |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| default | 2.11 | 3.67 | 2.74 | 5.37 | 4.31 | 1.65 | 3.31 | reference |
| default+icp | 1.57 | 2.05 | 2.52 | 2.63 | 2.88 | 2.23 | 2.31 | 5/1/0 |

## RPE over one pseudo-GT step, translation, cm

| variant | cap01_14pro/easy | cap01_14pro/medium | cap01_14pro/hard | cap02_tabletop1/full | cap03_tabletop2/full | cap04_tabletop3/full | mean | W/L/T vs default |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| default | 1.59 | 1.42 | 2.28 | 0.92 | 0.61 | 0.39 | 1.20 | reference |
| default+icp | 1.72 | 1.40 | 2.09 | 1.20 | 0.50 | 0.54 | 1.24 | 3/3/0 |

## RPE over one pseudo-GT step, rotation, deg

| variant | cap01_14pro/easy | cap01_14pro/medium | cap01_14pro/hard | cap02_tabletop1/full | cap03_tabletop2/full | cap04_tabletop3/full | mean | W/L/T vs default |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| default | 0.331 | 0.470 | 0.455 | 2.872 | 1.728 | 0.459 | 1.053 | reference |
| default+icp | 0.537 | 0.381 | 0.523 | 2.774 | 1.435 | 0.767 | 1.069 | 3/3/0 |

## Sim3 scale, trajectory -> ARKit (a size ratio only when the two paths have the same shape)

| variant | cap01_14pro/easy | cap01_14pro/medium | cap01_14pro/hard | cap02_tabletop1/full | cap03_tabletop2/full | cap04_tabletop3/full | mean |
|---|---:|---:|---:|---:|---:|---:|---:|
| default | 1.012 | 1.007 | 1.080 | 0.692 | 0.824 | 0.985 | 0.934 |
| default+icp | 0.997 | 1.008 | 1.027 | 1.225 | 0.934 | 0.930 | 1.020 |

## Differences against the reference noise floor

*Reference noise floor* of a segment: the Sim3 ATE between the primary pseudo-GT (Pi3X) and ARKit on that segment (`results/<capture>/evaluation/metrics.csv`, cross-reference row). The two references are both meant to be the truth and differ by that much, so a difference between two variants that is smaller than the floor is not resolved by this reference; one that is larger is resolved, which says nothing about its cause. The floor applies to the ATE against Pi3X only (method of `notes/verification.md`, 6c).

Each cell: difference in ATE vs Pi3X (Sim3, cm; negative = the first variant is lower), the segment's floor, and whether the difference exceeds it.

| difference | cap01_14pro/easy | cap01_14pro/medium | cap01_14pro/hard | cap02_tabletop1/full | cap03_tabletop2/full | cap04_tabletop3/full | above the floor: lower / higher; within the floor |
|---|---:|---:|---:|---:|---:|---:|---:|
| `default+icp` minus `default` | -1.36 (floor 2.81: no) | **-1.41** (floor 0.88: **yes**) | -0.07 (floor 2.13: no) | **-3.04** (floor 0.42: **yes**) | **-1.42** (floor 0.28: **yes**) | +0.50 (floor 0.59: no) | 3 / 0 / 3 |

The same pairs as counts. W/L/T = segments where the first variant is lower / higher / tied (ties are decided after rounding both values to two decimals, also for degree columns, which are printed with three); only the first column is tested against the floor, and the ARKit SE3 column also counts the size of the path.

| pair | segments | ATE vs Pi3X above the floor: lower / higher; within | ATE vs Pi3X: W/L/T | ATE vs ARKit SE3: W/L/T | RPE step cm: W/L/T | RPE step deg: W/L/T |
|---|---:|---:|---:|---:|---:|---:|
| `default+icp` vs `default` | 6 | 3 / 0 / 3 | 5/1/0 | 5/1/0 | 3/3/0 | 3/3/0 |
