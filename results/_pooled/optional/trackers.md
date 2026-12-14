# Point trackers: pooled over cap01_14pro, cap02_tabletop1, cap03_tabletop2, cap04_tabletop3

Written by `scripts/pool_optional.py` from `results/<capture>/optional/trackers.csv`; the per-capture `trackers.md` files explain the variants.

**The references are not ground truth.** The pseudo-GT is the Pi3X model's poses on sampled frames (compared after Sim3 alignment; its unit comes from ARKit); ARKit is the phone's own visual-inertial odometry. Lower is better. With this few segments read the per-segment values and the wins / losses; no significance is claimed.

Pooled over 6 segments. `n` is the number of segments that have the variant and the reference; W/L/T counts segments where the variant is better / worse / tied with `cotracker3` (CoTracker3 online, the pipeline default). Ties are decided after rounding both values to two decimals, also for degree columns, which are printed with three. Means are over the segments a variant has, so compare means only between variants with the same `n`.

| variant | ATE vs primary pseudo-GT, Sim3 (cm): n | mean | median | W/L/T | ATE vs ARKit, SE3 (cm): n | mean | median | W/L/T | RPE step vs pseudo-GT (cm): n | mean | median | W/L/T | RPE step vs pseudo-GT (deg): n | mean | median | W/L/T |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| cotracker3 | 6 | 3.88 | 4.13 | reference | 6 | 4.86 | 4.55 | reference | 6 | 1.20 | 1.17 | reference | 6 | 1.05 | 0.46 | reference |
| cotracker3_offline | 6 | 5.40 | 3.77 | 4/2/0 | 6 | 6.43 | 6.30 | 2/4/0 | 6 | 1.56 | 1.55 | 2/4/0 | 6 | 2.12 | 0.59 | 2/3/1 |
| tapir | 6 | 3.59 | 3.44 | 5/1/0 | 6 | 4.38 | 4.04 | 4/2/0 | 6 | 1.21 | 1.19 | 2/3/1 | 6 | 1.05 | 0.44 | 4/2/0 |
| locotrack | 6 | 4.25 | 3.93 | 3/3/0 | 6 | 6.08 | 4.95 | 2/4/0 | 6 | 1.32 | 1.37 | 1/5/0 | 6 | 1.36 | 0.50 | 1/5/0 |

## ATE vs the primary pseudo-GT (Pi3X), Sim3, cm

| variant | cap01_14pro/easy | cap01_14pro/medium | cap01_14pro/hard | cap02_tabletop1/full | cap03_tabletop2/full | cap04_tabletop3/full | mean | W/L/T vs cotracker3 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| cotracker3 | 4.39 | 3.31 | 3.86 | 5.60 | 4.43 | 1.67 | 3.88 | reference |
| cotracker3_offline | 4.04 | 3.05 | 3.49 | 10.73 | 9.73 | 1.38 | 5.40 | 4/2/0 |
| tapir | 3.61 | 3.28 | 3.09 | 5.59 | 4.57 | 1.40 | 3.59 | 5/1/0 |
| locotrack | 3.84 | 2.81 | 4.02 | 8.21 | 5.13 | 1.46 | 4.25 | 3/3/0 |

## ATE vs ARKit, SE3, cm (a wrong trajectory size counts)

| variant | cap01_14pro/easy | cap01_14pro/medium | cap01_14pro/hard | cap02_tabletop1/full | cap03_tabletop2/full | cap04_tabletop3/full | mean | W/L/T vs cotracker3 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| cotracker3 | 2.48 | 3.71 | 8.65 | 7.26 | 5.40 | 1.69 | 4.86 | reference |
| cotracker3_offline | 1.56 | 3.57 | 9.04 | 12.00 | 10.68 | 1.76 | 6.43 | 2/4/0 |
| tapir | 1.34 | 3.57 | 4.51 | 9.44 | 5.91 | 1.50 | 4.38 | 4/2/0 |
| locotrack | 1.87 | 3.36 | 11.03 | 11.82 | 6.54 | 1.86 | 6.08 | 2/4/0 |

## ATE vs ARKit, Sim3, cm (size fitted away)

| variant | cap01_14pro/easy | cap01_14pro/medium | cap01_14pro/hard | cap02_tabletop1/full | cap03_tabletop2/full | cap04_tabletop3/full | mean | W/L/T vs cotracker3 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| cotracker3 | 2.11 | 3.67 | 2.74 | 5.37 | 4.31 | 1.65 | 3.31 | reference |
| cotracker3_offline | 1.55 | 3.29 | 3.06 | 10.64 | 9.64 | 1.52 | 4.95 | 3/3/0 |
| tapir | 1.32 | 3.57 | 1.99 | 5.37 | 4.45 | 1.49 | 3.03 | 4/1/1 |
| locotrack | 1.45 | 3.34 | 3.01 | 8.00 | 5.01 | 1.60 | 3.74 | 3/3/0 |

## RPE over one pseudo-GT step, translation, cm

| variant | cap01_14pro/easy | cap01_14pro/medium | cap01_14pro/hard | cap02_tabletop1/full | cap03_tabletop2/full | cap04_tabletop3/full | mean | W/L/T vs cotracker3 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| cotracker3 | 1.59 | 1.42 | 2.28 | 0.92 | 0.61 | 0.39 | 1.20 | reference |
| cotracker3_offline | 1.68 | 1.28 | 2.79 | 1.79 | 1.41 | 0.38 | 1.56 | 2/4/0 |
| tapir | 1.67 | 1.35 | 2.16 | 1.03 | 0.61 | 0.43 | 1.21 | 2/3/1 |
| locotrack | 1.70 | 1.30 | 2.37 | 1.44 | 0.66 | 0.43 | 1.32 | 1/5/0 |

## RPE over one pseudo-GT step, rotation, deg

| variant | cap01_14pro/easy | cap01_14pro/medium | cap01_14pro/hard | cap02_tabletop1/full | cap03_tabletop2/full | cap04_tabletop3/full | mean | W/L/T vs cotracker3 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| cotracker3 | 0.331 | 0.470 | 0.455 | 2.872 | 1.728 | 0.459 | 1.053 | reference |
| cotracker3_offline | 0.308 | 0.394 | 0.724 | 6.753 | 4.097 | 0.463 | 2.123 | 2/3/1 |
| tapir | 0.357 | 0.413 | 0.439 | 3.032 | 1.612 | 0.446 | 1.050 | 4/2/0 |
| locotrack | 0.461 | 0.427 | 0.537 | 4.513 | 1.748 | 0.467 | 1.359 | 1/5/0 |

## Sim3 scale, trajectory -> ARKit (a size ratio only when the two paths have the same shape)

| variant | cap01_14pro/easy | cap01_14pro/medium | cap01_14pro/hard | cap02_tabletop1/full | cap03_tabletop2/full | cap04_tabletop3/full | mean |
|---|---:|---:|---:|---:|---:|---:|---:|
| cotracker3 | 1.012 | 1.007 | 1.080 | 0.692 | 0.824 | 0.985 | 0.934 |
| cotracker3_offline | 0.999 | 1.019 | 1.084 | 0.520 | 0.732 | 1.037 | 0.898 |
| tapir | 1.002 | 0.997 | 1.038 | 0.586 | 0.796 | 1.009 | 0.905 |
| locotrack | 1.011 | 1.004 | 1.107 | 0.515 | 0.782 | 1.039 | 0.910 |

## Failed pairs

| variant | cap01_14pro/easy | cap01_14pro/medium | cap01_14pro/hard | cap02_tabletop1/full | cap03_tabletop2/full | cap04_tabletop3/full | mean |
|---|---:|---:|---:|---:|---:|---:|---:|
| cotracker3 | 0 | 0 | 0 | 0 | 0 | 0 | 0.0 |
| cotracker3_offline | 0 | 0 | 0 | 0 | 0 | 0 | 0.0 |
| tapir | 0 | 0 | 0 | 0 | 0 | 0 | 0.0 |
| locotrack | 0 | 0 | 0 | 0 | 0 | 0 | 0.0 |

## Differences against the reference noise floor

*Reference noise floor* of a segment: the Sim3 ATE between the primary pseudo-GT (Pi3X) and ARKit on that segment (`results/<capture>/evaluation/metrics.csv`, cross-reference row). The two references are both meant to be the truth and differ by that much, so a difference between two variants that is smaller than the floor is not resolved by this reference; one that is larger is resolved, which says nothing about its cause. The floor applies to the ATE against Pi3X only (method of `notes/verification.md`, 6c).

Each cell: difference in ATE vs Pi3X (Sim3, cm; negative = the first variant is lower), the segment's floor, and whether the difference exceeds it.

| difference | cap01_14pro/easy | cap01_14pro/medium | cap01_14pro/hard | cap02_tabletop1/full | cap03_tabletop2/full | cap04_tabletop3/full | above the floor: lower / higher; within the floor |
|---|---:|---:|---:|---:|---:|---:|---:|
| `cotracker3_offline` minus `cotracker3` | -0.35 (floor 2.81: no) | -0.26 (floor 0.88: no) | -0.37 (floor 2.13: no) | **+5.13** (floor 0.42: **yes**) | **+5.30** (floor 0.28: **yes**) | -0.29 (floor 0.59: no) | 0 / 2 / 4 |
| `tapir` minus `cotracker3` | -0.78 (floor 2.81: no) | -0.03 (floor 0.88: no) | -0.78 (floor 2.13: no) | -0.01 (floor 0.42: no) | +0.14 (floor 0.28: no) | -0.26 (floor 0.59: no) | 0 / 0 / 6 |
| `locotrack` minus `cotracker3` | -0.55 (floor 2.81: no) | -0.50 (floor 0.88: no) | +0.16 (floor 2.13: no) | **+2.60** (floor 0.42: **yes**) | **+0.70** (floor 0.28: **yes**) | -0.20 (floor 0.59: no) | 0 / 2 / 4 |
| `tapir` minus `cotracker3_offline` | -0.43 (floor 2.81: no) | +0.22 (floor 0.88: no) | -0.41 (floor 2.13: no) | **-5.14** (floor 0.42: **yes**) | **-5.16** (floor 0.28: **yes**) | +0.02 (floor 0.59: no) | 2 / 0 / 4 |
| `locotrack` minus `cotracker3_offline` | -0.20 (floor 2.81: no) | -0.24 (floor 0.88: no) | +0.53 (floor 2.13: no) | **-2.53** (floor 0.42: **yes**) | **-4.60** (floor 0.28: **yes**) | +0.08 (floor 0.59: no) | 2 / 0 / 4 |
| `locotrack` minus `tapir` | +0.23 (floor 2.81: no) | -0.47 (floor 0.88: no) | +0.94 (floor 2.13: no) | **+2.62** (floor 0.42: **yes**) | **+0.57** (floor 0.28: **yes**) | +0.06 (floor 0.59: no) | 0 / 2 / 4 |

The same pairs as counts. W/L/T = segments where the first variant is lower / higher / tied (ties are decided after rounding both values to two decimals, also for degree columns, which are printed with three); only the first column is tested against the floor, and the ARKit SE3 column also counts the size of the path.

| pair | segments | ATE vs Pi3X above the floor: lower / higher; within | ATE vs Pi3X: W/L/T | ATE vs ARKit SE3: W/L/T | RPE step cm: W/L/T | RPE step deg: W/L/T |
|---|---:|---:|---:|---:|---:|---:|
| `cotracker3_offline` vs `cotracker3` | 6 | 0 / 2 / 4 | 4/2/0 | 2/4/0 | 2/4/0 | 2/3/1 |
| `tapir` vs `cotracker3` | 6 | 0 / 0 / 6 | 5/1/0 | 4/2/0 | 2/3/1 | 4/2/0 |
| `locotrack` vs `cotracker3` | 6 | 0 / 2 / 4 | 3/3/0 | 2/4/0 | 1/5/0 | 1/5/0 |
| `tapir` vs `cotracker3_offline` | 6 | 2 / 0 / 4 | 4/2/0 | 5/0/1 | 4/2/0 | 4/2/0 |
| `locotrack` vs `cotracker3_offline` | 6 | 2 / 0 / 4 | 4/2/0 | 3/3/0 | 3/3/0 | 3/3/0 |
| `locotrack` vs `tapir` | 6 | 0 / 2 / 4 | 1/5/0 | 1/5/0 | 1/4/1 | 0/6/0 |

## Reported apart: cotracker3 online, re-tracked from scratch with scripts/track.py (different query points)

Not the same query points as the rows above, so it is in none of the pooled tables or counts. The last column is the segment's reference noise floor for the ATE vs Pi3X.

| segment | tracks | ATE vs Pi3X, Sim3 (cm) | RPE step (cm) | RPE step (deg) | ATE vs ARKit, SE3 (cm) | ATE vs ARKit, Sim3 (cm) | scale -> ARKit | failed pairs | floor (cm) |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| cap04_tabletop3/full | `cotracker3` (cached) | 1.67 | 0.39 | 0.459 | 1.69 | 1.65 | 0.985 | 0 | 0.59 |
| cap04_tabletop3/full | cotracker3 online, re-tracked from scratch with scripts/track.py (different query points) | 1.78 | 0.39 | 0.465 | 1.80 | 1.76 | 0.984 | 0 | 0.59 |
