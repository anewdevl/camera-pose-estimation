# Depth sources: pooled over cap01_14pro, cap02_tabletop1, cap03_tabletop2, cap04_tabletop3

Written by `scripts/pool_optional.py` from `results/<capture>/optional/depth.csv`; the per-capture `depth.md` files explain the variants.

**The references are not ground truth.** The pseudo-GT is the Pi3X model's poses on sampled frames (compared after Sim3 alignment; its unit comes from ARKit); ARKit is the phone's own visual-inertial odometry. Lower is better. With this few segments read the per-segment values and the wins / losses; no significance is claimed.

Pooled over 6 segments. `n` is the number of segments that have the variant and the reference; W/L/T counts segments where the variant is better / worse / tied with `lidar` (LiDAR depth). Ties are decided after rounding both values to two decimals, also for degree columns, which are printed with three. Means are over the segments a variant has, so compare means only between variants with the same `n`.

| variant | ATE vs primary pseudo-GT, Sim3 (cm): n | mean | median | W/L/T | ATE vs ARKit, SE3 (cm): n | mean | median | W/L/T | RPE step vs pseudo-GT (cm): n | mean | median | W/L/T | RPE step vs pseudo-GT (deg): n | mean | median | W/L/T |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| lidar | 6 | 3.88 | 4.13 | reference | 6 | 4.86 | 4.55 | reference | 6 | 1.20 | 1.17 | reference | 6 | 1.05 | 0.46 | reference |
| promptda | 6 | 4.26 | 4.53 | 1/5/0 | 6 | 4.94 | 4.21 | 4/2/0 | 6 | 1.37 | 1.24 | 1/5/0 | 6 | 1.19 | 0.52 | 1/5/0 |
| promptda+lidarconf | 6 | 4.44 | 4.67 | 0/6/0 | 6 | 5.00 | 4.63 | 1/5/0 | 6 | 1.37 | 1.24 | 1/5/0 | 6 | 1.19 | 0.55 | 0/5/1 |
| vda_raw | 6 | 8.66 | 7.74 | 1/5/0 | 6 | 42.46 | 33.47 | 0/6/0 | 6 | 4.20 | 2.89 | 0/6/0 | 6 | 2.73 | 2.25 | 0/6/0 |
| vda_clip | 6 | 7.92 | 6.17 | 1/5/0 | 6 | 9.62 | 6.21 | 1/5/0 | 6 | 4.03 | 2.82 | 0/6/0 | 6 | 1.94 | 1.68 | 0/6/0 |
| vda_frame | 6 | 7.26 | 5.04 | 0/6/0 | 6 | 7.85 | 5.61 | 2/4/0 | 6 | 3.23 | 2.04 | 0/6/0 | 6 | 1.97 | 1.71 | 0/6/0 |
| vda_frame_affine | 6 | 8.42 | 6.60 | 0/6/0 | 6 | 8.13 | 6.45 | 1/5/0 | 6 | 3.26 | 2.76 | 0/6/0 | 6 | 2.68 | 1.98 | 0/6/0 |
| vda_large_raw | 6 | 7.63 | 6.49 | 0/6/0 | 6 | 29.12 | 25.80 | 0/6/0 | 6 | 3.80 | 3.51 | 0/6/0 | 6 | 2.32 | 1.91 | 0/6/0 |
| vda_large_clip | 6 | 7.53 | 6.82 | 0/6/0 | 6 | 8.12 | 7.43 | 0/6/0 | 6 | 3.72 | 3.66 | 0/6/0 | 6 | 1.91 | 1.59 | 0/6/0 |
| vda_large_frame | 6 | 6.78 | 5.60 | 0/6/0 | 6 | 7.27 | 6.57 | 0/6/0 | 6 | 2.54 | 1.79 | 0/6/0 | 6 | 1.72 | 1.44 | 0/6/0 |

## ATE vs the primary pseudo-GT (Pi3X), Sim3, cm

| variant | cap01_14pro/easy | cap01_14pro/medium | cap01_14pro/hard | cap02_tabletop1/full | cap03_tabletop2/full | cap04_tabletop3/full | mean | W/L/T vs lidar |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| lidar | 4.39 | 3.31 | 3.86 | 5.60 | 4.43 | 1.67 | 3.88 | reference |
| promptda | 4.47 | 2.97 | 5.18 | 6.29 | 4.59 | 2.04 | 4.26 | 1/5/0 |
| promptda+lidarconf | 4.65 | 3.58 | 5.00 | 6.37 | 4.68 | 2.35 | 4.44 | 0/6/0 |
| vda_raw | 4.25 | 11.16 | 16.01 | 9.61 | 5.86 | 5.04 | 8.66 | 1/5/0 |
| vda_clip | 4.08 | 10.29 | 16.28 | 6.24 | 6.10 | 4.51 | 7.92 | 1/5/0 |
| vda_frame | 4.82 | 4.52 | 19.19 | 5.91 | 5.25 | 3.89 | 7.26 | 0/6/0 |
| vda_frame_affine | 4.67 | 4.00 | 21.37 | 7.22 | 5.98 | 7.29 | 8.42 | 0/6/0 |
| vda_large_raw | 6.48 | 6.51 | 15.09 | 9.00 | 4.73 | 3.96 | 7.63 | 0/6/0 |
| vda_large_clip | 7.60 | 6.23 | 13.73 | 7.41 | 6.09 | 4.11 | 7.53 | 0/6/0 |
| vda_large_frame | 5.13 | 3.60 | 14.87 | 7.59 | 6.06 | 3.40 | 6.78 | 0/6/0 |

## ATE vs ARKit, SE3, cm (a wrong trajectory size counts)

| variant | cap01_14pro/easy | cap01_14pro/medium | cap01_14pro/hard | cap02_tabletop1/full | cap03_tabletop2/full | cap04_tabletop3/full | mean | W/L/T vs lidar |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| lidar | 2.48 | 3.71 | 8.65 | 7.26 | 5.40 | 1.69 | 4.86 | reference |
| promptda | 2.38 | 3.08 | 6.93 | 9.81 | 5.35 | 2.10 | 4.94 | 4/2/0 |
| promptda+lidarconf | 2.51 | 3.80 | 7.26 | 8.52 | 5.45 | 2.45 | 5.00 | 1/5/0 |
| vda_raw | 37.26 | 29.68 | 66.56 | 72.57 | 25.08 | 23.60 | 42.46 | 0/6/0 |
| vda_clip | 5.73 | 10.45 | 23.54 | 6.31 | 6.10 | 5.60 | 9.62 | 1/5/0 |
| vda_frame | 6.13 | 4.93 | 20.28 | 6.01 | 5.22 | 4.54 | 7.85 | 2/4/0 |
| vda_frame_affine | 2.56 | 4.53 | 20.04 | 6.99 | 5.90 | 8.76 | 8.13 | 1/5/0 |
| vda_large_raw | 18.37 | 28.99 | 53.30 | 30.77 | 22.62 | 20.67 | 29.12 | 0/6/0 |
| vda_large_clip | 9.10 | 6.93 | 14.14 | 7.92 | 6.05 | 4.58 | 8.12 | 0/6/0 |
| vda_large_frame | 7.22 | 4.84 | 14.16 | 8.12 | 5.93 | 3.36 | 7.27 | 0/6/0 |

## ATE vs ARKit, Sim3, cm (size fitted away)

| variant | cap01_14pro/easy | cap01_14pro/medium | cap01_14pro/hard | cap02_tabletop1/full | cap03_tabletop2/full | cap04_tabletop3/full | mean | W/L/T vs lidar |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| lidar | 2.11 | 3.67 | 2.74 | 5.37 | 4.31 | 1.65 | 3.31 | reference |
| promptda | 2.33 | 3.06 | 3.61 | 6.03 | 4.48 | 1.96 | 3.58 | 1/5/0 |
| promptda+lidarconf | 2.49 | 3.78 | 3.47 | 6.11 | 4.56 | 2.25 | 3.78 | 0/6/0 |
| vda_raw | 3.14 | 11.26 | 15.00 | 9.35 | 5.84 | 4.90 | 8.25 | 0/6/0 |
| vda_clip | 2.97 | 10.45 | 15.23 | 5.96 | 6.08 | 4.42 | 7.52 | 0/6/0 |
| vda_frame | 2.95 | 4.79 | 17.28 | 5.67 | 5.15 | 3.71 | 6.59 | 0/6/0 |
| vda_frame_affine | 2.40 | 4.07 | 19.89 | 6.99 | 5.88 | 7.18 | 7.73 | 0/6/0 |
| vda_large_raw | 5.68 | 5.71 | 13.45 | 8.76 | 4.61 | 4.16 | 7.06 | 0/6/0 |
| vda_large_clip | 5.62 | 5.62 | 12.17 | 7.21 | 5.99 | 4.31 | 6.82 | 0/6/0 |
| vda_large_frame | 3.21 | 3.52 | 13.45 | 7.42 | 5.91 | 3.33 | 6.14 | 1/5/0 |

## RPE over one pseudo-GT step, translation, cm

| variant | cap01_14pro/easy | cap01_14pro/medium | cap01_14pro/hard | cap02_tabletop1/full | cap03_tabletop2/full | cap04_tabletop3/full | mean | W/L/T vs lidar |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| lidar | 1.59 | 1.42 | 2.28 | 0.92 | 0.61 | 0.39 | 1.20 | reference |
| promptda | 1.69 | 1.35 | 2.46 | 1.13 | 0.75 | 0.85 | 1.37 | 1/5/0 |
| promptda+lidarconf | 1.65 | 1.39 | 2.49 | 1.10 | 0.73 | 0.83 | 1.37 | 1/5/0 |
| vda_raw | 3.02 | 8.40 | 6.32 | 2.48 | 2.23 | 2.77 | 4.20 | 0/6/0 |
| vda_clip | 3.00 | 7.24 | 6.64 | 2.58 | 2.08 | 2.65 | 4.03 | 0/6/0 |
| vda_frame | 2.52 | 3.01 | 9.54 | 1.55 | 1.29 | 1.48 | 3.23 | 0/6/0 |
| vda_frame_affine | 2.09 | 3.01 | 6.46 | 2.46 | 2.86 | 2.67 | 3.26 | 0/6/0 |
| vda_large_raw | 4.46 | 5.13 | 6.83 | 1.97 | 1.85 | 2.56 | 3.80 | 0/6/0 |
| vda_large_clip | 5.05 | 4.92 | 6.32 | 1.89 | 1.76 | 2.40 | 3.72 | 0/6/0 |
| vda_large_frame | 1.88 | 2.76 | 6.24 | 1.40 | 1.25 | 1.70 | 2.54 | 0/6/0 |

## RPE over one pseudo-GT step, rotation, deg

| variant | cap01_14pro/easy | cap01_14pro/medium | cap01_14pro/hard | cap02_tabletop1/full | cap03_tabletop2/full | cap04_tabletop3/full | mean | W/L/T vs lidar |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| lidar | 0.331 | 0.470 | 0.455 | 2.872 | 1.728 | 0.459 | 1.053 | reference |
| promptda | 0.406 | 0.424 | 0.495 | 3.253 | 2.018 | 0.538 | 1.189 | 1/5/0 |
| promptda+lidarconf | 0.367 | 0.469 | 0.533 | 3.221 | 1.989 | 0.560 | 1.190 | 0/5/1 |
| vda_raw | 0.752 | 2.308 | 1.632 | 7.002 | 2.510 | 2.185 | 2.732 | 0/6/0 |
| vda_clip | 0.671 | 1.144 | 1.641 | 3.847 | 2.619 | 1.718 | 1.940 | 0/6/0 |
| vda_frame | 0.646 | 0.971 | 1.791 | 4.331 | 2.475 | 1.622 | 1.973 | 0/6/0 |
| vda_frame_affine | 0.616 | 0.966 | 1.574 | 5.566 | 4.953 | 2.382 | 2.676 | 0/6/0 |
| vda_large_raw | 1.549 | 1.421 | 1.936 | 4.705 | 2.401 | 1.887 | 2.317 | 0/6/0 |
| vda_large_clip | 1.119 | 1.188 | 1.506 | 3.360 | 2.593 | 1.679 | 1.907 | 0/6/0 |
| vda_large_frame | 0.533 | 0.974 | 1.342 | 3.369 | 2.556 | 1.529 | 1.717 | 0/6/0 |

## Sim3 scale, trajectory -> ARKit (a size ratio only when the two paths have the same shape)

| variant | cap01_14pro/easy | cap01_14pro/medium | cap01_14pro/hard | cap02_tabletop1/full | cap03_tabletop2/full | cap04_tabletop3/full | mean |
|---|---:|---:|---:|---:|---:|---:|---:|
| lidar | 1.012 | 1.007 | 1.080 | 0.692 | 0.824 | 0.985 | 0.934 |
| promptda | 1.004 | 0.996 | 1.057 | 0.579 | 0.839 | 0.971 | 0.908 |
| promptda+lidarconf | 1.003 | 1.006 | 1.061 | 0.641 | 0.836 | 0.963 | 0.918 |
| vda_raw | 0.749 | 0.730 | 0.627 | 0.099 | 0.377 | 0.515 | 0.516 |
| vda_clip | 0.958 | 0.997 | 0.859 | 0.837 | 1.039 | 0.877 | 0.928 |
| vda_frame | 0.954 | 0.985 | 0.911 | 0.845 | 1.060 | 0.905 | 0.943 |
| vda_frame_affine | 0.992 | 0.974 | 1.023 | 0.991 | 1.040 | 0.827 | 0.975 |
| vda_large_raw | 0.863 | 0.725 | 0.680 | 0.224 | 0.406 | 0.549 | 0.575 |
| vda_large_clip | 1.069 | 0.948 | 0.938 | 0.750 | 0.945 | 0.941 | 0.932 |
| vda_large_frame | 1.062 | 0.957 | 0.961 | 0.747 | 0.968 | 0.981 | 0.946 |

## Failed pairs

| variant | cap01_14pro/easy | cap01_14pro/medium | cap01_14pro/hard | cap02_tabletop1/full | cap03_tabletop2/full | cap04_tabletop3/full | mean |
|---|---:|---:|---:|---:|---:|---:|---:|
| lidar | 0 | 0 | 0 | 0 | 0 | 0 | 0.0 |
| promptda | 0 | 0 | 0 | 0 | 0 | 0 | 0.0 |
| promptda+lidarconf | 0 | 0 | 0 | 0 | 0 | 0 | 0.0 |
| vda_raw | 0 | 3 | 4 | 6 | 0 | 1 | 2.3 |
| vda_clip | 0 | 2 | 3 | 0 | 0 | 0 | 0.8 |
| vda_frame | 0 | 0 | 1 | 0 | 0 | 0 | 0.2 |
| vda_frame_affine | 0 | 0 | 4 | 0 | 1 | 2 | 1.2 |
| vda_large_raw | 0 | 0 | 1 | 1 | 0 | 3 | 0.8 |
| vda_large_clip | 0 | 0 | 2 | 0 | 0 | 0 | 0.3 |
| vda_large_frame | 0 | 1 | 4 | 0 | 0 | 0 | 0.8 |

## Differences against the reference noise floor

*Reference noise floor* of a segment: the Sim3 ATE between the primary pseudo-GT (Pi3X) and ARKit on that segment (`results/<capture>/evaluation/metrics.csv`, cross-reference row). The two references are both meant to be the truth and differ by that much, so a difference between two variants that is smaller than the floor is not resolved by this reference; one that is larger is resolved, which says nothing about its cause. The floor applies to the ATE against Pi3X only (method of `notes/verification.md`, 6c).

Each cell: difference in ATE vs Pi3X (Sim3, cm; negative = the first variant is lower), the segment's floor, and whether the difference exceeds it.

| difference | cap01_14pro/easy | cap01_14pro/medium | cap01_14pro/hard | cap02_tabletop1/full | cap03_tabletop2/full | cap04_tabletop3/full | above the floor: lower / higher; within the floor |
|---|---:|---:|---:|---:|---:|---:|---:|
| `promptda+lidarconf` minus `lidar` | +0.26 (floor 2.81: no) | +0.27 (floor 0.88: no) | +1.13 (floor 2.13: no) | **+0.77** (floor 0.42: **yes**) | +0.25 (floor 0.28: no) | **+0.68** (floor 0.59: **yes**) | 0 / 2 / 4 |
| `vda_large_raw` minus `vda_raw` | +2.22 (floor 2.81: no) | **-4.66** (floor 0.88: **yes**) | -0.92 (floor 2.13: no) | **-0.62** (floor 0.42: **yes**) | **-1.13** (floor 0.28: **yes**) | **-1.07** (floor 0.59: **yes**) | 4 / 0 / 2 |
| `vda_large_clip` minus `vda_clip` | **+3.52** (floor 2.81: **yes**) | **-4.06** (floor 0.88: **yes**) | **-2.55** (floor 2.13: **yes**) | **+1.17** (floor 0.42: **yes**) | -0.01 (floor 0.28: no) | -0.40 (floor 0.59: no) | 2 / 2 / 2 |
| `vda_large_frame` minus `vda_frame` | +0.31 (floor 2.81: no) | **-0.92** (floor 0.88: **yes**) | **-4.32** (floor 2.13: **yes**) | **+1.69** (floor 0.42: **yes**) | **+0.81** (floor 0.28: **yes**) | -0.49 (floor 0.59: no) | 2 / 2 / 2 |

The same pairs as counts. W/L/T = segments where the first variant is lower / higher / tied (ties are decided after rounding both values to two decimals, also for degree columns, which are printed with three); only the first column is tested against the floor, and the ARKit SE3 column also counts the size of the path.

| pair | segments | ATE vs Pi3X above the floor: lower / higher; within | ATE vs Pi3X: W/L/T | ATE vs ARKit SE3: W/L/T | RPE step cm: W/L/T | RPE step deg: W/L/T |
|---|---:|---:|---:|---:|---:|---:|
| `promptda+lidarconf` vs `lidar` | 6 | 0 / 2 / 4 | 0/6/0 | 1/5/0 | 1/5/0 | 0/5/1 |
| `vda_large_raw` vs `vda_raw` | 6 | 4 / 0 / 2 | 5/1/0 | 6/0/0 | 4/2/0 | 4/2/0 |
| `vda_large_clip` vs `vda_clip` | 6 | 2 / 2 / 2 | 4/2/0 | 4/2/0 | 5/1/0 | 4/2/0 |
| `vda_large_frame` vs `vda_frame` | 6 | 2 / 2 / 2 | 3/3/0 | 3/3/0 | 5/1/0 | 4/1/1 |
