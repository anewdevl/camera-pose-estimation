# How to solve for the transform: cap01_14pro

Design question (b): how to solve for the transform. Written by `scripts/exp_solvers.py`.

Plain Kabsch, RANSAC without the final re-fit, and RANSAC with the re-fit on the inliers (default; threshold 3 cm, 256 iterations, seed 0), each with the default point filters and with all tracked points. Chaining: keyframe, step 5.

**The references are not ground truth.** `pi3x_k`, `vggt`, `mapanything_*` are camera poses predicted by 3D models on about every 10th frame (pseudo ground truth, compared after Sim3 alignment; `pi3x_k` is the primary one). `arkit` is the phone's own visual-inertial odometry (compared after SE3 and after Sim3 alignment). Errors are RMSE; lower is better. With this few segments the tables show per-segment values and wins/losses only; no significance is claimed.

![solvers](solvers.png)

Figure: ATE vs primary pseudo-GT, Sim3 (cm) for the three solvers, with the default filters (left) and with all tracked points (right); the two panels have different vertical scales. The reference is not ground truth.

### ATE vs `pi3x_k` (pseudo-GT, a reference, not ground truth), SIM3 alignment, cm

| variant | easy | medium | hard | mean | W/L/T vs ransac_refit__default_filters |
|---|---:|---:|---:|---:|---:|
| plain Kabsch, default filters | 4.97 | 2.94 | 6.96 | 4.96 | 1/2/0 |
| RANSAC, no re-fit, default filters | 7.48 | 4.24 | 8.45 | 6.72 | 0/3/0 |
| RANSAC + re-fit, default filters | 4.39 | 3.31 | 3.86 | 3.85 | reference |
| plain Kabsch, all tracked points | 88.06 | 45.88 | 67.95 | 67.30 | 0/3/0 |
| RANSAC, no re-fit, all tracked points | 13.42 | 8.66 | 12.47 | 11.52 | 0/3/0 |
| RANSAC + re-fit, all tracked points | 7.69 | 6.44 | 12.78 | 8.97 | 0/3/0 |

### ATE vs `mapanything_k` (pseudo-GT, a reference, not ground truth), SIM3 alignment, cm

| variant | easy | medium | hard | mean | W/L/T vs ransac_refit__default_filters |
|---|---:|---:|---:|---:|---:|
| plain Kabsch, default filters | 7.76 | 6.72 | 32.85 | 15.78 | 2/1/0 |
| RANSAC, no re-fit, default filters | 8.80 | 7.09 | 33.60 | 16.50 | 0/2/1 |
| RANSAC + re-fit, default filters | 7.79 | 7.09 | 31.78 | 15.56 | reference |
| plain Kabsch, all tracked points | 74.11 | 45.87 | 64.30 | 61.43 | 0/3/0 |
| RANSAC, no re-fit, all tracked points | 11.09 | 10.69 | 34.66 | 18.81 | 0/3/0 |
| RANSAC + re-fit, all tracked points | 8.30 | 8.89 | 34.44 | 17.21 | 0/3/0 |

### ATE vs `mapanything_kd` (pseudo-GT, a reference, not ground truth), SIM3 alignment, cm

| variant | easy | medium | hard | mean | W/L/T vs ransac_refit__default_filters |
|---|---:|---:|---:|---:|---:|
| plain Kabsch, default filters | 10.32 | 6.07 | 46.25 | 20.88 | 1/2/0 |
| RANSAC, no re-fit, default filters | 11.39 | 6.00 | 47.07 | 21.49 | 1/2/0 |
| RANSAC + re-fit, default filters | 10.42 | 6.05 | 45.53 | 20.67 | reference |
| plain Kabsch, all tracked points | 80.79 | 50.26 | 81.11 | 70.72 | 0/3/0 |
| RANSAC, no re-fit, all tracked points | 13.50 | 10.73 | 48.42 | 24.22 | 0/3/0 |
| RANSAC + re-fit, all tracked points | 11.02 | 8.47 | 48.23 | 22.57 | 0/3/0 |

### ATE vs `vggt` (pseudo-GT, a reference, not ground truth), SIM3 alignment, cm

| variant | easy | medium | hard | mean | W/L/T vs ransac_refit__default_filters |
|---|---:|---:|---:|---:|---:|
| plain Kabsch, default filters | 7.74 | 3.10 | 42.46 | 17.77 | 1/2/0 |
| RANSAC, no re-fit, default filters | 9.81 | 4.54 | 42.46 | 18.94 | 0/3/0 |
| RANSAC + re-fit, default filters | 7.15 | 3.38 | 42.03 | 17.52 | reference |
| plain Kabsch, all tracked points | 87.66 | 45.78 | 41.07 | 58.17 | 1/2/0 |
| RANSAC, no re-fit, all tracked points | 14.68 | 8.38 | 42.84 | 21.97 | 0/3/0 |
| RANSAC + re-fit, all tracked points | 9.36 | 6.14 | 42.51 | 19.34 | 0/3/0 |

### ATE vs `arkit` (the phone's own odometry, a reference, not ground truth), SE3 alignment, cm

| variant | easy | medium | hard | mean | W/L/T vs ransac_refit__default_filters |
|---|---:|---:|---:|---:|---:|
| plain Kabsch, default filters | 3.65 | 3.48 | 13.42 | 6.85 | 1/2/0 |
| RANSAC, no re-fit, default filters | 5.10 | 4.47 | 13.88 | 7.82 | 0/3/0 |
| RANSAC + re-fit, default filters | 2.48 | 3.71 | 8.65 | 4.94 | reference |
| plain Kabsch, all tracked points | 97.94 | 47.11 | 69.01 | 71.35 | 0/3/0 |
| RANSAC, no re-fit, all tracked points | 38.84 | 17.73 | 39.57 | 32.05 | 0/3/0 |
| RANSAC + re-fit, all tracked points | 16.02 | 12.92 | 33.58 | 20.84 | 0/3/0 |

### ATE vs `arkit` (the phone's own odometry, a reference, not ground truth), SIM3 alignment, cm

| variant | easy | medium | hard | mean | W/L/T vs ransac_refit__default_filters |
|---|---:|---:|---:|---:|---:|
| plain Kabsch, default filters | 2.72 | 3.32 | 5.66 | 3.90 | 1/2/0 |
| RANSAC, no re-fit, default filters | 5.03 | 4.47 | 7.65 | 5.72 | 0/3/0 |
| RANSAC + re-fit, default filters | 2.11 | 3.67 | 2.74 | 2.84 | reference |
| plain Kabsch, all tracked points | 88.19 | 45.09 | 64.58 | 65.95 | 0/3/0 |
| RANSAC, no re-fit, all tracked points | 11.11 | 9.21 | 11.84 | 10.72 | 0/3/0 |
| RANSAC + re-fit, all tracked points | 5.53 | 7.02 | 11.92 | 8.16 | 0/3/0 |

### RPE translation over one reference step (about 10 frames), cm, vs the primary pseudo-GT (Sim3-aligned)

| variant | easy | medium | hard | mean |
|---|---:|---:|---:|---:|
| plain Kabsch, default filters | 1.85 | 1.58 | 2.73 | 2.05 |
| RANSAC, no re-fit, default filters | 2.96 | 2.70 | 3.86 | 3.17 |
| RANSAC + re-fit, default filters | 1.59 | 1.42 | 2.28 | 1.76 |
| plain Kabsch, all tracked points | 34.78 | 18.23 | 19.88 | 24.30 |
| RANSAC, no re-fit, all tracked points | 4.73 | 4.12 | 5.59 | 4.81 |
| RANSAC + re-fit, all tracked points | 2.06 | 2.55 | 4.07 | 2.89 |

### RPE rotation over one reference step, deg, vs the primary pseudo-GT (Sim3-aligned)

| variant | easy | medium | hard | mean |
|---|---:|---:|---:|---:|
| plain Kabsch, default filters | 0.467 | 0.543 | 0.544 | 0.518 |
| RANSAC, no re-fit, default filters | 0.896 | 0.929 | 0.893 | 0.906 |
| RANSAC + re-fit, default filters | 0.331 | 0.470 | 0.455 | 0.419 |
| plain Kabsch, all tracked points | 4.169 | 9.108 | 3.706 | 5.661 |
| RANSAC, no re-fit, all tracked points | 1.612 | 1.565 | 1.241 | 1.473 |
| RANSAC + re-fit, all tracked points | 0.694 | 1.095 | 0.902 | 0.897 |

### RPE translation over about 1 s, cm, vs the primary pseudo-GT (Sim3-aligned)

| variant | easy | medium | hard | mean |
|---|---:|---:|---:|---:|
| plain Kabsch, default filters | 3.37 | 3.14 | 5.05 | 3.85 |
| RANSAC, no re-fit, default filters | 5.81 | 4.74 | 6.16 | 5.57 |
| RANSAC + re-fit, default filters | 2.84 | 2.75 | 3.40 | 3.00 |
| plain Kabsch, all tracked points | 58.99 | 42.20 | 51.76 | 50.98 |
| RANSAC, no re-fit, all tracked points | 8.75 | 8.66 | 11.18 | 9.53 |
| RANSAC + re-fit, all tracked points | 4.25 | 5.98 | 9.33 | 6.52 |

### RPE rotation over about 1 s, deg, vs the primary pseudo-GT (Sim3-aligned)

| variant | easy | medium | hard | mean |
|---|---:|---:|---:|---:|
| plain Kabsch, default filters | 1.114 | 1.140 | 1.070 | 1.108 |
| RANSAC, no re-fit, default filters | 1.852 | 1.682 | 1.405 | 1.646 |
| RANSAC + re-fit, default filters | 0.811 | 0.977 | 0.825 | 0.871 |
| plain Kabsch, all tracked points | 7.213 | 23.084 | 9.027 | 13.108 |
| RANSAC, no re-fit, all tracked points | 3.537 | 3.320 | 2.751 | 3.203 |
| RANSAC + re-fit, all tracked points | 1.816 | 2.547 | 2.353 | 2.239 |

### Inliers, per-pair failures and frame-to-frame error

A failed pair is one the solver could not solve (too few shared points, or no RANSAC consensus); its pose is extrapolated at constant velocity. Plain Kabsch uses every point, so its inlier ratio is 1 by definition and its residual is over all points. "RPE 1 frame vs ARKit" compares each frame-to-frame motion with the phone's odometry (a reference, not ground truth).

| segment | variant | median points / pair | median inliers | median inlier ratio | median inlier residual mm | failed pairs | failed frames | RPE 1 frame vs ARKit cm | RPE 1 frame vs ARKit deg |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| easy | plain Kabsch, default filters | 552 | 552 | 1.000 | 5.58 | 0 | - | 0.447 | 0.161 |
| easy | RANSAC, no re-fit, default filters | 552 | 527 | 0.954 | 7.23 | 0 | - | 1.250 | 0.467 |
| easy | RANSAC + re-fit, default filters | 552 | 518 | 0.948 | 4.88 | 0 | - | 0.327 | 0.125 |
| easy | plain Kabsch, all tracked points | 2072 | 2072 | 1.000 | 26.94 | 0 | - | 4.761 | 1.551 |
| easy | RANSAC, no re-fit, all tracked points | 2072 | 1379 | 0.741 | 11.14 | 0 | - | 1.533 | 0.647 |
| easy | RANSAC + re-fit, all tracked points | 2072 | 1387 | 0.738 | 8.25 | 0 | - | 0.457 | 0.183 |
| medium | plain Kabsch, default filters | 292 | 292 | 1.000 | 6.99 | 0 | - | 0.728 | 0.228 |
| medium | RANSAC, no re-fit, default filters | 292 | 276 | 0.942 | 8.32 | 0 | - | 1.423 | 0.460 |
| medium | RANSAC + re-fit, default filters | 292 | 272 | 0.934 | 5.96 | 0 | - | 0.559 | 0.185 |
| medium | plain Kabsch, all tracked points | 2065 | 2065 | 1.000 | 28.10 | 0 | - | 3.394 | 1.178 |
| medium | RANSAC, no re-fit, all tracked points | 2065 | 1274 | 0.670 | 12.98 | 0 | - | 1.843 | 0.776 |
| medium | RANSAC + re-fit, all tracked points | 2065 | 1266 | 0.666 | 10.11 | 2 | 1732 2018 | 0.894 | 0.430 |
| hard | plain Kabsch, default filters | 538 | 538 | 1.000 | 9.26 | 0 | - | 1.017 | 0.241 |
| hard | RANSAC, no re-fit, default filters | 538 | 476 | 0.908 | 10.43 | 0 | - | 1.659 | 0.455 |
| hard | RANSAC + re-fit, default filters | 538 | 463 | 0.899 | 7.40 | 0 | - | 0.605 | 0.157 |
| hard | plain Kabsch, all tracked points | 1998 | 1998 | 1.000 | 27.48 | 0 | - | 3.094 | 0.735 |
| hard | RANSAC, no re-fit, all tracked points | 1998 | 1371 | 0.704 | 13.23 | 0 | - | 1.623 | 0.534 |
| hard | RANSAC + re-fit, all tracked points | 1998 | 1370 | 0.704 | 10.75 | 1 | 3645 | 0.677 | 0.186 |
