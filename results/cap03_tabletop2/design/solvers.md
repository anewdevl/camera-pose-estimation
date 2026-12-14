# How to solve for the transform: cap03_tabletop2

Design question (b): how to solve for the transform. Written by `scripts/exp_solvers.py`.

Plain Kabsch, RANSAC without the final re-fit, and RANSAC with the re-fit on the inliers (default; threshold 3 cm, 256 iterations, seed 0), each with the default point filters and with all tracked points. Chaining: keyframe, step 5.

**The references are not ground truth.** `pi3x_k`, `vggt`, `mapanything_*` are camera poses predicted by 3D models on about every 10th frame (pseudo ground truth, compared after Sim3 alignment; `pi3x_k` is the primary one). `arkit` is the phone's own visual-inertial odometry (compared after SE3 and after Sim3 alignment). Errors are RMSE; lower is better. With this few segments the tables show per-segment values and wins/losses only; no significance is claimed.

![solvers](solvers.png)

Figure: ATE vs primary pseudo-GT, Sim3 (cm) for the three solvers, with the default filters (left) and with all tracked points (right); the two panels have different vertical scales. The reference is not ground truth.

### ATE vs `pi3x_k` (pseudo-GT, a reference, not ground truth), SIM3 alignment, cm

| variant | full | mean | W/L/T vs ransac_refit__default_filters |
|---|---:|---:|---:|
| plain Kabsch, default filters | 4.26 | 4.26 | 1/0/0 |
| RANSAC, no re-fit, default filters | 5.96 | 5.96 | 0/1/0 |
| RANSAC + re-fit, default filters | 4.43 | 4.43 | reference |
| plain Kabsch, all tracked points | 13.91 | 13.91 | 0/1/0 |
| RANSAC, no re-fit, all tracked points | 11.19 | 11.19 | 0/1/0 |
| RANSAC + re-fit, all tracked points | 11.20 | 11.20 | 0/1/0 |

### ATE vs `mapanything_k` (pseudo-GT, a reference, not ground truth), SIM3 alignment, cm

| variant | full | mean | W/L/T vs ransac_refit__default_filters |
|---|---:|---:|---:|
| plain Kabsch, default filters | 32.46 | 32.46 | 1/0/0 |
| RANSAC, no re-fit, default filters | 45.18 | 45.18 | 0/1/0 |
| RANSAC + re-fit, default filters | 33.77 | 33.77 | reference |
| plain Kabsch, all tracked points | 101.25 | 101.25 | 0/1/0 |
| RANSAC, no re-fit, all tracked points | 81.69 | 81.69 | 0/1/0 |
| RANSAC + re-fit, all tracked points | 81.12 | 81.12 | 0/1/0 |

### ATE vs `mapanything_kd` (pseudo-GT, a reference, not ground truth), SIM3 alignment, cm

| variant | full | mean | W/L/T vs ransac_refit__default_filters |
|---|---:|---:|---:|
| plain Kabsch, default filters | 6.21 | 6.21 | 1/0/0 |
| RANSAC, no re-fit, default filters | 8.14 | 8.14 | 0/1/0 |
| RANSAC + re-fit, default filters | 6.49 | 6.49 | reference |
| plain Kabsch, all tracked points | 16.38 | 16.38 | 0/1/0 |
| RANSAC, no re-fit, all tracked points | 13.54 | 13.54 | 0/1/0 |
| RANSAC + re-fit, all tracked points | 13.42 | 13.42 | 0/1/0 |

### ATE vs `vggt` (pseudo-GT, a reference, not ground truth), SIM3 alignment, cm

| variant | full | mean | W/L/T vs ransac_refit__default_filters |
|---|---:|---:|---:|
| plain Kabsch, default filters | 4.22 | 4.22 | 1/0/0 |
| RANSAC, no re-fit, default filters | 5.92 | 5.92 | 0/1/0 |
| RANSAC + re-fit, default filters | 4.40 | 4.40 | reference |
| plain Kabsch, all tracked points | 13.90 | 13.90 | 0/1/0 |
| RANSAC, no re-fit, all tracked points | 11.18 | 11.18 | 0/1/0 |
| RANSAC + re-fit, all tracked points | 11.20 | 11.20 | 0/1/0 |

### ATE vs `arkit` (the phone's own odometry, a reference, not ground truth), SE3 alignment, cm

| variant | full | mean | W/L/T vs ransac_refit__default_filters |
|---|---:|---:|---:|
| plain Kabsch, default filters | 5.31 | 5.31 | 1/0/0 |
| RANSAC, no re-fit, default filters | 9.37 | 9.37 | 0/1/0 |
| RANSAC + re-fit, default filters | 5.40 | 5.40 | reference |
| plain Kabsch, all tracked points | 15.74 | 15.74 | 0/1/0 |
| RANSAC, no re-fit, all tracked points | 12.00 | 12.00 | 0/1/0 |
| RANSAC + re-fit, all tracked points | 11.28 | 11.28 | 0/1/0 |

### ATE vs `arkit` (the phone's own odometry, a reference, not ground truth), SIM3 alignment, cm

| variant | full | mean | W/L/T vs ransac_refit__default_filters |
|---|---:|---:|---:|
| plain Kabsch, default filters | 4.12 | 4.12 | 1/0/0 |
| RANSAC, no re-fit, default filters | 5.91 | 5.91 | 0/1/0 |
| RANSAC + re-fit, default filters | 4.31 | 4.31 | reference |
| plain Kabsch, all tracked points | 13.97 | 13.97 | 0/1/0 |
| RANSAC, no re-fit, all tracked points | 11.17 | 11.17 | 0/1/0 |
| RANSAC + re-fit, all tracked points | 11.12 | 11.12 | 0/1/0 |

### RPE translation over one reference step (about 10 frames), cm, vs the primary pseudo-GT (Sim3-aligned)

| variant | full | mean |
|---|---:|---:|
| plain Kabsch, default filters | 0.77 | 0.77 |
| RANSAC, no re-fit, default filters | 1.25 | 1.25 |
| RANSAC + re-fit, default filters | 0.61 | 0.61 |
| plain Kabsch, all tracked points | 2.60 | 2.60 |
| RANSAC, no re-fit, all tracked points | 1.75 | 1.75 |
| RANSAC + re-fit, all tracked points | 1.40 | 1.40 |

### RPE rotation over one reference step, deg, vs the primary pseudo-GT (Sim3-aligned)

| variant | full | mean |
|---|---:|---:|
| plain Kabsch, default filters | 2.158 | 2.158 |
| RANSAC, no re-fit, default filters | 3.003 | 3.003 |
| RANSAC + re-fit, default filters | 1.728 | 1.728 |
| plain Kabsch, all tracked points | 7.371 | 7.371 |
| RANSAC, no re-fit, all tracked points | 5.228 | 5.228 |
| RANSAC + re-fit, all tracked points | 4.282 | 4.282 |

### RPE translation over about 1 s, cm, vs the primary pseudo-GT (Sim3-aligned)

| variant | full | mean |
|---|---:|---:|
| plain Kabsch, default filters | 1.55 | 1.55 |
| RANSAC, no re-fit, default filters | 2.54 | 2.54 |
| RANSAC + re-fit, default filters | 1.54 | 1.54 |
| plain Kabsch, all tracked points | 5.64 | 5.64 |
| RANSAC, no re-fit, all tracked points | 4.34 | 4.34 |
| RANSAC + re-fit, all tracked points | 3.81 | 3.81 |

### RPE rotation over about 1 s, deg, vs the primary pseudo-GT (Sim3-aligned)

| variant | full | mean |
|---|---:|---:|
| plain Kabsch, default filters | 4.753 | 4.753 |
| RANSAC, no re-fit, default filters | 5.988 | 5.988 |
| RANSAC + re-fit, default filters | 4.416 | 4.416 |
| plain Kabsch, all tracked points | 18.691 | 18.691 |
| RANSAC, no re-fit, all tracked points | 13.990 | 13.990 |
| RANSAC + re-fit, all tracked points | 12.200 | 12.200 |

### Inliers, per-pair failures and frame-to-frame error

A failed pair is one the solver could not solve (too few shared points, or no RANSAC consensus); its pose is extrapolated at constant velocity. Plain Kabsch uses every point, so its inlier ratio is 1 by definition and its residual is over all points. "RPE 1 frame vs ARKit" compares each frame-to-frame motion with the phone's odometry (a reference, not ground truth).

| segment | variant | median points / pair | median inliers | median inlier ratio | median inlier residual mm | failed pairs | failed frames | RPE 1 frame vs ARKit cm | RPE 1 frame vs ARKit deg |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| full | plain Kabsch, default filters | 464 | 464 | 1.000 | 2.50 | 0 | - | 0.383 | 0.664 |
| full | RANSAC, no re-fit, default filters | 464 | 458 | 0.994 | 3.31 | 0 | - | 0.950 | 1.519 |
| full | RANSAC + re-fit, default filters | 464 | 456 | 0.991 | 2.17 | 0 | - | 0.170 | 0.325 |
| full | plain Kabsch, all tracked points | 2145 | 2145 | 1.000 | 4.87 | 0 | - | 1.146 | 1.284 |
| full | RANSAC, no re-fit, all tracked points | 2145 | 1928 | 0.947 | 7.33 | 0 | - | 1.102 | 1.417 |
| full | RANSAC + re-fit, all tracked points | 2145 | 1914 | 0.940 | 2.81 | 1 | 399 | 0.210 | 0.516 |
