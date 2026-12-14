# How to solve for the transform: cap04_tabletop3

Design question (b): how to solve for the transform. Written by `scripts/exp_solvers.py`.

Plain Kabsch, RANSAC without the final re-fit, and RANSAC with the re-fit on the inliers (default; threshold 3 cm, 256 iterations, seed 0), each with the default point filters and with all tracked points. Chaining: keyframe, step 5.

**The references are not ground truth.** `pi3x_k`, `vggt`, `mapanything_*` are camera poses predicted by 3D models on about every 10th frame (pseudo ground truth, compared after Sim3 alignment; `pi3x_k` is the primary one). `arkit` is the phone's own visual-inertial odometry (compared after SE3 and after Sim3 alignment). Errors are RMSE; lower is better. With this few segments the tables show per-segment values and wins/losses only; no significance is claimed.

![solvers](solvers.png)

Figure: ATE vs primary pseudo-GT, Sim3 (cm) for the three solvers, with the default filters (left) and with all tracked points (right); the two panels have different vertical scales. The reference is not ground truth.

### ATE vs `pi3x_k` (pseudo-GT, a reference, not ground truth), SIM3 alignment, cm

| variant | full | mean | W/L/T vs ransac_refit__default_filters |
|---|---:|---:|---:|
| plain Kabsch, default filters | 2.15 | 2.15 | 0/1/0 |
| RANSAC, no re-fit, default filters | 2.87 | 2.87 | 0/1/0 |
| RANSAC + re-fit, default filters | 1.67 | 1.67 | reference |
| plain Kabsch, all tracked points | 21.16 | 21.16 | 0/1/0 |
| RANSAC, no re-fit, all tracked points | 10.59 | 10.59 | 0/1/0 |
| RANSAC + re-fit, all tracked points | 10.06 | 10.06 | 0/1/0 |

### ATE vs `mapanything_k` (pseudo-GT, a reference, not ground truth), SIM3 alignment, cm

| variant | full | mean | W/L/T vs ransac_refit__default_filters |
|---|---:|---:|---:|
| plain Kabsch, default filters | 13.85 | 13.85 | 0/1/0 |
| RANSAC, no re-fit, default filters | 15.00 | 15.00 | 0/1/0 |
| RANSAC + re-fit, default filters | 12.10 | 12.10 | reference |
| plain Kabsch, all tracked points | 96.18 | 96.18 | 0/1/0 |
| RANSAC, no re-fit, all tracked points | 50.12 | 50.12 | 0/1/0 |
| RANSAC + re-fit, all tracked points | 48.59 | 48.59 | 0/1/0 |

### ATE vs `mapanything_kd` (pseudo-GT, a reference, not ground truth), SIM3 alignment, cm

| variant | full | mean | W/L/T vs ransac_refit__default_filters |
|---|---:|---:|---:|
| plain Kabsch, default filters | 3.79 | 3.79 | 0/1/0 |
| RANSAC, no re-fit, default filters | 4.13 | 4.13 | 0/1/0 |
| RANSAC + re-fit, default filters | 3.47 | 3.47 | reference |
| plain Kabsch, all tracked points | 23.18 | 23.18 | 0/1/0 |
| RANSAC, no re-fit, all tracked points | 12.29 | 12.29 | 0/1/0 |
| RANSAC + re-fit, all tracked points | 11.81 | 11.81 | 0/1/0 |

### ATE vs `vggt` (pseudo-GT, a reference, not ground truth), SIM3 alignment, cm

| variant | full | mean | W/L/T vs ransac_refit__default_filters |
|---|---:|---:|---:|
| plain Kabsch, default filters | 2.13 | 2.13 | 0/1/0 |
| RANSAC, no re-fit, default filters | 2.84 | 2.84 | 0/1/0 |
| RANSAC + re-fit, default filters | 1.68 | 1.68 | reference |
| plain Kabsch, all tracked points | 21.19 | 21.19 | 0/1/0 |
| RANSAC, no re-fit, all tracked points | 10.63 | 10.63 | 0/1/0 |
| RANSAC + re-fit, all tracked points | 10.10 | 10.10 | 0/1/0 |

### ATE vs `arkit` (the phone's own odometry, a reference, not ground truth), SE3 alignment, cm

| variant | full | mean | W/L/T vs ransac_refit__default_filters |
|---|---:|---:|---:|
| plain Kabsch, default filters | 2.18 | 2.18 | 0/1/0 |
| RANSAC, no re-fit, default filters | 4.01 | 4.01 | 0/1/0 |
| RANSAC + re-fit, default filters | 1.69 | 1.69 | reference |
| plain Kabsch, all tracked points | 22.80 | 22.80 | 0/1/0 |
| RANSAC, no re-fit, all tracked points | 10.83 | 10.83 | 0/1/0 |
| RANSAC + re-fit, all tracked points | 10.22 | 10.22 | 0/1/0 |

### ATE vs `arkit` (the phone's own odometry, a reference, not ground truth), SIM3 alignment, cm

| variant | full | mean | W/L/T vs ransac_refit__default_filters |
|---|---:|---:|---:|
| plain Kabsch, default filters | 2.11 | 2.11 | 0/1/0 |
| RANSAC, no re-fit, default filters | 2.93 | 2.93 | 0/1/0 |
| RANSAC + re-fit, default filters | 1.65 | 1.65 | reference |
| plain Kabsch, all tracked points | 21.09 | 21.09 | 0/1/0 |
| RANSAC, no re-fit, all tracked points | 10.51 | 10.51 | 0/1/0 |
| RANSAC + re-fit, all tracked points | 9.98 | 9.98 | 0/1/0 |

### RPE translation over one reference step (about 10 frames), cm, vs the primary pseudo-GT (Sim3-aligned)

| variant | full | mean |
|---|---:|---:|
| plain Kabsch, default filters | 0.50 | 0.50 |
| RANSAC, no re-fit, default filters | 1.09 | 1.09 |
| RANSAC + re-fit, default filters | 0.39 | 0.39 |
| plain Kabsch, all tracked points | 3.06 | 3.06 |
| RANSAC, no re-fit, all tracked points | 2.07 | 2.07 |
| RANSAC + re-fit, all tracked points | 1.27 | 1.27 |

### RPE rotation over one reference step, deg, vs the primary pseudo-GT (Sim3-aligned)

| variant | full | mean |
|---|---:|---:|
| plain Kabsch, default filters | 0.514 | 0.514 |
| RANSAC, no re-fit, default filters | 1.023 | 1.023 |
| RANSAC + re-fit, default filters | 0.459 | 0.459 |
| plain Kabsch, all tracked points | 5.955 | 5.955 |
| RANSAC, no re-fit, all tracked points | 2.876 | 2.876 |
| RANSAC + re-fit, all tracked points | 2.178 | 2.178 |

### RPE translation over about 1 s, cm, vs the primary pseudo-GT (Sim3-aligned)

| variant | full | mean |
|---|---:|---:|
| plain Kabsch, default filters | 0.99 | 0.99 |
| RANSAC, no re-fit, default filters | 1.75 | 1.75 |
| RANSAC + re-fit, default filters | 0.72 | 0.72 |
| plain Kabsch, all tracked points | 7.86 | 7.86 |
| RANSAC, no re-fit, all tracked points | 4.67 | 4.67 |
| RANSAC + re-fit, all tracked points | 3.36 | 3.36 |

### RPE rotation over about 1 s, deg, vs the primary pseudo-GT (Sim3-aligned)

| variant | full | mean |
|---|---:|---:|
| plain Kabsch, default filters | 1.055 | 1.055 |
| RANSAC, no re-fit, default filters | 1.687 | 1.687 |
| RANSAC + re-fit, default filters | 0.903 | 0.903 |
| plain Kabsch, all tracked points | 16.025 | 16.025 |
| RANSAC, no re-fit, all tracked points | 7.172 | 7.172 |
| RANSAC + re-fit, all tracked points | 5.523 | 5.523 |

### Inliers, per-pair failures and frame-to-frame error

A failed pair is one the solver could not solve (too few shared points, or no RANSAC consensus); its pose is extrapolated at constant velocity. Plain Kabsch uses every point, so its inlier ratio is 1 by definition and its residual is over all points. "RPE 1 frame vs ARKit" compares each frame-to-frame motion with the phone's odometry (a reference, not ground truth).

| segment | variant | median points / pair | median inliers | median inlier ratio | median inlier residual mm | failed pairs | failed frames | RPE 1 frame vs ARKit cm | RPE 1 frame vs ARKit deg |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| full | plain Kabsch, default filters | 564 | 564 | 1.000 | 2.94 | 0 | - | 0.196 | 0.113 |
| full | RANSAC, no re-fit, default filters | 564 | 560 | 0.995 | 4.17 | 0 | - | 0.786 | 0.490 |
| full | RANSAC + re-fit, default filters | 564 | 558 | 0.992 | 2.72 | 0 | - | 0.141 | 0.097 |
| full | plain Kabsch, all tracked points | 2050 | 2050 | 1.000 | 7.59 | 0 | - | 0.712 | 0.777 |
| full | RANSAC, no re-fit, all tracked points | 2050 | 1699 | 0.915 | 7.64 | 0 | - | 0.968 | 0.707 |
| full | RANSAC + re-fit, all tracked points | 2050 | 1692 | 0.911 | 4.02 | 5 | 270 290 325 383 459 | 0.219 | 0.329 |
