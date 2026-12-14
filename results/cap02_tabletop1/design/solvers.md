# How to solve for the transform: cap02_tabletop1

Design question (b): how to solve for the transform. Written by `scripts/exp_solvers.py`.

Plain Kabsch, RANSAC without the final re-fit, and RANSAC with the re-fit on the inliers (default; threshold 3 cm, 256 iterations, seed 0), each with the default point filters and with all tracked points. Chaining: keyframe, step 5.

**The references are not ground truth.** `pi3x_k`, `vggt`, `mapanything_*` are camera poses predicted by 3D models on about every 10th frame (pseudo ground truth, compared after Sim3 alignment; `pi3x_k` is the primary one). `arkit` is the phone's own visual-inertial odometry (compared after SE3 and after Sim3 alignment). Errors are RMSE; lower is better. With this few segments the tables show per-segment values and wins/losses only; no significance is claimed.

![solvers](solvers.png)

Figure: ATE vs primary pseudo-GT, Sim3 (cm) for the three solvers, with the default filters (left) and with all tracked points (right); the two panels have different vertical scales. The reference is not ground truth.

### ATE vs `pi3x_k` (pseudo-GT, a reference, not ground truth), SIM3 alignment, cm

| variant | full | mean | W/L/T vs ransac_refit__default_filters |
|---|---:|---:|---:|
| plain Kabsch, default filters | 4.56 | 4.56 | 1/0/0 |
| RANSAC, no re-fit, default filters | 6.45 | 6.45 | 0/1/0 |
| RANSAC + re-fit, default filters | 5.60 | 5.60 | reference |
| plain Kabsch, all tracked points | 10.10 | 10.10 | 0/1/0 |
| RANSAC, no re-fit, all tracked points | 10.50 | 10.50 | 0/1/0 |
| RANSAC + re-fit, all tracked points | 10.50 | 10.50 | 0/1/0 |

### ATE vs `mapanything_k` (pseudo-GT, a reference, not ground truth), SIM3 alignment, cm

| variant | full | mean | W/L/T vs ransac_refit__default_filters |
|---|---:|---:|---:|
| plain Kabsch, default filters | 60.71 | 60.71 | 1/0/0 |
| RANSAC, no re-fit, default filters | 65.89 | 65.89 | 0/1/0 |
| RANSAC + re-fit, default filters | 63.44 | 63.44 | reference |
| plain Kabsch, all tracked points | 82.23 | 82.23 | 0/1/0 |
| RANSAC, no re-fit, all tracked points | 83.15 | 83.15 | 0/1/0 |
| RANSAC + re-fit, all tracked points | 83.17 | 83.17 | 0/1/0 |

### ATE vs `mapanything_kd` (pseudo-GT, a reference, not ground truth), SIM3 alignment, cm

| variant | full | mean | W/L/T vs ransac_refit__default_filters |
|---|---:|---:|---:|
| plain Kabsch, default filters | 3.11 | 3.11 | 1/0/0 |
| RANSAC, no re-fit, default filters | 3.17 | 3.17 | 0/0/1 |
| RANSAC + re-fit, default filters | 3.17 | 3.17 | reference |
| plain Kabsch, all tracked points | 3.71 | 3.71 | 0/1/0 |
| RANSAC, no re-fit, all tracked points | 3.90 | 3.90 | 0/1/0 |
| RANSAC + re-fit, all tracked points | 3.88 | 3.88 | 0/1/0 |

### ATE vs `vggt` (pseudo-GT, a reference, not ground truth), SIM3 alignment, cm

| variant | full | mean | W/L/T vs ransac_refit__default_filters |
|---|---:|---:|---:|
| plain Kabsch, default filters | 4.50 | 4.50 | 1/0/0 |
| RANSAC, no re-fit, default filters | 6.38 | 6.38 | 0/1/0 |
| RANSAC + re-fit, default filters | 5.51 | 5.51 | reference |
| plain Kabsch, all tracked points | 10.13 | 10.13 | 0/1/0 |
| RANSAC, no re-fit, all tracked points | 10.48 | 10.48 | 0/1/0 |
| RANSAC + re-fit, all tracked points | 10.50 | 10.50 | 0/1/0 |

### ATE vs `arkit` (the phone's own odometry, a reference, not ground truth), SE3 alignment, cm

| variant | full | mean | W/L/T vs ransac_refit__default_filters |
|---|---:|---:|---:|
| plain Kabsch, default filters | 6.00 | 6.00 | 1/0/0 |
| RANSAC, no re-fit, default filters | 8.56 | 8.56 | 0/1/0 |
| RANSAC + re-fit, default filters | 7.26 | 7.26 | reference |
| plain Kabsch, all tracked points | 9.94 | 9.94 | 0/1/0 |
| RANSAC, no re-fit, all tracked points | 12.85 | 12.85 | 0/1/0 |
| RANSAC + re-fit, all tracked points | 11.90 | 11.90 | 0/1/0 |

### ATE vs `arkit` (the phone's own odometry, a reference, not ground truth), SIM3 alignment, cm

| variant | full | mean | W/L/T vs ransac_refit__default_filters |
|---|---:|---:|---:|
| plain Kabsch, default filters | 4.33 | 4.33 | 1/0/0 |
| RANSAC, no re-fit, default filters | 6.18 | 6.18 | 0/1/0 |
| RANSAC + re-fit, default filters | 5.37 | 5.37 | reference |
| plain Kabsch, all tracked points | 9.90 | 9.90 | 0/1/0 |
| RANSAC, no re-fit, all tracked points | 10.37 | 10.37 | 0/1/0 |
| RANSAC + re-fit, all tracked points | 10.37 | 10.37 | 0/1/0 |

### RPE translation over one reference step (about 10 frames), cm, vs the primary pseudo-GT (Sim3-aligned)

| variant | full | mean |
|---|---:|---:|
| plain Kabsch, default filters | 0.78 | 0.78 |
| RANSAC, no re-fit, default filters | 1.37 | 1.37 |
| RANSAC + re-fit, default filters | 0.92 | 0.92 |
| plain Kabsch, all tracked points | 3.81 | 3.81 |
| RANSAC, no re-fit, all tracked points | 1.85 | 1.85 |
| RANSAC + re-fit, all tracked points | 1.62 | 1.62 |

### RPE rotation over one reference step, deg, vs the primary pseudo-GT (Sim3-aligned)

| variant | full | mean |
|---|---:|---:|
| plain Kabsch, default filters | 2.455 | 2.455 |
| RANSAC, no re-fit, default filters | 3.729 | 3.729 |
| RANSAC + re-fit, default filters | 2.872 | 2.872 |
| plain Kabsch, all tracked points | 10.018 | 10.018 |
| RANSAC, no re-fit, all tracked points | 6.841 | 6.841 |
| RANSAC + re-fit, all tracked points | 5.959 | 5.959 |

### RPE translation over about 1 s, cm, vs the primary pseudo-GT (Sim3-aligned)

| variant | full | mean |
|---|---:|---:|
| plain Kabsch, default filters | 1.26 | 1.26 |
| RANSAC, no re-fit, default filters | 2.12 | 2.12 |
| RANSAC + re-fit, default filters | 1.53 | 1.53 |
| plain Kabsch, all tracked points | 4.87 | 4.87 |
| RANSAC, no re-fit, all tracked points | 3.36 | 3.36 |
| RANSAC + re-fit, all tracked points | 2.94 | 2.94 |

### RPE rotation over about 1 s, deg, vs the primary pseudo-GT (Sim3-aligned)

| variant | full | mean |
|---|---:|---:|
| plain Kabsch, default filters | 4.534 | 4.534 |
| RANSAC, no re-fit, default filters | 5.899 | 5.899 |
| RANSAC + re-fit, default filters | 5.162 | 5.162 |
| plain Kabsch, all tracked points | 18.655 | 18.655 |
| RANSAC, no re-fit, all tracked points | 12.756 | 12.756 |
| RANSAC + re-fit, all tracked points | 11.540 | 11.540 |

### Inliers, per-pair failures and frame-to-frame error

A failed pair is one the solver could not solve (too few shared points, or no RANSAC consensus); its pose is extrapolated at constant velocity. Plain Kabsch uses every point, so its inlier ratio is 1 by definition and its residual is over all points. "RPE 1 frame vs ARKit" compares each frame-to-frame motion with the phone's odometry (a reference, not ground truth).

| segment | variant | median points / pair | median inliers | median inlier ratio | median inlier residual mm | failed pairs | failed frames | RPE 1 frame vs ARKit cm | RPE 1 frame vs ARKit deg |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| full | plain Kabsch, default filters | 795 | 795 | 1.000 | 2.37 | 0 | - | 0.200 | 0.383 |
| full | RANSAC, no re-fit, default filters | 795 | 795 | 0.997 | 4.08 | 0 | - | 0.864 | 1.580 |
| full | RANSAC + re-fit, default filters | 795 | 795 | 0.995 | 2.17 | 0 | - | 0.178 | 0.387 |
| full | plain Kabsch, all tracked points | 2107 | 2107 | 1.000 | 4.23 | 0 | - | 1.637 | 1.326 |
| full | RANSAC, no re-fit, all tracked points | 2107 | 1900 | 0.957 | 6.60 | 0 | - | 0.939 | 1.336 |
| full | RANSAC + re-fit, all tracked points | 2107 | 1889 | 0.952 | 2.39 | 0 | - | 0.173 | 0.533 |
