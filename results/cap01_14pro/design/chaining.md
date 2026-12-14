# How to chain poses: cap01_14pro

Design question (c): how to chain poses, and drift. Written by `scripts/exp_chaining.py`.

Consecutive-pair chaining against keyframe chaining (step 5, the default). The rows marked "sensitivity" vary the keyframe step to show how much the answer depends on it; they are not a tuning sweep and the default is not changed by them. Filters and solver: defaults. Drift: the estimate is aligned to the reference on the first second only; the error at the last frame is given in cm, in degrees and as a percentage of the reference path length.

**The references are not ground truth.** `pi3x_k`, `vggt`, `mapanything_*` are camera poses predicted by 3D models on about every 10th frame (pseudo ground truth, compared after Sim3 alignment; `pi3x_k` is the primary one). `arkit` is the phone's own visual-inertial odometry (compared after SE3 and after Sim3 alignment). Errors are RMSE; lower is better. With this few segments the tables show per-segment values and wins/losses only; no significance is claimed.

![chaining](chaining.png)

Figure: translation error over time after aligning each trajectory to the reference on the first second only. Solid lines: the two chaining modes compared; dashed: keyframe-step sensitivity. The pseudo-GT has a pose about every 10th frame, ARKit every frame. Neither is ground truth.

### ATE vs `pi3x_k` (pseudo-GT, a reference, not ground truth), SIM3 alignment, cm

| variant | easy | medium | hard | mean | W/L/T vs keyframe_5 |
|---|---:|---:|---:|---:|---:|
| consecutive pairs | 5.29 | 2.51 | 8.62 | 5.47 | 1/2/0 |
| keyframe, step 5 (default) | 4.39 | 3.31 | 3.86 | 3.85 | reference |
| keyframe, step 3 (sensitivity) | 5.30 | 3.24 | 5.55 | 4.70 | 1/2/0 |
| keyframe, step 10 (sensitivity) | 3.81 | 2.78 | 3.63 | 3.41 | 3/0/0 |

### ATE vs `mapanything_k` (pseudo-GT, a reference, not ground truth), SIM3 alignment, cm

| variant | easy | medium | hard | mean | W/L/T vs keyframe_5 |
|---|---:|---:|---:|---:|---:|
| consecutive pairs | 7.77 | 6.46 | 33.70 | 15.98 | 2/1/0 |
| keyframe, step 5 (default) | 7.79 | 7.09 | 31.78 | 15.56 | reference |
| keyframe, step 3 (sensitivity) | 7.75 | 6.61 | 32.48 | 15.61 | 2/1/0 |
| keyframe, step 10 (sensitivity) | 7.85 | 7.08 | 31.45 | 15.46 | 2/1/0 |

### ATE vs `mapanything_kd` (pseudo-GT, a reference, not ground truth), SIM3 alignment, cm

| variant | easy | medium | hard | mean | W/L/T vs keyframe_5 |
|---|---:|---:|---:|---:|---:|
| consecutive pairs | 10.41 | 5.94 | 47.17 | 21.17 | 2/1/0 |
| keyframe, step 5 (default) | 10.42 | 6.05 | 45.53 | 20.67 | reference |
| keyframe, step 3 (sensitivity) | 10.41 | 5.61 | 46.00 | 20.67 | 2/1/0 |
| keyframe, step 10 (sensitivity) | 10.51 | 6.20 | 45.29 | 20.67 | 1/2/0 |

### ATE vs `vggt` (pseudo-GT, a reference, not ground truth), SIM3 alignment, cm

| variant | easy | medium | hard | mean | W/L/T vs keyframe_5 |
|---|---:|---:|---:|---:|---:|
| consecutive pairs | 7.89 | 2.92 | 42.59 | 17.80 | 1/2/0 |
| keyframe, step 5 (default) | 7.15 | 3.38 | 42.03 | 17.52 | reference |
| keyframe, step 3 (sensitivity) | 8.02 | 3.43 | 42.37 | 17.94 | 0/3/0 |
| keyframe, step 10 (sensitivity) | 6.63 | 2.82 | 41.97 | 17.14 | 3/0/0 |

### ATE vs `arkit` (the phone's own odometry, a reference, not ground truth), SE3 alignment, cm

| variant | easy | medium | hard | mean | W/L/T vs keyframe_5 |
|---|---:|---:|---:|---:|---:|
| consecutive pairs | 4.93 | 2.76 | 13.43 | 7.04 | 1/2/0 |
| keyframe, step 5 (default) | 2.48 | 3.71 | 8.65 | 4.94 | reference |
| keyframe, step 3 (sensitivity) | 4.44 | 3.52 | 11.01 | 6.32 | 1/2/0 |
| keyframe, step 10 (sensitivity) | 1.65 | 3.28 | 6.71 | 3.88 | 3/0/0 |

### ATE vs `arkit` (the phone's own odometry, a reference, not ground truth), SIM3 alignment, cm

| variant | easy | medium | hard | mean | W/L/T vs keyframe_5 |
|---|---:|---:|---:|---:|---:|
| consecutive pairs | 3.09 | 2.72 | 7.16 | 4.32 | 1/2/0 |
| keyframe, step 5 (default) | 2.11 | 3.67 | 2.74 | 2.84 | reference |
| keyframe, step 3 (sensitivity) | 3.03 | 3.50 | 3.96 | 3.50 | 1/2/0 |
| keyframe, step 10 (sensitivity) | 1.62 | 3.18 | 2.49 | 2.43 | 3/0/0 |

### RPE translation over one reference step (about 10 frames), cm, vs the primary pseudo-GT (Sim3-aligned)

| variant | easy | medium | hard | mean |
|---|---:|---:|---:|---:|
| consecutive pairs | 1.70 | 1.45 | 2.93 | 2.03 |
| keyframe, step 5 (default) | 1.59 | 1.42 | 2.28 | 1.76 |
| keyframe, step 3 (sensitivity) | 1.73 | 1.37 | 2.44 | 1.85 |
| keyframe, step 10 (sensitivity) | 1.55 | 1.35 | 2.52 | 1.81 |

### RPE rotation over one reference step, deg, vs the primary pseudo-GT (Sim3-aligned)

| variant | easy | medium | hard | mean |
|---|---:|---:|---:|---:|
| consecutive pairs | 0.445 | 0.517 | 0.580 | 0.514 |
| keyframe, step 5 (default) | 0.331 | 0.470 | 0.455 | 0.419 |
| keyframe, step 3 (sensitivity) | 0.427 | 0.477 | 0.459 | 0.454 |
| keyframe, step 10 (sensitivity) | 0.274 | 0.462 | 0.548 | 0.428 |

### RPE translation over about 1 s, cm, vs the primary pseudo-GT (Sim3-aligned)

| variant | easy | medium | hard | mean |
|---|---:|---:|---:|---:|
| consecutive pairs | 3.21 | 2.76 | 5.85 | 3.94 |
| keyframe, step 5 (default) | 2.84 | 2.75 | 3.40 | 3.00 |
| keyframe, step 3 (sensitivity) | 3.24 | 2.72 | 4.36 | 3.44 |
| keyframe, step 10 (sensitivity) | 2.61 | 2.38 | 3.54 | 2.84 |

### RPE rotation over about 1 s, deg, vs the primary pseudo-GT (Sim3-aligned)

| variant | easy | medium | hard | mean |
|---|---:|---:|---:|---:|
| consecutive pairs | 1.160 | 1.059 | 1.246 | 1.155 |
| keyframe, step 5 (default) | 0.811 | 0.977 | 0.825 | 0.871 |
| keyframe, step 3 (sensitivity) | 1.101 | 1.024 | 0.919 | 1.015 |
| keyframe, step 10 (sensitivity) | 0.631 | 0.868 | 0.825 | 0.775 |

### Drift vs `pi3x_k` (a reference, not ground truth; first-second alignment, scale from the whole-trajectory Sim3 fit): end-point drift, % of path length

| variant | easy | medium | hard | mean | W/L/T vs keyframe_5 |
|---|---:|---:|---:|---:|---:|
| consecutive pairs | 5.28 | 7.18 | 15.41 | 9.29 | 0/3/0 |
| keyframe, step 5 (default) | 3.29 | 4.26 | 6.14 | 4.56 | reference |
| keyframe, step 3 (sensitivity) | 4.61 | 5.40 | 9.00 | 6.34 | 0/3/0 |
| keyframe, step 10 (sensitivity) | 2.53 | 3.18 | 4.44 | 3.38 | 3/0/0 |

### Drift vs `pi3x_k` (a reference, not ground truth; first-second alignment, scale from the whole-trajectory Sim3 fit): end-point translation drift, cm

| variant | easy | medium | hard | mean | W/L/T vs keyframe_5 |
|---|---:|---:|---:|---:|---:|
| consecutive pairs | 21.43 | 21.68 | 69.07 | 37.39 | 0/3/0 |
| keyframe, step 5 (default) | 13.36 | 12.87 | 27.49 | 17.91 | reference |
| keyframe, step 3 (sensitivity) | 18.72 | 16.32 | 40.34 | 25.12 | 0/3/0 |
| keyframe, step 10 (sensitivity) | 10.26 | 9.61 | 19.89 | 13.25 | 3/0/0 |

### Drift vs `pi3x_k` (a reference, not ground truth; first-second alignment, scale from the whole-trajectory Sim3 fit): end-point rotation drift, deg

| variant | easy | medium | hard | mean | W/L/T vs keyframe_5 |
|---|---:|---:|---:|---:|---:|
| consecutive pairs | 12.87 | 9.86 | 10.64 | 11.13 | 0/3/0 |
| keyframe, step 5 (default) | 7.93 | 6.12 | 6.06 | 6.70 | reference |
| keyframe, step 3 (sensitivity) | 11.67 | 8.03 | 7.33 | 9.01 | 0/3/0 |
| keyframe, step 10 (sensitivity) | 5.80 | 4.21 | 4.62 | 4.88 | 3/0/0 |

### Drift vs `arkit` (a reference, not ground truth; first-second alignment, SE3, scale 1): end-point drift, % of path length

| variant | easy | medium | hard | mean | W/L/T vs keyframe_5 |
|---|---:|---:|---:|---:|---:|
| consecutive pairs | 6.53 | 7.41 | 16.48 | 10.14 | 0/3/0 |
| keyframe, step 5 (default) | 3.60 | 4.43 | 8.69 | 5.57 | reference |
| keyframe, step 3 (sensitivity) | 5.68 | 5.66 | 11.18 | 7.50 | 0/3/0 |
| keyframe, step 10 (sensitivity) | 2.60 | 3.78 | 6.50 | 4.29 | 3/0/0 |

### Drift vs `arkit` (a reference, not ground truth; first-second alignment, SE3, scale 1): end-point translation drift, cm

| variant | easy | medium | hard | mean | W/L/T vs keyframe_5 |
|---|---:|---:|---:|---:|---:|
| consecutive pairs | 25.83 | 22.95 | 75.65 | 41.48 | 0/3/0 |
| keyframe, step 5 (default) | 14.24 | 13.74 | 39.92 | 22.63 | reference |
| keyframe, step 3 (sensitivity) | 22.47 | 17.53 | 51.31 | 30.43 | 0/3/0 |
| keyframe, step 10 (sensitivity) | 10.28 | 11.73 | 29.84 | 17.28 | 3/0/0 |

### Drift vs `arkit` (a reference, not ground truth; first-second alignment, SE3, scale 1): end-point rotation drift, deg

| variant | easy | medium | hard | mean | W/L/T vs keyframe_5 |
|---|---:|---:|---:|---:|---:|
| consecutive pairs | 12.76 | 9.78 | 11.36 | 11.30 | 0/3/0 |
| keyframe, step 5 (default) | 7.80 | 6.03 | 6.92 | 6.92 | reference |
| keyframe, step 3 (sensitivity) | 11.57 | 7.90 | 8.11 | 9.19 | 0/3/0 |
| keyframe, step 10 (sensitivity) | 5.63 | 4.12 | 5.48 | 5.08 | 3/0/0 |

### Pairs

| segment | variant | failed pairs | median points / pair | median inlier ratio | RPE 1 frame vs ARKit cm | RPE 1 s vs ARKit cm |
|---|---|---:|---:|---:|---:|---:|
| easy | consecutive pairs | 0 | 570 | 0.972 | 0.310 | 1.90 |
| easy | keyframe, step 5 (default) | 0 | 552 | 0.948 | 0.327 | 1.42 |
| easy | keyframe, step 3 (sensitivity) | 0 | 562 | 0.960 | 0.312 | 1.84 |
| easy | keyframe, step 10 (sensitivity) | 0 | 528 | 0.930 | 0.331 | 1.22 |
| medium | consecutive pairs | 0 | 296 | 0.956 | 0.534 | 2.78 |
| medium | keyframe, step 5 (default) | 0 | 292 | 0.934 | 0.559 | 2.83 |
| medium | keyframe, step 3 (sensitivity) | 0 | 293 | 0.948 | 0.563 | 2.78 |
| medium | keyframe, step 10 (sensitivity) | 0 | 291 | 0.917 | 0.575 | 2.54 |
| hard | consecutive pairs | 0 | 549 | 0.939 | 0.614 | 5.06 |
| hard | keyframe, step 5 (default) | 0 | 538 | 0.899 | 0.605 | 3.09 |
| hard | keyframe, step 3 (sensitivity) | 0 | 544 | 0.921 | 0.608 | 4.08 |
| hard | keyframe, step 10 (sensitivity) | 0 | 526 | 0.860 | 0.616 | 2.70 |
