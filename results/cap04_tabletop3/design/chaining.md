# How to chain poses: cap04_tabletop3

Design question (c): how to chain poses, and drift. Written by `scripts/exp_chaining.py`.

Consecutive-pair chaining against keyframe chaining (step 5, the default). The rows marked "sensitivity" vary the keyframe step to show how much the answer depends on it; they are not a tuning sweep and the default is not changed by them. Filters and solver: defaults. Drift: the estimate is aligned to the reference on the first second only; the error at the last frame is given in cm, in degrees and as a percentage of the reference path length.

**The references are not ground truth.** `pi3x_k`, `vggt`, `mapanything_*` are camera poses predicted by 3D models on about every 10th frame (pseudo ground truth, compared after Sim3 alignment; `pi3x_k` is the primary one). `arkit` is the phone's own visual-inertial odometry (compared after SE3 and after Sim3 alignment). Errors are RMSE; lower is better. With this few segments the tables show per-segment values and wins/losses only; no significance is claimed.

![chaining](chaining.png)

Figure: translation error over time after aligning each trajectory to the reference on the first second only. Solid lines: the two chaining modes compared; dashed: keyframe-step sensitivity. The pseudo-GT has a pose about every 10th frame, ARKit every frame. Neither is ground truth.

### ATE vs `pi3x_k` (pseudo-GT, a reference, not ground truth), SIM3 alignment, cm

| variant | full | mean | W/L/T vs keyframe_5 |
|---|---:|---:|---:|
| consecutive pairs | 2.33 | 2.33 | 0/1/0 |
| keyframe, step 5 (default) | 1.67 | 1.67 | reference |
| keyframe, step 3 (sensitivity) | 1.96 | 1.96 | 0/1/0 |
| keyframe, step 10 (sensitivity) | 1.70 | 1.70 | 0/1/0 |

### ATE vs `mapanything_k` (pseudo-GT, a reference, not ground truth), SIM3 alignment, cm

| variant | full | mean | W/L/T vs keyframe_5 |
|---|---:|---:|---:|
| consecutive pairs | 14.44 | 14.44 | 0/1/0 |
| keyframe, step 5 (default) | 12.10 | 12.10 | reference |
| keyframe, step 3 (sensitivity) | 13.24 | 13.24 | 0/1/0 |
| keyframe, step 10 (sensitivity) | 12.37 | 12.37 | 0/1/0 |

### ATE vs `mapanything_kd` (pseudo-GT, a reference, not ground truth), SIM3 alignment, cm

| variant | full | mean | W/L/T vs keyframe_5 |
|---|---:|---:|---:|
| consecutive pairs | 3.95 | 3.95 | 0/1/0 |
| keyframe, step 5 (default) | 3.47 | 3.47 | reference |
| keyframe, step 3 (sensitivity) | 3.69 | 3.69 | 0/1/0 |
| keyframe, step 10 (sensitivity) | 3.57 | 3.57 | 0/1/0 |

### ATE vs `vggt` (pseudo-GT, a reference, not ground truth), SIM3 alignment, cm

| variant | full | mean | W/L/T vs keyframe_5 |
|---|---:|---:|---:|
| consecutive pairs | 2.32 | 2.32 | 0/1/0 |
| keyframe, step 5 (default) | 1.68 | 1.68 | reference |
| keyframe, step 3 (sensitivity) | 1.96 | 1.96 | 0/1/0 |
| keyframe, step 10 (sensitivity) | 1.71 | 1.71 | 0/1/0 |

### ATE vs `arkit` (the phone's own odometry, a reference, not ground truth), SE3 alignment, cm

| variant | full | mean | W/L/T vs keyframe_5 |
|---|---:|---:|---:|
| consecutive pairs | 2.29 | 2.29 | 0/1/0 |
| keyframe, step 5 (default) | 1.69 | 1.69 | reference |
| keyframe, step 3 (sensitivity) | 1.97 | 1.97 | 0/1/0 |
| keyframe, step 10 (sensitivity) | 1.73 | 1.73 | 0/1/0 |

### ATE vs `arkit` (the phone's own odometry, a reference, not ground truth), SIM3 alignment, cm

| variant | full | mean | W/L/T vs keyframe_5 |
|---|---:|---:|---:|
| consecutive pairs | 2.25 | 2.25 | 0/1/0 |
| keyframe, step 5 (default) | 1.65 | 1.65 | reference |
| keyframe, step 3 (sensitivity) | 1.92 | 1.92 | 0/1/0 |
| keyframe, step 10 (sensitivity) | 1.65 | 1.65 | 0/0/1 |

### RPE translation over one reference step (about 10 frames), cm, vs the primary pseudo-GT (Sim3-aligned)

| variant | full | mean |
|---|---:|---:|
| consecutive pairs | 0.45 | 0.45 |
| keyframe, step 5 (default) | 0.39 | 0.39 |
| keyframe, step 3 (sensitivity) | 0.40 | 0.40 |
| keyframe, step 10 (sensitivity) | 0.35 | 0.35 |

### RPE rotation over one reference step, deg, vs the primary pseudo-GT (Sim3-aligned)

| variant | full | mean |
|---|---:|---:|
| consecutive pairs | 0.510 | 0.510 |
| keyframe, step 5 (default) | 0.459 | 0.459 |
| keyframe, step 3 (sensitivity) | 0.480 | 0.480 |
| keyframe, step 10 (sensitivity) | 0.445 | 0.445 |

### RPE translation over about 1 s, cm, vs the primary pseudo-GT (Sim3-aligned)

| variant | full | mean |
|---|---:|---:|
| consecutive pairs | 0.98 | 0.98 |
| keyframe, step 5 (default) | 0.72 | 0.72 |
| keyframe, step 3 (sensitivity) | 0.79 | 0.79 |
| keyframe, step 10 (sensitivity) | 0.65 | 0.65 |

### RPE rotation over about 1 s, deg, vs the primary pseudo-GT (Sim3-aligned)

| variant | full | mean |
|---|---:|---:|
| consecutive pairs | 1.101 | 1.101 |
| keyframe, step 5 (default) | 0.903 | 0.903 |
| keyframe, step 3 (sensitivity) | 0.974 | 0.974 |
| keyframe, step 10 (sensitivity) | 0.873 | 0.873 |

### Drift vs `pi3x_k` (a reference, not ground truth; first-second alignment, scale from the whole-trajectory Sim3 fit): end-point drift, % of path length

| variant | full | mean | W/L/T vs keyframe_5 |
|---|---:|---:|---:|
| consecutive pairs | 4.96 | 4.96 | 0/1/0 |
| keyframe, step 5 (default) | 3.41 | 3.41 | reference |
| keyframe, step 3 (sensitivity) | 4.07 | 4.07 | 0/1/0 |
| keyframe, step 10 (sensitivity) | 3.38 | 3.38 | 1/0/0 |

### Drift vs `pi3x_k` (a reference, not ground truth; first-second alignment, scale from the whole-trajectory Sim3 fit): end-point translation drift, cm

| variant | full | mean | W/L/T vs keyframe_5 |
|---|---:|---:|---:|
| consecutive pairs | 8.58 | 8.58 | 0/1/0 |
| keyframe, step 5 (default) | 5.89 | 5.89 | reference |
| keyframe, step 3 (sensitivity) | 7.04 | 7.04 | 0/1/0 |
| keyframe, step 10 (sensitivity) | 5.84 | 5.84 | 1/0/0 |

### Drift vs `pi3x_k` (a reference, not ground truth; first-second alignment, scale from the whole-trajectory Sim3 fit): end-point rotation drift, deg

| variant | full | mean | W/L/T vs keyframe_5 |
|---|---:|---:|---:|
| consecutive pairs | 10.15 | 10.15 | 0/1/0 |
| keyframe, step 5 (default) | 6.91 | 6.91 | reference |
| keyframe, step 3 (sensitivity) | 8.07 | 8.07 | 0/1/0 |
| keyframe, step 10 (sensitivity) | 5.83 | 5.83 | 1/0/0 |

### Drift vs `arkit` (a reference, not ground truth; first-second alignment, SE3, scale 1): end-point drift, % of path length

| variant | full | mean | W/L/T vs keyframe_5 |
|---|---:|---:|---:|
| consecutive pairs | 4.71 | 4.71 | 0/1/0 |
| keyframe, step 5 (default) | 3.27 | 3.27 | reference |
| keyframe, step 3 (sensitivity) | 3.87 | 3.87 | 0/1/0 |
| keyframe, step 10 (sensitivity) | 3.22 | 3.22 | 1/0/0 |

### Drift vs `arkit` (a reference, not ground truth; first-second alignment, SE3, scale 1): end-point translation drift, cm

| variant | full | mean | W/L/T vs keyframe_5 |
|---|---:|---:|---:|
| consecutive pairs | 8.59 | 8.59 | 0/1/0 |
| keyframe, step 5 (default) | 5.98 | 5.98 | reference |
| keyframe, step 3 (sensitivity) | 7.07 | 7.07 | 0/1/0 |
| keyframe, step 10 (sensitivity) | 5.88 | 5.88 | 1/0/0 |

### Drift vs `arkit` (a reference, not ground truth; first-second alignment, SE3, scale 1): end-point rotation drift, deg

| variant | full | mean | W/L/T vs keyframe_5 |
|---|---:|---:|---:|
| consecutive pairs | 10.25 | 10.25 | 0/1/0 |
| keyframe, step 5 (default) | 7.03 | 7.03 | reference |
| keyframe, step 3 (sensitivity) | 8.21 | 8.21 | 0/1/0 |
| keyframe, step 10 (sensitivity) | 5.91 | 5.91 | 1/0/0 |

### Pairs

| segment | variant | failed pairs | median points / pair | median inlier ratio | RPE 1 frame vs ARKit cm | RPE 1 s vs ARKit cm |
|---|---|---:|---:|---:|---:|---:|
| full | consecutive pairs | 0 | 567 | 0.997 | 0.142 | 0.92 |
| full | keyframe, step 5 (default) | 0 | 564 | 0.992 | 0.141 | 0.69 |
| full | keyframe, step 3 (sensitivity) | 0 | 564 | 0.995 | 0.144 | 0.76 |
| full | keyframe, step 10 (sensitivity) | 0 | 544 | 0.987 | 0.142 | 0.63 |
