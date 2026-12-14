# How to chain poses: cap03_tabletop2

Design question (c): how to chain poses, and drift. Written by `scripts/exp_chaining.py`.

Consecutive-pair chaining against keyframe chaining (step 5, the default). The rows marked "sensitivity" vary the keyframe step to show how much the answer depends on it; they are not a tuning sweep and the default is not changed by them. Filters and solver: defaults. Drift: the estimate is aligned to the reference on the first second only; the error at the last frame is given in cm, in degrees and as a percentage of the reference path length.

**The references are not ground truth.** `pi3x_k`, `vggt`, `mapanything_*` are camera poses predicted by 3D models on about every 10th frame (pseudo ground truth, compared after Sim3 alignment; `pi3x_k` is the primary one). `arkit` is the phone's own visual-inertial odometry (compared after SE3 and after Sim3 alignment). Errors are RMSE; lower is better. With this few segments the tables show per-segment values and wins/losses only; no significance is claimed.

![chaining](chaining.png)

Figure: translation error over time after aligning each trajectory to the reference on the first second only. Solid lines: the two chaining modes compared; dashed: keyframe-step sensitivity. The pseudo-GT has a pose about every 10th frame, ARKit every frame. Neither is ground truth.

### ATE vs `pi3x_k` (pseudo-GT, a reference, not ground truth), SIM3 alignment, cm

| variant | full | mean | W/L/T vs keyframe_5 |
|---|---:|---:|---:|
| consecutive pairs | 4.65 | 4.65 | 0/1/0 |
| keyframe, step 5 (default) | 4.43 | 4.43 | reference |
| keyframe, step 3 (sensitivity) | 4.45 | 4.45 | 0/1/0 |
| keyframe, step 10 (sensitivity) | 4.55 | 4.55 | 0/1/0 |

### ATE vs `mapanything_k` (pseudo-GT, a reference, not ground truth), SIM3 alignment, cm

| variant | full | mean | W/L/T vs keyframe_5 |
|---|---:|---:|---:|
| consecutive pairs | 35.23 | 35.23 | 0/1/0 |
| keyframe, step 5 (default) | 33.77 | 33.77 | reference |
| keyframe, step 3 (sensitivity) | 33.84 | 33.84 | 0/1/0 |
| keyframe, step 10 (sensitivity) | 34.24 | 34.24 | 0/1/0 |

### ATE vs `mapanything_kd` (pseudo-GT, a reference, not ground truth), SIM3 alignment, cm

| variant | full | mean | W/L/T vs keyframe_5 |
|---|---:|---:|---:|
| consecutive pairs | 6.66 | 6.66 | 0/1/0 |
| keyframe, step 5 (default) | 6.49 | 6.49 | reference |
| keyframe, step 3 (sensitivity) | 6.48 | 6.48 | 1/0/0 |
| keyframe, step 10 (sensitivity) | 6.57 | 6.57 | 0/1/0 |

### ATE vs `vggt` (pseudo-GT, a reference, not ground truth), SIM3 alignment, cm

| variant | full | mean | W/L/T vs keyframe_5 |
|---|---:|---:|---:|
| consecutive pairs | 4.61 | 4.61 | 0/1/0 |
| keyframe, step 5 (default) | 4.40 | 4.40 | reference |
| keyframe, step 3 (sensitivity) | 4.41 | 4.41 | 0/1/0 |
| keyframe, step 10 (sensitivity) | 4.53 | 4.53 | 0/1/0 |

### ATE vs `arkit` (the phone's own odometry, a reference, not ground truth), SE3 alignment, cm

| variant | full | mean | W/L/T vs keyframe_5 |
|---|---:|---:|---:|
| consecutive pairs | 5.76 | 5.76 | 0/1/0 |
| keyframe, step 5 (default) | 5.40 | 5.40 | reference |
| keyframe, step 3 (sensitivity) | 5.40 | 5.40 | 0/0/1 |
| keyframe, step 10 (sensitivity) | 5.23 | 5.23 | 1/0/0 |

### ATE vs `arkit` (the phone's own odometry, a reference, not ground truth), SIM3 alignment, cm

| variant | full | mean | W/L/T vs keyframe_5 |
|---|---:|---:|---:|
| consecutive pairs | 4.51 | 4.51 | 0/1/0 |
| keyframe, step 5 (default) | 4.31 | 4.31 | reference |
| keyframe, step 3 (sensitivity) | 4.32 | 4.32 | 0/1/0 |
| keyframe, step 10 (sensitivity) | 4.43 | 4.43 | 0/1/0 |

### RPE translation over one reference step (about 10 frames), cm, vs the primary pseudo-GT (Sim3-aligned)

| variant | full | mean |
|---|---:|---:|
| consecutive pairs | 0.63 | 0.63 |
| keyframe, step 5 (default) | 0.61 | 0.61 |
| keyframe, step 3 (sensitivity) | 0.62 | 0.62 |
| keyframe, step 10 (sensitivity) | 0.63 | 0.63 |

### RPE rotation over one reference step, deg, vs the primary pseudo-GT (Sim3-aligned)

| variant | full | mean |
|---|---:|---:|
| consecutive pairs | 1.858 | 1.858 |
| keyframe, step 5 (default) | 1.728 | 1.728 |
| keyframe, step 3 (sensitivity) | 1.762 | 1.762 |
| keyframe, step 10 (sensitivity) | 1.728 | 1.728 |

### RPE translation over about 1 s, cm, vs the primary pseudo-GT (Sim3-aligned)

| variant | full | mean |
|---|---:|---:|
| consecutive pairs | 1.54 | 1.54 |
| keyframe, step 5 (default) | 1.54 | 1.54 |
| keyframe, step 3 (sensitivity) | 1.51 | 1.51 |
| keyframe, step 10 (sensitivity) | 1.53 | 1.53 |

### RPE rotation over about 1 s, deg, vs the primary pseudo-GT (Sim3-aligned)

| variant | full | mean |
|---|---:|---:|
| consecutive pairs | 4.581 | 4.581 |
| keyframe, step 5 (default) | 4.416 | 4.416 |
| keyframe, step 3 (sensitivity) | 4.417 | 4.417 |
| keyframe, step 10 (sensitivity) | 3.968 | 3.968 |

### Drift vs `pi3x_k` (a reference, not ground truth; first-second alignment, scale from the whole-trajectory Sim3 fit): end-point drift, % of path length

| variant | full | mean | W/L/T vs keyframe_5 |
|---|---:|---:|---:|
| consecutive pairs | 8.82 | 8.82 | 0/1/0 |
| keyframe, step 5 (default) | 8.40 | 8.40 | reference |
| keyframe, step 3 (sensitivity) | 8.51 | 8.51 | 0/1/0 |
| keyframe, step 10 (sensitivity) | 8.41 | 8.41 | 0/1/0 |

### Drift vs `pi3x_k` (a reference, not ground truth; first-second alignment, scale from the whole-trajectory Sim3 fit): end-point translation drift, cm

| variant | full | mean | W/L/T vs keyframe_5 |
|---|---:|---:|---:|
| consecutive pairs | 10.78 | 10.78 | 0/1/0 |
| keyframe, step 5 (default) | 10.27 | 10.27 | reference |
| keyframe, step 3 (sensitivity) | 10.40 | 10.40 | 0/1/0 |
| keyframe, step 10 (sensitivity) | 10.28 | 10.28 | 0/1/0 |

### Drift vs `pi3x_k` (a reference, not ground truth; first-second alignment, scale from the whole-trajectory Sim3 fit): end-point rotation drift, deg

| variant | full | mean | W/L/T vs keyframe_5 |
|---|---:|---:|---:|
| consecutive pairs | 50.43 | 50.43 | 0/1/0 |
| keyframe, step 5 (default) | 49.64 | 49.64 | reference |
| keyframe, step 3 (sensitivity) | 47.76 | 47.76 | 1/0/0 |
| keyframe, step 10 (sensitivity) | 48.69 | 48.69 | 1/0/0 |

### Drift vs `arkit` (a reference, not ground truth; first-second alignment, SE3, scale 1): end-point drift, % of path length

| variant | full | mean | W/L/T vs keyframe_5 |
|---|---:|---:|---:|
| consecutive pairs | 10.79 | 10.79 | 0/1/0 |
| keyframe, step 5 (default) | 10.39 | 10.39 | reference |
| keyframe, step 3 (sensitivity) | 10.33 | 10.33 | 1/0/0 |
| keyframe, step 10 (sensitivity) | 10.24 | 10.24 | 1/0/0 |

### Drift vs `arkit` (a reference, not ground truth; first-second alignment, SE3, scale 1): end-point translation drift, cm

| variant | full | mean | W/L/T vs keyframe_5 |
|---|---:|---:|---:|
| consecutive pairs | 14.14 | 14.14 | 0/1/0 |
| keyframe, step 5 (default) | 13.61 | 13.61 | reference |
| keyframe, step 3 (sensitivity) | 13.54 | 13.54 | 1/0/0 |
| keyframe, step 10 (sensitivity) | 13.42 | 13.42 | 1/0/0 |

### Drift vs `arkit` (a reference, not ground truth; first-second alignment, SE3, scale 1): end-point rotation drift, deg

| variant | full | mean | W/L/T vs keyframe_5 |
|---|---:|---:|---:|
| consecutive pairs | 50.27 | 50.27 | 0/1/0 |
| keyframe, step 5 (default) | 49.50 | 49.50 | reference |
| keyframe, step 3 (sensitivity) | 47.61 | 47.61 | 1/0/0 |
| keyframe, step 10 (sensitivity) | 48.58 | 48.58 | 1/0/0 |

### Pairs

| segment | variant | failed pairs | median points / pair | median inlier ratio | RPE 1 frame vs ARKit cm | RPE 1 s vs ARKit cm |
|---|---|---:|---:|---:|---:|---:|
| full | consecutive pairs | 0 | 473 | 0.998 | 0.145 | 1.04 |
| full | keyframe, step 5 (default) | 0 | 464 | 0.991 | 0.170 | 1.12 |
| full | keyframe, step 3 (sensitivity) | 0 | 470 | 0.994 | 0.152 | 1.05 |
| full | keyframe, step 10 (sensitivity) | 1 | 458 | 0.985 | 0.241 | 1.13 |
