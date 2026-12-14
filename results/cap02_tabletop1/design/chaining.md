# How to chain poses: cap02_tabletop1

Design question (c): how to chain poses, and drift. Written by `scripts/exp_chaining.py`.

Consecutive-pair chaining against keyframe chaining (step 5, the default). The rows marked "sensitivity" vary the keyframe step to show how much the answer depends on it; they are not a tuning sweep and the default is not changed by them. Filters and solver: defaults. Drift: the estimate is aligned to the reference on the first second only; the error at the last frame is given in cm, in degrees and as a percentage of the reference path length.

**The references are not ground truth.** `pi3x_k`, `vggt`, `mapanything_*` are camera poses predicted by 3D models on about every 10th frame (pseudo ground truth, compared after Sim3 alignment; `pi3x_k` is the primary one). `arkit` is the phone's own visual-inertial odometry (compared after SE3 and after Sim3 alignment). Errors are RMSE; lower is better. With this few segments the tables show per-segment values and wins/losses only; no significance is claimed.

![chaining](chaining.png)

Figure: translation error over time after aligning each trajectory to the reference on the first second only. Solid lines: the two chaining modes compared; dashed: keyframe-step sensitivity. The pseudo-GT has a pose about every 10th frame, ARKit every frame. Neither is ground truth.

### ATE vs `pi3x_k` (pseudo-GT, a reference, not ground truth), SIM3 alignment, cm

| variant | full | mean | W/L/T vs keyframe_5 |
|---|---:|---:|---:|
| consecutive pairs | 5.15 | 5.15 | 1/0/0 |
| keyframe, step 5 (default) | 5.60 | 5.60 | reference |
| keyframe, step 3 (sensitivity) | 5.71 | 5.71 | 0/1/0 |
| keyframe, step 10 (sensitivity) | 6.46 | 6.46 | 0/1/0 |

### ATE vs `mapanything_k` (pseudo-GT, a reference, not ground truth), SIM3 alignment, cm

| variant | full | mean | W/L/T vs keyframe_5 |
|---|---:|---:|---:|
| consecutive pairs | 61.61 | 61.61 | 1/0/0 |
| keyframe, step 5 (default) | 63.44 | 63.44 | reference |
| keyframe, step 3 (sensitivity) | 63.67 | 63.67 | 0/1/0 |
| keyframe, step 10 (sensitivity) | 66.49 | 66.49 | 0/1/0 |

### ATE vs `mapanything_kd` (pseudo-GT, a reference, not ground truth), SIM3 alignment, cm

| variant | full | mean | W/L/T vs keyframe_5 |
|---|---:|---:|---:|
| consecutive pairs | 3.09 | 3.09 | 1/0/0 |
| keyframe, step 5 (default) | 3.17 | 3.17 | reference |
| keyframe, step 3 (sensitivity) | 3.17 | 3.17 | 0/0/1 |
| keyframe, step 10 (sensitivity) | 3.18 | 3.18 | 0/1/0 |

### ATE vs `vggt` (pseudo-GT, a reference, not ground truth), SIM3 alignment, cm

| variant | full | mean | W/L/T vs keyframe_5 |
|---|---:|---:|---:|
| consecutive pairs | 5.08 | 5.08 | 1/0/0 |
| keyframe, step 5 (default) | 5.51 | 5.51 | reference |
| keyframe, step 3 (sensitivity) | 5.63 | 5.63 | 0/1/0 |
| keyframe, step 10 (sensitivity) | 6.36 | 6.36 | 0/1/0 |

### ATE vs `arkit` (the phone's own odometry, a reference, not ground truth), SE3 alignment, cm

| variant | full | mean | W/L/T vs keyframe_5 |
|---|---:|---:|---:|
| consecutive pairs | 6.79 | 6.79 | 1/0/0 |
| keyframe, step 5 (default) | 7.26 | 7.26 | reference |
| keyframe, step 3 (sensitivity) | 7.61 | 7.61 | 0/1/0 |
| keyframe, step 10 (sensitivity) | 8.15 | 8.15 | 0/1/0 |

### ATE vs `arkit` (the phone's own odometry, a reference, not ground truth), SIM3 alignment, cm

| variant | full | mean | W/L/T vs keyframe_5 |
|---|---:|---:|---:|
| consecutive pairs | 4.91 | 4.91 | 1/0/0 |
| keyframe, step 5 (default) | 5.37 | 5.37 | reference |
| keyframe, step 3 (sensitivity) | 5.47 | 5.47 | 0/1/0 |
| keyframe, step 10 (sensitivity) | 6.23 | 6.23 | 0/1/0 |

### RPE translation over one reference step (about 10 frames), cm, vs the primary pseudo-GT (Sim3-aligned)

| variant | full | mean |
|---|---:|---:|
| consecutive pairs | 0.85 | 0.85 |
| keyframe, step 5 (default) | 0.92 | 0.92 |
| keyframe, step 3 (sensitivity) | 0.96 | 0.96 |
| keyframe, step 10 (sensitivity) | 1.06 | 1.06 |

### RPE rotation over one reference step, deg, vs the primary pseudo-GT (Sim3-aligned)

| variant | full | mean |
|---|---:|---:|
| consecutive pairs | 2.469 | 2.469 |
| keyframe, step 5 (default) | 2.872 | 2.872 |
| keyframe, step 3 (sensitivity) | 2.843 | 2.843 |
| keyframe, step 10 (sensitivity) | 3.471 | 3.471 |

### RPE translation over about 1 s, cm, vs the primary pseudo-GT (Sim3-aligned)

| variant | full | mean |
|---|---:|---:|
| consecutive pairs | 1.39 | 1.39 |
| keyframe, step 5 (default) | 1.53 | 1.53 |
| keyframe, step 3 (sensitivity) | 1.58 | 1.58 |
| keyframe, step 10 (sensitivity) | 1.84 | 1.84 |

### RPE rotation over about 1 s, deg, vs the primary pseudo-GT (Sim3-aligned)

| variant | full | mean |
|---|---:|---:|
| consecutive pairs | 4.635 | 4.635 |
| keyframe, step 5 (default) | 5.162 | 5.162 |
| keyframe, step 3 (sensitivity) | 5.182 | 5.182 |
| keyframe, step 10 (sensitivity) | 6.494 | 6.494 |

### Drift vs `pi3x_k` (a reference, not ground truth; first-second alignment, scale from the whole-trajectory Sim3 fit): end-point drift, % of path length

| variant | full | mean | W/L/T vs keyframe_5 |
|---|---:|---:|---:|
| consecutive pairs | 15.60 | 15.60 | 1/0/0 |
| keyframe, step 5 (default) | 16.28 | 16.28 | reference |
| keyframe, step 3 (sensitivity) | 16.74 | 16.74 | 0/1/0 |
| keyframe, step 10 (sensitivity) | 18.05 | 18.05 | 0/1/0 |

### Drift vs `pi3x_k` (a reference, not ground truth; first-second alignment, scale from the whole-trajectory Sim3 fit): end-point translation drift, cm

| variant | full | mean | W/L/T vs keyframe_5 |
|---|---:|---:|---:|
| consecutive pairs | 17.57 | 17.57 | 1/0/0 |
| keyframe, step 5 (default) | 18.33 | 18.33 | reference |
| keyframe, step 3 (sensitivity) | 18.85 | 18.85 | 0/1/0 |
| keyframe, step 10 (sensitivity) | 20.33 | 20.33 | 0/1/0 |

### Drift vs `pi3x_k` (a reference, not ground truth; first-second alignment, scale from the whole-trajectory Sim3 fit): end-point rotation drift, deg

| variant | full | mean | W/L/T vs keyframe_5 |
|---|---:|---:|---:|
| consecutive pairs | 61.42 | 61.42 | 1/0/0 |
| keyframe, step 5 (default) | 65.29 | 65.29 | reference |
| keyframe, step 3 (sensitivity) | 65.60 | 65.60 | 0/1/0 |
| keyframe, step 10 (sensitivity) | 81.72 | 81.72 | 0/1/0 |

### Drift vs `arkit` (a reference, not ground truth; first-second alignment, SE3, scale 1): end-point drift, % of path length

| variant | full | mean | W/L/T vs keyframe_5 |
|---|---:|---:|---:|
| consecutive pairs | 18.53 | 18.53 | 1/0/0 |
| keyframe, step 5 (default) | 19.69 | 19.69 | reference |
| keyframe, step 3 (sensitivity) | 20.69 | 20.69 | 0/1/0 |
| keyframe, step 10 (sensitivity) | 22.59 | 22.59 | 0/1/0 |

### Drift vs `arkit` (a reference, not ground truth; first-second alignment, SE3, scale 1): end-point translation drift, cm

| variant | full | mean | W/L/T vs keyframe_5 |
|---|---:|---:|---:|
| consecutive pairs | 23.80 | 23.80 | 1/0/0 |
| keyframe, step 5 (default) | 25.30 | 25.30 | reference |
| keyframe, step 3 (sensitivity) | 26.58 | 26.58 | 0/1/0 |
| keyframe, step 10 (sensitivity) | 29.01 | 29.01 | 0/1/0 |

### Drift vs `arkit` (a reference, not ground truth; first-second alignment, SE3, scale 1): end-point rotation drift, deg

| variant | full | mean | W/L/T vs keyframe_5 |
|---|---:|---:|---:|
| consecutive pairs | 61.61 | 61.61 | 1/0/0 |
| keyframe, step 5 (default) | 65.45 | 65.45 | reference |
| keyframe, step 3 (sensitivity) | 65.76 | 65.76 | 0/1/0 |
| keyframe, step 10 (sensitivity) | 81.87 | 81.87 | 0/1/0 |

### Pairs

| segment | variant | failed pairs | median points / pair | median inlier ratio | RPE 1 frame vs ARKit cm | RPE 1 s vs ARKit cm |
|---|---|---:|---:|---:|---:|---:|
| full | consecutive pairs | 0 | 817 | 0.999 | 0.158 | 0.98 |
| full | keyframe, step 5 (default) | 0 | 795 | 0.995 | 0.178 | 1.21 |
| full | keyframe, step 3 (sensitivity) | 0 | 765 | 0.996 | 0.183 | 1.23 |
| full | keyframe, step 10 (sensitivity) | 0 | 778 | 0.993 | 0.205 | 1.55 |
