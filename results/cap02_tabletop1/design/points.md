# Which points to use: cap02_tabletop1

Design question (a): which points to use. Written by `scripts/exp_points.py`.

Ladder F0..F5 adds one filter at a time (F4 is the default pipeline setting); the leave-one-out rows remove one filter from the default set; the add-on row adds the raw tracker-confidence filter. Each filter set is run with the default solver (RANSAC-Kabsch with inlier re-fit) and with plain Kabsch. Chaining: keyframe, step 5. "kept %" is the share of the "all tracked" observations (started, inside the image, valid depth) that the filter set lets through.

**The references are not ground truth.** `pi3x_k`, `vggt`, `mapanything_*` are camera poses predicted by 3D models on about every 10th frame (pseudo ground truth, compared after Sim3 alignment; `pi3x_k` is the primary one). `arkit` is the phone's own visual-inertial odometry (compared after SE3 and after Sim3 alignment). Errors are RMSE; lower is better. With this few segments the tables show per-segment values and wins/losses only; no significance is claimed.

![points](points.png)

Figure: ATE vs primary pseudo-GT, Sim3 (cm) along the filter ladder for the two solvers (same log axis in both panels), and the share of observations each step keeps. The reference is not ground truth.

### ATE vs `pi3x_k` (pseudo-GT, a reference, not ground truth), SIM3 alignment, cm

| variant | full | mean | W/L/T vs F4_edge_guard__ransac |
|---|---:|---:|---:|
| F0 all tracked points, RANSAC+refit | 10.50 | 10.50 | 0/1/0 |
| F1 +visibility/confidence flag, RANSAC+refit | 5.86 | 5.86 | 0/1/0 |
| F2 +depth range, RANSAC+refit | 5.86 | 5.86 | 0/1/0 |
| F3 +LiDAR confidence, RANSAC+refit | 5.67 | 5.67 | 0/1/0 |
| F4 +edge guard (default), RANSAC+refit | 5.60 | 5.60 | reference |
| F5 +edge band 10 cm, RANSAC+refit | 5.62 | 5.62 | 0/1/0 |
| default without visibility, RANSAC+refit | 10.58 | 10.58 | 0/1/0 |
| default without depth range, RANSAC+refit | 5.60 | 5.60 | 0/0/1 |
| default without LiDAR confidence, RANSAC+refit | 5.70 | 5.70 | 0/1/0 |
| default without edge guard, RANSAC+refit | 5.67 | 5.67 | 0/1/0 |
| default +raw confidence > 0.6, RANSAC+refit | 5.60 | 5.60 | 0/0/1 |
| F0 all tracked points, plain Kabsch | 10.10 | 10.10 | 0/1/0 |
| F1 +visibility/confidence flag, plain Kabsch | 3.83 | 3.83 | 1/0/0 |
| F2 +depth range, plain Kabsch | 3.83 | 3.83 | 1/0/0 |
| F3 +LiDAR confidence, plain Kabsch | 4.51 | 4.51 | 1/0/0 |
| F4 +edge guard (default), plain Kabsch | 4.56 | 4.56 | 1/0/0 |
| F5 +edge band 10 cm, plain Kabsch | 4.63 | 4.63 | 1/0/0 |
| default without visibility, plain Kabsch | 11.74 | 11.74 | 0/1/0 |
| default without depth range, plain Kabsch | 4.56 | 4.56 | 1/0/0 |
| default without LiDAR confidence, plain Kabsch | 3.82 | 3.82 | 1/0/0 |
| default without edge guard, plain Kabsch | 4.51 | 4.51 | 1/0/0 |
| default +raw confidence > 0.6, plain Kabsch | 4.56 | 4.56 | 1/0/0 |

### ATE vs `mapanything_k` (pseudo-GT, a reference, not ground truth), SIM3 alignment, cm

| variant | full | mean | W/L/T vs F4_edge_guard__ransac |
|---|---:|---:|---:|
| F0 all tracked points, RANSAC+refit | 83.17 | 83.17 | 0/1/0 |
| F1 +visibility/confidence flag, RANSAC+refit | 64.58 | 64.58 | 0/1/0 |
| F2 +depth range, RANSAC+refit | 64.58 | 64.58 | 0/1/0 |
| F3 +LiDAR confidence, RANSAC+refit | 63.68 | 63.68 | 0/1/0 |
| F4 +edge guard (default), RANSAC+refit | 63.44 | 63.44 | reference |
| F5 +edge band 10 cm, RANSAC+refit | 63.47 | 63.47 | 0/1/0 |
| default without visibility, RANSAC+refit | 83.60 | 83.60 | 0/1/0 |
| default without depth range, RANSAC+refit | 63.44 | 63.44 | 0/0/1 |
| default without LiDAR confidence, RANSAC+refit | 64.33 | 64.33 | 0/1/0 |
| default without edge guard, RANSAC+refit | 63.68 | 63.68 | 0/1/0 |
| default +raw confidence > 0.6, RANSAC+refit | 63.44 | 63.44 | 0/0/1 |
| F0 all tracked points, plain Kabsch | 82.23 | 82.23 | 0/1/0 |
| F1 +visibility/confidence flag, plain Kabsch | 59.31 | 59.31 | 1/0/0 |
| F2 +depth range, plain Kabsch | 59.31 | 59.31 | 1/0/0 |
| F3 +LiDAR confidence, plain Kabsch | 60.67 | 60.67 | 1/0/0 |
| F4 +edge guard (default), plain Kabsch | 60.71 | 60.71 | 1/0/0 |
| F5 +edge band 10 cm, plain Kabsch | 60.77 | 60.77 | 1/0/0 |
| default without visibility, plain Kabsch | 88.83 | 88.83 | 0/1/0 |
| default without depth range, plain Kabsch | 60.71 | 60.71 | 1/0/0 |
| default without LiDAR confidence, plain Kabsch | 58.94 | 58.94 | 1/0/0 |
| default without edge guard, plain Kabsch | 60.67 | 60.67 | 1/0/0 |
| default +raw confidence > 0.6, plain Kabsch | 60.71 | 60.71 | 1/0/0 |

### ATE vs `mapanything_kd` (pseudo-GT, a reference, not ground truth), SIM3 alignment, cm

| variant | full | mean | W/L/T vs F4_edge_guard__ransac |
|---|---:|---:|---:|
| F0 all tracked points, RANSAC+refit | 3.88 | 3.88 | 0/1/0 |
| F1 +visibility/confidence flag, RANSAC+refit | 3.19 | 3.19 | 0/1/0 |
| F2 +depth range, RANSAC+refit | 3.19 | 3.19 | 0/1/0 |
| F3 +LiDAR confidence, RANSAC+refit | 3.16 | 3.16 | 1/0/0 |
| F4 +edge guard (default), RANSAC+refit | 3.17 | 3.17 | reference |
| F5 +edge band 10 cm, RANSAC+refit | 3.16 | 3.16 | 1/0/0 |
| default without visibility, RANSAC+refit | 3.87 | 3.87 | 0/1/0 |
| default without depth range, RANSAC+refit | 3.17 | 3.17 | 0/0/1 |
| default without LiDAR confidence, RANSAC+refit | 3.19 | 3.19 | 0/1/0 |
| default without edge guard, RANSAC+refit | 3.16 | 3.16 | 1/0/0 |
| default +raw confidence > 0.6, RANSAC+refit | 3.17 | 3.17 | 0/0/1 |
| F0 all tracked points, plain Kabsch | 3.71 | 3.71 | 0/1/0 |
| F1 +visibility/confidence flag, plain Kabsch | 3.11 | 3.11 | 1/0/0 |
| F2 +depth range, plain Kabsch | 3.11 | 3.11 | 1/0/0 |
| F3 +LiDAR confidence, plain Kabsch | 3.11 | 3.11 | 1/0/0 |
| F4 +edge guard (default), plain Kabsch | 3.11 | 3.11 | 1/0/0 |
| F5 +edge band 10 cm, plain Kabsch | 3.11 | 3.11 | 1/0/0 |
| default without visibility, plain Kabsch | 3.98 | 3.98 | 0/1/0 |
| default without depth range, plain Kabsch | 3.11 | 3.11 | 1/0/0 |
| default without LiDAR confidence, plain Kabsch | 3.10 | 3.10 | 1/0/0 |
| default without edge guard, plain Kabsch | 3.11 | 3.11 | 1/0/0 |
| default +raw confidence > 0.6, plain Kabsch | 3.11 | 3.11 | 1/0/0 |

### ATE vs `vggt` (pseudo-GT, a reference, not ground truth), SIM3 alignment, cm

| variant | full | mean | W/L/T vs F4_edge_guard__ransac |
|---|---:|---:|---:|
| F0 all tracked points, RANSAC+refit | 10.50 | 10.50 | 0/1/0 |
| F1 +visibility/confidence flag, RANSAC+refit | 5.79 | 5.79 | 0/1/0 |
| F2 +depth range, RANSAC+refit | 5.79 | 5.79 | 0/1/0 |
| F3 +LiDAR confidence, RANSAC+refit | 5.58 | 5.58 | 0/1/0 |
| F4 +edge guard (default), RANSAC+refit | 5.51 | 5.51 | reference |
| F5 +edge band 10 cm, RANSAC+refit | 5.54 | 5.54 | 0/1/0 |
| default without visibility, RANSAC+refit | 10.59 | 10.59 | 0/1/0 |
| default without depth range, RANSAC+refit | 5.51 | 5.51 | 0/0/1 |
| default without LiDAR confidence, RANSAC+refit | 5.63 | 5.63 | 0/1/0 |
| default without edge guard, RANSAC+refit | 5.58 | 5.58 | 0/1/0 |
| default +raw confidence > 0.6, RANSAC+refit | 5.51 | 5.51 | 0/0/1 |
| F0 all tracked points, plain Kabsch | 10.13 | 10.13 | 0/1/0 |
| F1 +visibility/confidence flag, plain Kabsch | 3.78 | 3.78 | 1/0/0 |
| F2 +depth range, plain Kabsch | 3.78 | 3.78 | 1/0/0 |
| F3 +LiDAR confidence, plain Kabsch | 4.45 | 4.45 | 1/0/0 |
| F4 +edge guard (default), plain Kabsch | 4.50 | 4.50 | 1/0/0 |
| F5 +edge band 10 cm, plain Kabsch | 4.56 | 4.56 | 1/0/0 |
| default without visibility, plain Kabsch | 11.73 | 11.73 | 0/1/0 |
| default without depth range, plain Kabsch | 4.50 | 4.50 | 1/0/0 |
| default without LiDAR confidence, plain Kabsch | 3.77 | 3.77 | 1/0/0 |
| default without edge guard, plain Kabsch | 4.45 | 4.45 | 1/0/0 |
| default +raw confidence > 0.6, plain Kabsch | 4.50 | 4.50 | 1/0/0 |

### ATE vs `arkit` (the phone's own odometry, a reference, not ground truth), SE3 alignment, cm

| variant | full | mean | W/L/T vs F4_edge_guard__ransac |
|---|---:|---:|---:|
| F0 all tracked points, RANSAC+refit | 11.90 | 11.90 | 0/1/0 |
| F1 +visibility/confidence flag, RANSAC+refit | 8.79 | 8.79 | 0/1/0 |
| F2 +depth range, RANSAC+refit | 8.79 | 8.79 | 0/1/0 |
| F3 +LiDAR confidence, RANSAC+refit | 7.31 | 7.31 | 0/1/0 |
| F4 +edge guard (default), RANSAC+refit | 7.26 | 7.26 | reference |
| F5 +edge band 10 cm, RANSAC+refit | 7.27 | 7.27 | 0/1/0 |
| default without visibility, RANSAC+refit | 11.87 | 11.87 | 0/1/0 |
| default without depth range, RANSAC+refit | 7.26 | 7.26 | 0/0/1 |
| default without LiDAR confidence, RANSAC+refit | 8.44 | 8.44 | 0/1/0 |
| default without edge guard, RANSAC+refit | 7.31 | 7.31 | 0/1/0 |
| default +raw confidence > 0.6, RANSAC+refit | 7.26 | 7.26 | 0/0/1 |
| F0 all tracked points, plain Kabsch | 9.94 | 9.94 | 0/1/0 |
| F1 +visibility/confidence flag, plain Kabsch | 6.46 | 6.46 | 1/0/0 |
| F2 +depth range, plain Kabsch | 6.46 | 6.46 | 1/0/0 |
| F3 +LiDAR confidence, plain Kabsch | 5.96 | 5.96 | 1/0/0 |
| F4 +edge guard (default), plain Kabsch | 6.00 | 6.00 | 1/0/0 |
| F5 +edge band 10 cm, plain Kabsch | 6.08 | 6.08 | 1/0/0 |
| default without visibility, plain Kabsch | 12.81 | 12.81 | 0/1/0 |
| default without depth range, plain Kabsch | 6.00 | 6.00 | 1/0/0 |
| default without LiDAR confidence, plain Kabsch | 6.27 | 6.27 | 1/0/0 |
| default without edge guard, plain Kabsch | 5.96 | 5.96 | 1/0/0 |
| default +raw confidence > 0.6, plain Kabsch | 6.00 | 6.00 | 1/0/0 |

### ATE vs `arkit` (the phone's own odometry, a reference, not ground truth), SIM3 alignment, cm

| variant | full | mean | W/L/T vs F4_edge_guard__ransac |
|---|---:|---:|---:|
| F0 all tracked points, RANSAC+refit | 10.37 | 10.37 | 0/1/0 |
| F1 +visibility/confidence flag, RANSAC+refit | 5.64 | 5.64 | 0/1/0 |
| F2 +depth range, RANSAC+refit | 5.64 | 5.64 | 0/1/0 |
| F3 +LiDAR confidence, RANSAC+refit | 5.44 | 5.44 | 0/1/0 |
| F4 +edge guard (default), RANSAC+refit | 5.37 | 5.37 | reference |
| F5 +edge band 10 cm, RANSAC+refit | 5.39 | 5.39 | 0/1/0 |
| default without visibility, RANSAC+refit | 10.46 | 10.46 | 0/1/0 |
| default without depth range, RANSAC+refit | 5.37 | 5.37 | 0/0/1 |
| default without LiDAR confidence, RANSAC+refit | 5.48 | 5.48 | 0/1/0 |
| default without edge guard, RANSAC+refit | 5.44 | 5.44 | 0/1/0 |
| default +raw confidence > 0.6, RANSAC+refit | 5.37 | 5.37 | 0/0/1 |
| F0 all tracked points, plain Kabsch | 9.90 | 9.90 | 0/1/0 |
| F1 +visibility/confidence flag, plain Kabsch | 3.63 | 3.63 | 1/0/0 |
| F2 +depth range, plain Kabsch | 3.63 | 3.63 | 1/0/0 |
| F3 +LiDAR confidence, plain Kabsch | 4.28 | 4.28 | 1/0/0 |
| F4 +edge guard (default), plain Kabsch | 4.33 | 4.33 | 1/0/0 |
| F5 +edge band 10 cm, plain Kabsch | 4.39 | 4.39 | 1/0/0 |
| default without visibility, plain Kabsch | 11.67 | 11.67 | 0/1/0 |
| default without depth range, plain Kabsch | 4.33 | 4.33 | 1/0/0 |
| default without LiDAR confidence, plain Kabsch | 3.61 | 3.61 | 1/0/0 |
| default without edge guard, plain Kabsch | 4.28 | 4.28 | 1/0/0 |
| default +raw confidence > 0.6, plain Kabsch | 4.33 | 4.33 | 1/0/0 |

### RPE translation over one reference step (about 10 frames), cm, vs the primary pseudo-GT (Sim3-aligned)

| variant | full | mean |
|---|---:|---:|
| F0 all tracked points, RANSAC+refit | 1.62 | 1.62 |
| F1 +visibility/confidence flag, RANSAC+refit | 0.99 | 0.99 |
| F2 +depth range, RANSAC+refit | 0.99 | 0.99 |
| F3 +LiDAR confidence, RANSAC+refit | 0.93 | 0.93 |
| F4 +edge guard (default), RANSAC+refit | 0.92 | 0.92 |
| F5 +edge band 10 cm, RANSAC+refit | 0.93 | 0.93 |
| default without visibility, RANSAC+refit | 1.64 | 1.64 |
| default without depth range, RANSAC+refit | 0.92 | 0.92 |
| default without LiDAR confidence, RANSAC+refit | 0.96 | 0.96 |
| default without edge guard, RANSAC+refit | 0.93 | 0.93 |
| default +raw confidence > 0.6, RANSAC+refit | 0.92 | 0.92 |
| F0 all tracked points, plain Kabsch | 3.81 | 3.81 |
| F1 +visibility/confidence flag, plain Kabsch | 1.03 | 1.03 |
| F2 +depth range, plain Kabsch | 1.03 | 1.03 |
| F3 +LiDAR confidence, plain Kabsch | 0.77 | 0.77 |
| F4 +edge guard (default), plain Kabsch | 0.78 | 0.78 |
| F5 +edge band 10 cm, plain Kabsch | 0.77 | 0.77 |
| default without visibility, plain Kabsch | 2.20 | 2.20 |
| default without depth range, plain Kabsch | 0.78 | 0.78 |
| default without LiDAR confidence, plain Kabsch | 1.03 | 1.03 |
| default without edge guard, plain Kabsch | 0.77 | 0.77 |
| default +raw confidence > 0.6, plain Kabsch | 0.78 | 0.78 |

### RPE rotation over one reference step, deg, vs the primary pseudo-GT (Sim3-aligned)

| variant | full | mean |
|---|---:|---:|
| F0 all tracked points, RANSAC+refit | 5.959 | 5.959 |
| F1 +visibility/confidence flag, RANSAC+refit | 2.857 | 2.857 |
| F2 +depth range, RANSAC+refit | 2.857 | 2.857 |
| F3 +LiDAR confidence, RANSAC+refit | 2.906 | 2.906 |
| F4 +edge guard (default), RANSAC+refit | 2.872 | 2.872 |
| F5 +edge band 10 cm, RANSAC+refit | 2.871 | 2.871 |
| default without visibility, RANSAC+refit | 6.079 | 6.079 |
| default without depth range, RANSAC+refit | 2.872 | 2.872 |
| default without LiDAR confidence, RANSAC+refit | 2.806 | 2.806 |
| default without edge guard, RANSAC+refit | 2.906 | 2.906 |
| default +raw confidence > 0.6, RANSAC+refit | 2.872 | 2.872 |
| F0 all tracked points, plain Kabsch | 10.018 | 10.018 |
| F1 +visibility/confidence flag, plain Kabsch | 2.626 | 2.626 |
| F2 +depth range, plain Kabsch | 2.626 | 2.626 |
| F3 +LiDAR confidence, plain Kabsch | 2.473 | 2.473 |
| F4 +edge guard (default), plain Kabsch | 2.455 | 2.455 |
| F5 +edge band 10 cm, plain Kabsch | 2.433 | 2.433 |
| default without visibility, plain Kabsch | 9.389 | 9.389 |
| default without depth range, plain Kabsch | 2.455 | 2.455 |
| default without LiDAR confidence, plain Kabsch | 2.603 | 2.603 |
| default without edge guard, plain Kabsch | 2.473 | 2.473 |
| default +raw confidence > 0.6, plain Kabsch | 2.455 | 2.455 |

### RPE translation over about 1 s, cm, vs the primary pseudo-GT (Sim3-aligned)

| variant | full | mean |
|---|---:|---:|
| F0 all tracked points, RANSAC+refit | 2.94 | 2.94 |
| F1 +visibility/confidence flag, RANSAC+refit | 1.63 | 1.63 |
| F2 +depth range, RANSAC+refit | 1.63 | 1.63 |
| F3 +LiDAR confidence, RANSAC+refit | 1.55 | 1.55 |
| F4 +edge guard (default), RANSAC+refit | 1.53 | 1.53 |
| F5 +edge band 10 cm, RANSAC+refit | 1.54 | 1.54 |
| default without visibility, RANSAC+refit | 2.96 | 2.96 |
| default without depth range, RANSAC+refit | 1.53 | 1.53 |
| default without LiDAR confidence, RANSAC+refit | 1.58 | 1.58 |
| default without edge guard, RANSAC+refit | 1.55 | 1.55 |
| default +raw confidence > 0.6, RANSAC+refit | 1.53 | 1.53 |
| F0 all tracked points, plain Kabsch | 4.87 | 4.87 |
| F1 +visibility/confidence flag, plain Kabsch | 1.37 | 1.37 |
| F2 +depth range, plain Kabsch | 1.37 | 1.37 |
| F3 +LiDAR confidence, plain Kabsch | 1.25 | 1.25 |
| F4 +edge guard (default), plain Kabsch | 1.26 | 1.26 |
| F5 +edge band 10 cm, plain Kabsch | 1.27 | 1.27 |
| default without visibility, plain Kabsch | 3.66 | 3.66 |
| default without depth range, plain Kabsch | 1.26 | 1.26 |
| default without LiDAR confidence, plain Kabsch | 1.35 | 1.35 |
| default without edge guard, plain Kabsch | 1.25 | 1.25 |
| default +raw confidence > 0.6, plain Kabsch | 1.26 | 1.26 |

### RPE rotation over about 1 s, deg, vs the primary pseudo-GT (Sim3-aligned)

| variant | full | mean |
|---|---:|---:|
| F0 all tracked points, RANSAC+refit | 11.540 | 11.540 |
| F1 +visibility/confidence flag, RANSAC+refit | 5.269 | 5.269 |
| F2 +depth range, RANSAC+refit | 5.269 | 5.269 |
| F3 +LiDAR confidence, RANSAC+refit | 5.254 | 5.254 |
| F4 +edge guard (default), RANSAC+refit | 5.162 | 5.162 |
| F5 +edge band 10 cm, RANSAC+refit | 5.154 | 5.154 |
| default without visibility, RANSAC+refit | 11.777 | 11.777 |
| default without depth range, RANSAC+refit | 5.162 | 5.162 |
| default without LiDAR confidence, RANSAC+refit | 5.182 | 5.182 |
| default without edge guard, RANSAC+refit | 5.254 | 5.254 |
| default +raw confidence > 0.6, RANSAC+refit | 5.162 | 5.162 |
| F0 all tracked points, plain Kabsch | 18.655 | 18.655 |
| F1 +visibility/confidence flag, plain Kabsch | 4.583 | 4.583 |
| F2 +depth range, plain Kabsch | 4.583 | 4.583 |
| F3 +LiDAR confidence, plain Kabsch | 4.573 | 4.573 |
| F4 +edge guard (default), plain Kabsch | 4.534 | 4.534 |
| F5 +edge band 10 cm, plain Kabsch | 4.522 | 4.522 |
| default without visibility, plain Kabsch | 17.027 | 17.027 |
| default without depth range, plain Kabsch | 4.534 | 4.534 |
| default without LiDAR confidence, plain Kabsch | 4.538 | 4.538 |
| default without edge guard, plain Kabsch | 4.573 | 4.573 |
| default +raw confidence > 0.6, plain Kabsch | 4.534 | 4.534 |

### Observations kept, points per pair and failures

The inlier ratio of plain Kabsch is 1 by definition (it uses every point).

| segment | variant | kept % | median points / pair | median inlier ratio | failed pairs | ATE primary pseudo-GT Sim3 cm | ATE ARKit SE3 cm |
|---|---|---:|---:|---:|---:|---:|---:|
| full | F0 all tracked points, RANSAC+refit | 100.0 | 2107 | 0.952 | 0 | 10.50 | 11.90 |
| full | F1 +visibility/confidence flag, RANSAC+refit | 48.6 | 973 | 0.973 | 0 | 5.86 | 8.79 |
| full | F2 +depth range, RANSAC+refit | 48.6 | 973 | 0.973 | 0 | 5.86 | 8.79 |
| full | F3 +LiDAR confidence, RANSAC+refit | 44.0 | 797 | 0.995 | 0 | 5.67 | 7.31 |
| full | F4 +edge guard (default), RANSAC+refit | 43.9 | 795 | 0.995 | 0 | 5.60 | 7.26 |
| full | F5 +edge band 10 cm, RANSAC+refit | 43.9 | 788 | 0.996 | 0 | 5.62 | 7.27 |
| full | default without visibility, RANSAC+refit | 90.5 | 1873 | 0.983 | 0 | 10.58 | 11.87 |
| full | default without depth range, RANSAC+refit | 43.9 | 795 | 0.995 | 0 | 5.60 | 7.26 |
| full | default without LiDAR confidence, RANSAC+refit | 48.3 | 960 | 0.980 | 0 | 5.70 | 8.44 |
| full | default without edge guard, RANSAC+refit | 44.0 | 797 | 0.995 | 0 | 5.67 | 7.31 |
| full | default +raw confidence > 0.6, RANSAC+refit | 43.9 | 795 | 0.995 | 0 | 5.60 | 7.26 |
| full | F0 all tracked points, plain Kabsch | 100.0 | 2107 | 1.000 | 0 | 10.10 | 9.94 |
| full | F1 +visibility/confidence flag, plain Kabsch | 48.6 | 973 | 1.000 | 0 | 3.83 | 6.46 |
| full | F2 +depth range, plain Kabsch | 48.6 | 973 | 1.000 | 0 | 3.83 | 6.46 |
| full | F3 +LiDAR confidence, plain Kabsch | 44.0 | 797 | 1.000 | 0 | 4.51 | 5.96 |
| full | F4 +edge guard (default), plain Kabsch | 43.9 | 795 | 1.000 | 0 | 4.56 | 6.00 |
| full | F5 +edge band 10 cm, plain Kabsch | 43.9 | 788 | 1.000 | 0 | 4.63 | 6.08 |
| full | default without visibility, plain Kabsch | 90.5 | 1873 | 1.000 | 0 | 11.74 | 12.81 |
| full | default without depth range, plain Kabsch | 43.9 | 795 | 1.000 | 0 | 4.56 | 6.00 |
| full | default without LiDAR confidence, plain Kabsch | 48.3 | 960 | 1.000 | 0 | 3.82 | 6.27 |
| full | default without edge guard, plain Kabsch | 44.0 | 797 | 1.000 | 0 | 4.51 | 5.96 |
| full | default +raw confidence > 0.6, plain Kabsch | 43.9 | 795 | 1.000 | 0 | 4.56 | 6.00 |
