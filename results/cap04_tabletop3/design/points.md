# Which points to use: cap04_tabletop3

Design question (a): which points to use. Written by `scripts/exp_points.py`.

Ladder F0..F5 adds one filter at a time (F4 is the default pipeline setting); the leave-one-out rows remove one filter from the default set; the add-on row adds the raw tracker-confidence filter. Each filter set is run with the default solver (RANSAC-Kabsch with inlier re-fit) and with plain Kabsch. Chaining: keyframe, step 5. "kept %" is the share of the "all tracked" observations (started, inside the image, valid depth) that the filter set lets through.

**The references are not ground truth.** `pi3x_k`, `vggt`, `mapanything_*` are camera poses predicted by 3D models on about every 10th frame (pseudo ground truth, compared after Sim3 alignment; `pi3x_k` is the primary one). `arkit` is the phone's own visual-inertial odometry (compared after SE3 and after Sim3 alignment). Errors are RMSE; lower is better. With this few segments the tables show per-segment values and wins/losses only; no significance is claimed.

![points](points.png)

Figure: ATE vs primary pseudo-GT, Sim3 (cm) along the filter ladder for the two solvers (same log axis in both panels), and the share of observations each step keeps. The reference is not ground truth.

### ATE vs `pi3x_k` (pseudo-GT, a reference, not ground truth), SIM3 alignment, cm

| variant | full | mean | W/L/T vs F4_edge_guard__ransac |
|---|---:|---:|---:|
| F0 all tracked points, RANSAC+refit | 10.06 | 10.06 | 0/1/0 |
| F1 +visibility/confidence flag, RANSAC+refit | 1.38 | 1.38 | 1/0/0 |
| F2 +depth range, RANSAC+refit | 1.38 | 1.38 | 1/0/0 |
| F3 +LiDAR confidence, RANSAC+refit | 1.66 | 1.66 | 1/0/0 |
| F4 +edge guard (default), RANSAC+refit | 1.67 | 1.67 | reference |
| F5 +edge band 10 cm, RANSAC+refit | 1.72 | 1.72 | 0/1/0 |
| default without visibility, RANSAC+refit | 10.83 | 10.83 | 0/1/0 |
| default without depth range, RANSAC+refit | 1.67 | 1.67 | 0/0/1 |
| default without LiDAR confidence, RANSAC+refit | 1.40 | 1.40 | 1/0/0 |
| default without edge guard, RANSAC+refit | 1.66 | 1.66 | 1/0/0 |
| default +raw confidence > 0.6, RANSAC+refit | 1.67 | 1.67 | 0/0/1 |
| F0 all tracked points, plain Kabsch | 21.16 | 21.16 | 0/1/0 |
| F1 +visibility/confidence flag, plain Kabsch | 2.86 | 2.86 | 0/1/0 |
| F2 +depth range, plain Kabsch | 2.86 | 2.86 | 0/1/0 |
| F3 +LiDAR confidence, plain Kabsch | 2.27 | 2.27 | 0/1/0 |
| F4 +edge guard (default), plain Kabsch | 2.15 | 2.15 | 0/1/0 |
| F5 +edge band 10 cm, plain Kabsch | 2.16 | 2.16 | 0/1/0 |
| default without visibility, plain Kabsch | 21.94 | 21.94 | 0/1/0 |
| default without depth range, plain Kabsch | 2.15 | 2.15 | 0/1/0 |
| default without LiDAR confidence, plain Kabsch | 2.41 | 2.41 | 0/1/0 |
| default without edge guard, plain Kabsch | 2.27 | 2.27 | 0/1/0 |
| default +raw confidence > 0.6, plain Kabsch | 2.15 | 2.15 | 0/1/0 |

### ATE vs `mapanything_k` (pseudo-GT, a reference, not ground truth), SIM3 alignment, cm

| variant | full | mean | W/L/T vs F4_edge_guard__ransac |
|---|---:|---:|---:|
| F0 all tracked points, RANSAC+refit | 48.59 | 48.59 | 0/1/0 |
| F1 +visibility/confidence flag, RANSAC+refit | 11.07 | 11.07 | 1/0/0 |
| F2 +depth range, RANSAC+refit | 11.07 | 11.07 | 1/0/0 |
| F3 +LiDAR confidence, RANSAC+refit | 12.09 | 12.09 | 1/0/0 |
| F4 +edge guard (default), RANSAC+refit | 12.10 | 12.10 | reference |
| F5 +edge band 10 cm, RANSAC+refit | 12.24 | 12.24 | 0/1/0 |
| default without visibility, RANSAC+refit | 51.91 | 51.91 | 0/1/0 |
| default without depth range, RANSAC+refit | 12.10 | 12.10 | 0/0/1 |
| default without LiDAR confidence, RANSAC+refit | 11.11 | 11.11 | 1/0/0 |
| default without edge guard, RANSAC+refit | 12.09 | 12.09 | 1/0/0 |
| default +raw confidence > 0.6, RANSAC+refit | 12.10 | 12.10 | 0/0/1 |
| F0 all tracked points, plain Kabsch | 96.18 | 96.18 | 0/1/0 |
| F1 +visibility/confidence flag, plain Kabsch | 17.61 | 17.61 | 0/1/0 |
| F2 +depth range, plain Kabsch | 17.61 | 17.61 | 0/1/0 |
| F3 +LiDAR confidence, plain Kabsch | 14.38 | 14.38 | 0/1/0 |
| F4 +edge guard (default), plain Kabsch | 13.85 | 13.85 | 0/1/0 |
| F5 +edge band 10 cm, plain Kabsch | 13.88 | 13.88 | 0/1/0 |
| default without visibility, plain Kabsch | 99.46 | 99.46 | 0/1/0 |
| default without depth range, plain Kabsch | 13.85 | 13.85 | 0/1/0 |
| default without LiDAR confidence, plain Kabsch | 15.56 | 15.56 | 0/1/0 |
| default without edge guard, plain Kabsch | 14.38 | 14.38 | 0/1/0 |
| default +raw confidence > 0.6, plain Kabsch | 13.85 | 13.85 | 0/1/0 |

### ATE vs `mapanything_kd` (pseudo-GT, a reference, not ground truth), SIM3 alignment, cm

| variant | full | mean | W/L/T vs F4_edge_guard__ransac |
|---|---:|---:|---:|
| F0 all tracked points, RANSAC+refit | 11.81 | 11.81 | 0/1/0 |
| F1 +visibility/confidence flag, RANSAC+refit | 3.30 | 3.30 | 1/0/0 |
| F2 +depth range, RANSAC+refit | 3.30 | 3.30 | 1/0/0 |
| F3 +LiDAR confidence, RANSAC+refit | 3.48 | 3.48 | 0/1/0 |
| F4 +edge guard (default), RANSAC+refit | 3.47 | 3.47 | reference |
| F5 +edge band 10 cm, RANSAC+refit | 3.50 | 3.50 | 0/1/0 |
| default without visibility, RANSAC+refit | 12.57 | 12.57 | 0/1/0 |
| default without depth range, RANSAC+refit | 3.47 | 3.47 | 0/0/1 |
| default without LiDAR confidence, RANSAC+refit | 3.29 | 3.29 | 1/0/0 |
| default without edge guard, RANSAC+refit | 3.48 | 3.48 | 0/1/0 |
| default +raw confidence > 0.6, RANSAC+refit | 3.47 | 3.47 | 0/0/1 |
| F0 all tracked points, plain Kabsch | 23.18 | 23.18 | 0/1/0 |
| F1 +visibility/confidence flag, plain Kabsch | 4.53 | 4.53 | 0/1/0 |
| F2 +depth range, plain Kabsch | 4.53 | 4.53 | 0/1/0 |
| F3 +LiDAR confidence, plain Kabsch | 3.90 | 3.90 | 0/1/0 |
| F4 +edge guard (default), plain Kabsch | 3.79 | 3.79 | 0/1/0 |
| F5 +edge band 10 cm, plain Kabsch | 3.79 | 3.79 | 0/1/0 |
| default without visibility, plain Kabsch | 23.95 | 23.95 | 0/1/0 |
| default without depth range, plain Kabsch | 3.79 | 3.79 | 0/1/0 |
| default without LiDAR confidence, plain Kabsch | 4.08 | 4.08 | 0/1/0 |
| default without edge guard, plain Kabsch | 3.90 | 3.90 | 0/1/0 |
| default +raw confidence > 0.6, plain Kabsch | 3.79 | 3.79 | 0/1/0 |

### ATE vs `vggt` (pseudo-GT, a reference, not ground truth), SIM3 alignment, cm

| variant | full | mean | W/L/T vs F4_edge_guard__ransac |
|---|---:|---:|---:|
| F0 all tracked points, RANSAC+refit | 10.10 | 10.10 | 0/1/0 |
| F1 +visibility/confidence flag, RANSAC+refit | 1.41 | 1.41 | 1/0/0 |
| F2 +depth range, RANSAC+refit | 1.41 | 1.41 | 1/0/0 |
| F3 +LiDAR confidence, RANSAC+refit | 1.68 | 1.68 | 0/0/1 |
| F4 +edge guard (default), RANSAC+refit | 1.68 | 1.68 | reference |
| F5 +edge band 10 cm, RANSAC+refit | 1.74 | 1.74 | 0/1/0 |
| default without visibility, RANSAC+refit | 10.86 | 10.86 | 0/1/0 |
| default without depth range, RANSAC+refit | 1.68 | 1.68 | 0/0/1 |
| default without LiDAR confidence, RANSAC+refit | 1.42 | 1.42 | 1/0/0 |
| default without edge guard, RANSAC+refit | 1.68 | 1.68 | 0/0/1 |
| default +raw confidence > 0.6, RANSAC+refit | 1.68 | 1.68 | 0/0/1 |
| F0 all tracked points, plain Kabsch | 21.19 | 21.19 | 0/1/0 |
| F1 +visibility/confidence flag, plain Kabsch | 2.79 | 2.79 | 0/1/0 |
| F2 +depth range, plain Kabsch | 2.79 | 2.79 | 0/1/0 |
| F3 +LiDAR confidence, plain Kabsch | 2.24 | 2.24 | 0/1/0 |
| F4 +edge guard (default), plain Kabsch | 2.13 | 2.13 | 0/1/0 |
| F5 +edge band 10 cm, plain Kabsch | 2.15 | 2.15 | 0/1/0 |
| default without visibility, plain Kabsch | 21.98 | 21.98 | 0/1/0 |
| default without depth range, plain Kabsch | 2.13 | 2.13 | 0/1/0 |
| default without LiDAR confidence, plain Kabsch | 2.37 | 2.37 | 0/1/0 |
| default without edge guard, plain Kabsch | 2.24 | 2.24 | 0/1/0 |
| default +raw confidence > 0.6, plain Kabsch | 2.13 | 2.13 | 0/1/0 |

### ATE vs `arkit` (the phone's own odometry, a reference, not ground truth), SE3 alignment, cm

| variant | full | mean | W/L/T vs F4_edge_guard__ransac |
|---|---:|---:|---:|
| F0 all tracked points, RANSAC+refit | 10.22 | 10.22 | 0/1/0 |
| F1 +visibility/confidence flag, RANSAC+refit | 1.40 | 1.40 | 1/0/0 |
| F2 +depth range, RANSAC+refit | 1.40 | 1.40 | 1/0/0 |
| F3 +LiDAR confidence, RANSAC+refit | 1.69 | 1.69 | 0/0/1 |
| F4 +edge guard (default), RANSAC+refit | 1.69 | 1.69 | reference |
| F5 +edge band 10 cm, RANSAC+refit | 1.75 | 1.75 | 0/1/0 |
| default without visibility, RANSAC+refit | 10.85 | 10.85 | 0/1/0 |
| default without depth range, RANSAC+refit | 1.69 | 1.69 | 0/0/1 |
| default without LiDAR confidence, RANSAC+refit | 1.41 | 1.41 | 1/0/0 |
| default without edge guard, RANSAC+refit | 1.69 | 1.69 | 0/0/1 |
| default +raw confidence > 0.6, RANSAC+refit | 1.69 | 1.69 | 0/0/1 |
| F0 all tracked points, plain Kabsch | 22.80 | 22.80 | 0/1/0 |
| F1 +visibility/confidence flag, plain Kabsch | 2.95 | 2.95 | 0/1/0 |
| F2 +depth range, plain Kabsch | 2.95 | 2.95 | 0/1/0 |
| F3 +LiDAR confidence, plain Kabsch | 2.32 | 2.32 | 0/1/0 |
| F4 +edge guard (default), plain Kabsch | 2.18 | 2.18 | 0/1/0 |
| F5 +edge band 10 cm, plain Kabsch | 2.21 | 2.21 | 0/1/0 |
| default without visibility, plain Kabsch | 22.12 | 22.12 | 0/1/0 |
| default without depth range, plain Kabsch | 2.18 | 2.18 | 0/1/0 |
| default without LiDAR confidence, plain Kabsch | 2.49 | 2.49 | 0/1/0 |
| default without edge guard, plain Kabsch | 2.32 | 2.32 | 0/1/0 |
| default +raw confidence > 0.6, plain Kabsch | 2.18 | 2.18 | 0/1/0 |

### ATE vs `arkit` (the phone's own odometry, a reference, not ground truth), SIM3 alignment, cm

| variant | full | mean | W/L/T vs F4_edge_guard__ransac |
|---|---:|---:|---:|
| F0 all tracked points, RANSAC+refit | 9.98 | 9.98 | 0/1/0 |
| F1 +visibility/confidence flag, RANSAC+refit | 1.38 | 1.38 | 1/0/0 |
| F2 +depth range, RANSAC+refit | 1.38 | 1.38 | 1/0/0 |
| F3 +LiDAR confidence, RANSAC+refit | 1.65 | 1.65 | 0/0/1 |
| F4 +edge guard (default), RANSAC+refit | 1.65 | 1.65 | reference |
| F5 +edge band 10 cm, RANSAC+refit | 1.69 | 1.69 | 0/1/0 |
| default without visibility, RANSAC+refit | 10.73 | 10.73 | 0/1/0 |
| default without depth range, RANSAC+refit | 1.65 | 1.65 | 0/0/1 |
| default without LiDAR confidence, RANSAC+refit | 1.39 | 1.39 | 1/0/0 |
| default without edge guard, RANSAC+refit | 1.65 | 1.65 | 0/0/1 |
| default +raw confidence > 0.6, RANSAC+refit | 1.65 | 1.65 | 0/0/1 |
| F0 all tracked points, plain Kabsch | 21.09 | 21.09 | 0/1/0 |
| F1 +visibility/confidence flag, plain Kabsch | 2.88 | 2.88 | 0/1/0 |
| F2 +depth range, plain Kabsch | 2.88 | 2.88 | 0/1/0 |
| F3 +LiDAR confidence, plain Kabsch | 2.25 | 2.25 | 0/1/0 |
| F4 +edge guard (default), plain Kabsch | 2.11 | 2.11 | 0/1/0 |
| F5 +edge band 10 cm, plain Kabsch | 2.11 | 2.11 | 0/1/0 |
| default without visibility, plain Kabsch | 21.97 | 21.97 | 0/1/0 |
| default without depth range, plain Kabsch | 2.11 | 2.11 | 0/1/0 |
| default without LiDAR confidence, plain Kabsch | 2.43 | 2.43 | 0/1/0 |
| default without edge guard, plain Kabsch | 2.25 | 2.25 | 0/1/0 |
| default +raw confidence > 0.6, plain Kabsch | 2.11 | 2.11 | 0/1/0 |

### RPE translation over one reference step (about 10 frames), cm, vs the primary pseudo-GT (Sim3-aligned)

| variant | full | mean |
|---|---:|---:|
| F0 all tracked points, RANSAC+refit | 1.27 | 1.27 |
| F1 +visibility/confidence flag, RANSAC+refit | 0.40 | 0.40 |
| F2 +depth range, RANSAC+refit | 0.40 | 0.40 |
| F3 +LiDAR confidence, RANSAC+refit | 0.39 | 0.39 |
| F4 +edge guard (default), RANSAC+refit | 0.39 | 0.39 |
| F5 +edge band 10 cm, RANSAC+refit | 0.39 | 0.39 |
| default without visibility, RANSAC+refit | 1.30 | 1.30 |
| default without depth range, RANSAC+refit | 0.39 | 0.39 |
| default without LiDAR confidence, RANSAC+refit | 0.40 | 0.40 |
| default without edge guard, RANSAC+refit | 0.39 | 0.39 |
| default +raw confidence > 0.6, RANSAC+refit | 0.39 | 0.39 |
| F0 all tracked points, plain Kabsch | 3.06 | 3.06 |
| F1 +visibility/confidence flag, plain Kabsch | 0.91 | 0.91 |
| F2 +depth range, plain Kabsch | 0.91 | 0.91 |
| F3 +LiDAR confidence, plain Kabsch | 0.53 | 0.53 |
| F4 +edge guard (default), plain Kabsch | 0.50 | 0.50 |
| F5 +edge band 10 cm, plain Kabsch | 0.49 | 0.49 |
| default without visibility, plain Kabsch | 3.10 | 3.10 |
| default without depth range, plain Kabsch | 0.50 | 0.50 |
| default without LiDAR confidence, plain Kabsch | 0.78 | 0.78 |
| default without edge guard, plain Kabsch | 0.53 | 0.53 |
| default +raw confidence > 0.6, plain Kabsch | 0.50 | 0.50 |

### RPE rotation over one reference step, deg, vs the primary pseudo-GT (Sim3-aligned)

| variant | full | mean |
|---|---:|---:|
| F0 all tracked points, RANSAC+refit | 2.178 | 2.178 |
| F1 +visibility/confidence flag, RANSAC+refit | 0.449 | 0.449 |
| F2 +depth range, RANSAC+refit | 0.449 | 0.449 |
| F3 +LiDAR confidence, RANSAC+refit | 0.463 | 0.463 |
| F4 +edge guard (default), RANSAC+refit | 0.459 | 0.459 |
| F5 +edge band 10 cm, RANSAC+refit | 0.465 | 0.465 |
| default without visibility, RANSAC+refit | 2.235 | 2.235 |
| default without depth range, RANSAC+refit | 0.459 | 0.459 |
| default without LiDAR confidence, RANSAC+refit | 0.448 | 0.448 |
| default without edge guard, RANSAC+refit | 0.463 | 0.463 |
| default +raw confidence > 0.6, RANSAC+refit | 0.459 | 0.459 |
| F0 all tracked points, plain Kabsch | 5.955 | 5.955 |
| F1 +visibility/confidence flag, plain Kabsch | 0.669 | 0.669 |
| F2 +depth range, plain Kabsch | 0.669 | 0.669 |
| F3 +LiDAR confidence, plain Kabsch | 0.529 | 0.529 |
| F4 +edge guard (default), plain Kabsch | 0.514 | 0.514 |
| F5 +edge band 10 cm, plain Kabsch | 0.511 | 0.511 |
| default without visibility, plain Kabsch | 5.757 | 5.757 |
| default without depth range, plain Kabsch | 0.514 | 0.514 |
| default without LiDAR confidence, plain Kabsch | 0.592 | 0.592 |
| default without edge guard, plain Kabsch | 0.529 | 0.529 |
| default +raw confidence > 0.6, plain Kabsch | 0.514 | 0.514 |

### RPE translation over about 1 s, cm, vs the primary pseudo-GT (Sim3-aligned)

| variant | full | mean |
|---|---:|---:|
| F0 all tracked points, RANSAC+refit | 3.36 | 3.36 |
| F1 +visibility/confidence flag, RANSAC+refit | 0.68 | 0.68 |
| F2 +depth range, RANSAC+refit | 0.68 | 0.68 |
| F3 +LiDAR confidence, RANSAC+refit | 0.72 | 0.72 |
| F4 +edge guard (default), RANSAC+refit | 0.72 | 0.72 |
| F5 +edge band 10 cm, RANSAC+refit | 0.72 | 0.72 |
| default without visibility, RANSAC+refit | 3.54 | 3.54 |
| default without depth range, RANSAC+refit | 0.72 | 0.72 |
| default without LiDAR confidence, RANSAC+refit | 0.69 | 0.69 |
| default without edge guard, RANSAC+refit | 0.72 | 0.72 |
| default +raw confidence > 0.6, RANSAC+refit | 0.72 | 0.72 |
| F0 all tracked points, plain Kabsch | 7.86 | 7.86 |
| F1 +visibility/confidence flag, plain Kabsch | 1.78 | 1.78 |
| F2 +depth range, plain Kabsch | 1.78 | 1.78 |
| F3 +LiDAR confidence, plain Kabsch | 1.05 | 1.05 |
| F4 +edge guard (default), plain Kabsch | 0.99 | 0.99 |
| F5 +edge band 10 cm, plain Kabsch | 0.97 | 0.97 |
| default without visibility, plain Kabsch | 7.86 | 7.86 |
| default without depth range, plain Kabsch | 0.99 | 0.99 |
| default without LiDAR confidence, plain Kabsch | 1.49 | 1.49 |
| default without edge guard, plain Kabsch | 1.05 | 1.05 |
| default +raw confidence > 0.6, plain Kabsch | 0.99 | 0.99 |

### RPE rotation over about 1 s, deg, vs the primary pseudo-GT (Sim3-aligned)

| variant | full | mean |
|---|---:|---:|
| F0 all tracked points, RANSAC+refit | 5.523 | 5.523 |
| F1 +visibility/confidence flag, RANSAC+refit | 0.848 | 0.848 |
| F2 +depth range, RANSAC+refit | 0.848 | 0.848 |
| F3 +LiDAR confidence, RANSAC+refit | 0.916 | 0.916 |
| F4 +edge guard (default), RANSAC+refit | 0.903 | 0.903 |
| F5 +edge band 10 cm, RANSAC+refit | 0.933 | 0.933 |
| default without visibility, RANSAC+refit | 5.740 | 5.740 |
| default without depth range, RANSAC+refit | 0.903 | 0.903 |
| default without LiDAR confidence, RANSAC+refit | 0.844 | 0.844 |
| default without edge guard, RANSAC+refit | 0.916 | 0.916 |
| default +raw confidence > 0.6, RANSAC+refit | 0.903 | 0.903 |
| F0 all tracked points, plain Kabsch | 16.025 | 16.025 |
| F1 +visibility/confidence flag, plain Kabsch | 1.183 | 1.183 |
| F2 +depth range, plain Kabsch | 1.183 | 1.183 |
| F3 +LiDAR confidence, plain Kabsch | 1.074 | 1.074 |
| F4 +edge guard (default), plain Kabsch | 1.055 | 1.055 |
| F5 +edge band 10 cm, plain Kabsch | 1.064 | 1.064 |
| default without visibility, plain Kabsch | 15.520 | 15.520 |
| default without depth range, plain Kabsch | 1.055 | 1.055 |
| default without LiDAR confidence, plain Kabsch | 1.126 | 1.126 |
| default without edge guard, plain Kabsch | 1.074 | 1.074 |
| default +raw confidence > 0.6, plain Kabsch | 1.055 | 1.055 |

### Observations kept, points per pair and failures

The inlier ratio of plain Kabsch is 1 by definition (it uses every point).

| segment | variant | kept % | median points / pair | median inlier ratio | failed pairs | ATE primary pseudo-GT Sim3 cm | ATE ARKit SE3 cm |
|---|---|---:|---:|---:|---:|---:|---:|
| full | F0 all tracked points, RANSAC+refit | 100.0 | 2050 | 0.911 | 5 | 10.06 | 10.22 |
| full | F1 +visibility/confidence flag, RANSAC+refit | 41.3 | 628 | 0.964 | 0 | 1.38 | 1.40 |
| full | F2 +depth range, RANSAC+refit | 41.3 | 628 | 0.964 | 0 | 1.38 | 1.40 |
| full | F3 +LiDAR confidence, RANSAC+refit | 37.7 | 577 | 0.991 | 0 | 1.66 | 1.69 |
| full | F4 +edge guard (default), RANSAC+refit | 37.4 | 564 | 0.992 | 0 | 1.67 | 1.69 |
| full | F5 +edge band 10 cm, RANSAC+refit | 37.0 | 558 | 0.993 | 0 | 1.72 | 1.75 |
| full | default without visibility, RANSAC+refit | 89.2 | 1771 | 0.959 | 5 | 10.83 | 10.85 |
| full | default without depth range, RANSAC+refit | 37.4 | 564 | 0.992 | 0 | 1.67 | 1.69 |
| full | default without LiDAR confidence, RANSAC+refit | 40.8 | 604 | 0.971 | 0 | 1.40 | 1.41 |
| full | default without edge guard, RANSAC+refit | 37.7 | 577 | 0.991 | 0 | 1.66 | 1.69 |
| full | default +raw confidence > 0.6, RANSAC+refit | 37.4 | 564 | 0.992 | 0 | 1.67 | 1.69 |
| full | F0 all tracked points, plain Kabsch | 100.0 | 2050 | 1.000 | 0 | 21.16 | 22.80 |
| full | F1 +visibility/confidence flag, plain Kabsch | 41.3 | 628 | 1.000 | 0 | 2.86 | 2.95 |
| full | F2 +depth range, plain Kabsch | 41.3 | 628 | 1.000 | 0 | 2.86 | 2.95 |
| full | F3 +LiDAR confidence, plain Kabsch | 37.7 | 577 | 1.000 | 0 | 2.27 | 2.32 |
| full | F4 +edge guard (default), plain Kabsch | 37.4 | 564 | 1.000 | 0 | 2.15 | 2.18 |
| full | F5 +edge band 10 cm, plain Kabsch | 37.0 | 558 | 1.000 | 0 | 2.16 | 2.21 |
| full | default without visibility, plain Kabsch | 89.2 | 1771 | 1.000 | 0 | 21.94 | 22.12 |
| full | default without depth range, plain Kabsch | 37.4 | 564 | 1.000 | 0 | 2.15 | 2.18 |
| full | default without LiDAR confidence, plain Kabsch | 40.8 | 604 | 1.000 | 0 | 2.41 | 2.49 |
| full | default without edge guard, plain Kabsch | 37.7 | 577 | 1.000 | 0 | 2.27 | 2.32 |
| full | default +raw confidence > 0.6, plain Kabsch | 37.4 | 564 | 1.000 | 0 | 2.15 | 2.18 |
