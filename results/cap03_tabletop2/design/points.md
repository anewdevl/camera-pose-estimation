# Which points to use: cap03_tabletop2

Design question (a): which points to use. Written by `scripts/exp_points.py`.

Ladder F0..F5 adds one filter at a time (F4 is the default pipeline setting); the leave-one-out rows remove one filter from the default set; the add-on row adds the raw tracker-confidence filter. Each filter set is run with the default solver (RANSAC-Kabsch with inlier re-fit) and with plain Kabsch. Chaining: keyframe, step 5. "kept %" is the share of the "all tracked" observations (started, inside the image, valid depth) that the filter set lets through.

**The references are not ground truth.** `pi3x_k`, `vggt`, `mapanything_*` are camera poses predicted by 3D models on about every 10th frame (pseudo ground truth, compared after Sim3 alignment; `pi3x_k` is the primary one). `arkit` is the phone's own visual-inertial odometry (compared after SE3 and after Sim3 alignment). Errors are RMSE; lower is better. With this few segments the tables show per-segment values and wins/losses only; no significance is claimed.

![points](points.png)

Figure: ATE vs primary pseudo-GT, Sim3 (cm) along the filter ladder for the two solvers (same log axis in both panels), and the share of observations each step keeps. The reference is not ground truth.

### ATE vs `pi3x_k` (pseudo-GT, a reference, not ground truth), SIM3 alignment, cm

| variant | full | mean | W/L/T vs F4_edge_guard__ransac |
|---|---:|---:|---:|
| F0 all tracked points, RANSAC+refit | 11.20 | 11.20 | 0/1/0 |
| F1 +visibility/confidence flag, RANSAC+refit | 4.21 | 4.21 | 1/0/0 |
| F2 +depth range, RANSAC+refit | 4.21 | 4.21 | 1/0/0 |
| F3 +LiDAR confidence, RANSAC+refit | 4.53 | 4.53 | 0/1/0 |
| F4 +edge guard (default), RANSAC+refit | 4.43 | 4.43 | reference |
| F5 +edge band 10 cm, RANSAC+refit | 4.61 | 4.61 | 0/1/0 |
| default without visibility, RANSAC+refit | 11.42 | 11.42 | 0/1/0 |
| default without depth range, RANSAC+refit | 4.43 | 4.43 | 0/0/1 |
| default without LiDAR confidence, RANSAC+refit | 4.16 | 4.16 | 1/0/0 |
| default without edge guard, RANSAC+refit | 4.53 | 4.53 | 0/1/0 |
| default +raw confidence > 0.6, RANSAC+refit | 4.43 | 4.43 | 0/0/1 |
| F0 all tracked points, plain Kabsch | 13.91 | 13.91 | 0/1/0 |
| F1 +visibility/confidence flag, plain Kabsch | 3.40 | 3.40 | 1/0/0 |
| F2 +depth range, plain Kabsch | 3.40 | 3.40 | 1/0/0 |
| F3 +LiDAR confidence, plain Kabsch | 4.23 | 4.23 | 1/0/0 |
| F4 +edge guard (default), plain Kabsch | 4.26 | 4.26 | 1/0/0 |
| F5 +edge band 10 cm, plain Kabsch | 4.24 | 4.24 | 1/0/0 |
| default without visibility, plain Kabsch | 11.82 | 11.82 | 0/1/0 |
| default without depth range, plain Kabsch | 4.26 | 4.26 | 1/0/0 |
| default without LiDAR confidence, plain Kabsch | 3.39 | 3.39 | 1/0/0 |
| default without edge guard, plain Kabsch | 4.23 | 4.23 | 1/0/0 |
| default +raw confidence > 0.6, plain Kabsch | 4.26 | 4.26 | 1/0/0 |

### ATE vs `mapanything_k` (pseudo-GT, a reference, not ground truth), SIM3 alignment, cm

| variant | full | mean | W/L/T vs F4_edge_guard__ransac |
|---|---:|---:|---:|
| F0 all tracked points, RANSAC+refit | 81.12 | 81.12 | 0/1/0 |
| F1 +visibility/confidence flag, RANSAC+refit | 32.28 | 32.28 | 1/0/0 |
| F2 +depth range, RANSAC+refit | 32.28 | 32.28 | 1/0/0 |
| F3 +LiDAR confidence, RANSAC+refit | 34.52 | 34.52 | 0/1/0 |
| F4 +edge guard (default), RANSAC+refit | 33.77 | 33.77 | reference |
| F5 +edge band 10 cm, RANSAC+refit | 35.20 | 35.20 | 0/1/0 |
| default without visibility, RANSAC+refit | 82.77 | 82.77 | 0/1/0 |
| default without depth range, RANSAC+refit | 33.77 | 33.77 | 0/0/1 |
| default without LiDAR confidence, RANSAC+refit | 31.75 | 31.75 | 1/0/0 |
| default without edge guard, RANSAC+refit | 34.52 | 34.52 | 0/1/0 |
| default +raw confidence > 0.6, RANSAC+refit | 33.77 | 33.77 | 0/0/1 |
| F0 all tracked points, plain Kabsch | 101.25 | 101.25 | 0/1/0 |
| F1 +visibility/confidence flag, plain Kabsch | 25.93 | 25.93 | 1/0/0 |
| F2 +depth range, plain Kabsch | 25.93 | 25.93 | 1/0/0 |
| F3 +LiDAR confidence, plain Kabsch | 32.22 | 32.22 | 1/0/0 |
| F4 +edge guard (default), plain Kabsch | 32.46 | 32.46 | 1/0/0 |
| F5 +edge band 10 cm, plain Kabsch | 32.35 | 32.35 | 1/0/0 |
| default without visibility, plain Kabsch | 84.29 | 84.29 | 0/1/0 |
| default without depth range, plain Kabsch | 32.46 | 32.46 | 1/0/0 |
| default without LiDAR confidence, plain Kabsch | 25.87 | 25.87 | 1/0/0 |
| default without edge guard, plain Kabsch | 32.22 | 32.22 | 1/0/0 |
| default +raw confidence > 0.6, plain Kabsch | 32.46 | 32.46 | 1/0/0 |

### ATE vs `mapanything_kd` (pseudo-GT, a reference, not ground truth), SIM3 alignment, cm

| variant | full | mean | W/L/T vs F4_edge_guard__ransac |
|---|---:|---:|---:|
| F0 all tracked points, RANSAC+refit | 13.42 | 13.42 | 0/1/0 |
| F1 +visibility/confidence flag, RANSAC+refit | 6.28 | 6.28 | 1/0/0 |
| F2 +depth range, RANSAC+refit | 6.28 | 6.28 | 1/0/0 |
| F3 +LiDAR confidence, RANSAC+refit | 6.61 | 6.61 | 0/1/0 |
| F4 +edge guard (default), RANSAC+refit | 6.49 | 6.49 | reference |
| F5 +edge band 10 cm, RANSAC+refit | 6.71 | 6.71 | 0/1/0 |
| default without visibility, RANSAC+refit | 13.68 | 13.68 | 0/1/0 |
| default without depth range, RANSAC+refit | 6.49 | 6.49 | 0/0/1 |
| default without LiDAR confidence, RANSAC+refit | 6.20 | 6.20 | 1/0/0 |
| default without edge guard, RANSAC+refit | 6.61 | 6.61 | 0/1/0 |
| default +raw confidence > 0.6, RANSAC+refit | 6.49 | 6.49 | 0/0/1 |
| F0 all tracked points, plain Kabsch | 16.38 | 16.38 | 0/1/0 |
| F1 +visibility/confidence flag, plain Kabsch | 5.23 | 5.23 | 1/0/0 |
| F2 +depth range, plain Kabsch | 5.23 | 5.23 | 1/0/0 |
| F3 +LiDAR confidence, plain Kabsch | 6.17 | 6.17 | 1/0/0 |
| F4 +edge guard (default), plain Kabsch | 6.21 | 6.21 | 1/0/0 |
| F5 +edge band 10 cm, plain Kabsch | 6.20 | 6.20 | 1/0/0 |
| default without visibility, plain Kabsch | 13.47 | 13.47 | 0/1/0 |
| default without depth range, plain Kabsch | 6.21 | 6.21 | 1/0/0 |
| default without LiDAR confidence, plain Kabsch | 5.22 | 5.22 | 1/0/0 |
| default without edge guard, plain Kabsch | 6.17 | 6.17 | 1/0/0 |
| default +raw confidence > 0.6, plain Kabsch | 6.21 | 6.21 | 1/0/0 |

### ATE vs `vggt` (pseudo-GT, a reference, not ground truth), SIM3 alignment, cm

| variant | full | mean | W/L/T vs F4_edge_guard__ransac |
|---|---:|---:|---:|
| F0 all tracked points, RANSAC+refit | 11.20 | 11.20 | 0/1/0 |
| F1 +visibility/confidence flag, RANSAC+refit | 4.17 | 4.17 | 1/0/0 |
| F2 +depth range, RANSAC+refit | 4.17 | 4.17 | 1/0/0 |
| F3 +LiDAR confidence, RANSAC+refit | 4.50 | 4.50 | 0/1/0 |
| F4 +edge guard (default), RANSAC+refit | 4.40 | 4.40 | reference |
| F5 +edge band 10 cm, RANSAC+refit | 4.57 | 4.57 | 0/1/0 |
| default without visibility, RANSAC+refit | 11.42 | 11.42 | 0/1/0 |
| default without depth range, RANSAC+refit | 4.40 | 4.40 | 0/0/1 |
| default without LiDAR confidence, RANSAC+refit | 4.11 | 4.11 | 1/0/0 |
| default without edge guard, RANSAC+refit | 4.50 | 4.50 | 0/1/0 |
| default +raw confidence > 0.6, RANSAC+refit | 4.40 | 4.40 | 0/0/1 |
| F0 all tracked points, plain Kabsch | 13.90 | 13.90 | 0/1/0 |
| F1 +visibility/confidence flag, plain Kabsch | 3.37 | 3.37 | 1/0/0 |
| F2 +depth range, plain Kabsch | 3.37 | 3.37 | 1/0/0 |
| F3 +LiDAR confidence, plain Kabsch | 4.20 | 4.20 | 1/0/0 |
| F4 +edge guard (default), plain Kabsch | 4.22 | 4.22 | 1/0/0 |
| F5 +edge band 10 cm, plain Kabsch | 4.21 | 4.21 | 1/0/0 |
| default without visibility, plain Kabsch | 11.81 | 11.81 | 0/1/0 |
| default without depth range, plain Kabsch | 4.22 | 4.22 | 1/0/0 |
| default without LiDAR confidence, plain Kabsch | 3.36 | 3.36 | 1/0/0 |
| default without edge guard, plain Kabsch | 4.20 | 4.20 | 1/0/0 |
| default +raw confidence > 0.6, plain Kabsch | 4.22 | 4.22 | 1/0/0 |

### ATE vs `arkit` (the phone's own odometry, a reference, not ground truth), SE3 alignment, cm

| variant | full | mean | W/L/T vs F4_edge_guard__ransac |
|---|---:|---:|---:|
| F0 all tracked points, RANSAC+refit | 11.28 | 11.28 | 0/1/0 |
| F1 +visibility/confidence flag, RANSAC+refit | 5.22 | 5.22 | 1/0/0 |
| F2 +depth range, RANSAC+refit | 5.22 | 5.22 | 1/0/0 |
| F3 +LiDAR confidence, RANSAC+refit | 5.52 | 5.52 | 0/1/0 |
| F4 +edge guard (default), RANSAC+refit | 5.40 | 5.40 | reference |
| F5 +edge band 10 cm, RANSAC+refit | 5.67 | 5.67 | 0/1/0 |
| default without visibility, RANSAC+refit | 11.59 | 11.59 | 0/1/0 |
| default without depth range, RANSAC+refit | 5.40 | 5.40 | 0/0/1 |
| default without LiDAR confidence, RANSAC+refit | 5.07 | 5.07 | 1/0/0 |
| default without edge guard, RANSAC+refit | 5.52 | 5.52 | 0/1/0 |
| default +raw confidence > 0.6, RANSAC+refit | 5.40 | 5.40 | 0/0/1 |
| F0 all tracked points, plain Kabsch | 15.74 | 15.74 | 0/1/0 |
| F1 +visibility/confidence flag, plain Kabsch | 4.35 | 4.35 | 1/0/0 |
| F2 +depth range, plain Kabsch | 4.35 | 4.35 | 1/0/0 |
| F3 +LiDAR confidence, plain Kabsch | 5.31 | 5.31 | 1/0/0 |
| F4 +edge guard (default), plain Kabsch | 5.31 | 5.31 | 1/0/0 |
| F5 +edge band 10 cm, plain Kabsch | 5.29 | 5.29 | 1/0/0 |
| default without visibility, plain Kabsch | 11.83 | 11.83 | 0/1/0 |
| default without depth range, plain Kabsch | 5.31 | 5.31 | 1/0/0 |
| default without LiDAR confidence, plain Kabsch | 4.29 | 4.29 | 1/0/0 |
| default without edge guard, plain Kabsch | 5.31 | 5.31 | 1/0/0 |
| default +raw confidence > 0.6, plain Kabsch | 5.31 | 5.31 | 1/0/0 |

### ATE vs `arkit` (the phone's own odometry, a reference, not ground truth), SIM3 alignment, cm

| variant | full | mean | W/L/T vs F4_edge_guard__ransac |
|---|---:|---:|---:|
| F0 all tracked points, RANSAC+refit | 11.12 | 11.12 | 0/1/0 |
| F1 +visibility/confidence flag, RANSAC+refit | 4.10 | 4.10 | 1/0/0 |
| F2 +depth range, RANSAC+refit | 4.10 | 4.10 | 1/0/0 |
| F3 +LiDAR confidence, RANSAC+refit | 4.41 | 4.41 | 0/1/0 |
| F4 +edge guard (default), RANSAC+refit | 4.31 | 4.31 | reference |
| F5 +edge band 10 cm, RANSAC+refit | 4.49 | 4.49 | 0/1/0 |
| default without visibility, RANSAC+refit | 11.35 | 11.35 | 0/1/0 |
| default without depth range, RANSAC+refit | 4.31 | 4.31 | 0/0/1 |
| default without LiDAR confidence, RANSAC+refit | 4.04 | 4.04 | 1/0/0 |
| default without edge guard, RANSAC+refit | 4.41 | 4.41 | 0/1/0 |
| default +raw confidence > 0.6, RANSAC+refit | 4.31 | 4.31 | 0/0/1 |
| F0 all tracked points, plain Kabsch | 13.97 | 13.97 | 0/1/0 |
| F1 +visibility/confidence flag, plain Kabsch | 3.26 | 3.26 | 1/0/0 |
| F2 +depth range, plain Kabsch | 3.26 | 3.26 | 1/0/0 |
| F3 +LiDAR confidence, plain Kabsch | 4.09 | 4.09 | 1/0/0 |
| F4 +edge guard (default), plain Kabsch | 4.12 | 4.12 | 1/0/0 |
| F5 +edge band 10 cm, plain Kabsch | 4.11 | 4.11 | 1/0/0 |
| default without visibility, plain Kabsch | 11.82 | 11.82 | 0/1/0 |
| default without depth range, plain Kabsch | 4.12 | 4.12 | 1/0/0 |
| default without LiDAR confidence, plain Kabsch | 3.25 | 3.25 | 1/0/0 |
| default without edge guard, plain Kabsch | 4.09 | 4.09 | 1/0/0 |
| default +raw confidence > 0.6, plain Kabsch | 4.12 | 4.12 | 1/0/0 |

### RPE translation over one reference step (about 10 frames), cm, vs the primary pseudo-GT (Sim3-aligned)

| variant | full | mean |
|---|---:|---:|
| F0 all tracked points, RANSAC+refit | 1.40 | 1.40 |
| F1 +visibility/confidence flag, RANSAC+refit | 0.61 | 0.61 |
| F2 +depth range, RANSAC+refit | 0.61 | 0.61 |
| F3 +LiDAR confidence, RANSAC+refit | 0.63 | 0.63 |
| F4 +edge guard (default), RANSAC+refit | 0.61 | 0.61 |
| F5 +edge band 10 cm, RANSAC+refit | 0.63 | 0.63 |
| default without visibility, RANSAC+refit | 1.40 | 1.40 |
| default without depth range, RANSAC+refit | 0.61 | 0.61 |
| default without LiDAR confidence, RANSAC+refit | 0.61 | 0.61 |
| default without edge guard, RANSAC+refit | 0.63 | 0.63 |
| default +raw confidence > 0.6, RANSAC+refit | 0.61 | 0.61 |
| F0 all tracked points, plain Kabsch | 2.60 | 2.60 |
| F1 +visibility/confidence flag, plain Kabsch | 1.13 | 1.13 |
| F2 +depth range, plain Kabsch | 1.13 | 1.13 |
| F3 +LiDAR confidence, plain Kabsch | 0.80 | 0.80 |
| F4 +edge guard (default), plain Kabsch | 0.77 | 0.77 |
| F5 +edge band 10 cm, plain Kabsch | 0.76 | 0.76 |
| default without visibility, plain Kabsch | 3.25 | 3.25 |
| default without depth range, plain Kabsch | 0.77 | 0.77 |
| default without LiDAR confidence, plain Kabsch | 1.06 | 1.06 |
| default without edge guard, plain Kabsch | 0.80 | 0.80 |
| default +raw confidence > 0.6, plain Kabsch | 0.77 | 0.77 |

### RPE rotation over one reference step, deg, vs the primary pseudo-GT (Sim3-aligned)

| variant | full | mean |
|---|---:|---:|
| F0 all tracked points, RANSAC+refit | 4.282 | 4.282 |
| F1 +visibility/confidence flag, RANSAC+refit | 1.710 | 1.710 |
| F2 +depth range, RANSAC+refit | 1.710 | 1.710 |
| F3 +LiDAR confidence, RANSAC+refit | 1.739 | 1.739 |
| F4 +edge guard (default), RANSAC+refit | 1.728 | 1.728 |
| F5 +edge band 10 cm, RANSAC+refit | 1.743 | 1.743 |
| default without visibility, RANSAC+refit | 4.298 | 4.298 |
| default without depth range, RANSAC+refit | 1.728 | 1.728 |
| default without LiDAR confidence, RANSAC+refit | 1.727 | 1.727 |
| default without edge guard, RANSAC+refit | 1.739 | 1.739 |
| default +raw confidence > 0.6, RANSAC+refit | 1.728 | 1.728 |
| F0 all tracked points, plain Kabsch | 7.371 | 7.371 |
| F1 +visibility/confidence flag, plain Kabsch | 2.169 | 2.169 |
| F2 +depth range, plain Kabsch | 2.169 | 2.169 |
| F3 +LiDAR confidence, plain Kabsch | 2.207 | 2.207 |
| F4 +edge guard (default), plain Kabsch | 2.158 | 2.158 |
| F5 +edge band 10 cm, plain Kabsch | 2.128 | 2.128 |
| default without visibility, plain Kabsch | 6.737 | 6.737 |
| default without depth range, plain Kabsch | 2.158 | 2.158 |
| default without LiDAR confidence, plain Kabsch | 2.125 | 2.125 |
| default without edge guard, plain Kabsch | 2.207 | 2.207 |
| default +raw confidence > 0.6, plain Kabsch | 2.158 | 2.158 |

### RPE translation over about 1 s, cm, vs the primary pseudo-GT (Sim3-aligned)

| variant | full | mean |
|---|---:|---:|
| F0 all tracked points, RANSAC+refit | 3.81 | 3.81 |
| F1 +visibility/confidence flag, RANSAC+refit | 1.53 | 1.53 |
| F2 +depth range, RANSAC+refit | 1.53 | 1.53 |
| F3 +LiDAR confidence, RANSAC+refit | 1.60 | 1.60 |
| F4 +edge guard (default), RANSAC+refit | 1.54 | 1.54 |
| F5 +edge band 10 cm, RANSAC+refit | 1.62 | 1.62 |
| default without visibility, RANSAC+refit | 3.85 | 3.85 |
| default without depth range, RANSAC+refit | 1.54 | 1.54 |
| default without LiDAR confidence, RANSAC+refit | 1.50 | 1.50 |
| default without edge guard, RANSAC+refit | 1.60 | 1.60 |
| default +raw confidence > 0.6, RANSAC+refit | 1.54 | 1.54 |
| F0 all tracked points, plain Kabsch | 5.64 | 5.64 |
| F1 +visibility/confidence flag, plain Kabsch | 1.69 | 1.69 |
| F2 +depth range, plain Kabsch | 1.69 | 1.69 |
| F3 +LiDAR confidence, plain Kabsch | 1.55 | 1.55 |
| F4 +edge guard (default), plain Kabsch | 1.55 | 1.55 |
| F5 +edge band 10 cm, plain Kabsch | 1.53 | 1.53 |
| default without visibility, plain Kabsch | 7.03 | 7.03 |
| default without depth range, plain Kabsch | 1.55 | 1.55 |
| default without LiDAR confidence, plain Kabsch | 1.64 | 1.64 |
| default without edge guard, plain Kabsch | 1.55 | 1.55 |
| default +raw confidence > 0.6, plain Kabsch | 1.55 | 1.55 |

### RPE rotation over about 1 s, deg, vs the primary pseudo-GT (Sim3-aligned)

| variant | full | mean |
|---|---:|---:|
| F0 all tracked points, RANSAC+refit | 12.200 | 12.200 |
| F1 +visibility/confidence flag, RANSAC+refit | 4.400 | 4.400 |
| F2 +depth range, RANSAC+refit | 4.400 | 4.400 |
| F3 +LiDAR confidence, RANSAC+refit | 4.471 | 4.471 |
| F4 +edge guard (default), RANSAC+refit | 4.416 | 4.416 |
| F5 +edge band 10 cm, RANSAC+refit | 4.501 | 4.501 |
| default without visibility, RANSAC+refit | 12.314 | 12.314 |
| default without depth range, RANSAC+refit | 4.416 | 4.416 |
| default without LiDAR confidence, RANSAC+refit | 4.422 | 4.422 |
| default without edge guard, RANSAC+refit | 4.471 | 4.471 |
| default +raw confidence > 0.6, RANSAC+refit | 4.416 | 4.416 |
| F0 all tracked points, plain Kabsch | 18.691 | 18.691 |
| F1 +visibility/confidence flag, plain Kabsch | 4.473 | 4.473 |
| F2 +depth range, plain Kabsch | 4.473 | 4.473 |
| F3 +LiDAR confidence, plain Kabsch | 4.745 | 4.745 |
| F4 +edge guard (default), plain Kabsch | 4.753 | 4.753 |
| F5 +edge band 10 cm, plain Kabsch | 4.719 | 4.719 |
| default without visibility, plain Kabsch | 17.749 | 17.749 |
| default without depth range, plain Kabsch | 4.753 | 4.753 |
| default without LiDAR confidence, plain Kabsch | 4.470 | 4.470 |
| default without edge guard, plain Kabsch | 4.745 | 4.745 |
| default +raw confidence > 0.6, plain Kabsch | 4.753 | 4.753 |

### Observations kept, points per pair and failures

The inlier ratio of plain Kabsch is 1 by definition (it uses every point).

| segment | variant | kept % | median points / pair | median inlier ratio | failed pairs | ATE primary pseudo-GT Sim3 cm | ATE ARKit SE3 cm |
|---|---|---:|---:|---:|---:|---:|---:|
| full | F0 all tracked points, RANSAC+refit | 100.0 | 2145 | 0.940 | 1 | 11.20 | 11.28 |
| full | F1 +visibility/confidence flag, RANSAC+refit | 33.2 | 519 | 0.972 | 0 | 4.21 | 5.22 |
| full | F2 +depth range, RANSAC+refit | 33.2 | 519 | 0.972 | 0 | 4.21 | 5.22 |
| full | F3 +LiDAR confidence, RANSAC+refit | 31.0 | 479 | 0.990 | 0 | 4.53 | 5.52 |
| full | F4 +edge guard (default), RANSAC+refit | 30.5 | 464 | 0.991 | 0 | 4.43 | 5.40 |
| full | F5 +edge band 10 cm, RANSAC+refit | 30.5 | 464 | 0.991 | 0 | 4.61 | 5.67 |
| full | default without visibility, RANSAC+refit | 90.4 | 2028 | 0.971 | 0 | 11.42 | 11.59 |
| full | default without depth range, RANSAC+refit | 30.5 | 464 | 0.991 | 0 | 4.43 | 5.40 |
| full | default without LiDAR confidence, RANSAC+refit | 32.7 | 502 | 0.973 | 0 | 4.16 | 5.07 |
| full | default without edge guard, RANSAC+refit | 31.0 | 479 | 0.990 | 0 | 4.53 | 5.52 |
| full | default +raw confidence > 0.6, RANSAC+refit | 30.5 | 464 | 0.991 | 0 | 4.43 | 5.40 |
| full | F0 all tracked points, plain Kabsch | 100.0 | 2145 | 1.000 | 0 | 13.91 | 15.74 |
| full | F1 +visibility/confidence flag, plain Kabsch | 33.2 | 519 | 1.000 | 0 | 3.40 | 4.35 |
| full | F2 +depth range, plain Kabsch | 33.2 | 519 | 1.000 | 0 | 3.40 | 4.35 |
| full | F3 +LiDAR confidence, plain Kabsch | 31.0 | 479 | 1.000 | 0 | 4.23 | 5.31 |
| full | F4 +edge guard (default), plain Kabsch | 30.5 | 464 | 1.000 | 0 | 4.26 | 5.31 |
| full | F5 +edge band 10 cm, plain Kabsch | 30.5 | 464 | 1.000 | 0 | 4.24 | 5.29 |
| full | default without visibility, plain Kabsch | 90.4 | 2028 | 1.000 | 0 | 11.82 | 11.83 |
| full | default without depth range, plain Kabsch | 30.5 | 464 | 1.000 | 0 | 4.26 | 5.31 |
| full | default without LiDAR confidence, plain Kabsch | 32.7 | 502 | 1.000 | 0 | 3.39 | 4.29 |
| full | default without edge guard, plain Kabsch | 31.0 | 479 | 1.000 | 0 | 4.23 | 5.31 |
| full | default +raw confidence > 0.6, plain Kabsch | 30.5 | 464 | 1.000 | 0 | 4.26 | 5.31 |
