# Which points to use: cap01_14pro

Design question (a): which points to use. Written by `scripts/exp_points.py`.

Ladder F0..F5 adds one filter at a time (F4 is the default pipeline setting); the leave-one-out rows remove one filter from the default set; the add-on row adds the raw tracker-confidence filter. Each filter set is run with the default solver (RANSAC-Kabsch with inlier re-fit) and with plain Kabsch. Chaining: keyframe, step 5. "kept %" is the share of the "all tracked" observations (started, inside the image, valid depth) that the filter set lets through.

**The references are not ground truth.** `pi3x_k`, `vggt`, `mapanything_*` are camera poses predicted by 3D models on about every 10th frame (pseudo ground truth, compared after Sim3 alignment; `pi3x_k` is the primary one). `arkit` is the phone's own visual-inertial odometry (compared after SE3 and after Sim3 alignment). Errors are RMSE; lower is better. With this few segments the tables show per-segment values and wins/losses only; no significance is claimed.

![points](points.png)

Figure: ATE vs primary pseudo-GT, Sim3 (cm) along the filter ladder for the two solvers (same log axis in both panels), and the share of observations each step keeps. The reference is not ground truth.

### ATE vs `pi3x_k` (pseudo-GT, a reference, not ground truth), SIM3 alignment, cm

| variant | easy | medium | hard | mean | W/L/T vs F4_edge_guard__ransac |
|---|---:|---:|---:|---:|---:|
| F0 all tracked points, RANSAC+refit | 7.69 | 6.44 | 12.78 | 8.97 | 0/3/0 |
| F1 +visibility/confidence flag, RANSAC+refit | 4.52 | 3.06 | 3.90 | 3.83 | 1/2/0 |
| F2 +depth range, RANSAC+refit | 4.52 | 3.09 | 3.82 | 3.81 | 2/1/0 |
| F3 +LiDAR confidence, RANSAC+refit | 4.40 | 3.32 | 3.84 | 3.85 | 1/2/0 |
| F4 +edge guard (default), RANSAC+refit | 4.39 | 3.31 | 3.86 | 3.85 | reference |
| F5 +edge band 10 cm, RANSAC+refit | 4.33 | 4.14 | 3.48 | 3.98 | 2/1/0 |
| default without visibility, RANSAC+refit | 7.93 | 6.95 | 12.51 | 9.13 | 0/3/0 |
| default without depth range, RANSAC+refit | 4.39 | 3.31 | 3.83 | 3.84 | 1/0/2 |
| default without LiDAR confidence, RANSAC+refit | 4.57 | 3.08 | 3.84 | 3.83 | 2/1/0 |
| default without edge guard, RANSAC+refit | 4.40 | 3.32 | 3.84 | 3.85 | 1/2/0 |
| default +raw confidence > 0.6, RANSAC+refit | 4.39 | 3.31 | 3.86 | 3.85 | 0/0/3 |
| F0 all tracked points, plain Kabsch | 88.06 | 45.88 | 67.95 | 67.30 | 0/3/0 |
| F1 +visibility/confidence flag, plain Kabsch | 13.42 | 10.54 | 17.10 | 13.69 | 0/3/0 |
| F2 +depth range, plain Kabsch | 13.68 | 9.17 | 17.15 | 13.33 | 0/3/0 |
| F3 +LiDAR confidence, plain Kabsch | 5.06 | 2.92 | 6.99 | 4.99 | 1/2/0 |
| F4 +edge guard (default), plain Kabsch | 4.97 | 2.94 | 6.96 | 4.96 | 1/2/0 |
| F5 +edge band 10 cm, plain Kabsch | 5.05 | 3.07 | 5.09 | 4.40 | 1/2/0 |
| default without visibility, plain Kabsch | 29.27 | 32.11 | 69.06 | 43.48 | 0/3/0 |
| default without depth range, plain Kabsch | 4.97 | 2.95 | 6.99 | 4.97 | 1/2/0 |
| default without LiDAR confidence, plain Kabsch | 12.87 | 10.21 | 12.59 | 11.89 | 0/3/0 |
| default without edge guard, plain Kabsch | 5.06 | 2.92 | 6.99 | 4.99 | 1/2/0 |
| default +raw confidence > 0.6, plain Kabsch | 4.97 | 2.94 | 6.96 | 4.96 | 1/2/0 |

### ATE vs `mapanything_k` (pseudo-GT, a reference, not ground truth), SIM3 alignment, cm

| variant | easy | medium | hard | mean | W/L/T vs F4_edge_guard__ransac |
|---|---:|---:|---:|---:|---:|
| F0 all tracked points, RANSAC+refit | 8.30 | 8.89 | 34.44 | 17.21 | 0/3/0 |
| F1 +visibility/confidence flag, RANSAC+refit | 7.63 | 6.87 | 31.66 | 15.39 | 3/0/0 |
| F2 +depth range, RANSAC+refit | 7.63 | 6.88 | 31.63 | 15.38 | 3/0/0 |
| F3 +LiDAR confidence, RANSAC+refit | 7.79 | 7.18 | 31.75 | 15.57 | 1/1/1 |
| F4 +edge guard (default), RANSAC+refit | 7.79 | 7.09 | 31.78 | 15.56 | reference |
| F5 +edge band 10 cm, RANSAC+refit | 7.84 | 7.13 | 31.32 | 15.43 | 1/2/0 |
| default without visibility, RANSAC+refit | 8.72 | 9.80 | 34.28 | 17.60 | 0/3/0 |
| default without depth range, RANSAC+refit | 7.79 | 7.09 | 31.73 | 15.54 | 1/0/2 |
| default without LiDAR confidence, RANSAC+refit | 7.62 | 6.79 | 31.66 | 15.35 | 3/0/0 |
| default without edge guard, RANSAC+refit | 7.79 | 7.18 | 31.75 | 15.57 | 1/1/1 |
| default +raw confidence > 0.6, RANSAC+refit | 7.79 | 7.09 | 31.78 | 15.56 | 0/0/3 |
| F0 all tracked points, plain Kabsch | 74.11 | 45.87 | 64.30 | 61.43 | 0/3/0 |
| F1 +visibility/confidence flag, plain Kabsch | 13.17 | 9.41 | 36.12 | 19.56 | 0/3/0 |
| F2 +depth range, plain Kabsch | 12.92 | 9.06 | 36.48 | 19.49 | 0/3/0 |
| F3 +LiDAR confidence, plain Kabsch | 7.65 | 6.77 | 32.92 | 15.78 | 2/1/0 |
| F4 +edge guard (default), plain Kabsch | 7.76 | 6.72 | 32.85 | 15.78 | 2/1/0 |
| F5 +edge band 10 cm, plain Kabsch | 7.84 | 6.67 | 31.43 | 15.31 | 2/1/0 |
| default without visibility, plain Kabsch | 19.75 | 30.83 | 69.82 | 40.13 | 0/3/0 |
| default without depth range, plain Kabsch | 7.76 | 6.73 | 32.87 | 15.79 | 2/1/0 |
| default without LiDAR confidence, plain Kabsch | 12.20 | 9.25 | 34.21 | 18.55 | 0/3/0 |
| default without edge guard, plain Kabsch | 7.65 | 6.77 | 32.92 | 15.78 | 2/1/0 |
| default +raw confidence > 0.6, plain Kabsch | 7.76 | 6.72 | 32.85 | 15.78 | 2/1/0 |

### ATE vs `mapanything_kd` (pseudo-GT, a reference, not ground truth), SIM3 alignment, cm

| variant | easy | medium | hard | mean | W/L/T vs F4_edge_guard__ransac |
|---|---:|---:|---:|---:|---:|
| F0 all tracked points, RANSAC+refit | 11.02 | 8.47 | 48.23 | 22.57 | 0/3/0 |
| F1 +visibility/confidence flag, RANSAC+refit | 10.27 | 5.92 | 45.47 | 20.55 | 3/0/0 |
| F2 +depth range, RANSAC+refit | 10.27 | 5.92 | 45.43 | 20.54 | 3/0/0 |
| F3 +LiDAR confidence, RANSAC+refit | 10.42 | 6.15 | 45.49 | 20.69 | 1/1/1 |
| F4 +edge guard (default), RANSAC+refit | 10.42 | 6.05 | 45.53 | 20.67 | reference |
| F5 +edge band 10 cm, RANSAC+refit | 10.49 | 6.10 | 45.14 | 20.58 | 1/2/0 |
| default without visibility, RANSAC+refit | 11.42 | 9.80 | 47.82 | 23.01 | 0/3/0 |
| default without depth range, RANSAC+refit | 10.42 | 6.05 | 45.48 | 20.65 | 1/0/2 |
| default without LiDAR confidence, RANSAC+refit | 10.25 | 5.83 | 45.46 | 20.51 | 3/0/0 |
| default without edge guard, RANSAC+refit | 10.42 | 6.15 | 45.49 | 20.69 | 1/1/1 |
| default +raw confidence > 0.6, RANSAC+refit | 10.42 | 6.05 | 45.53 | 20.67 | 0/0/3 |
| F0 all tracked points, plain Kabsch | 80.79 | 50.26 | 81.11 | 70.72 | 0/3/0 |
| F1 +visibility/confidence flag, plain Kabsch | 16.00 | 10.64 | 49.96 | 25.53 | 0/3/0 |
| F2 +depth range, plain Kabsch | 15.57 | 10.17 | 50.29 | 25.34 | 0/3/0 |
| F3 +LiDAR confidence, plain Kabsch | 10.19 | 6.09 | 46.31 | 20.86 | 1/2/0 |
| F4 +edge guard (default), plain Kabsch | 10.32 | 6.07 | 46.25 | 20.88 | 1/2/0 |
| F5 +edge band 10 cm, plain Kabsch | 10.43 | 6.36 | 45.32 | 20.70 | 1/2/0 |
| default without visibility, plain Kabsch | 22.31 | 34.68 | 86.35 | 47.78 | 0/3/0 |
| default without depth range, plain Kabsch | 10.32 | 6.07 | 46.26 | 20.88 | 1/2/0 |
| default without LiDAR confidence, plain Kabsch | 14.82 | 10.60 | 47.89 | 24.44 | 0/3/0 |
| default without edge guard, plain Kabsch | 10.19 | 6.09 | 46.31 | 20.86 | 1/2/0 |
| default +raw confidence > 0.6, plain Kabsch | 10.32 | 6.07 | 46.25 | 20.88 | 1/2/0 |

### ATE vs `vggt` (pseudo-GT, a reference, not ground truth), SIM3 alignment, cm

| variant | easy | medium | hard | mean | W/L/T vs F4_edge_guard__ransac |
|---|---:|---:|---:|---:|---:|
| F0 all tracked points, RANSAC+refit | 9.36 | 6.14 | 42.51 | 19.34 | 0/3/0 |
| F1 +visibility/confidence flag, RANSAC+refit | 7.30 | 3.19 | 42.00 | 17.50 | 2/1/0 |
| F2 +depth range, RANSAC+refit | 7.30 | 3.21 | 42.01 | 17.51 | 2/1/0 |
| F3 +LiDAR confidence, RANSAC+refit | 7.16 | 3.39 | 42.02 | 17.52 | 1/2/0 |
| F4 +edge guard (default), RANSAC+refit | 7.15 | 3.38 | 42.03 | 17.52 | reference |
| F5 +edge band 10 cm, RANSAC+refit | 7.08 | 4.17 | 41.99 | 17.75 | 2/1/0 |
| default without visibility, RANSAC+refit | 9.49 | 6.50 | 42.38 | 19.46 | 0/3/0 |
| default without depth range, RANSAC+refit | 7.15 | 3.38 | 42.02 | 17.52 | 1/0/2 |
| default without LiDAR confidence, RANSAC+refit | 7.35 | 3.22 | 42.00 | 17.53 | 2/1/0 |
| default without edge guard, RANSAC+refit | 7.16 | 3.39 | 42.02 | 17.52 | 1/2/0 |
| default +raw confidence > 0.6, RANSAC+refit | 7.15 | 3.38 | 42.03 | 17.52 | 0/0/3 |
| F0 all tracked points, plain Kabsch | 87.66 | 45.78 | 41.07 | 58.17 | 1/2/0 |
| F1 +visibility/confidence flag, plain Kabsch | 15.50 | 10.89 | 43.48 | 23.29 | 0/3/0 |
| F2 +depth range, plain Kabsch | 15.93 | 9.48 | 43.63 | 23.01 | 0/3/0 |
| F3 +LiDAR confidence, plain Kabsch | 7.80 | 3.07 | 42.47 | 17.78 | 1/2/0 |
| F4 +edge guard (default), plain Kabsch | 7.74 | 3.10 | 42.46 | 17.77 | 1/2/0 |
| F5 +edge band 10 cm, plain Kabsch | 7.83 | 3.25 | 42.28 | 17.79 | 1/2/0 |
| default without visibility, plain Kabsch | 28.94 | 32.10 | 44.85 | 35.30 | 0/3/0 |
| default without depth range, plain Kabsch | 7.74 | 3.11 | 42.47 | 17.77 | 1/2/0 |
| default without LiDAR confidence, plain Kabsch | 15.10 | 10.61 | 43.24 | 22.99 | 0/3/0 |
| default without edge guard, plain Kabsch | 7.80 | 3.07 | 42.47 | 17.78 | 1/2/0 |
| default +raw confidence > 0.6, plain Kabsch | 7.74 | 3.10 | 42.46 | 17.77 | 1/2/0 |

### ATE vs `arkit` (the phone's own odometry, a reference, not ground truth), SE3 alignment, cm

| variant | easy | medium | hard | mean | W/L/T vs F4_edge_guard__ransac |
|---|---:|---:|---:|---:|---:|
| F0 all tracked points, RANSAC+refit | 16.02 | 12.92 | 33.58 | 20.84 | 0/3/0 |
| F1 +visibility/confidence flag, RANSAC+refit | 2.86 | 3.41 | 9.31 | 5.19 | 1/2/0 |
| F2 +depth range, RANSAC+refit | 2.85 | 3.43 | 9.11 | 5.13 | 1/2/0 |
| F3 +LiDAR confidence, RANSAC+refit | 2.48 | 3.71 | 8.43 | 4.87 | 1/0/2 |
| F4 +edge guard (default), RANSAC+refit | 2.48 | 3.71 | 8.65 | 4.94 | reference |
| F5 +edge band 10 cm, RANSAC+refit | 2.37 | 4.70 | 6.30 | 4.45 | 2/1/0 |
| default without visibility, RANSAC+refit | 15.81 | 12.26 | 33.40 | 20.49 | 0/3/0 |
| default without depth range, RANSAC+refit | 2.48 | 3.71 | 8.44 | 4.87 | 1/0/2 |
| default without LiDAR confidence, RANSAC+refit | 2.89 | 3.39 | 9.16 | 5.15 | 1/2/0 |
| default without edge guard, RANSAC+refit | 2.48 | 3.71 | 8.43 | 4.87 | 1/0/2 |
| default +raw confidence > 0.6, RANSAC+refit | 2.48 | 3.71 | 8.65 | 4.94 | 0/0/3 |
| F0 all tracked points, plain Kabsch | 97.94 | 47.11 | 69.01 | 71.35 | 0/3/0 |
| F1 +visibility/confidence flag, plain Kabsch | 22.59 | 13.54 | 25.22 | 20.45 | 0/3/0 |
| F2 +depth range, plain Kabsch | 23.93 | 12.11 | 24.20 | 20.08 | 0/3/0 |
| F3 +LiDAR confidence, plain Kabsch | 3.74 | 3.44 | 13.17 | 6.79 | 1/2/0 |
| F4 +edge guard (default), plain Kabsch | 3.65 | 3.48 | 13.42 | 6.85 | 1/2/0 |
| F5 +edge band 10 cm, plain Kabsch | 3.02 | 3.43 | 6.61 | 4.35 | 2/1/0 |
| default without visibility, plain Kabsch | 74.23 | 34.59 | 73.88 | 60.90 | 0/3/0 |
| default without depth range, plain Kabsch | 3.65 | 3.49 | 13.45 | 6.87 | 1/2/0 |
| default without LiDAR confidence, plain Kabsch | 21.42 | 16.16 | 16.91 | 18.17 | 0/3/0 |
| default without edge guard, plain Kabsch | 3.74 | 3.44 | 13.17 | 6.79 | 1/2/0 |
| default +raw confidence > 0.6, plain Kabsch | 3.65 | 3.48 | 13.42 | 6.85 | 1/2/0 |

### ATE vs `arkit` (the phone's own odometry, a reference, not ground truth), SIM3 alignment, cm

| variant | easy | medium | hard | mean | W/L/T vs F4_edge_guard__ransac |
|---|---:|---:|---:|---:|---:|
| F0 all tracked points, RANSAC+refit | 5.53 | 7.02 | 11.92 | 8.16 | 0/3/0 |
| F1 +visibility/confidence flag, RANSAC+refit | 2.23 | 3.34 | 2.85 | 2.81 | 1/2/0 |
| F2 +depth range, RANSAC+refit | 2.23 | 3.36 | 2.75 | 2.78 | 1/2/0 |
| F3 +LiDAR confidence, RANSAC+refit | 2.13 | 3.68 | 2.72 | 2.84 | 1/2/0 |
| F4 +edge guard (default), RANSAC+refit | 2.11 | 3.67 | 2.74 | 2.84 | reference |
| F5 +edge band 10 cm, RANSAC+refit | 2.01 | 4.43 | 2.55 | 3.00 | 2/1/0 |
| default without visibility, RANSAC+refit | 5.94 | 7.60 | 11.78 | 8.44 | 0/3/0 |
| default without depth range, RANSAC+refit | 2.11 | 3.67 | 2.71 | 2.83 | 1/0/2 |
| default without LiDAR confidence, RANSAC+refit | 2.27 | 3.34 | 2.76 | 2.79 | 1/2/0 |
| default without edge guard, RANSAC+refit | 2.13 | 3.68 | 2.72 | 2.84 | 1/2/0 |
| default +raw confidence > 0.6, RANSAC+refit | 2.11 | 3.67 | 2.74 | 2.84 | 0/0/3 |
| F0 all tracked points, plain Kabsch | 88.19 | 45.09 | 64.58 | 65.95 | 0/3/0 |
| F1 +visibility/confidence flag, plain Kabsch | 12.18 | 10.10 | 15.73 | 12.67 | 0/3/0 |
| F2 +depth range, plain Kabsch | 13.17 | 8.81 | 15.43 | 12.47 | 0/3/0 |
| F3 +LiDAR confidence, plain Kabsch | 2.81 | 3.31 | 5.68 | 3.94 | 1/2/0 |
| F4 +edge guard (default), plain Kabsch | 2.72 | 3.32 | 5.66 | 3.90 | 1/2/0 |
| F5 +edge band 10 cm, plain Kabsch | 2.61 | 3.29 | 3.87 | 3.26 | 1/2/0 |
| default without visibility, plain Kabsch | 27.42 | 31.27 | 66.52 | 41.74 | 0/3/0 |
| default without depth range, plain Kabsch | 2.72 | 3.32 | 5.68 | 3.91 | 1/2/0 |
| default without LiDAR confidence, plain Kabsch | 12.35 | 9.83 | 11.06 | 11.08 | 0/3/0 |
| default without edge guard, plain Kabsch | 2.81 | 3.31 | 5.68 | 3.94 | 1/2/0 |
| default +raw confidence > 0.6, plain Kabsch | 2.72 | 3.32 | 5.66 | 3.90 | 1/2/0 |

### RPE translation over one reference step (about 10 frames), cm, vs the primary pseudo-GT (Sim3-aligned)

| variant | easy | medium | hard | mean |
|---|---:|---:|---:|---:|
| F0 all tracked points, RANSAC+refit | 2.06 | 2.55 | 4.07 | 2.89 |
| F1 +visibility/confidence flag, RANSAC+refit | 1.64 | 1.33 | 2.27 | 1.75 |
| F2 +depth range, RANSAC+refit | 1.65 | 1.33 | 2.25 | 1.74 |
| F3 +LiDAR confidence, RANSAC+refit | 1.59 | 1.39 | 2.24 | 1.74 |
| F4 +edge guard (default), RANSAC+refit | 1.59 | 1.42 | 2.28 | 1.76 |
| F5 +edge band 10 cm, RANSAC+refit | 1.61 | 1.65 | 2.28 | 1.84 |
| default without visibility, RANSAC+refit | 2.06 | 3.22 | 4.09 | 3.12 |
| default without depth range, RANSAC+refit | 1.59 | 1.42 | 2.24 | 1.75 |
| default without LiDAR confidence, RANSAC+refit | 1.66 | 1.32 | 2.28 | 1.75 |
| default without edge guard, RANSAC+refit | 1.59 | 1.39 | 2.24 | 1.74 |
| default +raw confidence > 0.6, RANSAC+refit | 1.59 | 1.42 | 2.28 | 1.76 |
| F0 all tracked points, plain Kabsch | 34.78 | 18.23 | 19.88 | 24.30 |
| F1 +visibility/confidence flag, plain Kabsch | 10.44 | 7.14 | 7.63 | 8.40 |
| F2 +depth range, plain Kabsch | 8.71 | 7.06 | 7.69 | 7.82 |
| F3 +LiDAR confidence, plain Kabsch | 1.86 | 1.59 | 2.74 | 2.06 |
| F4 +edge guard (default), plain Kabsch | 1.85 | 1.58 | 2.73 | 2.05 |
| F5 +edge band 10 cm, plain Kabsch | 1.79 | 1.71 | 2.32 | 1.94 |
| default without visibility, plain Kabsch | 15.89 | 13.13 | 16.87 | 15.30 |
| default without depth range, plain Kabsch | 1.85 | 1.59 | 2.74 | 2.06 |
| default without LiDAR confidence, plain Kabsch | 8.48 | 7.03 | 6.16 | 7.22 |
| default without edge guard, plain Kabsch | 1.86 | 1.59 | 2.74 | 2.06 |
| default +raw confidence > 0.6, plain Kabsch | 1.85 | 1.58 | 2.73 | 2.05 |

### RPE rotation over one reference step, deg, vs the primary pseudo-GT (Sim3-aligned)

| variant | easy | medium | hard | mean |
|---|---:|---:|---:|---:|
| F0 all tracked points, RANSAC+refit | 0.694 | 1.095 | 0.902 | 0.897 |
| F1 +visibility/confidence flag, RANSAC+refit | 0.373 | 0.445 | 0.461 | 0.426 |
| F2 +depth range, RANSAC+refit | 0.374 | 0.445 | 0.457 | 0.425 |
| F3 +LiDAR confidence, RANSAC+refit | 0.330 | 0.458 | 0.447 | 0.412 |
| F4 +edge guard (default), RANSAC+refit | 0.331 | 0.470 | 0.455 | 0.419 |
| F5 +edge band 10 cm, RANSAC+refit | 0.337 | 0.613 | 0.544 | 0.498 |
| default without visibility, RANSAC+refit | 0.738 | 1.381 | 0.869 | 0.996 |
| default without depth range, RANSAC+refit | 0.331 | 0.470 | 0.448 | 0.416 |
| default without LiDAR confidence, RANSAC+refit | 0.377 | 0.447 | 0.467 | 0.430 |
| default without edge guard, RANSAC+refit | 0.330 | 0.458 | 0.447 | 0.412 |
| default +raw confidence > 0.6, RANSAC+refit | 0.331 | 0.470 | 0.455 | 0.419 |
| F0 all tracked points, plain Kabsch | 4.169 | 9.108 | 3.706 | 5.661 |
| F1 +visibility/confidence flag, plain Kabsch | 3.605 | 2.274 | 1.267 | 2.382 |
| F2 +depth range, plain Kabsch | 2.980 | 2.265 | 1.322 | 2.189 |
| F3 +LiDAR confidence, plain Kabsch | 0.471 | 0.552 | 0.549 | 0.524 |
| F4 +edge guard (default), plain Kabsch | 0.467 | 0.543 | 0.544 | 0.518 |
| F5 +edge band 10 cm, plain Kabsch | 0.430 | 0.675 | 0.576 | 0.560 |
| default without visibility, plain Kabsch | 2.664 | 7.188 | 2.700 | 4.184 |
| default without depth range, plain Kabsch | 0.467 | 0.544 | 0.547 | 0.520 |
| default without LiDAR confidence, plain Kabsch | 2.854 | 2.386 | 1.092 | 2.111 |
| default without edge guard, plain Kabsch | 0.471 | 0.552 | 0.549 | 0.524 |
| default +raw confidence > 0.6, plain Kabsch | 0.467 | 0.543 | 0.544 | 0.518 |

### RPE translation over about 1 s, cm, vs the primary pseudo-GT (Sim3-aligned)

| variant | easy | medium | hard | mean |
|---|---:|---:|---:|---:|
| F0 all tracked points, RANSAC+refit | 4.25 | 5.98 | 9.33 | 6.52 |
| F1 +visibility/confidence flag, RANSAC+refit | 3.09 | 2.59 | 3.45 | 3.04 |
| F2 +depth range, RANSAC+refit | 3.10 | 2.59 | 3.39 | 3.03 |
| F3 +LiDAR confidence, RANSAC+refit | 2.84 | 2.72 | 3.36 | 2.97 |
| F4 +edge guard (default), RANSAC+refit | 2.84 | 2.75 | 3.40 | 3.00 |
| F5 +edge band 10 cm, RANSAC+refit | 2.86 | 3.28 | 3.55 | 3.23 |
| default without visibility, RANSAC+refit | 4.18 | 6.12 | 9.41 | 6.57 |
| default without depth range, RANSAC+refit | 2.84 | 2.75 | 3.35 | 2.98 |
| default without LiDAR confidence, RANSAC+refit | 3.12 | 2.61 | 3.43 | 3.06 |
| default without edge guard, RANSAC+refit | 2.84 | 2.72 | 3.36 | 2.97 |
| default +raw confidence > 0.6, RANSAC+refit | 2.84 | 2.75 | 3.40 | 3.00 |
| F0 all tracked points, plain Kabsch | 58.99 | 42.20 | 51.76 | 50.98 |
| F1 +visibility/confidence flag, plain Kabsch | 14.67 | 11.23 | 14.66 | 13.52 |
| F2 +depth range, plain Kabsch | 14.31 | 10.31 | 14.83 | 13.15 |
| F3 +LiDAR confidence, plain Kabsch | 3.43 | 3.06 | 5.07 | 3.86 |
| F4 +edge guard (default), plain Kabsch | 3.37 | 3.14 | 5.05 | 3.85 |
| F5 +edge band 10 cm, plain Kabsch | 3.35 | 3.33 | 4.31 | 3.67 |
| default without visibility, plain Kabsch | 33.66 | 30.77 | 44.18 | 36.20 |
| default without depth range, plain Kabsch | 3.37 | 3.16 | 5.06 | 3.86 |
| default without LiDAR confidence, plain Kabsch | 13.69 | 10.25 | 11.34 | 11.76 |
| default without edge guard, plain Kabsch | 3.43 | 3.06 | 5.07 | 3.86 |
| default +raw confidence > 0.6, plain Kabsch | 3.37 | 3.14 | 5.05 | 3.85 |

### RPE rotation over about 1 s, deg, vs the primary pseudo-GT (Sim3-aligned)

| variant | easy | medium | hard | mean |
|---|---:|---:|---:|---:|
| F0 all tracked points, RANSAC+refit | 1.816 | 2.547 | 2.353 | 2.239 |
| F1 +visibility/confidence flag, RANSAC+refit | 0.892 | 0.907 | 0.887 | 0.895 |
| F2 +depth range, RANSAC+refit | 0.892 | 0.909 | 0.868 | 0.890 |
| F3 +LiDAR confidence, RANSAC+refit | 0.811 | 0.965 | 0.807 | 0.861 |
| F4 +edge guard (default), RANSAC+refit | 0.811 | 0.977 | 0.825 | 0.871 |
| F5 +edge band 10 cm, RANSAC+refit | 0.807 | 1.282 | 0.961 | 1.017 |
| default without visibility, RANSAC+refit | 1.922 | 2.536 | 2.239 | 2.232 |
| default without depth range, RANSAC+refit | 0.811 | 0.977 | 0.808 | 0.865 |
| default without LiDAR confidence, RANSAC+refit | 0.899 | 0.920 | 0.885 | 0.901 |
| default without edge guard, RANSAC+refit | 0.811 | 0.965 | 0.807 | 0.861 |
| default +raw confidence > 0.6, RANSAC+refit | 0.811 | 0.977 | 0.825 | 0.871 |
| F0 all tracked points, plain Kabsch | 7.213 | 23.084 | 9.027 | 13.108 |
| F1 +visibility/confidence flag, plain Kabsch | 4.767 | 3.616 | 2.581 | 3.655 |
| F2 +depth range, plain Kabsch | 4.714 | 3.361 | 2.662 | 3.579 |
| F3 +LiDAR confidence, plain Kabsch | 1.136 | 1.133 | 1.072 | 1.113 |
| F4 +edge guard (default), plain Kabsch | 1.114 | 1.140 | 1.070 | 1.108 |
| F5 +edge band 10 cm, plain Kabsch | 1.039 | 1.384 | 1.085 | 1.170 |
| default without visibility, plain Kabsch | 6.308 | 18.165 | 6.895 | 10.456 |
| default without depth range, plain Kabsch | 1.114 | 1.145 | 1.073 | 1.111 |
| default without LiDAR confidence, plain Kabsch | 4.473 | 3.515 | 2.088 | 3.359 |
| default without edge guard, plain Kabsch | 1.136 | 1.133 | 1.072 | 1.113 |
| default +raw confidence > 0.6, plain Kabsch | 1.114 | 1.140 | 1.070 | 1.108 |

### Observations kept, points per pair and failures

The inlier ratio of plain Kabsch is 1 by definition (it uses every point).

| segment | variant | kept % | median points / pair | median inlier ratio | failed pairs | ATE primary pseudo-GT Sim3 cm | ATE ARKit SE3 cm |
|---|---|---:|---:|---:|---:|---:|---:|
| easy | F0 all tracked points, RANSAC+refit | 100.0 | 2072 | 0.738 | 0 | 7.69 | 16.02 |
| easy | F1 +visibility/confidence flag, RANSAC+refit | 39.4 | 742 | 0.851 | 0 | 4.52 | 2.86 |
| easy | F2 +depth range, RANSAC+refit | 39.4 | 742 | 0.851 | 0 | 4.52 | 2.85 |
| easy | F3 +LiDAR confidence, RANSAC+refit | 31.3 | 555 | 0.944 | 0 | 4.40 | 2.48 |
| easy | F4 +edge guard (default), RANSAC+refit | 31.1 | 552 | 0.948 | 0 | 4.39 | 2.48 |
| easy | F5 +edge band 10 cm, RANSAC+refit | 28.9 | 521 | 0.970 | 0 | 4.33 | 2.37 |
| easy | default without visibility, RANSAC+refit | 79.0 | 1519 | 0.857 | 0 | 7.93 | 15.81 |
| easy | default without depth range, RANSAC+refit | 31.1 | 552 | 0.948 | 0 | 4.39 | 2.48 |
| easy | default without LiDAR confidence, RANSAC+refit | 38.3 | 714 | 0.869 | 0 | 4.57 | 2.89 |
| easy | default without edge guard, RANSAC+refit | 31.3 | 555 | 0.944 | 0 | 4.40 | 2.48 |
| easy | default +raw confidence > 0.6, RANSAC+refit | 31.1 | 552 | 0.948 | 0 | 4.39 | 2.48 |
| easy | F0 all tracked points, plain Kabsch | 100.0 | 2072 | 1.000 | 0 | 88.06 | 97.94 |
| easy | F1 +visibility/confidence flag, plain Kabsch | 39.4 | 742 | 1.000 | 0 | 13.42 | 22.59 |
| easy | F2 +depth range, plain Kabsch | 39.4 | 742 | 1.000 | 0 | 13.68 | 23.93 |
| easy | F3 +LiDAR confidence, plain Kabsch | 31.3 | 555 | 1.000 | 0 | 5.06 | 3.74 |
| easy | F4 +edge guard (default), plain Kabsch | 31.1 | 552 | 1.000 | 0 | 4.97 | 3.65 |
| easy | F5 +edge band 10 cm, plain Kabsch | 28.9 | 521 | 1.000 | 0 | 5.05 | 3.02 |
| easy | default without visibility, plain Kabsch | 79.0 | 1519 | 1.000 | 0 | 29.27 | 74.23 |
| easy | default without depth range, plain Kabsch | 31.1 | 552 | 1.000 | 0 | 4.97 | 3.65 |
| easy | default without LiDAR confidence, plain Kabsch | 38.3 | 714 | 1.000 | 0 | 12.87 | 21.42 |
| easy | default without edge guard, plain Kabsch | 31.3 | 555 | 1.000 | 0 | 5.06 | 3.74 |
| easy | default +raw confidence > 0.6, plain Kabsch | 31.1 | 552 | 1.000 | 0 | 4.97 | 3.65 |
| medium | F0 all tracked points, RANSAC+refit | 100.0 | 2065 | 0.666 | 2 | 6.44 | 12.92 |
| medium | F1 +visibility/confidence flag, RANSAC+refit | 30.7 | 396 | 0.820 | 0 | 3.06 | 3.41 |
| medium | F2 +depth range, RANSAC+refit | 30.6 | 395 | 0.822 | 0 | 3.09 | 3.43 |
| medium | F3 +LiDAR confidence, RANSAC+refit | 24.9 | 296 | 0.928 | 0 | 3.32 | 3.71 |
| medium | F4 +edge guard (default), RANSAC+refit | 24.6 | 292 | 0.934 | 0 | 3.31 | 3.71 |
| medium | F5 +edge band 10 cm, RANSAC+refit | 18.6 | 215 | 0.975 | 0 | 4.14 | 4.70 |
| medium | default without visibility, RANSAC+refit | 79.1 | 1381 | 0.793 | 4 | 6.95 | 12.26 |
| medium | default without depth range, RANSAC+refit | 24.6 | 292 | 0.934 | 0 | 3.31 | 3.71 |
| medium | default without LiDAR confidence, RANSAC+refit | 29.7 | 373 | 0.853 | 0 | 3.08 | 3.39 |
| medium | default without edge guard, RANSAC+refit | 24.9 | 296 | 0.928 | 0 | 3.32 | 3.71 |
| medium | default +raw confidence > 0.6, RANSAC+refit | 24.6 | 292 | 0.934 | 0 | 3.31 | 3.71 |
| medium | F0 all tracked points, plain Kabsch | 100.0 | 2065 | 1.000 | 0 | 45.88 | 47.11 |
| medium | F1 +visibility/confidence flag, plain Kabsch | 30.7 | 396 | 1.000 | 0 | 10.54 | 13.54 |
| medium | F2 +depth range, plain Kabsch | 30.6 | 395 | 1.000 | 0 | 9.17 | 12.11 |
| medium | F3 +LiDAR confidence, plain Kabsch | 24.9 | 296 | 1.000 | 0 | 2.92 | 3.44 |
| medium | F4 +edge guard (default), plain Kabsch | 24.6 | 292 | 1.000 | 0 | 2.94 | 3.48 |
| medium | F5 +edge band 10 cm, plain Kabsch | 18.6 | 215 | 1.000 | 0 | 3.07 | 3.43 |
| medium | default without visibility, plain Kabsch | 79.1 | 1381 | 1.000 | 0 | 32.11 | 34.59 |
| medium | default without depth range, plain Kabsch | 24.6 | 292 | 1.000 | 0 | 2.95 | 3.49 |
| medium | default without LiDAR confidence, plain Kabsch | 29.7 | 373 | 1.000 | 0 | 10.21 | 16.16 |
| medium | default without edge guard, plain Kabsch | 24.9 | 296 | 1.000 | 0 | 2.92 | 3.44 |
| medium | default +raw confidence > 0.6, plain Kabsch | 24.6 | 292 | 1.000 | 0 | 2.94 | 3.48 |
| hard | F0 all tracked points, RANSAC+refit | 100.0 | 1998 | 0.704 | 1 | 12.78 | 33.58 |
| hard | F1 +visibility/confidence flag, RANSAC+refit | 36.6 | 684 | 0.751 | 0 | 3.90 | 9.31 |
| hard | F2 +depth range, RANSAC+refit | 36.5 | 682 | 0.755 | 0 | 3.82 | 9.11 |
| hard | F3 +LiDAR confidence, RANSAC+refit | 28.6 | 538 | 0.899 | 0 | 3.84 | 8.43 |
| hard | F4 +edge guard (default), RANSAC+refit | 28.6 | 538 | 0.899 | 0 | 3.86 | 8.65 |
| hard | F5 +edge band 10 cm, RANSAC+refit | 19.9 | 368 | 0.965 | 0 | 3.48 | 6.30 |
| hard | default without visibility, RANSAC+refit | 78.1 | 1567 | 0.832 | 0 | 12.51 | 33.40 |
| hard | default without depth range, RANSAC+refit | 28.6 | 538 | 0.899 | 0 | 3.83 | 8.44 |
| hard | default without LiDAR confidence, RANSAC+refit | 35.6 | 648 | 0.782 | 0 | 3.84 | 9.16 |
| hard | default without edge guard, RANSAC+refit | 28.6 | 538 | 0.899 | 0 | 3.84 | 8.43 |
| hard | default +raw confidence > 0.6, RANSAC+refit | 28.6 | 538 | 0.899 | 0 | 3.86 | 8.65 |
| hard | F0 all tracked points, plain Kabsch | 100.0 | 1998 | 1.000 | 0 | 67.95 | 69.01 |
| hard | F1 +visibility/confidence flag, plain Kabsch | 36.6 | 684 | 1.000 | 0 | 17.10 | 25.22 |
| hard | F2 +depth range, plain Kabsch | 36.5 | 682 | 1.000 | 0 | 17.15 | 24.20 |
| hard | F3 +LiDAR confidence, plain Kabsch | 28.6 | 538 | 1.000 | 0 | 6.99 | 13.17 |
| hard | F4 +edge guard (default), plain Kabsch | 28.6 | 538 | 1.000 | 0 | 6.96 | 13.42 |
| hard | F5 +edge band 10 cm, plain Kabsch | 19.9 | 368 | 1.000 | 0 | 5.09 | 6.61 |
| hard | default without visibility, plain Kabsch | 78.1 | 1567 | 1.000 | 0 | 69.06 | 73.88 |
| hard | default without depth range, plain Kabsch | 28.6 | 538 | 1.000 | 0 | 6.99 | 13.45 |
| hard | default without LiDAR confidence, plain Kabsch | 35.6 | 648 | 1.000 | 0 | 12.59 | 16.91 |
| hard | default without edge guard, plain Kabsch | 28.6 | 538 | 1.000 | 0 | 6.99 | 13.17 |
| hard | default +raw confidence > 0.6, plain Kabsch | 28.6 | 538 | 1.000 | 0 | 6.96 | 13.42 |
