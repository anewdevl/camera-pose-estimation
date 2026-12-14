# Which points to use: pooled over cap01_14pro, cap02_tabletop1, cap03_tabletop2, cap04_tabletop3

Design question (a): which points to use. Written by `scripts/exp_points.py`.

Ladder F0..F5 adds one filter at a time (F4 is the default pipeline setting); the leave-one-out rows remove one filter from the default set; the add-on row adds the raw tracker-confidence filter. Each filter set is run with the default solver (RANSAC-Kabsch with inlier re-fit) and with plain Kabsch. Chaining: keyframe, step 5. "kept %" is the share of the "all tracked" observations (started, inside the image, valid depth) that the filter set lets through.

**The references are not ground truth.** `pi3x_k`, `vggt`, `mapanything_*` are camera poses predicted by 3D models on about every 10th frame (pseudo ground truth, compared after Sim3 alignment; `pi3x_k` is the primary one). `arkit` is the phone's own visual-inertial odometry (compared after SE3 and after Sim3 alignment). Errors are RMSE; lower is better. With this few segments the tables show per-segment values and wins/losses only; no significance is claimed.

Pooled over 6 segments. `n` is the number of segments that have the reference; W/L/T counts segments where the variant is better / worse / tied with `F4_edge_guard__ransac`. Ties are decided after rounding both values to two decimals, also for degree columns, which are printed with three.

| variant | ATE vs primary pseudo-GT, Sim3 (cm): n | mean | median | W/L/T | ATE vs ARKit, SE3 (cm): n | mean | median | W/L/T |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| F0 all tracked points, RANSAC+refit | 6 | 9.78 | 10.28 | 0/6/0 | 6 | 15.99 | 12.41 | 0/6/0 |
| F1 +visibility/confidence flag, RANSAC+refit | 6 | 3.82 | 4.05 | 3/3/0 | 6 | 5.17 | 4.31 | 3/3/0 |
| F2 +depth range, RANSAC+refit | 6 | 3.82 | 4.02 | 4/2/0 | 6 | 5.13 | 4.33 | 3/3/0 |
| F3 +LiDAR confidence, RANSAC+refit | 6 | 3.90 | 4.12 | 2/4/0 | 6 | 4.86 | 4.62 | 1/2/3 |
| F4 +edge guard (default), RANSAC+refit | 6 | 3.88 | 4.13 | reference | 6 | 4.86 | 4.55 | reference |
| F5 +edge band 10 cm, RANSAC+refit | 6 | 3.98 | 4.23 | 2/4/0 | 6 | 4.67 | 5.18 | 2/4/0 |
| default without visibility, RANSAC+refit | 6 | 10.04 | 10.71 | 0/6/0 | 6 | 15.96 | 12.06 | 0/6/0 |
| default without depth range, RANSAC+refit | 6 | 3.87 | 4.11 | 1/0/5 | 6 | 4.83 | 4.55 | 1/0/5 |
| default without LiDAR confidence, RANSAC+refit | 6 | 3.79 | 4.00 | 4/2/0 | 6 | 5.06 | 4.23 | 3/3/0 |
| default without edge guard, RANSAC+refit | 6 | 3.90 | 4.12 | 2/4/0 | 6 | 4.86 | 4.62 | 1/2/3 |
| default +raw confidence > 0.6, RANSAC+refit | 6 | 3.88 | 4.13 | 0/0/6 | 6 | 4.86 | 4.55 | 0/0/6 |
| F0 all tracked points, plain Kabsch | 6 | 41.18 | 33.52 | 0/6/0 | 6 | 43.76 | 34.96 | 0/6/0 |
| F1 +visibility/confidence flag, plain Kabsch | 6 | 8.52 | 7.19 | 2/4/0 | 6 | 12.52 | 10.00 | 2/4/0 |
| F2 +depth range, plain Kabsch | 6 | 8.35 | 6.50 | 2/4/0 | 6 | 12.33 | 9.28 | 2/4/0 |
| F3 +LiDAR confidence, plain Kabsch | 6 | 4.33 | 4.37 | 3/3/0 | 6 | 5.66 | 4.52 | 3/3/0 |
| F4 +edge guard (default), plain Kabsch | 6 | 4.31 | 4.41 | 3/3/0 | 6 | 5.67 | 4.48 | 3/3/0 |
| F5 +edge band 10 cm, plain Kabsch | 6 | 4.04 | 4.43 | 3/3/0 | 6 | 4.44 | 4.36 | 4/2/0 |
| default without visibility, plain Kabsch | 6 | 29.32 | 25.60 | 0/6/0 | 6 | 38.24 | 28.35 | 0/6/0 |
| default without depth range, plain Kabsch | 6 | 4.31 | 4.41 | 3/3/0 | 6 | 5.68 | 4.48 | 3/3/0 |
| default without LiDAR confidence, plain Kabsch | 6 | 7.55 | 7.02 | 2/4/0 | 6 | 11.26 | 11.21 | 2/4/0 |
| default without edge guard, plain Kabsch | 6 | 4.33 | 4.37 | 3/3/0 | 6 | 5.66 | 4.52 | 3/3/0 |
| default +raw confidence > 0.6, plain Kabsch | 6 | 4.31 | 4.41 | 3/3/0 | 6 | 5.67 | 4.48 | 3/3/0 |
