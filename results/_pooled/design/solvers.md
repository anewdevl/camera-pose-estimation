# How to solve for the transform: pooled over cap01_14pro, cap02_tabletop1, cap03_tabletop2, cap04_tabletop3

Design question (b): how to solve for the transform. Written by `scripts/exp_solvers.py`.

Plain Kabsch, RANSAC without the final re-fit, and RANSAC with the re-fit on the inliers (default; threshold 3 cm, 256 iterations, seed 0), each with the default point filters and with all tracked points. Chaining: keyframe, step 5.

**The references are not ground truth.** `pi3x_k`, `vggt`, `mapanything_*` are camera poses predicted by 3D models on about every 10th frame (pseudo ground truth, compared after Sim3 alignment; `pi3x_k` is the primary one). `arkit` is the phone's own visual-inertial odometry (compared after SE3 and after Sim3 alignment). Errors are RMSE; lower is better. With this few segments the tables show per-segment values and wins/losses only; no significance is claimed.

Pooled over 6 segments. `n` is the number of segments that have the reference; W/L/T counts segments where the variant is better / worse / tied with `ransac_refit__default_filters`. Ties are decided after rounding both values to two decimals, also for degree columns, which are printed with three.

| variant | ATE vs primary pseudo-GT, Sim3 (cm): n | mean | median | W/L/T | ATE vs ARKit, SE3 (cm): n | mean | median | W/L/T |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| plain Kabsch, default filters | 6 | 4.31 | 4.41 | 3/3/0 | 6 | 5.67 | 4.48 | 3/3/0 |
| RANSAC, no re-fit, default filters | 6 | 5.91 | 6.21 | 0/6/0 | 6 | 7.56 | 6.83 | 0/6/0 |
| RANSAC + re-fit, default filters | 6 | 3.88 | 4.13 | reference | 6 | 4.86 | 4.55 | reference |
| plain Kabsch, all tracked points | 6 | 41.18 | 33.52 | 0/6/0 | 6 | 43.76 | 34.96 | 0/6/0 |
| RANSAC, no re-fit, all tracked points | 6 | 11.14 | 10.89 | 0/6/0 | 6 | 21.97 | 15.29 | 0/6/0 |
| RANSAC + re-fit, all tracked points | 6 | 9.78 | 10.28 | 0/6/0 | 6 | 15.99 | 12.41 | 0/6/0 |
