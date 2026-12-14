# How to chain poses: pooled over cap01_14pro, cap02_tabletop1, cap03_tabletop2, cap04_tabletop3

Design question (c): how to chain poses, and drift. Written by `scripts/exp_chaining.py`.

Consecutive-pair chaining against keyframe chaining (step 5, the default). The rows marked "sensitivity" vary the keyframe step to show how much the answer depends on it; they are not a tuning sweep and the default is not changed by them. Filters and solver: defaults. Drift: the estimate is aligned to the reference on the first second only; the error at the last frame is given in cm, in degrees and as a percentage of the reference path length.

**The references are not ground truth.** `pi3x_k`, `vggt`, `mapanything_*` are camera poses predicted by 3D models on about every 10th frame (pseudo ground truth, compared after Sim3 alignment; `pi3x_k` is the primary one). `arkit` is the phone's own visual-inertial odometry (compared after SE3 and after Sim3 alignment). Errors are RMSE; lower is better. With this few segments the tables show per-segment values and wins/losses only; no significance is claimed.

Pooled over 6 segments. `n` is the number of segments that have the reference; W/L/T counts segments where the variant is better / worse / tied with `keyframe_5`. Ties are decided after rounding both values to two decimals, also for degree columns, which are printed with three.

| variant | ATE vs primary pseudo-GT, Sim3 (cm): n | mean | median | W/L/T | drift vs primary pseudo-GT (% of path): n | mean | median | W/L/T | ATE vs ARKit, SE3 (cm): n | mean | median | W/L/T | drift vs ARKit (% of path): n | mean | median | W/L/T |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| consecutive pairs | 6 | 4.76 | 4.90 | 2/4/0 | 6 | 9.54 | 8.00 | 1/5/0 | 6 | 5.99 | 5.34 | 2/4/0 | 6 | 10.74 | 9.10 | 1/5/0 |
| keyframe, step 5 (default) | 6 | 3.88 | 4.13 | reference | 6 | 6.96 | 5.20 | reference | 6 | 4.86 | 4.55 | reference | 6 | 8.35 | 6.56 | reference |
| keyframe, step 3 (sensitivity) | 6 | 4.37 | 4.88 | 1/5/0 | 6 | 8.06 | 6.96 | 0/6/0 | 6 | 5.66 | 4.92 | 1/4/1 | 6 | 9.57 | 8.00 | 1/5/0 |
| keyframe, step 10 (sensitivity) | 6 | 3.82 | 3.72 | 3/3/0 | 6 | 6.67 | 3.91 | 4/2/0 | 6 | 4.46 | 4.25 | 4/2/0 | 6 | 8.15 | 5.14 | 5/1/0 |
