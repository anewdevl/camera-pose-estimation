# cap04_tabletop3: pipeline results, config `default`

Written by `scripts/run_pipeline.py`. Errors are RMSE. "RPE step" is the relative pose
error between neighbouring reference samples (about 10 frames apart for the sampled
pseudo-GT, 1 frame for ARKit), "RPE 1 s" over about one second. "drift" is the end-point translation error as
a percentage of the path length after aligning on the first second only. "scale" is the
fitted Sim3 scale, our trajectory -> reference (1 for SE3).

Units: our trajectory is aligned onto the reference and the error is measured in the
reference's frame. "metric factor" turns that into centimetres: 1 for a metric
reference; for a reference without metric scale (Pi3X, VGGT) the Sim3 scale that maps
it onto the phone's ARKit poses. It belongs to the reference, not to our trajectory.
Such a reference is therefore independent of ARKit in shape but not in scale. Where the
units column says "reference (non-metric)" no metric poses were available and the
values are in the reference's own units.
Caveat for the `mapanything_*` rows: "metres" is what that model declares, not something
checked here. On the close-range tabletop clips its poses are far from metric (the scale
that maps `mapanything_k` onto ARKit is 0.11 to 0.22 on cap02 to cap04, i.e. 4.5 to 9.4
times off; cross rows of `evaluation/metrics.csv`), so those rows are not centimetres
in any useful sense there.

**The references are not ground truth.** `pi3x_k`, `vggt`, `mapanything_*` are poses
predicted by 3D models on about every 10th frame (pseudo ground truth); `arkit` is the
phone's own visual-inertial odometry.

| segment | reference | alignment | frames | ATE cm | RPE step cm | RPE step deg | RPE 1 s cm | RPE 1 s deg | drift % of path | scale | metric factor | units |
|---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|
| full | pi3x_k | sim3 | 60 | 1.67 | 0.39 | 0.459 | 0.72 | 0.903 | 3.41 | 4.1128 | 0.2392 | metres |
| full | mapanything_k | sim3 | 60 | 12.10 | 5.11 | 1.381 | 8.99 | 2.331 | 3.27 | 4.4186 | 1.0000 | metres |
| full | mapanything_kd | sim3 | 60 | 3.47 | 1.73 | 3.125 | 2.87 | 4.838 | 3.29 | 1.0600 | 1.0000 | metres |
| full | vggt | sim3 | 60 | 1.68 | 0.49 | 0.488 | 0.83 | 1.006 | 3.49 | 1.9456 | 0.5056 | metres |
| full | arkit | se3 | 640 | 1.69 | 0.14 | 0.097 | 0.69 | 0.581 | 3.27 | 1.0000 | 1.0000 | metres |
| full | arkit | sim3 | 640 | 1.65 | 0.14 | 0.097 | 0.72 | 0.581 | 3.22 | 0.9851 | 1.0000 | metres |

| segment | frames | failed pairs | median inliers | observations kept by the filters % |
|---|---:|---:|---:|---:|
| full | 640 | 0 | 558 | 37.4 |
