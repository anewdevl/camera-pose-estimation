# cap02_tabletop1: pipeline results, config `default`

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
| full | pi3x_k | sim3 | 60 | 5.60 | 0.92 | 2.872 | 1.53 | 5.162 | 16.28 | 7.8376 | 0.0874 | metres |
| full | mapanything_k | sim3 | 60 | 63.44 | 42.62 | 31.850 | 59.41 | 37.258 | 5.65 | 4.2995 | 1.0000 | metres |
| full | mapanything_kd | sim3 | 60 | 3.17 | 2.17 | 7.454 | 3.10 | 14.252 | 5.58 | 0.1978 | 1.0000 | metres |
| full | vggt | sim3 | 60 | 5.51 | 0.99 | 2.714 | 1.58 | 4.831 | 16.22 | 3.1777 | 0.2164 | metres |
| full | arkit | se3 | 846 | 7.26 | 0.18 | 0.387 | 1.21 | 5.215 | 19.69 | 1.0000 | 1.0000 | metres |
| full | arkit | sim3 | 846 | 5.37 | 0.14 | 0.387 | 1.57 | 5.215 | 13.88 | 0.6924 | 1.0000 | metres |

| segment | frames | failed pairs | median inliers | observations kept by the filters % |
|---|---:|---:|---:|---:|
| full | 846 | 0 | 795 | 43.9 |
