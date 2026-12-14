# cap03_tabletop2: pipeline results, config `default`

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
| full | pi3x_k | sim3 | 60 | 4.43 | 0.61 | 1.728 | 1.54 | 4.416 | 8.40 | 6.6406 | 0.1237 | metres |
| full | mapanything_k | sim3 | 60 | 33.77 | 5.87 | 1.966 | 13.93 | 4.978 | 7.43 | 5.9792 | 1.0000 | metres |
| full | mapanything_kd | sim3 | 60 | 6.49 | 1.55 | 3.387 | 3.03 | 6.442 | 8.84 | 0.9236 | 1.0000 | metres |
| full | vggt | sim3 | 60 | 4.40 | 0.63 | 1.602 | 1.52 | 4.100 | 8.59 | 2.6569 | 0.3093 | metres |
| full | arkit | se3 | 624 | 5.40 | 0.17 | 0.325 | 1.12 | 4.238 | 10.39 | 1.0000 | 1.0000 | metres |
| full | arkit | sim3 | 624 | 4.31 | 0.15 | 0.325 | 1.47 | 4.238 | 7.74 | 0.8244 | 1.0000 | metres |

| segment | frames | failed pairs | median inliers | observations kept by the filters % |
|---|---:|---:|---:|---:|
| full | 624 | 0 | 456 | 30.5 |
