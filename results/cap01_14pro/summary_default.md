# cap01_14pro: pipeline results, config `default`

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
| easy | pi3x_k | sim3 | 45 | 4.39 | 1.59 | 0.331 | 2.84 | 0.811 | 3.29 | 0.8204 | 1.2330 | metres |
| easy | mapanything_k | sim3 | 45 | 7.79 | 6.04 | 0.692 | 8.39 | 1.171 | 2.27 | 0.8649 | 1.0000 | metres |
| easy | mapanything_kd | sim3 | 45 | 10.42 | 8.31 | 0.689 | 9.97 | 1.155 | 3.68 | 0.9493 | 1.0000 | metres |
| easy | vggt | sim3 | 45 | 7.15 | 4.00 | 0.353 | 6.61 | 0.803 | 6.68 | 0.1259 | 8.0143 | metres |
| easy | arkit | se3 | 450 | 2.48 | 0.33 | 0.125 | 1.42 | 0.764 | 3.60 | 1.0000 | 1.0000 | metres |
| easy | arkit | sim3 | 450 | 2.11 | 0.33 | 0.125 | 1.38 | 0.764 | 3.34 | 1.0118 | 1.0000 | metres |
| medium | pi3x_k | sim3 | 45 | 3.31 | 1.42 | 0.470 | 2.75 | 0.977 | 4.26 | 0.9049 | 1.1136 | metres |
| medium | mapanything_k | sim3 | 45 | 7.09 | 5.67 | 1.229 | 8.10 | 2.191 | 4.65 | 0.9968 | 1.0000 | metres |
| medium | mapanything_kd | sim3 | 45 | 6.05 | 3.69 | 1.137 | 5.89 | 2.265 | 3.95 | 1.1103 | 1.0000 | metres |
| medium | vggt | sim3 | 45 | 3.38 | 1.57 | 0.496 | 3.10 | 1.046 | 5.11 | 0.3489 | 2.8872 | metres |
| medium | arkit | se3 | 450 | 3.71 | 0.56 | 0.185 | 2.83 | 1.024 | 4.43 | 1.0000 | 1.0000 | metres |
| medium | arkit | sim3 | 450 | 3.67 | 0.56 | 0.185 | 2.87 | 1.024 | 4.53 | 1.0072 | 1.0000 | metres |
| hard | pi3x_k | sim3 | 45 | 3.86 | 2.28 | 0.455 | 3.40 | 0.825 | 6.14 | 0.9128 | 1.1828 | metres |
| hard | mapanything_k | sim3 | 45 | 31.78 | 25.86 | 1.763 | 42.10 | 2.684 | 4.49 | 0.9569 | 1.0000 | metres |
| hard | mapanything_kd | sim3 | 45 | 45.53 | 59.73 | 1.512 | 55.47 | 2.348 | 6.80 | 1.1399 | 1.0000 | metres |
| hard | vggt | sim3 | 45 | 42.03 | 13.92 | 0.746 | 33.23 | 1.337 | 5.44 | 0.0773 | 2.3240 | metres |
| hard | arkit | se3 | 450 | 8.65 | 0.60 | 0.157 | 3.09 | 0.829 | 8.69 | 1.0000 | 1.0000 | metres |
| hard | arkit | sim3 | 450 | 2.74 | 0.65 | 0.157 | 2.59 | 0.829 | 6.55 | 1.0804 | 1.0000 | metres |

| segment | frames | failed pairs | median inliers | observations kept by the filters % |
|---|---:|---:|---:|---:|
| easy | 450 | 0 | 518 | 31.1 |
| medium | 450 | 0 | 272 | 24.6 |
| hard | 450 | 0 | 463 | 28.6 |
