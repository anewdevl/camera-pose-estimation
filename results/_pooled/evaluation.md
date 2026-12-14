# The default pipeline on every segment: cap01_14pro, cap02_tabletop1, cap03_tabletop2, cap04_tabletop3

Written by `scripts/pool_optional.py` from `results/<capture>/evaluation/metrics.csv`, `results/<capture>/<segment>/metrics_default.json` and `results/<capture>/failure_analysis/pairs.csv`. One row per segment; nothing is averaged.

**The references are not ground truth.** The pseudo-GT is the Pi3X model's poses on sampled frames (compared after Sim3 alignment; its unit comes from ARKit); ARKit is the phone's own visual-inertial odometry. Lower is better. With this few segments read the per-segment values and the wins / losses; no significance is claimed.

- *headline reference*: Pi3X (`pi3x_k`) when present, else the first pseudo-GT; `-` = none.
- *floor*: the same Sim3 ATE between the headline reference and ARKit. Two references that are both meant to be the truth differ by that much, so an error of ours below it cannot be resolved.
- *scale, ours -> ARKit*: the Sim3 scale that maps our trajectory onto ARKit's. It is a size ratio only when the two paths have the same shape (cap01 hard: 1.080, our path is about 7 % short). On cap02 and cap03 it is not: `notes/verification.md` (6a) measures step lengths within 2 % of ARKit's and too little rotation, which bends the orbit into a wider arc that the Sim3 fit then shrinks.
- *path length*: length of the ARKit path over the segment. *Median depth of used points*: median over the solved pairs of the median depth of the points shared by the pair.
- *RPE step* is over one pseudo-GT sample (about 10 frames), *RPE 1 s* over about one second.

| segment | frames | path length, ARKit (m) | median depth of used points (m) | headline reference | ATE Sim3 (cm) | RPE step (cm / deg) | RPE 1 s (cm / deg) | floor: reference vs ARKit, ATE (cm) | ATE / floor | ATE vs ARKit SE3 (cm) | ATE vs ARKit Sim3 (cm) | scale, ours -> ARKit | failed pairs | median inliers | observations kept (%) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| cap01_14pro/easy | 450 | 3.96 | 0.99 | pi3x_k | 4.39 | 1.59 / 0.331 | 2.84 / 0.811 | 2.81 | 1.6 | 2.48 | 2.11 | 1.012 | 0 | 518 | 31.1 |
| cap01_14pro/medium | 450 | 3.10 | 1.39 | pi3x_k | 3.31 | 1.42 / 0.470 | 2.75 / 0.977 | 0.88 | 3.8 | 3.71 | 3.67 | 1.007 | 0 | 272 | 24.6 |
| cap01_14pro/hard | 450 | 4.59 | 1.88 | pi3x_k | 3.86 | 2.28 / 0.455 | 3.40 / 0.825 | 2.13 | 1.8 | 8.65 | 2.74 | 1.080 | 0 | 463 | 28.6 |
| cap02_tabletop1/full | 846 | 1.28 | 0.25 | pi3x_k | 5.60 | 0.92 / 2.872 | 1.53 / 5.162 | 0.42 | 13.3 | 7.26 | 5.37 | 0.692 | 0 | 795 | 43.9 |
| cap03_tabletop2/full | 624 | 1.31 | 0.30 | pi3x_k | 4.43 | 0.61 / 1.728 | 1.54 / 4.416 | 0.28 | 16.1 | 5.40 | 4.31 | 0.824 | 0 | 456 | 30.5 |
| cap04_tabletop3/full | 640 | 1.83 | 0.49 | pi3x_k | 1.67 | 0.39 / 0.459 | 0.72 / 0.903 | 0.59 | 2.8 | 1.69 | 1.65 | 0.985 | 0 | 558 | 37.4 |
