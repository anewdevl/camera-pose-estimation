# cap01_14pro: point trackers

Written by `scripts/exp_trackers.py`. Only the tracks change; depth (LiDAR), point filters,
solver and chaining are the default setting. Trackers found: `cotracker3`, `cotracker3_offline`, `tapir`, `locotrack`.

**The references are not ground truth.** `pgt` columns compare with the Pi3X pseudo-GT (poses predicted by a 3D model on about every 10th frame) after Sim3 alignment; `ARKit` is the phone's own visual-inertial odometry. With three segments nothing here is a significance claim: read the per-segment values and the wins / losses.

**What is like for like.** All trackers in the tables of this file follow the same query
points, except a run marked "re-tracked from scratch" in a last section of its own.
`cotracker3` is
the pipeline default: *online* (each frame is tracked from past frames only), 384x512 input.
`cotracker3_offline`, `tapir` (BootsTAPIR) and `locotrack` ran *offline* (the whole clip at
once, future included), so those three are compared in the same mode, and
`cotracker3_offline` against `cotracker3` is the same model in the two modes. Still not
equal: BootsTAPIR and LocoTrack ran at their demo resolution of 256x256, CoTracker3 at
384x512; and the offline CoTracker3 run tracks forward from each query frame only, the
other two in both directions. A row is present only if its tracks file is in the cache.

## Pose accuracy

| segment | tracker | ATE pgt Sim3 cm | RPE step cm | RPE step deg | RPE 1 s cm | RPE 1 s deg | ATE ARKit SE3 cm | ATE ARKit Sim3 cm | failed pairs |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| easy | cotracker3 | 4.39 | 1.59 | 0.331 | 2.84 | 0.811 | 2.48 | 2.11 | 0 |
| easy | cotracker3_offline | 4.04 | 1.68 | 0.308 | 2.92 | 0.657 | 1.56 | 1.55 | 0 |
| easy | tapir | 3.61 | 1.67 | 0.357 | 2.72 | 0.740 | 1.34 | 1.32 | 0 |
| easy | locotrack | 3.84 | 1.70 | 0.461 | 2.84 | 1.093 | 1.87 | 1.45 | 0 |
| medium | cotracker3 | 3.31 | 1.42 | 0.470 | 2.75 | 0.977 | 3.71 | 3.67 | 0 |
| medium | cotracker3_offline | 3.05 | 1.28 | 0.394 | 2.46 | 0.801 | 3.57 | 3.29 | 0 |
| medium | tapir | 3.28 | 1.35 | 0.413 | 2.69 | 0.867 | 3.57 | 3.57 | 0 |
| medium | locotrack | 2.81 | 1.30 | 0.427 | 2.30 | 0.758 | 3.36 | 3.34 | 0 |
| hard | cotracker3 | 3.86 | 2.28 | 0.455 | 3.40 | 0.825 | 8.65 | 2.74 | 0 |
| hard | cotracker3_offline | 3.49 | 2.79 | 0.724 | 3.90 | 1.331 | 9.04 | 3.06 | 0 |
| hard | tapir | 3.09 | 2.16 | 0.439 | 2.98 | 0.773 | 4.51 | 1.99 | 0 |
| hard | locotrack | 4.02 | 2.37 | 0.537 | 3.37 | 1.023 | 11.03 | 3.01 | 0 |

## Wins / losses against `cotracker3` (lower is a win)

| variant vs `cotracker3` | ATE pgt: wins / losses (mean change) | RPE step cm: wins / losses (mean change) | RPE step deg: wins / losses (mean change) | ATE ARKit SE3: wins / losses (mean change) |
|---|---|---|---|---|
| cotracker3_offline | 3 / 0 of 3 (-8 %) | 1 / 2 of 3 (+6 %) | 2 / 1 of 3 (+12 %) | 2 / 1 of 3 (-12 %) |
| tapir | 3 / 0 of 3 (-13 %) | 2 / 1 of 3 (-2 %) | 2 / 1 of 3 (-3 %) | 3 / 0 of 3 (-32 %) |
| locotrack | 2 / 1 of 3 (-8 %) | 1 / 2 of 3 (+1 %) | 1 / 2 of 3 (+16 %) | 2 / 1 of 3 (-2 %) |

## Wins / losses among the offline trackers, against `cotracker3_offline` (lower is a win)

All three ran offline on the same query points, so this comparison is like for like in
mode; the input resolution still differs (384x512 against 256x256).

| variant vs `cotracker3_offline` | ATE pgt: wins / losses (mean change) | RPE step cm: wins / losses (mean change) | RPE step deg: wins / losses (mean change) | ATE ARKit SE3: wins / losses (mean change) |
|---|---|---|---|---|
| tapir | 2 / 1 of 3 (-5 %) | 2 / 1 of 3 (-6 %) | 1 / 2 of 3 (-6 %) | 2 / 1 of 3 (-21 %) |
| locotrack | 2 / 1 of 3 (+1 %) | 1 / 2 of 3 (-4 %) | 1 / 2 of 3 (+11 %) | 1 / 2 of 3 (+12 %) |

## Track statistics (no reference needed)

"visible" = the tracker's own visible flag; "usable" = observations that also pass the depth
filters; "shared" = points usable in both frames of a pair; "inlier ratio" = share of those
that RANSAC keeps (3 cm threshold); "inlier residual" = their median 3D misfit. The visible
flag is each tracker's own rule, so the counts are not the same quantity across trackers.

| segment | tracker | tracks | visible / frame (median) | visible / frame (min) | usable / frame (median) | usable / frame (min) | track length (median frames) | shared points / pair | inliers / pair | inlier ratio | inlier residual mm |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| easy | cotracker3 | 3000 | 805 | 406 | 620 | 258 | 94 | 552 | 518 | 0.948 | 4.88 |
| easy | cotracker3_offline | 3000 | 400 | 235 | 312 | 165 | 84 | 279 | 264 | 0.924 | 6.27 |
| easy | tapir | 3000 | 676 | 436 | 567 | 337 | 92 | 512 | 482 | 0.943 | 5.84 |
| easy | locotrack | 3000 | 1145 | 680 | 962 | 547 | 173 | 874 | 822 | 0.923 | 6.94 |
| medium | cotracker3 | 3000 | 414 | 217 | 312 | 129 | 77 | 292 | 272 | 0.934 | 5.96 |
| medium | cotracker3_offline | 3000 | 459 | 247 | 328 | 155 | 78 | 306 | 271 | 0.902 | 7.42 |
| medium | tapir | 3000 | 404 | 181 | 321 | 107 | 77 | 289 | 267 | 0.919 | 7.32 |
| medium | locotrack | 3000 | 791 | 202 | 602 | 130 | 117 | 523 | 435 | 0.873 | 8.74 |
| hard | cotracker3 | 3000 | 716 | 259 | 576 | 104 | 95 | 538 | 463 | 0.899 | 7.40 |
| hard | cotracker3_offline | 3000 | 462 | 163 | 385 | 97 | 76 | 349 | 283 | 0.853 | 9.19 |
| hard | tapir | 3000 | 672 | 282 | 542 | 248 | 83 | 474 | 394 | 0.871 | 9.57 |
| hard | locotrack | 3000 | 1154 | 638 | 938 | 479 | 174 | 856 | 663 | 0.804 | 10.61 |
