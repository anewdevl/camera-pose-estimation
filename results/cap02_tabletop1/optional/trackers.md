# cap02_tabletop1: point trackers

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
| full | cotracker3 | 5.60 | 0.92 | 2.872 | 1.53 | 5.162 | 7.26 | 5.37 | 0 |
| full | cotracker3_offline | 10.73 | 1.79 | 6.753 | 3.18 | 12.986 | 12.00 | 10.64 | 0 |
| full | tapir | 5.59 | 1.03 | 3.032 | 1.64 | 5.473 | 9.44 | 5.37 | 0 |
| full | locotrack | 8.21 | 1.44 | 4.513 | 2.42 | 8.564 | 11.82 | 8.00 | 0 |

## Wins / losses against `cotracker3` (lower is a win)

| variant vs `cotracker3` | ATE pgt: wins / losses (mean change) | RPE step cm: wins / losses (mean change) | RPE step deg: wins / losses (mean change) | ATE ARKit SE3: wins / losses (mean change) |
|---|---|---|---|---|
| cotracker3_offline | 0 / 1 of 1 (+92 %) | 0 / 1 of 1 (+94 %) | 0 / 1 of 1 (+135 %) | 0 / 1 of 1 (+65 %) |
| tapir | 1 / 0 of 1 (-0 %) | 0 / 1 of 1 (+12 %) | 0 / 1 of 1 (+6 %) | 0 / 1 of 1 (+30 %) |
| locotrack | 0 / 1 of 1 (+46 %) | 0 / 1 of 1 (+55 %) | 0 / 1 of 1 (+57 %) | 0 / 1 of 1 (+63 %) |

## Wins / losses among the offline trackers, against `cotracker3_offline` (lower is a win)

All three ran offline on the same query points, so this comparison is like for like in
mode; the input resolution still differs (384x512 against 256x256).

| variant vs `cotracker3_offline` | ATE pgt: wins / losses (mean change) | RPE step cm: wins / losses (mean change) | RPE step deg: wins / losses (mean change) | ATE ARKit SE3: wins / losses (mean change) |
|---|---|---|---|---|
| tapir | 1 / 0 of 1 (-48 %) | 1 / 0 of 1 (-42 %) | 1 / 0 of 1 (-55 %) | 1 / 0 of 1 (-21 %) |
| locotrack | 1 / 0 of 1 (-24 %) | 1 / 0 of 1 (-20 %) | 1 / 0 of 1 (-33 %) | 1 / 0 of 1 (-2 %) |

## Track statistics (no reference needed)

"visible" = the tracker's own visible flag; "usable" = observations that also pass the depth
filters; "shared" = points usable in both frames of a pair; "inlier ratio" = share of those
that RANSAC keeps (3 cm threshold); "inlier residual" = their median 3D misfit. The visible
flag is each tracker's own rule, so the counts are not the same quantity across trackers.

| segment | tracker | tracks | visible / frame (median) | visible / frame (min) | usable / frame (median) | usable / frame (min) | track length (median frames) | shared points / pair | inliers / pair | inlier ratio | inlier residual mm |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| full | cotracker3 | 2863 | 1004 | 165 | 884 | 134 | 323 | 795 | 795 | 0.995 | 2.17 |
| full | cotracker3_offline | 2863 | 1319 | 649 | 1220 | 574 | 395 | 1151 | 1145 | 0.995 | 2.40 |
| full | tapir | 2863 | 981 | 218 | 884 | 193 | 306 | 810 | 809 | 0.995 | 2.70 |
| full | locotrack | 2863 | 1022 | 276 | 921 | 267 | 358 | 798 | 789 | 0.994 | 2.85 |
