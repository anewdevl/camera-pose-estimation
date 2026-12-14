# cap03_tabletop2: point trackers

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
| full | cotracker3 | 4.43 | 0.61 | 1.728 | 1.54 | 4.416 | 5.40 | 4.31 | 0 |
| full | cotracker3_offline | 9.73 | 1.41 | 4.097 | 3.52 | 11.393 | 10.68 | 9.64 | 0 |
| full | tapir | 4.57 | 0.61 | 1.612 | 1.46 | 4.129 | 5.91 | 4.45 | 0 |
| full | locotrack | 5.13 | 0.66 | 1.748 | 1.59 | 4.591 | 6.54 | 5.01 | 0 |

## Wins / losses against `cotracker3` (lower is a win)

| variant vs `cotracker3` | ATE pgt: wins / losses (mean change) | RPE step cm: wins / losses (mean change) | RPE step deg: wins / losses (mean change) | ATE ARKit SE3: wins / losses (mean change) |
|---|---|---|---|---|
| cotracker3_offline | 0 / 1 of 1 (+120 %) | 0 / 1 of 1 (+132 %) | 0 / 1 of 1 (+137 %) | 0 / 1 of 1 (+98 %) |
| tapir | 0 / 1 of 1 (+3 %) | 1 / 0 of 1 (-1 %) | 1 / 0 of 1 (-7 %) | 0 / 1 of 1 (+9 %) |
| locotrack | 0 / 1 of 1 (+16 %) | 0 / 1 of 1 (+8 %) | 0 / 1 of 1 (+1 %) | 0 / 1 of 1 (+21 %) |

## Wins / losses among the offline trackers, against `cotracker3_offline` (lower is a win)

All three ran offline on the same query points, so this comparison is like for like in
mode; the input resolution still differs (384x512 against 256x256).

| variant vs `cotracker3_offline` | ATE pgt: wins / losses (mean change) | RPE step cm: wins / losses (mean change) | RPE step deg: wins / losses (mean change) | ATE ARKit SE3: wins / losses (mean change) |
|---|---|---|---|---|
| tapir | 1 / 0 of 1 (-53 %) | 1 / 0 of 1 (-57 %) | 1 / 0 of 1 (-61 %) | 1 / 0 of 1 (-45 %) |
| locotrack | 1 / 0 of 1 (-47 %) | 1 / 0 of 1 (-53 %) | 1 / 0 of 1 (-57 %) | 1 / 0 of 1 (-39 %) |

## Track statistics (no reference needed)

"visible" = the tracker's own visible flag; "usable" = observations that also pass the depth
filters; "shared" = points usable in both frames of a pair; "inlier ratio" = share of those
that RANSAC keeps (3 cm threshold); "inlier residual" = their median 3D misfit. The visible
flag is each tracker's own rule, so the counts are not the same quantity across trackers.

| segment | tracker | tracks | visible / frame (median) | visible / frame (min) | usable / frame (median) | usable / frame (min) | track length (median frames) | shared points / pair | inliers / pair | inlier ratio | inlier residual mm |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| full | cotracker3 | 3000 | 534 | 269 | 496 | 245 | 100 | 464 | 456 | 0.991 | 2.17 |
| full | cotracker3_offline | 3000 | 795 | 530 | 736 | 478 | 122 | 708 | 693 | 0.991 | 3.21 |
| full | tapir | 3000 | 492 | 275 | 459 | 214 | 98 | 425 | 416 | 0.990 | 2.69 |
| full | locotrack | 3000 | 730 | 316 | 682 | 258 | 147 | 596 | 582 | 0.987 | 2.99 |
