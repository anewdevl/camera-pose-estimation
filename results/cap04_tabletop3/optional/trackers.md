# cap04_tabletop3: point trackers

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
| full | cotracker3 | 1.67 | 0.39 | 0.459 | 0.72 | 0.903 | 1.69 | 1.65 | 0 |
| full | cotracker3_offline | 1.38 | 0.38 | 0.463 | 0.76 | 0.954 | 1.76 | 1.52 | 0 |
| full | tapir | 1.40 | 0.43 | 0.446 | 0.75 | 0.912 | 1.50 | 1.49 | 0 |
| full | locotrack | 1.46 | 0.43 | 0.467 | 0.77 | 0.948 | 1.86 | 1.60 | 0 |

## Wins / losses against `cotracker3` (lower is a win)

| variant vs `cotracker3` | ATE pgt: wins / losses (mean change) | RPE step cm: wins / losses (mean change) | RPE step deg: wins / losses (mean change) | ATE ARKit SE3: wins / losses (mean change) |
|---|---|---|---|---|
| cotracker3_offline | 1 / 0 of 1 (-17 %) | 1 / 0 of 1 (-2 %) | 0 / 1 of 1 (+1 %) | 0 / 1 of 1 (+4 %) |
| tapir | 1 / 0 of 1 (-16 %) | 0 / 1 of 1 (+10 %) | 1 / 0 of 1 (-3 %) | 1 / 0 of 1 (-11 %) |
| locotrack | 1 / 0 of 1 (-12 %) | 0 / 1 of 1 (+11 %) | 0 / 1 of 1 (+2 %) | 0 / 1 of 1 (+10 %) |

## Wins / losses among the offline trackers, against `cotracker3_offline` (lower is a win)

All three ran offline on the same query points, so this comparison is like for like in
mode; the input resolution still differs (384x512 against 256x256).

| variant vs `cotracker3_offline` | ATE pgt: wins / losses (mean change) | RPE step cm: wins / losses (mean change) | RPE step deg: wins / losses (mean change) | ATE ARKit SE3: wins / losses (mean change) |
|---|---|---|---|---|
| tapir | 0 / 1 of 1 (+2 %) | 0 / 1 of 1 (+12 %) | 1 / 0 of 1 (-4 %) | 1 / 0 of 1 (-14 %) |
| locotrack | 0 / 1 of 1 (+6 %) | 0 / 1 of 1 (+13 %) | 0 / 1 of 1 (+1 %) | 0 / 1 of 1 (+6 %) |

## Track statistics (no reference needed)

"visible" = the tracker's own visible flag; "usable" = observations that also pass the depth
filters; "shared" = points usable in both frames of a pair; "inlier ratio" = share of those
that RANSAC keeps (3 cm threshold); "inlier residual" = their median 3D misfit. The visible
flag is each tracker's own rule, so the counts are not the same quantity across trackers.

| segment | tracker | tracks | visible / frame (median) | visible / frame (min) | usable / frame (median) | usable / frame (min) | track length (median frames) | shared points / pair | inliers / pair | inlier ratio | inlier residual mm |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| full | cotracker3 | 2923 | 654 | 317 | 600 | 260 | 141 | 564 | 558 | 0.992 | 2.72 |
| full | cotracker3_offline | 2923 | 623 | 314 | 572 | 257 | 164 | 546 | 534 | 0.986 | 3.65 |
| full | tapir | 2923 | 433 | 276 | 383 | 212 | 139 | 359 | 354 | 0.991 | 3.55 |
| full | locotrack | 2923 | 767 | 335 | 697 | 296 | 185 | 607 | 595 | 0.981 | 4.01 |

## Re-tracked from scratch (not the same query points)

`tracks_fromscratch.npz` is the output of this repository's `scripts/track.py` (CoTracker3 online)
run end to end. It selects its own query points, so this row differs from the cached
`cotracker3` row in the points tracked as well as in the run; it is not counted in the
wins / losses above. It shows what a fresh run of the tracking script gives, not which
tracker is better.

| segment | tracker | ATE pgt Sim3 cm | RPE step cm | RPE step deg | RPE 1 s cm | RPE 1 s deg | ATE ARKit SE3 cm | ATE ARKit Sim3 cm | failed pairs | tracks | usable / frame (median) | inlier ratio |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| full | cotracker3 (cached) | 1.67 | 0.39 | 0.459 | 0.72 | 0.903 | 1.69 | 1.65 | 0 | 2923 | 600 | 0.992 |
| full | cotracker3 online, re-tracked from scratch with scripts/track.py (different query points) | 1.78 | 0.39 | 0.465 | 0.74 | 0.894 | 1.80 | 1.76 | 0 | 2947 | 564 | 0.992 |
