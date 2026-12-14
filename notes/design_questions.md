# The three design questions on the team's own clips

**In short.** Three experiments, one per proposal question, on the same six segments. The
tracker's visible flag matters most, the RANSAC re-fit is what makes robust solving worth
having, and keyframe chaining reduces drift on five of six segments.

The proposal asks three questions: (a) which points to use, (b) how to solve for the
rigid transform, (c) how to chain relative poses. Each is one script that runs a fixed
list of pipeline variants (config overrides over `configs/default.json`) on every
segment of the named captures and compares each trajectory with every reference
available.

**The references are not ground truth.** Primary: camera poses predicted by the Pi3X
model on sampled frames (`pi3x_k`, "pseudo-GT"; 45 frames per cap01 segment, 60 per
tabletop clip), compared after Sim3 alignment. Also VGGT and MapAnything, and ARKit, the
phone's own visual-inertial odometry (SE3 and Sim3). Six segments from two recording
sessions with one phone (the three cap01 segments share one recording, the three
tabletop clips share a table) are not a sample to do statistics on: wins / losses
below are counts, not tests. No significance is claimed anywhere.

## What was built

| file | what it is |
|---|---|
| `dtp/experiments.py` | sweep helper: `Variant`, `merge_overrides`, `iter_segments` (loads each segment once), `run_variants` (one tidy row per variant), `drift_curve`, table writers (`write_csv`, `matrix_table`, `long_table`, `pooled_table`, `write_outputs`) and the shared figure style |
| `scripts/exp_points.py` | question (a): 11 filter sets x 2 solvers |
| `scripts/exp_solvers.py` | question (b): 3 solvers x 2 point sets |
| `scripts/exp_chaining.py` | question (c): consecutive, keyframe 5, and keyframe 3 / 10 as sensitivity; drift curves |
| `tests/test_dtp_experiments.py` | 12 synthetic tests (helper, declared variants, each script end to end with a pseudo-GT capture and an ARKit-only capture) |

## Commands (from the repository root)

```
python scripts/exp_points.py   cap01_14pro     # 22 variants x 3 segments, several minutes
python scripts/exp_solvers.py  cap01_14pro     # 6 variants x 3 segments
python scripts/exp_chaining.py cap01_14pro     # 4 variants x 3 segments
python scripts/exp_points.py cap01_14pro cap02_tabletop1 cap03_tabletop2 cap04_tabletop3   # several captures -> also results/_pooled/design/
python scripts/exp_chaining.py cap01_14pro --segment hard
```

Outputs, per capture, in `results/<capture>/design/`: `points.csv/.md/.png`,
`solvers.csv/.md/.png`, `chaining.csv/.md/.png`, `chaining_drift_curves.csv`. The `.md`
files hold every table (each reference, SE3 and Sim3, ATE, RPE, drift, kept fractions,
failures); the CSVs hold one row per (segment, variant) with every metric. With several
captures a pooled table (mean, median, wins/losses over all segments) goes to
`results/_pooled/design/`. A capture without pseudo-GT is evaluated against ARKit only,
with a message; a segment without tracks is skipped with a message.

Sanity anchor: the default variant in all three experiments gives the numbers of
`results/_pooled/evaluation.md` (ATE vs Pi3X, Sim3: 4.39 / 3.31 / 3.86 / 5.60 / 4.43 /
1.67 cm on cap01 easy / medium / hard, cap02, cap03, cap04).

**Units.** Pi3X is not metric. Every error measured in a non-metric reference's frame
is multiplied by one factor per segment, the Sim3 scale that maps that reference onto
ARKit (Pi3X on cap01: 1.2330 / 1.1136 / 1.1828). The factor does not depend on the
variant, so rankings, wins / losses and ratios are those of the raw reference-frame
errors. Pi3X therefore gives the shape of the reference path while its unit comes from
the phone's poses. A variant whose trajectory has the wrong size is not helped or hurt
by this in the Sim3 columns (Sim3 fits the size away for every variant alike); its size
error shows in the ARKit SE3 column and in `arkit__sim3_scale` in the CSVs.

All variants and thresholds were written into the scripts before any result was
produced; thresholds are those of `configs/default.json` and `dtp/filters.py`. The same
scripts, variants and thresholds were applied unchanged to the three tabletop clips.

## (a) Which points

Ladder: F0 all tracked points (started, in the image, valid depth) -> F1 + tracker
visible flag (CoTracker3 visibility x confidence > 0.6) -> F2 + depth range 0..4.5 m ->
F3 + LiDAR confidence >= 2 -> F4 + edge guard (the 4 interpolation neighbours agree
within 5 %; this is the default) -> F5 + edge band (5x5 depth range <= 10 cm).
Leave-one-out removes one filter from F4.

### All six segments

ATE vs Pi3X, Sim3, cm, per segment (from `results/<capture>/design/points.md`; the mean
and W/L/T columns are those of `results/_pooled/design/points.md`, W/L/T against the
default F4 with RANSAC + re-fit):

| filter set, solver | cap01 easy | medium | hard | cap02 | cap03 | cap04 | mean | W/L/T |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| F0 all tracked points, RANSAC + re-fit | 7.69 | 6.44 | 12.78 | 10.50 | 11.20 | 10.06 | 9.78 | 0/6/0 |
| F1 + visibility flag, RANSAC + re-fit | 4.52 | 3.06 | 3.90 | 5.86 | 4.21 | 1.38 | 3.82 | 3/3/0 |
| F4 default, RANSAC + re-fit | 4.39 | 3.31 | 3.86 | 5.60 | 4.43 | 1.67 | 3.88 | reference |
| F5 + edge band 10 cm, RANSAC + re-fit | 4.33 | 4.14 | 3.48 | 5.62 | 4.61 | 1.72 | 3.98 | 2/4/0 |
| default without visibility, RANSAC + re-fit | 7.93 | 6.95 | 12.51 | 10.58 | 11.42 | 10.83 | 10.04 | 0/6/0 |
| default without LiDAR confidence, RANSAC + re-fit | 4.57 | 3.08 | 3.84 | 5.70 | 4.16 | 1.40 | 3.79 | 4/2/0 |
| F0 all tracked points, plain Kabsch | 88.06 | 45.88 | 67.95 | 10.10 | 13.91 | 21.16 | 41.18 | 0/6/0 |
| F1 + visibility flag, plain Kabsch | 13.42 | 10.54 | 17.10 | 3.83 | 3.40 | 2.86 | 8.52 | 2/4/0 |
| F4 default filters, plain Kabsch | 4.97 | 2.94 | 6.96 | 4.56 | 4.26 | 2.15 | 4.31 | 3/3/0 |
| default without LiDAR confidence, plain Kabsch | 12.87 | 10.21 | 12.59 | 3.82 | 3.39 | 2.41 | 7.55 | 2/4/0 |

The filters keep 31.1 / 24.6 / 28.6 % of the "all tracked" observations on cap01 easy /
medium / hard and 43.9 / 30.5 / 37.4 % on cap02 / cap03 / cap04.

Reading:

- **The tracker's visible flag is the filter that matters, with either solver; this is
  the best supported finding of the three questions.** Using all tracked points is worse
  than the default on 6 of 6 segments with both solvers, and removing only the
  visibility flag from the default set is worse on 6 of 6 as well. ARKit (SE3) agrees on
  6 of 6 (`results/_pooled/design/points.md`). With RANSAC, F1 (the flag alone) already
  reaches the level of the full filter set: 3 wins, 3 losses against the default, mean
  3.82 against 3.88 cm.
- **With RANSAC, LiDAR confidence changes little**: dropping it changes the ATE by at
  most 0.3 cm on every segment (4 wins, 2 losses). With plain Kabsch it is the second big
  step on cap01 (12.9 / 10.2 / 12.6 cm without it against 5.0 / 2.9 / 7.0 with it), but
  on the two closest clips plain Kabsch is *better without it* (cap02 3.82 against
  4.56 cm, cap03 3.39 against 4.26 cm) and on cap04 only slightly worse (2.41 against
  2.15 cm). Why low-confidence LiDAR points help rather than hurt at 0.25 to 0.3 m was
  not investigated.
- **The depth-range filter is untested by this data**: almost no tracked point is beyond
  4.5 m on any clip (5 ties and one 0.03 cm difference with RANSAC).
- **The edge guard does almost nothing once LiDAR confidence is on** (at most 0.1 cm on
  every segment): low LiDAR confidence already covers most depth edges.
- **The wider edge band leans negative**: slightly worse than the default on all three
  tabletop clips (5.62 / 4.61 / 1.72 against 5.60 / 4.43 / 1.67), 2 wins / 4 losses
  overall. It stays off.
- **The raw-confidence filter is a no-op after the visible flag**: identical to the
  default on 6 of 6, because the flag already is visibility x confidence > 0.6.
- **Filtering and robust solving are partly substitutes.** On the tabletop clips there
  are few outliers to reject once the visible flag is on (median inlier ratio of the
  default run 0.995 / 0.991 / 0.992 against 0.948 / 0.934 / 0.899 on cap01,
  `results/<capture>/design/solvers.md`), so plain Kabsch with the visibility flag alone
  is the best row of the whole table on cap02 and cap03 (3.83 and 3.40 cm), while on
  cap01 the same row is 10 to 17 cm.

### cap01 detail

All filter sets on the three cap01 segments (`results/cap01_14pro/design/points.md`):

| filter set | kept % easy / medium / hard | RANSAC+re-fit: easy | medium | hard | plain Kabsch: easy | medium | hard |
|---|---|---:|---:|---:|---:|---:|---:|
| F0 all tracked points | 100 / 100 / 100 | 7.69 | 6.44 | 12.78 | 88.06 | 45.88 | 67.95 |
| F1 + visibility/confidence flag | 39.4 / 30.7 / 36.6 | 4.52 | 3.06 | 3.90 | 13.42 | 10.54 | 17.10 |
| F2 + depth range | 39.4 / 30.6 / 36.5 | 4.52 | 3.09 | 3.82 | 13.68 | 9.17 | 17.15 |
| F3 + LiDAR confidence | 31.3 / 24.9 / 28.6 | 4.40 | 3.32 | 3.84 | 5.06 | 2.92 | 6.99 |
| F4 + edge guard (default) | 31.1 / 24.6 / 28.6 | 4.39 | 3.31 | 3.86 | 4.97 | 2.94 | 6.96 |
| F5 + edge band 10 cm | 28.9 / 18.6 / 19.9 | 4.33 | 4.14 | 3.48 | 5.05 | 3.07 | 5.09 |
| default without visibility | 79.0 / 79.1 / 78.1 | 7.93 | 6.95 | 12.51 | 29.27 | 32.11 | 69.06 |
| default without depth range | 31.1 / 24.6 / 28.6 | 4.39 | 3.31 | 3.83 | 4.97 | 2.95 | 6.99 |
| default without LiDAR confidence | 38.3 / 29.7 / 35.6 | 4.57 | 3.08 | 3.84 | 12.87 | 10.21 | 12.59 |
| default without edge guard | 31.3 / 24.9 / 28.6 | 4.40 | 3.32 | 3.84 | 5.06 | 2.92 | 6.99 |
| default + raw confidence > 0.6 | 31.1 / 24.6 / 28.6 | 4.39 | 3.31 | 3.86 | 4.97 | 2.94 | 6.96 |

- The visible flag removes 60 to 70 % of the observations (most "all tracked"
  observations are points the tracker itself marks as not visible) and takes RANSAC from
  7.7 / 6.4 / 12.8 cm to 4.5 / 3.1 / 3.9 cm and Kabsch from 88 / 46 / 68 cm to 13 / 11 /
  17 cm. Removing it from the full set undoes this in all three segments (and causes 4
  failed pairs in medium). ARKit agrees (SE3 ATE 16 / 13 / 34 cm -> 2.9 / 3.4 / 9.3 cm
  with RANSAC).
- With RANSAC, LiDAR confidence changes the Pi3X ATE by at most 0.23 cm, in both
  directions (better on easy, worse on medium): RANSAC already discards those points. It
  does raise the median inlier ratio (0.85 / 0.82 / 0.75 -> 0.94 / 0.93 / 0.90).
- Depth range lowers the kept share by 0.02 / 0.11 / 0.15 percentage points and moves
  the RANSAC ATE by at most 0.08 cm. With plain Kabsch the same few points do matter: in
  the ladder the step F1 -> F2 moves medium from 10.54 to 9.17 cm and easy from 13.42 to
  13.68 cm.
- The pixel-scale edge guard removes 0.0 to 0.3 % of observations once LiDAR confidence
  is on (ATE changes of at most 0.1 cm). Its own effect was not isolated beyond the
  leave-one-out row.
- The wider edge band removes a further 2 to 9 % of all tracked observations; with
  RANSAC it is better on easy and hard (4.33, 3.48) and clearly worse on medium (4.14 vs
  3.31), the segment with the fewest points per pair (215 after the band). With Kabsch it
  helps on hard only (6.96 -> 5.09). Against ARKit (SE3) the picture is the same.
- With RANSAC, F1 to F5 are all within about 1 cm of each other and none wins in all
  three segments against the default (F1 and F3 are 1 win / 2 losses, F2 and F5 are 2 /
  1). With good filters plain Kabsch comes within about 0.6 cm of RANSAC on easy and
  beats it on medium (2.94 vs 3.31), but is worse on hard (6.96 vs 3.86).

## (b) How to solve

Plain Kabsch on all shared points; RANSAC (3-point hypotheses, 3 cm, 256 iterations)
returning the best hypothesis as it is; the same with a Kabsch re-fit on the inliers
(default).

### All six segments

From `results/_pooled/design/solvers.csv` (per segment) and `solvers.md` (mean, W/L/T
against RANSAC + re-fit with default filters). ATE vs Pi3X, Sim3, cm:

| solver, points | cap01 easy | medium | hard | cap02 | cap03 | cap04 | mean | W/L/T |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| plain Kabsch, default filters | 4.97 | 2.94 | 6.96 | 4.56 | 4.26 | 2.15 | 4.31 | 3/3/0 |
| RANSAC no re-fit, default filters | 7.48 | 4.24 | 8.45 | 6.45 | 5.96 | 2.87 | 5.91 | 0/6/0 |
| RANSAC + re-fit, default filters (default) | 4.39 | 3.31 | 3.86 | 5.60 | 4.43 | 1.67 | 3.88 | reference |
| plain Kabsch, all tracked points | 88.06 | 45.88 | 67.95 | 10.10 | 13.91 | 21.16 | 41.18 | 0/6/0 |
| RANSAC no re-fit, all tracked points | 13.42 | 8.66 | 12.47 | 10.50 | 11.19 | 10.59 | 11.14 | 0/6/0 |
| RANSAC + re-fit, all tracked points | 7.69 | 6.44 | 12.78 | 10.50 | 11.20 | 10.06 | 9.78 | 0/6/0 |

Reading:

- **The re-fit is what makes RANSAC worth having**: RANSAC without it is worse on 6 of 6
  segments against Pi3X and 6 of 6 against ARKit (SE3). A transform fitted to three
  noisy points is a poor estimate even when it finds the right inliers. Its one-frame RPE
  against ARKit is about three times that of the re-fitted solution on cap01 (1.25 /
  1.42 / 1.66 cm vs 0.33 / 0.56 / 0.60 cm) and larger still on the tabletop clips (0.86 /
  0.95 / 0.79 cm vs 0.18 / 0.17 / 0.14 cm on cap02 / cap03 / cap04,
  `results/<capture>/design/solvers.md`).
- **Robust against plain depends on the points.** Under the default filters plain Kabsch
  against RANSAC + re-fit is 3 wins, 3 losses: plain Kabsch is better on cap01 medium,
  cap02 and cap03 and worse on cap01 easy, cap01 hard and cap04, against both Pi3X and
  ARKit SE3. The mean still favours RANSAC + re-fit (3.88 against 4.31 cm) because its
  losses are small (0.2 to 1.0 cm) and plain Kabsch's loss on cap01 hard is large
  (3.1 cm). With these filters the robust solver is insurance against the hard case, not
  a consistent gain. Plain Kabsch has the larger one-frame error against ARKit on every
  tabletop clip (0.20 / 0.38 / 0.20 cm against 0.18 / 0.17 / 0.14) although its ATE is
  lower on two of them; the two measures do not agree there and which is right is not
  established.
- **With unfiltered points robustness is necessary on cap01 and cap04, not on cap02 /
  cap03.** With all tracked points plain Kabsch is unusable on cap01 (46 to 88 cm,
  against 6 to 13 cm with RANSAC: about 30 % of the points are outliers) and 21 cm on
  cap04 (RANSAC 10), but 10.1 and 13.9 cm on cap02 and cap03, about the same as RANSAC
  (10.5 and 11.2). On those two clips nothing done in the solver repairs unfiltered
  points. Filtering still helps the robust solver everywhere: RANSAC + re-fit goes from
  7.7 / 6.4 / 12.8 (all points) to 4.4 / 3.3 / 3.9 cm (default filters) on cap01.
- **Per-pair failures** occur only for RANSAC + re-fit on unfiltered points: 2 pairs on
  cap01 medium (frames 1732 and 2018), 1 on cap01 hard (frame 3645), 1 on cap03 and 5 on
  cap04. In every failed pair the RANSAC consensus existed, but the inlier re-fit did not
  converge within its cap of 20 rounds (`failure_reason = "RANSAC inlier re-fit did not
  converge"`, `notes/verification.md` section 5), so the pair was discarded and the frame
  filled by constant-velocity extrapolation. No variant fails with the default filters
  on any segment. Plain Kabsch never "fails", it just returns a wrong transform, which is
  why failures alone are not a quality measure.

### cap01 detail

`results/cap01_14pro/design/solvers.md`:

| solver, points | ATE vs Pi3X Sim3 cm: easy | medium | hard | ATE vs ARKit SE3 cm: easy | medium | hard | median inlier ratio e / m / h | failed pairs e / m / h |
|---|---:|---:|---:|---:|---:|---:|---|---|
| plain Kabsch, default filters | 4.97 | 2.94 | 6.96 | 3.65 | 3.48 | 13.42 | 1 by definition | 0 / 0 / 0 |
| RANSAC no re-fit, default filters | 7.48 | 4.24 | 8.45 | 5.10 | 4.47 | 13.88 | 0.954 / 0.942 / 0.908 | 0 / 0 / 0 |
| RANSAC + re-fit, default filters (default) | 4.39 | 3.31 | 3.86 | 2.48 | 3.71 | 8.65 | 0.948 / 0.934 / 0.899 | 0 / 0 / 0 |
| plain Kabsch, all tracked points | 88.06 | 45.88 | 67.95 | 97.94 | 47.11 | 69.01 | 1 by definition | 0 / 0 / 0 |
| RANSAC no re-fit, all tracked points | 13.42 | 8.66 | 12.47 | 38.84 | 17.73 | 39.57 | 0.741 / 0.670 / 0.704 | 0 / 0 / 0 |
| RANSAC + re-fit, all tracked points | 7.69 | 6.44 | 12.78 | 16.02 | 12.92 | 33.58 | 0.738 / 0.666 / 0.704 | 0 / 2 / 1 |

Under "all points" the re-fit wins easy and medium and is level on hard (12.78 vs 12.47
vs Pi3X; better vs ARKit, 33.6 vs 39.6 SE3).

## (c) How to chain, and drift

Consecutive: frame b against frame b-1. Keyframe: frame b against the last keyframe
(every 5th frame; default). Keyframe steps 3 and 10 are shown as a sensitivity check
only. Drift: align the estimate to the reference on the first second only, then report
the error at the last frame. Curves in `results/<capture>/design/chaining.png` and
`chaining_drift_curves.csv`.

### All six segments

From `results/_pooled/design/chaining.csv` (per segment) and `chaining.md`.

| chaining | drift vs Pi3X, % of path: easy | medium | hard | cap02 | cap03 | cap04 | ATE vs Pi3X Sim3, cm: easy | medium | hard | cap02 | cap03 | cap04 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| consecutive pairs | 5.28 | 7.18 | 15.41 | 15.60 | 8.82 | 4.96 | 5.29 | 2.51 | 8.62 | 5.15 | 4.65 | 2.33 |
| keyframe, step 5 (default) | 3.29 | 4.26 | 6.14 | 16.28 | 8.40 | 3.41 | 4.39 | 3.31 | 3.86 | 5.60 | 4.43 | 1.67 |
| keyframe, step 3 (sensitivity) | 4.61 | 5.40 | 9.00 | 16.74 | 8.51 | 4.07 | 5.30 | 3.24 | 5.55 | 5.71 | 4.45 | 1.96 |
| keyframe, step 10 (sensitivity) | 2.53 | 3.18 | 4.44 | 18.05 | 8.41 | 3.38 | 3.81 | 2.78 | 3.63 | 6.46 | 4.55 | 1.70 |

Reading:

- **Keyframe chaining drifts less than consecutive chaining on 5 of 6 segments**,
  against Pi3X and against ARKit (the one loss is cap02: drift vs ARKit 19.69 against
  18.53 %). On ATE it is 4 of 6 (losses: cap01 medium and cap02).
- **The size of the effect depends on the clip.** On cap01 and cap04 keyframe chaining
  cuts the drift by about a third to 60 %. On cap02 and cap03 the two modes are within
  one percentage point of each other, and the drift itself is large in both: 16.3 and
  8.4 % of the path, with an end rotation drift of 65 and 50 degrees against 6 to 8
  degrees on the other four segments (`pi3x_k__drift_final_deg` in
  `results/_pooled/design/chaining.csv`; ARKit gives the same, 65 and 49 degrees). On
  the two closest clips the drift is not the accumulation of many small independent
  errors that keyframes reduce; it is an error that both chaining modes share.
  `notes/verification.md` (6a) traces it to tracked points on the plain table plane that
  lag behind the true image motion, from which the solver under-recovers rotation
  (rotation over one second is 0.833 and 0.870 of ARKit's on cap02 and cap03, path
  length 1.010 and 0.983); see `notes/evaluation_failure_analysis.md` and
  `notes/plane_lag.md` (the lag is a 2D effect far from strong image structure; its
  physical appearance cause is not established).
- **ATE and drift do not tell the same story everywhere.** On cap01 medium consecutive
  chaining has the lower ATE (2.51 vs 3.31; ARKit agrees: 2.76 vs 3.71 SE3) although its
  drift is larger (7.2 vs 4.3 %). A global alignment can absorb a smooth drift; the
  first-second alignment cannot.
- **Per-frame accuracy is the same in both modes**: one-frame RPE against ARKit is
  0.31 / 0.53 / 0.61 cm (consecutive) and 0.33 / 0.56 / 0.60 cm (keyframe) on cap01, and
  0.16 / 0.15 / 0.14 against 0.18 / 0.17 / 0.14 cm on cap02 / cap03 / cap04. The
  difference between the modes is accumulation, not the quality of each solve. The
  keyframe pairs have a slightly lower inlier ratio on cap01 (0.95 / 0.93 / 0.90 against
  0.97 / 0.96 / 0.94), since points move further between the two frames.
- **The keyframe step.** On cap01 a longer step is monotonically better for drift (step 3
  > 5 > 10 in every segment, both references) and step 10 also has a lower ATE than step
  5 in all three. On the tabletop clips it is not: step 10 is the worst variant on cap02
  (drift 18.05 %, ATE 6.46 cm), level with step 5 on cap03 (8.41 against 8.40 %) while
  producing the only failed pair of any chaining variant (1 pair), and level on cap04.
  Pooled, step 10 against step 5 is 4 wins / 2 losses on drift and 3 / 3 on ATE. A longer
  step must eventually fail when too few points survive between keyframes; the tabletop
  clips show that trade-off. The default stays at 5, fixed beforehand: choosing 10 from
  the cap01 rows would have been tuning on the reported clips.
- On cap01 the drift curves separate in the first half of each segment (earliest on
  hard, after about 4 s) and keep diverging; end-point drift 3.3 / 4.3 / 6.1 % of the
  path against 5.3 / 7.2 / 15.4 % (Pi3X), 3.6 / 4.4 / 8.7 % against 6.5 / 7.4 / 16.5 %
  (ARKit), end rotation drift about 6 to 8 deg against 10 to 13 deg. With consecutive
  pairs 449 small errors are multiplied together, with keyframes only about 90
  keyframe-to-keyframe steps accumulate.

### cap01 detail

`results/cap01_14pro/design/chaining.md`:

| chaining | ATE vs Pi3X Sim3 cm: easy | medium | hard | drift vs Pi3X, % of path: easy | medium | hard | end rotation drift vs Pi3X, deg: easy | medium | hard | drift vs ARKit (SE3), % of path: easy | medium | hard |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| consecutive pairs | 5.29 | 2.51 | 8.62 | 5.28 | 7.18 | 15.41 | 12.87 | 9.86 | 10.64 | 6.53 | 7.41 | 16.48 |
| keyframe, step 5 (default) | 4.39 | 3.31 | 3.86 | 3.29 | 4.26 | 6.14 | 7.93 | 6.12 | 6.06 | 3.60 | 4.43 | 8.69 |
| keyframe, step 3 (sensitivity) | 5.30 | 3.24 | 5.55 | 4.61 | 5.40 | 9.00 | 11.67 | 8.03 | 7.33 | 5.68 | 5.66 | 11.18 |
| keyframe, step 10 (sensitivity) | 3.81 | 2.78 | 3.63 | 2.53 | 3.18 | 4.44 | 5.80 | 4.21 | 4.62 | 2.60 | 3.78 | 6.50 |

## Conclusions from the first capture alone that did not hold on the tabletop clips

| cap01 conclusion | on all six segments |
|---|---|
| LiDAR confidence is the second big step for plain Kabsch | true on cap01, reversed on cap02 and cap03, small on cap04 |
| the wider edge band is mixed | 2 wins / 4 losses; worse on all tabletop clips |
| RANSAC + re-fit beats plain Kabsch under default filters (2 of 3) | 3 of 6; the mean still favours RANSAC + re-fit |
| keyframe chaining drifts less (3 of 3) | 5 of 6; no real difference on cap02 and cap03 |
| a longer keyframe step is better | worst on cap02, one failed pair on cap03 |

The other cap01 conclusions (all tracked points worse, the visibility flag does nearly
all the work, depth range / edge guard / raw confidence make no difference, RANSAC
without re-fit is the worst solver) held on 6 of 6.

## Choices made after seeing results

- None that change a variant, a threshold or the default setting.
- Presentation only: shared log axis with plain tick labels in `points.png`, linear axes
  starting at zero in `solvers.png`, and the drift tables in `chaining.md` limited to the
  primary pseudo-GT and ARKit to keep the file readable (drift against every reference
  is in `chaining.csv`).

## Limitations

- Six segments, two sessions, one device. Differences of a few millimetres between
  filter sets are well inside what one more clip could reverse.
- The references are imperfect. Pi3X is a model prediction on 45 or 60 frames; ARKit is
  the phone's own estimate and uses the same LiDAR and camera. On cap01 hard VGGT and
  MapAnything disagree strongly with Pi3X and ARKit (ATE 31 to 86 cm across the
  variants), so those rows barely discriminate between variants there; they are in the
  `.md` files for completeness. On cap01 easy and medium VGGT ranks the main contrasts
  the same way as Pi3X.
- On cap02 and cap03 the default run is 13 and 16 times its reference noise floor and
  has a rotation problem (too little rotation recovered, which also lowers the Sim3
  scale) that no variant here addresses (`notes/evaluation_failure_analysis.md`), so
  sub-centimetre differences between variants on those two clips rank trajectories that
  are all wrong in the same way.
- The Pi3X drift uses the Sim3 scale fitted on the whole trajectory (a few early frames
  cannot fix a scale), so it is not a pure "first second only" quantity; the ARKit drift
  (scale 1) is.
- RANSAC is run with one seed (0) and 256 iterations. Seed-to-seed variation was not
  measured, so sub-centimetre differences between RANSAC variants may partly be seed
  noise.
- The filters interact (LiDAR confidence and the edge guard remove largely the same
  points), and the ladder order is fixed, so the ladder shows the effect of each filter
  given the ones before it; the leave-one-out rows give the other view. Other orders and
  threshold values were not explored, on purpose.
- The depth-range filter is untested by this data (nothing beyond 4.5 m).
- "All tracked points" still requires a valid depth sample; without depth there is no
  3D point to use.
