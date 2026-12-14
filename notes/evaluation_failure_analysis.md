# Evaluation against pseudo-GT, and failure analysis

**In short.** How a trajectory is scored (Sim3 / SE3, ATE, RPE) and how the cap02 / cap03
failure is traced to the tracks rather than the depth, using controlled swaps and per-pair
diagnostics.

Two proposal items: "align our trajectory to the pseudo-GT (similarity alignment) and
report absolute trajectory error and relative pose error", and "when results are poor,
determine whether the cause is the point tracks, the depth maps, or both".

**Nothing here is ground truth.** Pi3X, VGGT and MapAnything are predictions of 3D
models on sampled frames (45 per cap01 segment, 60 per tabletop clip); ARKit is the
phone's own visual-inertial odometry. Six segments from two sessions with one phone, so
no statement below is a statistical claim: values are per segment.

## What was built

| file | what it does |
|---|---|
| `scripts/evaluate.py` | default trajectory vs every reference, reference vs reference, tables and figures |
| `dtp/diagnose.py` | the measurements: epipolar error of tracks, cross-view depth consistency, depth-source agreement, residual split, the two track swaps, motion ratio, depth-only scale test |
| `scripts/failure_analysis.py` | runs all of them per segment, swap tests, per-pair attribution, verdict |
| `tests/test_dtp_diagnose.py` | 23 synthetic tests (including the ARKit-only path of `evaluate.py`) |

Commands (from the repository root; any number of captures):

```
python scripts/evaluate.py cap01_14pro            # ~30 s
python scripts/failure_analysis.py cap01_14pro    # ~5 min (6 pipeline runs per segment)
```

Outputs: `results/<capture>/evaluation/` (`evaluation.md`, `metrics.csv`,
`reference_steps.csv`, `overlay_*.png`, `error_over_time_*.png`,
`reference_agreement_*.png`) and `results/<capture>/failure_analysis/`
(`failure_analysis.md`, ten csv files, `swap_tests.png`, and per segment `tracks_*.png`,
`depth_*.png`, `attribution_*.png`, `timeline_*.png`). One table of the default pipeline
over all six segments is `results/_pooled/evaluation.md` (written by
`scripts/pool_optional.py`).

Both scripts skip a segment without tracks with a message, and work with ARKit as the
only reference (checked on a temporary capture made of the cap01 easy segment with only
`tracks.npz` in its cache: `evaluate.py` reports ARKit SE3 / Sim3 and says no pseudo-GT
was found; `failure_analysis.py` skips the depth swap, runs everything else and gives the
verdict "undetermined (no independent reference)").

## Part 1: evaluation

### Units

`dtp.metrics.evaluate_trajectory` aligns our trajectory *onto* the reference, so the raw
error is in the reference's units. Pi3X and VGGT are not metric (`metric=False` in their
files). The rule implemented in the core, for every script: the error is measured in the
reference's frame and multiplied by that reference's `metric_scale`. For a metric
reference (ARKit, MapAnything) it is 1. For Pi3X and VGGT it is the scale of the Sim3
alignment of the reference onto ARKit on their common frames, computed once per segment
(`dtp.pipeline.set_metric_scales`); on cap01:

| segment | Pi3X -> ARKit | VGGT -> ARKit |
|---|---:|---:|
| easy | 1.2330 | 8.0143 |
| medium | 1.1136 | 2.8872 |
| hard | 1.1828 | 2.3240 (meaningless: VGGT is broken here) |

The factor belongs to the reference, not to the trajectory being scored, so all
variants scored against one reference are multiplied by the same number, and
reference-versus-reference comparisons use the same factors. A factor computed from the
trajectory being scored would make the unit depend on that trajectory's size and reward
a run that under-reports motion. Two things follow and should be said wherever these
numbers are used: Pi3X and VGGT are independent of ARKit in the *shape* of the path but
get their *unit* from ARKit; and for a reference that breaks, the factor is as
unreliable as the reference. Rotation errors are unaffected.

### Headline: the default pipeline on all six segments

Rule: Pi3X when present, else the first pseudo-GT, else ARKit. Pi3X was fixed as the
primary reference before any of this was computed; the cross-reference tables below
support that choice. From `results/_pooled/evaluation.md`:

| segment | frames | ARKit path (m) | median depth of used points (m) | ATE vs Pi3X, Sim3 (cm) | RPE step (cm / deg) | floor: Pi3X vs ARKit (cm) | ATE / floor | ATE vs ARKit SE3 (cm) | ATE vs ARKit Sim3 (cm) | scale, ours -> ARKit | failed pairs |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| cap01 easy | 450 | 3.96 | 0.99 | 4.39 | 1.59 / 0.331 | 2.81 | 1.6 | 2.48 | 2.11 | 1.012 | 0 |
| cap01 medium | 450 | 3.10 | 1.39 | 3.31 | 1.42 / 0.470 | 0.88 | 3.8 | 3.71 | 3.67 | 1.007 | 0 |
| cap01 hard | 450 | 4.59 | 1.88 | 3.86 | 2.28 / 0.455 | 2.13 | 1.8 | 8.65 | 2.74 | 1.080 | 0 |
| cap02 full | 846 | 1.28 | 0.25 | 5.60 | 0.92 / 2.872 | 0.42 | 13.3 | 7.26 | 5.37 | 0.692 | 0 |
| cap03 full | 624 | 1.31 | 0.30 | 4.43 | 0.61 / 1.728 | 0.28 | 16.1 | 5.40 | 4.31 | 0.824 | 0 |
| cap04 full | 640 | 1.83 | 0.49 | 1.67 | 0.39 / 0.459 | 0.59 | 2.8 | 1.69 | 1.65 | 0.985 | 0 |

"RPE step" is over one pseudo-GT sample (10 to 14 frames). RPE over one second on cap01
is 2.84 / 0.811, 2.75 / 0.977 and 3.40 / 0.825 (cm / deg).

Reading:

- **In centimetres the six segments look alike; relative to the size of the motion and
  to the reference noise they do not.** On cap01 the paths are 3.10 to 4.59 m long, so
  3 to 4 cm is about 1 % of the path, 1.6 to 3.8 times the floor. The tabletop paths are
  1.3 to 1.8 m: 5.60 cm on cap02 is 4.4 % of the path and 4.43 cm on cap03 is 3.4 %,
  against 0.9 % on cap04, and the floor is much lower there (0.3 to 0.6 cm), so cap02 and
  cap03 are 13 and 16 times their floor. **cap04 is the best segment of the six, cap02
  and cap03 are clear failures.**
- **The Sim3 scale onto ARKit falls as the camera gets closer to the table, and it is
  not a size ratio.** It is 0.985 (cap04, used points at 0.49 m), 0.824 (cap03, 0.30 m)
  and 0.692 (cap02, 0.25 m). Measured over one-second windows our path length is 1.010 /
  0.983 / 0.979 of ARKit's on cap02 / cap03 / cap04, i.e. the step lengths are right;
  what is short is the rotation: 0.833 / 0.870 / 0.982 of ARKit's over one second
  (`notes/verification.md`, 6a). The camera orbits the objects; an orbit with the right
  step length and too little turning becomes a wider arc, so the camera centres spread
  out more than ARKit's (by 30 / 17 / 1.3 %) and the Sim3 fit shrinks them. For a pure
  size difference the scale ours -> ARKit times the scale ARKit -> ours is 1 (cap01
  hard: 0.999, a real 7 % shortfall in path length); on cap02 and cap03 the product is
  0.807 and 0.926. The Pi3X shape error grows in the same order: 1.67, 4.43, 5.60 cm.
  Three clips are three points, not a law, and distance is not the only thing that
  differs between them (cap04 also has room background and three objects); inside a
  clip the path ratio does not follow the point depth (Spearman 0.15 / -0.39 / 0.09).
- **The rotation is off on cap02 and cap03.** RPE over one pseudo-GT step is 2.87 and
  1.73 degrees against a floor (Pi3X against ARKit) of 0.65 and 0.34 degrees; on cap04
  it is 0.46 against 0.38, on cap01 0.33 to 0.47. Over one second against ARKit the
  default run is off by 5.2 and 4.2 degrees on cap02 and cap03 against 0.58 on cap04
  and 0.76 to 1.02 on cap01 (`results/<capture>/summary_default.md`, ARKit SE3 rows).
- No pair failed on any of the six segments. "No failed pairs" is therefore not
  evidence of a good trajectory: on cap02 the median inlier ratio is 0.995
  (`results/cap02_tabletop1/design/solvers.md`) while the result is the worst of the
  six.

### How far the references can be trusted

Sim3 ATE (cm, metric) between every pair of trajectories on common frames
(`results/<capture>/evaluation/evaluation.md`, cross tables):

| segment | Pi3X-ARKit | Pi3X-VGGT | VGGT-ARKit | Pi3X-MapAnything k / kd | MapAnything k-ARKit / kd-ARKit | ours-Pi3X | ours-ARKit |
|---|---:|---:|---:|---:|---:|---:|---:|
| cap01 easy | 2.81 | 4.39 | 5.98 | 8.67 / 11.22 | 9.51 / 11.51 | 4.39 | 2.11 |
| cap01 medium | 0.88 | 1.15 | 1.73 | 6.36 / 5.74 | 6.20 / 5.05 | 3.31 | 3.67 |
| cap01 hard | 2.13 | 41.75 | 102.73 | 30.70 / 44.72 | 33.35 / 39.58 | 3.86 | 2.74 |
| cap02 full | 0.42 | 0.47 | 0.52 | - | 7.17 / 8.82 | 5.60 | 5.37 |
| cap03 full | 0.28 | 0.36 | 0.38 | - | 1.11 / 2.24 | 4.43 | 4.31 |
| cap04 full | 0.59 | 0.60 | 0.76 | - | 1.72 / 2.65 | 1.67 | 1.65 |

Reading:

- **Pi3X and ARKit agree to 0.9 to 2.8 cm on cap01 and 0.3 to 0.6 cm on the tabletop
  clips**, and that is the noise floor: an error of ours against Pi3X, or a difference
  between two variants, cannot be resolved below it. On cap01 our trajectory, which uses
  neither, is within 2.1 to 4.4 cm of both (Pi3X's unit comes from ARKit, so this is
  agreement in shape; in scale only ours and ARKit are independent); on cap01 easy our
  error (4.39) is only 1.6 times the floor. On the tabletop clips VGGT agrees with Pi3X
  and ARKit to 0.4 to 0.8 cm, so three references are within 0.8 cm of each other while
  our trajectory is 4 to 6 cm from all of them on cap02 and cap03: there the error is
  ours beyond reasonable doubt.
- **VGGT breaks on cap01 hard, in the second half, and is fine elsewhere.** Step by step
  against ARKit (no alignment; `reference_steps.csv`, `reference_agreement_hard.png`):
  for the first 20 steps VGGT's relative rotations differ from ARKit's by 0.1 to 0.3 deg
  and its step lengths are within about 10 % of the typical ratio. From the step at
  frames 3579-3589 on, directly before the fastest turn of the segment (ARKit: 21.9 deg
  within one 11-frame step at 3589-3600), the rotation difference rises to 0.4 to 1.9
  deg and the step lengths are off by factors of 0.3 to 13 (14 of 44 steps off by more
  than 1.5x). Its global Sim3 fit is then meaningless (our scale onto it is 0.077 and
  its metric factor 2.3 where easy and medium give 8.0 and 2.9; the ATE of 40 to 100 cm
  against it depends on which trajectory is aligned to which and on that factor). On
  cap01 easy and medium VGGT is usable: 4.4 and 1.2 cm from Pi3X.
- **MapAnything (both variants) is the least consistent reference on every segment and
  breaks on cap01 hard and cap02.** On cap01 easy and medium it is 5 to 12 cm from Pi3X
  and from ARKit, with 0.6 to 1.2 deg rotation RPE per step against 0.12 to 0.19 deg for
  Pi3X and VGGT, and 9 to 22 of 44 steps have a length off by more than 1.5x. On cap01
  hard it degrades from the same place as VGGT (first bad steps 3508-3518 and 3569-3579)
  and ends with step lengths 9 to 25 times too long and a 6.4 deg rotation difference in
  the step 3804-3814. On cap02 its K-only variant is 7.2 cm from ARKit with a rotation
  RPE of 31.8 degrees per step against every other trajectory and a single step that
  differs from ARKit by 159.9 degrees (frames 344-358), with 23 of 59 steps off in
  length by more than 1.5x. On cap03 and cap04 it is 1.1 to 2.7 cm from ARKit, three to
  eight times Pi3X's distance from ARKit. The two variants agree with each other better
  than with anything else (they share a model).
- **MapAnything's metric scale is not usable on the tabletop clips.** The scale that
  maps our trajectory onto the K-only variant is 4.30 / 5.98 / 4.42 where onto ARKit it
  is 0.69 / 0.82 / 0.99, i.e. that variant's "metric" path is 4.5 to 7 times ARKit's.
  Errors measured in its frame are inflated by that factor (the tables label these rows
  "metres" because the reference is flagged metric), which is why the rows "ours vs
  mapanything_k" read 63 / 34 / 12 cm; they are not pipeline errors. The K + depth
  variant is 0.20 / 0.92 / 1.06 (0.3x ARKit's size on cap02, 1.1x on the other two). So
  no metric pseudo-GT independent of ARKit is available to settle a scale question.
- Pi3X on cap01 hard has one doubtful step, the same 3804-3814 (1.0 deg, length ratio
  0.6). The 32 to 46 cm rows for VGGT and MapAnything on cap01 hard in
  `summary_default.md` are failures of those references, not of the pipeline: in the
  same frames Pi3X, ARKit and our trajectory agree to 2 to 4 cm.

Caveat: ARKit is the arbiter in the step-by-step tables. It is the phone's
visual-inertial odometry and its rotation is the most trustworthy quantity available,
but the argument that does not depend on it is the cross table (VGGT and MapAnything are
far from *everything*, including each other).

## Part 2: failure analysis

### Swap tests

Six runs of the unchanged default pipeline per segment. Depth swap: PromptDA depth
(`depth.source = depth_promptda`, LiDAR confidence filter kept so the point filters stay
the same). Track swap, two constructions:

- *query-anchored*: each point's LiDAR 3D position at the first frame where it passes
  the filters (its query frame for 90 to 93 % of the points on cap01) is re-projected
  into all frames with ARKit poses, tracker visibility kept;
- *pair-level*: the points and first-frame pixels of the default run are kept; only the
  pixel in the second frame of each solved pair is replaced by the ARKit re-projection.

The query-anchored swap changes two things at once: it also drops the observations of
long-lived tracks (on cap01 it keeps 62 / 97 / 81 % as many usable observations on easy /
medium / hard, and the median number of shared points per pair on easy falls from 552 to
233; see "long tracks" below). The pair-level swap keeps the point set (552 -> 542).

cap01 (`results/cap01_14pro/failure_analysis/`):

| segment | inputs | ATE vs Pi3X (cm) | ATE vs ARKit SE3 (cm) | translation ratio | rotation ratio |
|---|---|---:|---:|---:|---:|
| easy | default | 4.39 | 2.48 | 0.988 | 0.956 |
| easy | PromptDA depth | 4.65 | 2.51 | 1.000 | 0.941 |
| easy | tracks: query-anchored | 2.73 | 3.62 | 0.976 | 0.993 |
| easy | tracks: pair-level | 3.02 | 0.62 | 1.001 | 0.993 |
| easy | both (query / pair) | 2.78 / 2.98 | 2.47 / 0.85 | 0.989 / 1.008 | 0.983 / 0.995 |
| medium | default | 3.31 | 3.71 | 1.022 | 1.012 |
| medium | PromptDA depth | 3.58 | 3.80 | 1.016 | 0.995 |
| medium | tracks: query-anchored | 2.20 | 2.71 | 1.007 | 1.007 |
| medium | tracks: pair-level | 1.14 | 1.42 | 1.015 | 1.005 |
| medium | both (query / pair) | 1.90 / 2.41 | 2.52 / 2.72 | 1.010 / 1.008 | 0.994 / 0.992 |
| hard | default | 3.86 | 8.65 | 0.929 | 1.016 |
| hard | PromptDA depth | 5.00 | 7.26 | 0.947 | 1.009 |
| hard | tracks: query-anchored | 3.25 | 5.92 | 0.967 | 1.013 |
| hard | tracks: pair-level | 2.71 | 2.35 | 0.980 | 1.005 |
| hard | both (query / pair) | 2.31 / 3.72 | 2.49 / 2.01 | 0.983 / 0.999 | 1.011 / 0.997 |

Noise floor (Pi3X vs ARKit): 2.81 / 0.88 / 2.13 cm. "Translation / rotation ratio" = how
much motion the run reports relative to ARKit over one-second windows.

Tabletop clips (`results/<capture>/failure_analysis/failure_analysis.md`; ATE vs Pi3X,
Sim3, cm; in brackets ATE vs ARKit SE3, which for the track swaps is circular as
explained below):

| segment | default | PromptDA depth | tracks: query-anchored | tracks: pair-level | both (pair-level) | floor | script verdict |
|---|---:|---:|---:|---:|---:|---:|---|
| cap02 full | 5.60 (7.26) | 6.37 (8.52) | 1.09 (0.99) | 1.07 (1.12) | 1.70 (1.68) | 0.42 | tracks |
| cap03 full | 4.43 (5.40) | 4.68 (5.45) | 0.34 (0.38) | 0.65 (0.73) | 1.08 (1.23) | 0.28 | tracks |
| cap04 full | 1.67 (1.69) | 2.35 (2.45) | 0.75 (1.08) | 0.65 (0.75) | 1.29 (1.35) | 0.59 | tracks |

**What the track swap can and cannot show.** Reference-projected pixels are built from
ARKit, so the swapped run is pulled to ARKit by construction. Its ARKit column is not an
accuracy; it is the error that the depth alone leaves when the pixels agree with ARKit.
Scoring against Pi3X avoids the direct circularity but not all of it: a run that
reproduces ARKit scores roughly what ARKit scores against Pi3X, which is the floor. So
the swap bounds what ARKit-consistent tracks could gain and shows how small the
depth-only error is; by itself it cannot show that the tracker rather than ARKit is
wrong, and it resolves nothing below the floor. On the tabletop clips Pi3X and VGGT,
which use neither the tracker nor the LiDAR, side with ARKit to 0.3 to 0.8 cm, so there
the circularity matters less, though it is not removed.

Reading:

- **The depth swap never helps** (6 of 6): PromptDA depth is worse against Pi3X by
  +0.3, +0.3, +1.1 cm on cap01 and +0.8, +0.3, +0.7 cm on cap02 / cap03 / cap04.
  PromptDA is prompted by the same LiDAR, so this does not test LiDAR against an
  independent sensor; it says that the refinement does not remove whatever limits the
  pose.
- **The track swap lowers the Pi3X error on 6 of 6.** On cap01 the pair-level gain is
  1.4 (easy), 2.2 (medium) and 1.2 cm (hard); only on medium is that larger than the
  floor. On the tabletop clips it is far above the floor: cap02 5.60 -> 1.07 cm (floor
  0.42), cap03 4.43 -> 0.65 cm (floor 0.28), cap04 1.67 -> 0.65 cm (floor 0.59), a gain
  of 11, 14 and 1.7 times the floor (10.7, 13.7 and 1.73 from the unrounded values in
  `swap_tests.csv` and `metrics.csv`).
- **With ARKit-consistent pixels, LiDAR depth reproduces ARKit**: 0.62 / 1.42 / 2.35 cm
  (SE3) on cap01 and 1.12 / 0.73 / 0.75 cm on cap02 / cap03 / cap04, against 1.69 to
  8.65 cm for the default runs. If ARKit is right, most of the default run's
  disagreement with it enters through the 2D positions, not through the depth values;
  the LiDAR depth at 0.25 to 0.5 m is good enough for a sub-centimetre to 1 cm
  trajectory.

### Track quality measured without depth

Epipolar (Sampson) error of the tracker's pixels under the reference relative pose,
pairs about 10 frames apart, points visible in both frames (RGB is 1920 px wide; "gross"
= above 7.5 px, 2 px at the tracker's input size). cap01:

| segment | visible tracks / frame (median, min) | usable 3D points / frame (median, min) | Sampson median / p90 px, gross (ARKit motion) | same under Pi3X motion |
|---|---|---|---|---|
| easy | 805, 406 | 620, 258 | 1.07 / 3.33, 1.4 % | 2.20 / 6.28, 6.1 % |
| medium | 414, 217 | 312, 129 | 1.22 / 4.37, 3.4 % | 1.60 / 4.86, 4.1 % |
| hard | 716, 259 | 576, 104 | 1.46 / 5.42, 5.1 % | 2.09 / 7.24, 9.3 % |

All six segments, together with the depth and motion measures
(`results/<capture>/failure_analysis/segments.csv` and `failure_analysis.md`):

| segment | Sampson median px / gross share (ARKit motion, 10 frames) | LiDAR cross-view difference (%) | LiDAR pixels at confidence 2 | translation ratio ours / ARKit (1 s windows) | rotation ratio | depth-only scale, LiDAR (IQR) | fastest rotation (deg/s) |
|---|---|---:|---:|---:|---:|---|---:|
| cap01 easy | 1.07 / 1.4 % | 0.76 | 0.49 | 0.988 | 0.956 | 1.035 (1.022-1.049) | 19.9 |
| cap01 medium | 1.22 / 3.4 % | 0.54 | 0.54 | 1.022 | 1.012 | 0.997 (0.968-1.046) | 56.0 |
| cap01 hard | 1.46 / 5.1 % | 0.77 | 0.50 | 0.929 | 1.016 | 0.979 (0.946-1.004) | 93.1 |
| cap02 full | 3.20 / 25.8 % | 1.19 | 0.81 | 0.987 | 0.798 | 1.003 (0.952-1.048) | 57.2 |
| cap03 full | 2.79 / 18.6 % | 0.49 | 0.83 | 0.982 | 0.860 | 1.001 (0.979-1.035) | 45.5 |
| cap04 full | 2.07 / 9.4 % | 0.44 | 0.78 | 0.979 | 0.983 | 0.998 (0.947-1.051) | 40.7 |

- On cap01 the tracks are consistent with the reference motion over 10 frames to about
  one pixel in the median; hard is 35 % worse than easy in the median and has 3.6 times
  as many gross errors. The error is larger under Pi3X's poses than under ARKit's, which
  is a statement about the references (Pi3X's relative poses over 10 frames are
  noisier), not about the tracks.
- **On the tabletop clips the tracks are worse**: median 2.1 to 3.2 px and 9 to 26 %
  grossly inconsistent, although the peak rotation speeds (41 to 57 deg/s) are in the
  range of cap01 medium (56) and below cap01 hard (93). Even at a gap of 5 frames, the
  gap the default pipeline uses, cap02 has 20 % gross errors among the usable points and
  cap03 11 % (cap04 2.8 %; cap01 0.2 to 1.3 %). On cap01 track errors appear mainly at
  long gaps, which the default pipeline does not use; on cap02 and cap03 they are
  present at the gap it uses.
- By track age on cap01 (ARKit motion): 0.86 -> 1.38 px (easy), 1.15 -> 2.15 px
  (medium), 1.00 -> 2.09 px (hard) from tracks younger than 30 frames to tracks older
  than 180; gross share on hard 1.4 % -> 9.0 %. Old tracks are worse.
- **Long tracks do not stay on the same physical point.** Epipolar error against the
  frame gap on cap01 (`epipolar_by_gap.csv`, usable points, median px / gross share):

  | gap (frames) | easy | medium | hard |
  |---:|---|---|---|
  | 5 | 0.80 / 0.2 % | 0.94 / 0.6 % | 1.05 / 1.3 % |
  | 10 | 1.08 / 0.9 % | 1.21 / 2.1 % | 1.43 / 4.8 % |
  | 30 | 1.71 / 5.2 % | 2.06 / 8.4 % | 2.36 / 16.9 % |
  | 60 | 3.35 / 33.6 % | 3.25 / 14.8 % | 3.31 / 26.6 % |
  | 120 | 15.17 / 60.3 % | 6.18 / 42.5 % | 12.21 / 56.6 % |

  At 4 s more than half of the points that the tracker still marks visible (and that
  pass every depth filter) violate the epipolar geometry grossly. On easy the camera
  moves about 1 m sideways past objects 1.0 to 1.4 m away in that time, so many of those
  points cannot be in view any more; the track has slid onto something else while
  keeping its "visible" flag. On the tabletop clips, at a gap of 120 frames, 38 %, 66 %
  and 68 % of usable points are gross on cap02 / cap03 / cap04. The default pipeline
  only ever uses a point across at most 5 frames; anything that uses long tracks (long
  keyframe gaps, 3D track visualisation, any joint optimisation over many frames) would
  be affected.

### Depth quality measured without tracks

cap01:

| segment | LiDAR pixels at confidence 2 (median, min) | visible tracks passing the depth filters | cross-view difference, LiDAR (median %, cm) | LiDAR conf 2 | PromptDA | PromptDA vs LiDAR at conf-2 pixels (median %, signed cm) |
|---|---|---:|---|---:|---|---|
| easy | 0.49, 0.45 | 0.80 | 0.76 %, 0.92 cm | 0.51 % | 0.86 %, 1.05 cm | 1.31 %, +1.34 |
| medium | 0.54, 0.41 | 0.76 | 0.54 %, 0.74 cm | 0.41 % | 0.64 %, 0.93 cm | 0.94 %, +1.03 |
| hard | 0.50, 0.38 | 0.79 | 0.77 %, 1.14 cm | 0.44 % | 0.74 %, 1.25 cm | 1.14 %, +1.26 |

- Depth maps 10 frames apart agree to 0.4 to 0.8 % of depth (under 1.3 cm) once warped
  with the ARKit motion on cap01, cap03 and cap04 (table above and the six-segment
  table); cap01 hard is not worse than easy. This number includes ARKit's own error over
  10 frames, so the depth itself is at least this good. On cap02, the clip at 0.25 m, it
  is 1.19 % (12 % of pixels differing by more than 5 %): there the depth is measurably
  less consistent than elsewhere, though replacing the tracks alone still removes four
  fifths of the error.
- On cap01 about half of the LiDAR pixels have confidence 2 and about 80 % of visible
  tracks pass the depth filters, on every segment; no collapse of depth coverage on
  hard. On the tabletop clips 78 to 83 % of LiDAR pixels have confidence 2.
- On cap01 PromptDA is systematically about 1 % (1.0 to 1.3 cm) deeper than the LiDAR it
  is prompted with, and is not more self-consistent across views than the LiDAR.

### Metric scale: the 8.65 cm on cap01 hard

The SE3 error against ARKit on cap01 hard (8.65 cm against 2.48 and 3.71) drops to
2.74 cm with one extra scale factor (1.080). It is a disagreement about how far the
camera moved, not about the shape of the path:

| segment | translation ratio ours / ARKit | rotation ratio | depth-only scale, LiDAR (median, IQR) | depth-only scale, PromptDA |
|---|---:|---:|---|---|
| easy | 0.988 | 0.956 | 1.035 (1.022-1.049) | 1.053 (1.044-1.072) |
| medium | 1.022 | 1.012 | 0.997 (0.968-1.046) | 1.038 (1.021-1.059) |
| hard | 0.929 | 1.016 | 0.979 (0.946-1.004) | 1.006 (0.986-1.020) |

- On hard we report 7 % less translation than ARKit and 1.6 % more rotation. A tracker
  that under-reports image motion (blur, lag) would shorten both, so that simple
  explanation does not fit.
- "Depth-only scale" is a test that uses no tracks: keep ARKit's rotation, scale its
  translation, and find the scale at which depth maps 30 frames apart agree best. It has
  a bias of its own (it is not 1 on easy), so only differences between segments mean
  something: from easy to hard it falls by 5.6 points with LiDAR and 4.7 with PromptDA,
  the pipeline's translation ratio by 5.9. **The depth maps alone, without any tracks,
  show the same shift.** So most of the scale disagreement on hard is between the depth
  maps and ARKit's translation and is not created by the tracker. Which of the two is
  off cannot be decided with the data here (Pi3X has no metric scale; MapAnything claims
  one but is broken on this segment).
- PromptDA depth reports 1.8 points more translation than LiDAR on hard (0.947 vs
  0.929), consistent with being 1 % deeper.
- The test is noisy per pair (IQR of 3 to 8 points), needs depth relief along the
  motion, and medium does not follow the pattern cleanly. Treat the direction as
  supported and the size as rough.
- This explanation does not apply to the tabletop clips: there the depth-only scale is
  1.003 / 1.001 / 0.998 and the translation ratio 0.99 / 0.98 / 0.98, i.e. the LiDAR depth
  is consistent with ARKit's translation and the steps have the right length; what is
  off is the rotation (0.80 / 0.86 / 0.98 of ARKit's in these one-second windows). The low
  Sim3 scale of cap02 and cap03 largely disappears when the tracks are replaced (scale
  onto ARKit after the pair-level swap: 0.941 on cap02, 1.000 on cap03, 0.988 on cap04;
  `arkit_sim3_scale` in `swap_tests.csv`).

### Per-pair attribution

Error of each solved pair against ARKit's relative pose, Spearman rank correlation with
per-pair measures (`correlations.csv`; translation error, all pairs). cap01:

| measure | easy | medium | hard |
|---|---:|---:|---:|
| tracks: Sampson median px (no depth) | 0.16 | 0.36 | 0.42 |
| tracks: share of gross epipolar errors | 0.04 | 0.27 | 0.36 |
| depth: cross-view difference % (no tracks) | 0.27 | 0.30 | 0.19 |
| depth: confidence-2 share | -0.11 | -0.23 | 0.05 |
| both: 3D residual along the ray | 0.39 | 0.59 | 0.59 |
| both: 3D residual across the ray | 0.30 | 0.51 | 0.47 |
| motion: ARKit rotation speed | -0.02 | 0.33 | 0.20 |

For the rotation error on cap01 the track measure against the depth measure is 0.40 /
0.39 / 0.54 against 0.41 / 0.31 / 0.23: level on easy, ahead on medium and clearly ahead
on hard. The 3D residuals correlate best but they mix both inputs. On the tabletop clips
the solver's 3D residual again correlates best with the per-pair translation error (rho
0.81 / 0.66 / 0.54); the number of shared points correlates negatively with the error
(rho -0.58 / -0.49 / -0.30), and on cap02 the depth cross-view measure correlates as
strongly as the motion speed (0.66 and 0.64). These are moderate correlations of noisy
per-pair errors (a few millimetres, the size of ARKit's own frame-to-frame noise) within
one clip, driven largely by how fast the camera moves; supporting evidence only.

Worst one-second stretches (`windows.csv`, `timeline_*.png`): on cap01 hard, frames
210-240 contain the fastest turn (44 deg in the second, up to 93 deg/s); there the
Sampson median is 1.7 times the segment's typical value, 3 % of tracks are gross, the
shared points fall to 330 (0.6x), and the depth cross-view difference is 1.2x. The other
worst stretch on hard (60-90) has slow rotation and unremarkable measures and is a pure
translation shortfall (ours / ARKit = 0.845). On cap01 medium both worst stretches are
the fast turns (21 and 28 deg per second); on cap01 easy the worst stretches are 2 cm and
nothing stands out. On cap02 and cap03 the worst stretches fall at frames 450-510 of each
clip, with 22 to 31 degrees of rotation in the second and our translation at 0.66 to
0.90 of ARKit's; on cap02 the Sampson median is 2.6 times the clip's typical value and
half of the tracks are gross in the worst second.

### Cause of the tabletop failure

From the independent verification (`notes/verification.md`, 6a), made with ad-hoc
analysis scripts that are not part of the repository; these experiments are not options
of the pipeline and their numbers are quoted from that note.

- *Finding:* tracked points on the plain table plane lag behind the true image motion
  (they slide), and the solver under-recovers rotation from them. The flow the tracker
  reports, as a fraction of the flow that LiDAR depth and ARKit motion predict, at the
  5-frame gap the default pipeline uses, is 0.878 / 0.938 / 0.947 for points on the
  dominant plane on cap02 / cap03 / cap04 against 0.930 / 1.004 / 0.997 for points off it
  (cap01: 0.98 to 1.02 for both). Plane points are 60 / 57 / 47 % of the points used.
  They pass RANSAC because a point that slides along a plane still lies on the plane,
  which is why the inlier ratio stays above 0.99.
- *Using only off-plane points* repairs cap03 (ATE vs Pi3X 4.43 -> 1.81 cm, Sim3 scale
  1.009) and improves cap04 (1.67 -> 1.11 cm) but not cap02 (5.60 -> 5.37 cm), where the
  off-plane points lag too (0.930, at every depth). Plane points alone give the worst
  trajectory on all three clips.
- *Ruled out:* the LiDAR depth scale (a track-free cross-view test gives a best
  translation factor of 1.000 / 1.013 / 1.025, where a depth error matching the Sim3
  scale would need 1.44 on cap02; the test is weak on cap02 and excludes a large error,
  not a 5 % one); ARKit (the rotation ratio against Pi3X, which uses neither ARKit nor
  the LiDAR, is the same: 0.840 / 0.873 / 0.983); the pipeline's geometry (same depth,
  lifting, filters, solver and chaining with ARKit-reprojected pixels: Sim3 scale 0.954 /
  0.985 / 1.033); a missing lower depth limit on cap02 (with `depth_min` 0.20 to 0.30 m
  the result gets worse). All three trackers show the effect (Sim3 scale on cap02 0.692
  / 0.586 / 0.515 for CoTracker3 / BootsTAPIR / LocoTrack).

**Why the table points lag, and why that shortens rotation** (plane-lag analysis,
`scripts/analyze_plane_lag.py`, `results/<capture>/plane_lag/`, full write-up and the
list of one-off checks in `notes/plane_lag.md`; not independently recomputed):

- *Established:*
  - the lag is a purely 2D effect along the flow direction: a depth-free test that
    predicts table points with the plane homography from ARKit reproduces it;
  - it is governed by the distance to strong image structure, for all four trackers:
    online CoTracker3's table points move with about 0.96 to 0.98 of the true motion next
    to structure and 0.80 to 0.90 at 40 or more pixels (384 x 512) away;
  - far from structure the images do not determine the surface position: the true
    position is the best of seven candidate matches for only 18 to 25 % of table points
    against 55 to 75 % of background points, and what weak signal there is favours less
    motion than the surface makes;
  - glossy near surfaces lag while the matte, distant background at equally low texture
    does not;
  - the tracked motion is a shrunken copy of the surface motion, not the motion of a
    reflection;
  - lagging table queries were never on a surface feature: 43 to 61 % of table query
    points have no strong structure within 20 px at their query frame, and they lag from
    the first frames;
  - flow magnitude, shadows, point density (one-off check) and joint tracking are ruled
    out.
- *Consistent with, but not proven:* that the camera-following appearance component is
  the table's gloss; that the trackers fall back towards too little motion when
  appearance is uninformative.
- *Not established:* which physical appearance component causes the bias; why
  BootsTAPIR, LocoTrack and offline CoTracker3 fall back much further than online
  CoTracker3 far from structure (0.51, 0.47 and 0.39 against 0.80 on cap02); whether the
  phone's reflection or the hand's shadow contributes.
- *Why rotation and not translation, established in direction:* a lagging table point is
  still lifted onto the true plane, so the table points keep fixing the plane's tilt and
  distance and corrupt only the in-plane degrees of freedom; about 80 % of the rotation in
  these orbits is yaw (one-off check); the measured deficit is in yaw (0.831 / 0.862 /
  0.981 of ARKit's), present already in the pair solves before chaining (0.867 / 0.887 /
  0.983); making only the table points homography-consistent removes 73 / 85 / 93 % of
  the rotation deficit (rotation ratio 0.833 -> 0.955, 0.870 -> 0.981, 0.982 -> 0.999); a
  synthetic uniform lag removes rotation faster than path, while a reflection-type lag
  collapses the path instead.
- *Not fully explained in size:* a uniform lag at the measured median predicts only 1 to
  3 % rotation loss against the measured 13 to 17 %; the lag is worst during fast turns
  (rotation-weighted lag 0.66 / 0.71 against a per-step median of 0.78), which is
  consistent with the gap but not shown to close it. The near-unity path length is a
  balance of terms, not an invariance.
- Possible follow-up: a capture on a matte, textured table under the same motion would
  separate gloss from the other camera-fixed appearance components.

### Verdict per segment

The script's labels come from rules written after the first full cap01 run (so they are
a reading aid) and were applied unchanged to the tabletop clips: not failing if the
Pi3X ATE is not above the floor; otherwise the input whose swap removes at least 25 % of
the error; "undetermined (x suggested)" when that gain is smaller than the floor.

| segment | script label | reading | confidence |
|---|---|---|---|
| cap01 easy | undetermined (tracks suggested) | Not failing in any practical sense: 4.4 cm against a reference that is itself 2.8 cm from ARKit. What can be improved points to the tracks (swap gain 1.4 cm, depth swap none), but that gain is below the floor. | low |
| cap01 medium | tracks | Tracks. ARKit-consistent pixels cut the Pi3X error from 3.31 to 1.14 cm, a gain 2.5 times the floor; PromptDA depth does not help; depth-only error budget 1.4 cm; the worst stretches are the turns, where the epipolar error rises. | moderate |
| cap01 hard | undetermined (tracks suggested) | Two different things. (1) Shape: 3.86 cm against Pi3X, no worse than easy; tracks are suggested (swap gain 1.2 cm, track measures correlate with per-pair error, the fast turn at frames 210-240 degrades tracks and halves the usable points) but the gain is below the floor. (2) The 8.65 cm against ARKit is a 7 % translation-scale disagreement that the depth maps show without any tracks; it is between depth and ARKit, and which one is wrong is not decidable here. | low for (1); moderate that (2) is not a track failure, none on depth vs ARKit |
| cap02 full | tracks | Failing (13x the floor). Tracks: replacing the second pixel of each pair cuts 5.60 to 1.07 cm; PromptDA depth makes it worse; a quarter of the tracks are grossly inconsistent with the reference motion over 10 frames. The depth is less self-consistent here than on the other clips but is not what limits the result. | moderate to high that the 2D positions are where the error enters (sliding points on the table plane and, on this clip, off it too; `notes/verification.md` 6a); why they slide is open |
| cap03 full | tracks | Failing (16x the floor). Tracks, same pattern: 4.43 to 0.65 cm with the pair-level swap, depth swap worse, depth cross-view consistency as good as cap01. | moderate to high; off-plane points alone repair it in the independent test; why plane points slide is open |
| cap04 full | tracks | Working (1.67 cm, 2.8x the floor). What remains points to the tracks: 1.67 to 0.65 cm with the pair-level swap against a 0.59 cm floor, i.e. down to the floor; depth swap worse. | moderate |

"Both" is not supported anywhere. Depth is not the limiting input on any segment as far
as these tests can see: the depth swap never helps and the depth-only error budget is
the smallest term. The answer to the proposal's question on these six segments: when the
result is poor (cap02, cap03) the tests point at the point tracks, not the depth maps;
the independent verification narrows this to tracked points on the plain table plane
lagging behind the true image motion where no strong image structure is nearby, which
under-recovers the rotation about the table normal. Which appearance component causes the
lag is not established (see above).

## Conclusions from the first capture alone that did not hold on the tabletop clips

- "Over 10 frames the tracks are consistent with the reference motion to about one
  pixel": on the tabletop clips the median is 2.1 to 3.2 px with 9 to 26 % gross errors.
- "The default pipeline is not hurt by track errors because they appear only at long
  gaps": on cap02 and cap03 they are present at the 5-frame gap it uses.
- "A low Sim3 scale onto ARKit is a translation-scale disagreement that the depth maps
  show without tracks" (cap01 hard): on cap02 and cap03 the depth scale is consistent
  with ARKit and the low scale comes from under-recovered rotation.
- "VGGT breaks on fast motion" was a cap01-hard observation; VGGT is fine on all three
  tabletop clips.
- "3 to 4 cm is about 1 % of the path": true on cap01; on the shorter tabletop paths the
  same centimetres are 3.4 to 4.4 % of the path on the two failing clips.

## Choices made after seeing results

- The step-by-step reference table and figure (after the cross table showed VGGT and
  MapAnything far off on cap01 hard).
- The pair-level track swap, the epipolar-error-against-gap table, the motion ratios
  and the depth-only scale test (after the query-anchored swap lost up to 38 % of the
  observations and the cap01 hard error turned out to be a scale factor).
- The verdict rules and their thresholds (25 % gain, floor).
- Pre-declared and unchanged: Pi3X as headline, gross threshold 7.5 px, age bins, sample
  gap 10 frames, 3 cm / 5 % edge and occlusion tolerances (taken from the pipeline's own
  filter settings).

## Limitations

- Reference error, rolling shutter and any camera/pose time offset are counted as track
  or depth error by the epipolar and warp measures. They are upper bounds.
- The Sampson error does not see track error along the epipolar line, which is the
  direction that carries the translation magnitude.
- PromptDA is not an independent depth source. Video Depth Anything was not used for a
  swap: it needs scale alignment, and its scale is off by 1.7 to 5.9x on the tabletop
  clips (`notes/optional.md`).
- The track swap needs ARKit; on the tabletop clips ARKit, Pi3X and VGGT agree closely,
  so the circularity matters less than on cap01 but is not removed.
- Per-pair errors use ARKit only (the pseudo-GT has no pose for most pair frames).
- The cross-reference ATE is computed in one alignment direction; for a broken
  reference the number depends on the direction and on its metric factor (VGGT on cap01
  hard: 40 to 100 cm).
- The verdict rules were written after the first cap01 run and applied unchanged to the
  tabletop clips.
- `scripts/failure_analysis.py` is long (about 960 lines, mostly tables and figures).
