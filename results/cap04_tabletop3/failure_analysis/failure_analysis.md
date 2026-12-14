# cap04_tabletop3: failure analysis

Written by `scripts/failure_analysis.py`. Question: when the pose is poor, is the cause the
point tracks, the depth maps, or both? Everything below is measured on the capture itself.
**ARKit and the pseudo-GT are references, not ground truth**; an error in the reference
pose, rolling shutter or a camera/pose time offset is counted by the epipolar and
depth-warp measures as if tracks or depth were wrong.

## Verdict per segment

Rules (written after the first full run on cap01_14pro, so a reading aid, not a pre-registered
test): a segment is *not failing* when its ATE against the headline pseudo-GT is not above the
noise floor of that reference (the reference's own ATE against ARKit). Otherwise the cause is the
input whose swap removes at least 25 % of the error (pair-level track swap, PromptDA
depth swap); when that gain is smaller than the noise floor the verdict is "undetermined" with
the suggested input in brackets. Without a pseudo-GT the track swap cannot be scored fairly.
The labels compress the tables below; read them together with the scale section.

| segment | verdict | evidence |
|---|---|---|
| full | tracks | ATE vs pseudo-GT: default 1.67 cm; depth_swap 2.35, track_swap_pair 0.65, both_swap_pair 1.29; noise floor 0.59 cm |

## Swap tests

The default pipeline rerun with one input replaced. *Depth swap*: PromptDA depth (LiDAR-
prompted, so not independent of the LiDAR) with the same tracks and the same LiDAR confidence
filter. *Track swap, anchored at the query frame*: every point is anchored at its LiDAR 3D
position in the first frame where it passes the filters and re-projected into all other frames
with the **ARKit** poses; the tracker's visibility is kept and depth is read at the new pixels.
*Track swap, pair level*: the points and their first-frame pixels are those of the default run;
only the pixel in the second frame of each solved pair is replaced by the ARKit re-projection.
The pair-level swap keeps the point set (see "median shared points"); the query-anchored one
loses the observations of long-lived tracks, which no longer agree with the geometry (see the
gap table below), so it changes two things at once.

**Circularity.** Reference-projected pixels are built from ARKit, so a track-swapped run is
pulled towards ARKit by construction. Its ARKit columns are not an accuracy: they show how
closely the pipeline reproduces the poses it was handed, i.e. the error the *depth alone*
leaves, if ARKit is right. Its pseudo-GT column is independent of ARKit only in part: a run
that reproduces ARKit scores about what ARKit scores (the noise floor). So the track swap can
show an upper bound on what tracks that agree with ARKit would gain and how small the
depth-only error is; it cannot show that the tracker rather than ARKit is wrong, and nothing
finer than the noise floor. "Translation / rotation ratio" = how much motion the run reports
relative to ARKit over one-second windows (1 = the same).

| segment | inputs | ATE vs pseudo-GT cm | RPE step cm | RPE step deg | ATE vs ARKit SE3 cm | ATE vs ARKit Sim3 cm | translation ratio | rotation ratio | RPE 1 s vs ARKit cm | deg | median shared points |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| full | LiDAR depth + tracker tracks (default) | 1.67 | 0.39 | 0.459 | 1.69 | 1.65 | 0.979 | 0.983 | 0.69 | 0.581 | 564 |
| full | PromptDA depth + tracker tracks | 2.35 | 0.83 | 0.560 | 2.45 | 2.25 | 0.979 | 0.978 | 0.98 | 0.828 | 576 |
| full | LiDAR depth + reference-projected tracks (anchored at the query frame) | 0.75 | 0.34 | 0.399 | 1.08 | 0.74 | 0.964 | 1.000 | 0.59 | 0.263 | 554 |
| full | PromptDA depth + reference-projected tracks (anchored at the query frame) | 1.11 | 0.86 | 0.430 | 1.12 | 0.97 | 0.962 | 0.997 | 0.92 | 0.281 | 569 |
| full | LiDAR depth + reference-projected second pixel of each pair | 0.65 | 0.34 | 0.400 | 0.75 | 0.68 | 1.006 | 1.000 | 0.49 | 0.213 | 560 |
| full | PromptDA depth + reference-projected second pixel of each pair | 1.29 | 0.81 | 0.452 | 1.35 | 1.18 | 1.003 | 0.999 | 0.88 | 0.337 | 576 |

Noise floor (headline pseudo-GT vs ARKit, Sim3 ATE): full 0.59 cm.

Query-anchored tracks: full: 100.0 % of points anchored, 99.6 % of those at their query frame, 99 % as many usable observations as the default run. Points that never pass the filters have no anchor and are unused in both runs.

## Metric scale: our translation against ARKit's, and what the depth maps alone say

"Translation / rotation ratio": motion of the default run relative to ARKit over one-second
windows. A tracker that under-reports image motion would lower both; a ratio that is off for
translation only is a disagreement about metric scale. "Depth-only scale": the factor on
ARKit's translation that makes depth maps 30 frames apart most consistent with each other
(median and interquartile range over pairs; no tracks involved; LiDAR at confidence 2). It has
its own bias, so compare it between segments rather than with 1. It cannot say whether the
depth or ARKit is right.

| segment | translation ratio (default run) | rotation ratio (default run) | depth-only scale, LiDAR (median) | IQR | depth-only scale, PromptDA (median) | IQR | pairs |
|---|---:|---:|---:|---|---:|---|---:|
| full | 0.979 | 0.983 | 0.998 | 0.947-1.051 | 0.977 | 0.956-1.029 | 34 |

## Track quality, measured without depth

Epipolar (Sampson) error of the tracker's 2D positions for frame pairs about 10 frames
apart, under the reference's relative pose, over points the tracker marks visible in both
frames. "Gross" = above 7.5 px (2 px at the tracker's 512-px input; the RGB frame
is 1920 px wide). It sees only the error across the epipolar line.

| segment | visible tracks / frame (median) | min | usable 3D points / frame (median) | min | visible track length (median frames) | Sampson median px (ARKit) | p90 px | gross frac | Sampson median px (pseudo-GT) | p90 px | gross frac |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| full | 654 | 317 | 600 | 260 | 141 | 2.07 | 7.25 | 0.094 | 2.27 | 8.24 | 0.121 |

By track age (frames since the point was queried), all sample pairs pooled:

| segment | reference motion | track age | observations | median px | p90 px | gross frac |
|---|---|---|---:|---:|---:|---:|
| full | arkit | 0-29 | 1951 | 1.31 | 5.39 | 0.063 |
| full | arkit | 30-89 | 9223 | 2.15 | 6.06 | 0.068 |
| full | arkit | 90-179 | 8504 | 2.83 | 9.02 | 0.150 |
| full | arkit | 180+ | 17891 | 1.80 | 6.83 | 0.083 |
| full | pi3x_k | 0-29 | 3434 | 1.38 | 6.83 | 0.087 |
| full | pi3x_k | 30-89 | 9315 | 2.29 | 7.34 | 0.095 |
| full | pi3x_k | 90-179 | 8578 | 2.98 | 9.34 | 0.160 |
| full | pi3x_k | 180+ | 19303 | 2.17 | 8.29 | 0.122 |

Against the frame gap of the pair (ARKit motion; a pair starts every 15 frames). A track that still follows the same physical point keeps a small error
at any gap; "usable" = points that also pass the point filters in both frames:

| segment | gap (frames) | points | pairs | observations | median px | p90 px | gross frac |
|---|---:|---|---:|---:|---:|---:|---:|
| full | 5 | visible | 43 | 27374 | 1.35 | 4.25 | 0.027 |
| full | 5 | usable | 43 | 23808 | 1.33 | 4.25 | 0.028 |
| full | 10 | visible | 42 | 27975 | 1.95 | 6.89 | 0.085 |
| full | 10 | usable | 42 | 24114 | 1.94 | 6.89 | 0.086 |
| full | 30 | visible | 41 | 24602 | 3.94 | 15.36 | 0.278 |
| full | 30 | usable | 41 | 21115 | 3.89 | 15.31 | 0.274 |
| full | 60 | visible | 39 | 20412 | 6.00 | 25.85 | 0.428 |
| full | 60 | usable | 39 | 17689 | 5.79 | 25.10 | 0.417 |
| full | 120 | visible | 35 | 12162 | 13.26 | 50.69 | 0.693 |
| full | 120 | usable | 35 | 10514 | 12.57 | 48.36 | 0.682 |

## Depth quality, measured without tracks

Cross-view test: depth map a warped into frame b (~10 frames later) with the ARKit motion
and compared with depth map b; medians over pixels, depth edges excluded; "outliers" = pixels
differing by more than 5 % (occlusion or gross depth error). An ARKit translation error along
the viewing direction adds directly to this number.

| segment | LiDAR pixels at confidence 2 (median) | min | visible tracks passing depth filters | LiDAR cross-view median % | cm | outliers | LiDAR conf-2 cross-view % | PromptDA cross-view % | cm | PromptDA vs LiDAR (conf 2) median % | signed cm |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| full | 0.776 | 0.653 | 0.909 | 0.44 | 0.30 | 0.043 | 0.37 | 0.58 | 0.39 | 1.16 | -0.61 |

## Per-pair attribution (default run)

Every solved frame pair has an error against ARKit's relative pose and its own track, depth
and motion measures. Spearman rank correlation with the pair's translation / rotation error;
"keyframe pairs" are the keyframe-to-keyframe pairs (equal frame gap). Correlation is not
cause: fast motion raises the error and several measures at once.

### full (639 pairs, 127 keyframe pairs)

| input | measure | rho, trans err, all pairs | rho, rot err, all pairs | rho, trans err, keyframe pairs | rho, rot err, keyframe pairs |
|---|---|---:|---:|---:|---:|
| track | sampson_median_px | 0.17 | 0.36 | 0.03 | 0.26 |
| track | sampson_p90_px | 0.20 | 0.36 | 0.09 | 0.25 |
| track | sampson_gross_frac | 0.27 | 0.31 | 0.24 | 0.30 |
| track | sampson_used_median_px | 0.16 | 0.36 | 0.03 | 0.26 |
| track | n_shared | -0.30 | -0.22 | -0.24 | -0.12 |
| track | track_age_median | 0.10 | 0.20 | 0.17 | 0.25 |
| depth | warp_rel_median_pct | 0.33 | 0.46 | 0.21 | 0.36 |
| depth | warp_outlier_frac | 0.22 | 0.35 | 0.23 | 0.30 |
| depth | conf2_frac | 0.12 | 0.07 | 0.16 | 0.06 |
| depth | usable_of_visible_frac | -0.13 | -0.11 | -0.16 | -0.07 |
| depth | depth_median_m | 0.01 | -0.06 | -0.12 | -0.11 |
| both | inlier_ratio | -0.27 | -0.21 | -0.31 | -0.20 |
| both | solver_residual_median_mm | 0.54 | 0.49 | 0.45 | 0.32 |
| both | residual_along_ray_median_mm | 0.51 | 0.39 | 0.47 | 0.30 |
| both | residual_lateral_median_mm | 0.36 | 0.52 | 0.25 | 0.44 |
| motion | ref_rot_deg_per_s | 0.26 | 0.33 | 0.32 | 0.39 |
| motion | ref_trans_cm_per_s | 0.24 | 0.27 | 0.29 | 0.34 |

## Worst one-second stretches

The two stretches of each segment with the largest relative-pose error against ARKit across
the stretch, with the median of the per-pair measures inside and, in brackets, that value
divided by the segment's median over all stretches.

| segment | frames | error cm | error deg | our / ARKit translation | rotation in stretch deg | Sampson median px | gross frac | depth cross-view % | shared points | residual along ray mm | residual across ray mm |
|---|---|---:|---:|---:|---:|---|---|---|---|---|---|
| full | 90-120 | 1.85 | 0.44 | 0.995 | 20.9 | 1.32 (1.1x) | 0.011 (1.2x) | 0.38 (1.1x) | 984 (1.7x) | 2.0 (0.9x) | 1.3 (1.3x) |
| full | 570-600 | 1.40 | 0.84 | 0.829 | 15.7 | 0.99 (0.8x) | 0.026 (2.7x) | 0.36 (1.1x) | 1177 (2.1x) | 2.1 (1.0x) | 1.2 (1.2x) |

## Files

`segments.csv`, `swap_tests.csv`, `epipolar_by_age.csv`, `epipolar_by_gap.csv`,
`depth_scale_test.csv`, `sample_pairs.csv`, `frames.csv`, `pairs.csv`, `correlations.csv`,
`windows.csv`; figures `swap_tests.png` and per segment
`tracks_*.png`, `depth_*.png`, `attribution_*.png`, `timeline_*.png`.
