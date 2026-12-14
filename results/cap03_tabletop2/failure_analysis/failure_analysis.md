# cap03_tabletop2: failure analysis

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
| full | tracks | ATE vs pseudo-GT: default 4.43 cm; depth_swap 4.68, track_swap_pair 0.65, both_swap_pair 1.08; noise floor 0.28 cm |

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
| full | LiDAR depth + tracker tracks (default) | 4.43 | 0.61 | 1.728 | 5.40 | 4.31 | 0.982 | 0.860 | 1.12 | 4.238 | 464 |
| full | PromptDA depth + tracker tracks | 4.68 | 0.73 | 1.989 | 5.45 | 4.56 | 0.955 | 0.850 | 1.39 | 4.596 | 476 |
| full | LiDAR depth + reference-projected tracks (anchored at the query frame) | 0.34 | 0.21 | 0.470 | 0.38 | 0.29 | 1.016 | 0.997 | 0.30 | 0.473 | 448 |
| full | PromptDA depth + reference-projected tracks (anchored at the query frame) | 0.32 | 0.34 | 0.626 | 0.44 | 0.37 | 0.989 | 0.999 | 0.43 | 0.593 | 459 |
| full | LiDAR depth + reference-projected second pixel of each pair | 0.65 | 0.22 | 0.452 | 0.73 | 0.73 | 1.007 | 0.999 | 0.35 | 0.523 | 458 |
| full | PromptDA depth + reference-projected second pixel of each pair | 1.08 | 0.44 | 0.754 | 1.23 | 1.18 | 0.994 | 0.999 | 0.57 | 0.886 | 473 |

Noise floor (headline pseudo-GT vs ARKit, Sim3 ATE): full 0.28 cm.

Query-anchored tracks: full: 100.0 % of points anchored, 98.7 % of those at their query frame, 96 % as many usable observations as the default run. Points that never pass the filters have no anchor and are unused in both runs.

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
| full | 0.982 | 0.860 | 1.001 | 0.979-1.035 | 1.003 | 0.969-1.045 | 33 |

## Track quality, measured without depth

Epipolar (Sampson) error of the tracker's 2D positions for frame pairs about 10 frames
apart, under the reference's relative pose, over points the tracker marks visible in both
frames. "Gross" = above 7.5 px (2 px at the tracker's 512-px input; the RGB frame
is 1920 px wide). It sees only the error across the epipolar line.

| segment | visible tracks / frame (median) | min | usable 3D points / frame (median) | min | visible track length (median frames) | Sampson median px (ARKit) | p90 px | gross frac | Sampson median px (pseudo-GT) | p90 px | gross frac |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| full | 534 | 269 | 496 | 245 | 100 | 2.79 | 14.28 | 0.186 | 2.10 | 11.28 | 0.160 |

By track age (frames since the point was queried), all sample pairs pooled:

| segment | reference motion | track age | observations | median px | p90 px | gross frac |
|---|---|---|---:|---:|---:|---:|
| full | arkit | 0-29 | 2123 | 2.79 | 16.80 | 0.211 |
| full | arkit | 30-89 | 7346 | 3.03 | 12.70 | 0.176 |
| full | arkit | 90-179 | 6685 | 2.79 | 12.43 | 0.187 |
| full | arkit | 180+ | 10789 | 2.59 | 18.49 | 0.186 |
| full | pi3x_k | 0-29 | 5352 | 1.18 | 8.22 | 0.109 |
| full | pi3x_k | 30-89 | 12354 | 1.65 | 8.72 | 0.117 |
| full | pi3x_k | 90-179 | 7007 | 3.37 | 12.99 | 0.218 |
| full | pi3x_k | 180+ | 13003 | 2.55 | 14.74 | 0.190 |

Against the frame gap of the pair (ARKit motion; a pair starts every 15 frames). A track that still follows the same physical point keeps a small error
at any gap; "usable" = points that also pass the point filters in both frames:

| segment | gap (frames) | points | pairs | observations | median px | p90 px | gross frac |
|---|---:|---|---:|---:|---:|---:|---:|
| full | 5 | visible | 42 | 19327 | 1.75 | 8.63 | 0.116 |
| full | 5 | usable | 42 | 17334 | 1.74 | 8.41 | 0.113 |
| full | 10 | visible | 41 | 20659 | 2.44 | 13.27 | 0.176 |
| full | 10 | usable | 41 | 18385 | 2.42 | 12.96 | 0.173 |
| full | 30 | visible | 40 | 19416 | 4.29 | 24.10 | 0.322 |
| full | 30 | usable | 40 | 17186 | 4.23 | 23.54 | 0.317 |
| full | 60 | visible | 38 | 16465 | 6.44 | 35.29 | 0.451 |
| full | 60 | usable | 38 | 14709 | 6.27 | 33.58 | 0.441 |
| full | 120 | visible | 34 | 8717 | 12.97 | 70.85 | 0.673 |
| full | 120 | usable | 34 | 7762 | 12.45 | 69.45 | 0.661 |

## Depth quality, measured without tracks

Cross-view test: depth map a warped into frame b (~10 frames later) with the ARKit motion
and compared with depth map b; medians over pixels, depth edges excluded; "outliers" = pixels
differing by more than 5 % (occlusion or gross depth error). An ARKit translation error along
the viewing direction adds directly to this number.

| segment | LiDAR pixels at confidence 2 (median) | min | visible tracks passing depth filters | LiDAR cross-view median % | cm | outliers | LiDAR conf-2 cross-view % | PromptDA cross-view % | cm | PromptDA vs LiDAR (conf 2) median % | signed cm |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| full | 0.829 | 0.737 | 0.923 | 0.49 | 0.17 | 0.055 | 0.43 | 0.62 | 0.19 | 1.44 | -0.42 |

## Per-pair attribution (default run)

Every solved frame pair has an error against ARKit's relative pose and its own track, depth
and motion measures. Spearman rank correlation with the pair's translation / rotation error;
"keyframe pairs" are the keyframe-to-keyframe pairs (equal frame gap). Correlation is not
cause: fast motion raises the error and several measures at once.

### full (623 pairs, 124 keyframe pairs)

| input | measure | rho, trans err, all pairs | rho, rot err, all pairs | rho, trans err, keyframe pairs | rho, rot err, keyframe pairs |
|---|---|---:|---:|---:|---:|
| track | sampson_median_px | 0.24 | 0.31 | 0.33 | 0.38 |
| track | sampson_p90_px | 0.29 | 0.49 | 0.28 | 0.48 |
| track | sampson_gross_frac | 0.29 | 0.50 | 0.31 | 0.47 |
| track | sampson_used_median_px | 0.21 | 0.28 | 0.30 | 0.34 |
| track | n_shared | -0.49 | -0.58 | -0.54 | -0.58 |
| track | track_age_median | 0.18 | 0.34 | 0.28 | 0.42 |
| depth | warp_rel_median_pct | 0.37 | 0.43 | 0.31 | 0.32 |
| depth | warp_outlier_frac | 0.34 | 0.35 | 0.25 | 0.21 |
| depth | conf2_frac | -0.16 | -0.17 | -0.10 | -0.11 |
| depth | usable_of_visible_frac | -0.26 | -0.30 | -0.29 | -0.31 |
| depth | depth_median_m | 0.20 | 0.06 | 0.14 | 0.02 |
| both | inlier_ratio | -0.39 | -0.38 | -0.35 | -0.34 |
| both | solver_residual_median_mm | 0.66 | 0.71 | 0.65 | 0.74 |
| both | residual_along_ray_median_mm | 0.60 | 0.67 | 0.54 | 0.64 |
| both | residual_lateral_median_mm | 0.43 | 0.50 | 0.37 | 0.40 |
| motion | ref_rot_deg_per_s | 0.37 | 0.57 | 0.45 | 0.61 |
| motion | ref_trans_cm_per_s | 0.41 | 0.48 | 0.50 | 0.53 |

## Worst one-second stretches

The two stretches of each segment with the largest relative-pose error against ARKit across
the stretch, with the median of the per-pair measures inside and, in brackets, that value
divided by the segment's median over all stretches.

| segment | frames | error cm | error deg | our / ARKit translation | rotation in stretch deg | Sampson median px | gross frac | depth cross-view % | shared points | residual along ray mm | residual across ray mm |
|---|---|---:|---:|---:|---:|---|---|---|---|---|---|
| full | 450-480 | 2.56 | 8.50 | 0.688 | 22.1 | 1.41 (1.0x) | 0.124 (1.6x) | 0.37 (1.0x) | 368 (0.8x) | 1.8 (1.1x) | 0.8 (1.0x) |
| full | 480-510 | 2.41 | 8.81 | 0.752 | 22.6 | 1.69 (1.2x) | 0.162 (2.1x) | 0.41 (1.1x) | 464 (1.0x) | 1.9 (1.2x) | 0.9 (1.2x) |

## Files

`segments.csv`, `swap_tests.csv`, `epipolar_by_age.csv`, `epipolar_by_gap.csv`,
`depth_scale_test.csv`, `sample_pairs.csv`, `frames.csv`, `pairs.csv`, `correlations.csv`,
`windows.csv`; figures `swap_tests.png` and per segment
`tracks_*.png`, `depth_*.png`, `attribution_*.png`, `timeline_*.png`.
