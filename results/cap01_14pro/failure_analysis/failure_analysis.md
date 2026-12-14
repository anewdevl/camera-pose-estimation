# cap01_14pro: failure analysis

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
| easy | undetermined (tracks suggested) | ATE vs pseudo-GT: default 4.39 cm; depth_swap 4.65, track_swap_pair 3.02, both_swap_pair 2.98; noise floor 2.81 cm; the gain 1.37 cm is below the floor |
| medium | tracks | ATE vs pseudo-GT: default 3.31 cm; depth_swap 3.58, track_swap_pair 1.14, both_swap_pair 2.41; noise floor 0.88 cm |
| hard | undetermined (tracks suggested) | ATE vs pseudo-GT: default 3.86 cm; depth_swap 5.00, track_swap_pair 2.71, both_swap_pair 3.72; noise floor 2.13 cm; the gain 1.15 cm is below the floor |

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
| easy | LiDAR depth + tracker tracks (default) | 4.39 | 1.59 | 0.331 | 2.48 | 2.11 | 0.988 | 0.956 | 1.42 | 0.764 | 552 |
| easy | PromptDA depth + tracker tracks | 4.65 | 1.65 | 0.367 | 2.51 | 2.49 | 1.000 | 0.941 | 1.68 | 0.842 | 551 |
| easy | LiDAR depth + reference-projected tracks (anchored at the query frame) | 2.73 | 1.53 | 0.228 | 3.62 | 1.48 | 0.976 | 0.993 | 1.25 | 0.388 | 233 |
| easy | PromptDA depth + reference-projected tracks (anchored at the query frame) | 2.78 | 1.60 | 0.248 | 2.47 | 1.22 | 0.989 | 0.983 | 1.15 | 0.401 | 231 |
| easy | LiDAR depth + reference-projected second pixel of each pair | 3.02 | 1.52 | 0.207 | 0.62 | 0.61 | 1.001 | 0.993 | 0.77 | 0.261 | 542 |
| easy | PromptDA depth + reference-projected second pixel of each pair | 2.98 | 1.53 | 0.219 | 0.85 | 0.73 | 1.008 | 0.995 | 0.99 | 0.332 | 540 |
| medium | LiDAR depth + tracker tracks (default) | 3.31 | 1.42 | 0.470 | 3.71 | 3.67 | 1.022 | 1.012 | 2.83 | 1.024 | 292 |
| medium | PromptDA depth + tracker tracks | 3.58 | 1.39 | 0.469 | 3.80 | 3.78 | 1.016 | 0.995 | 3.01 | 1.081 | 294 |
| medium | LiDAR depth + reference-projected tracks (anchored at the query frame) | 2.20 | 1.04 | 0.327 | 2.71 | 2.39 | 1.007 | 1.007 | 2.31 | 0.710 | 291 |
| medium | PromptDA depth + reference-projected tracks (anchored at the query frame) | 1.90 | 1.21 | 0.404 | 2.52 | 1.71 | 1.010 | 0.994 | 2.47 | 0.789 | 291 |
| medium | LiDAR depth + reference-projected second pixel of each pair | 1.14 | 0.88 | 0.270 | 1.42 | 1.05 | 1.015 | 1.005 | 1.48 | 0.426 | 289 |
| medium | PromptDA depth + reference-projected second pixel of each pair | 2.41 | 1.27 | 0.408 | 2.72 | 2.13 | 1.008 | 0.992 | 2.36 | 0.713 | 293 |
| hard | LiDAR depth + tracker tracks (default) | 3.86 | 2.28 | 0.455 | 8.65 | 2.74 | 0.929 | 1.016 | 3.09 | 0.829 | 538 |
| hard | PromptDA depth + tracker tracks | 5.00 | 2.49 | 0.533 | 7.26 | 3.47 | 0.947 | 1.009 | 2.99 | 0.766 | 536 |
| hard | LiDAR depth + reference-projected tracks (anchored at the query frame) | 3.25 | 2.08 | 0.467 | 5.92 | 3.93 | 0.967 | 1.013 | 2.57 | 0.952 | 300 |
| hard | PromptDA depth + reference-projected tracks (anchored at the query frame) | 2.31 | 2.22 | 0.525 | 2.49 | 1.86 | 0.983 | 1.011 | 1.90 | 0.606 | 299 |
| hard | LiDAR depth + reference-projected second pixel of each pair | 2.71 | 1.99 | 0.347 | 2.35 | 1.42 | 0.980 | 1.005 | 1.69 | 0.357 | 534 |
| hard | PromptDA depth + reference-projected second pixel of each pair | 3.72 | 2.28 | 0.498 | 2.01 | 2.00 | 0.999 | 0.997 | 1.88 | 0.505 | 533 |

Noise floor (headline pseudo-GT vs ARKit, Sim3 ATE): easy 2.81 cm, medium 0.88 cm, hard 2.13 cm.

Query-anchored tracks: easy: 98.7 % of points anchored, 92.8 % of those at their query frame, 62 % as many usable observations as the default run; medium: 98.4 % of points anchored, 90.3 % of those at their query frame, 97 % as many usable observations as the default run; hard: 96.6 % of points anchored, 93.0 % of those at their query frame, 81 % as many usable observations as the default run. Points that never pass the filters have no anchor and are unused in both runs.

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
| easy | 0.988 | 0.956 | 1.035 | 1.022-1.049 | 1.053 | 1.044-1.072 | 28 |
| medium | 1.022 | 1.012 | 0.997 | 0.968-1.046 | 1.038 | 1.021-1.059 | 27 |
| hard | 0.929 | 1.016 | 0.979 | 0.946-1.004 | 1.006 | 0.986-1.020 | 27 |

## Track quality, measured without depth

Epipolar (Sampson) error of the tracker's 2D positions for frame pairs about 10 frames
apart, under the reference's relative pose, over points the tracker marks visible in both
frames. "Gross" = above 7.5 px (2 px at the tracker's 512-px input; the RGB frame
is 1920 px wide). It sees only the error across the epipolar line.

| segment | visible tracks / frame (median) | min | usable 3D points / frame (median) | min | visible track length (median frames) | Sampson median px (ARKit) | p90 px | gross frac | Sampson median px (pseudo-GT) | p90 px | gross frac |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| easy | 805 | 406 | 620 | 258 | 94 | 1.07 | 3.33 | 0.014 | 2.20 | 6.28 | 0.061 |
| medium | 414 | 217 | 312 | 129 | 77 | 1.22 | 4.37 | 0.034 | 1.60 | 4.86 | 0.041 |
| hard | 716 | 259 | 576 | 104 | 95 | 1.46 | 5.42 | 0.051 | 2.09 | 7.24 | 0.093 |

By track age (frames since the point was queried), all sample pairs pooled:

| segment | reference motion | track age | observations | median px | p90 px | gross frac |
|---|---|---|---:|---:|---:|---:|
| easy | arkit | 0-29 | 4929 | 0.86 | 2.32 | 0.010 |
| easy | arkit | 30-89 | 8968 | 0.94 | 2.79 | 0.005 |
| easy | arkit | 90-179 | 6446 | 1.14 | 3.31 | 0.016 |
| easy | arkit | 180+ | 9411 | 1.38 | 4.26 | 0.023 |
| easy | pi3x_k | 0-29 | 4929 | 1.64 | 4.47 | 0.015 |
| easy | pi3x_k | 30-89 | 8968 | 2.74 | 6.60 | 0.071 |
| easy | pi3x_k | 90-179 | 6446 | 1.99 | 7.41 | 0.095 |
| easy | pi3x_k | 180+ | 9411 | 2.20 | 5.99 | 0.053 |
| medium | arkit | 0-29 | 5009 | 1.15 | 3.51 | 0.031 |
| medium | arkit | 30-89 | 10964 | 0.98 | 3.35 | 0.012 |
| medium | arkit | 90-179 | 3962 | 1.64 | 5.16 | 0.037 |
| medium | arkit | 180+ | 3339 | 2.15 | 7.95 | 0.111 |
| medium | pi3x_k | 0-29 | 5009 | 1.59 | 4.44 | 0.038 |
| medium | pi3x_k | 30-89 | 10964 | 1.42 | 4.05 | 0.018 |
| medium | pi3x_k | 90-179 | 3962 | 1.77 | 5.29 | 0.048 |
| medium | pi3x_k | 180+ | 3339 | 2.33 | 8.14 | 0.116 |
| hard | arkit | 0-29 | 4950 | 1.00 | 3.40 | 0.014 |
| hard | arkit | 30-89 | 10381 | 1.35 | 4.96 | 0.038 |
| hard | arkit | 90-179 | 7257 | 1.46 | 5.13 | 0.050 |
| hard | arkit | 180+ | 8037 | 2.09 | 7.07 | 0.090 |
| hard | pi3x_k | 0-29 | 4950 | 2.66 | 7.46 | 0.098 |
| hard | pi3x_k | 30-89 | 10381 | 1.98 | 6.96 | 0.085 |
| hard | pi3x_k | 90-179 | 7257 | 1.49 | 5.53 | 0.059 |
| hard | pi3x_k | 180+ | 8037 | 2.70 | 8.42 | 0.130 |

Against the frame gap of the pair (ARKit motion; a pair starts every 15 frames). A track that still follows the same physical point keeps a small error
at any gap; "usable" = points that also pass the point filters in both frames:

| segment | gap (frames) | points | pairs | observations | median px | p90 px | gross frac |
|---|---:|---|---:|---:|---:|---:|---:|
| easy | 5 | visible | 30 | 22992 | 0.83 | 2.41 | 0.004 |
| easy | 5 | usable | 30 | 17450 | 0.80 | 2.29 | 0.002 |
| easy | 10 | visible | 30 | 21256 | 1.10 | 3.32 | 0.012 |
| easy | 10 | usable | 30 | 15909 | 1.08 | 3.17 | 0.009 |
| easy | 30 | visible | 28 | 14619 | 1.86 | 6.30 | 0.078 |
| easy | 30 | usable | 28 | 9889 | 1.71 | 5.40 | 0.052 |
| easy | 60 | visible | 26 | 10793 | 3.49 | 62.91 | 0.331 |
| easy | 60 | usable | 26 | 7027 | 3.35 | 65.55 | 0.336 |
| easy | 120 | visible | 22 | 6618 | 12.28 | 79.44 | 0.584 |
| easy | 120 | usable | 22 | 3638 | 15.17 | 78.43 | 0.603 |
| medium | 5 | visible | 30 | 17812 | 1.00 | 2.91 | 0.010 |
| medium | 5 | usable | 30 | 13846 | 0.94 | 2.60 | 0.006 |
| medium | 10 | visible | 30 | 16762 | 1.27 | 4.04 | 0.032 |
| medium | 10 | usable | 30 | 12775 | 1.21 | 3.51 | 0.021 |
| medium | 30 | visible | 28 | 12415 | 2.23 | 8.43 | 0.118 |
| medium | 30 | usable | 28 | 9056 | 2.06 | 6.83 | 0.084 |
| medium | 60 | visible | 26 | 7628 | 3.53 | 12.05 | 0.200 |
| medium | 60 | usable | 26 | 5029 | 3.25 | 9.25 | 0.148 |
| medium | 120 | visible | 22 | 2540 | 7.01 | 27.70 | 0.474 |
| medium | 120 | usable | 22 | 1429 | 6.18 | 21.52 | 0.425 |
| hard | 5 | visible | 30 | 22964 | 1.08 | 3.59 | 0.018 |
| hard | 5 | usable | 30 | 17285 | 1.05 | 3.43 | 0.013 |
| hard | 10 | visible | 30 | 21754 | 1.48 | 5.49 | 0.054 |
| hard | 10 | usable | 30 | 16178 | 1.43 | 5.25 | 0.048 |
| hard | 30 | visible | 28 | 16193 | 2.43 | 10.60 | 0.173 |
| hard | 30 | usable | 28 | 11525 | 2.36 | 10.54 | 0.169 |
| hard | 60 | visible | 26 | 10854 | 3.47 | 15.77 | 0.272 |
| hard | 60 | usable | 26 | 7419 | 3.31 | 16.08 | 0.266 |
| hard | 120 | visible | 22 | 5492 | 9.39 | 173.08 | 0.550 |
| hard | 120 | usable | 22 | 3523 | 12.21 | 203.62 | 0.566 |

## Depth quality, measured without tracks

Cross-view test: depth map a warped into frame b (~10 frames later) with the ARKit motion
and compared with depth map b; medians over pixels, depth edges excluded; "outliers" = pixels
differing by more than 5 % (occlusion or gross depth error). An ARKit translation error along
the viewing direction adds directly to this number.

| segment | LiDAR pixels at confidence 2 (median) | min | visible tracks passing depth filters | LiDAR cross-view median % | cm | outliers | LiDAR conf-2 cross-view % | PromptDA cross-view % | cm | PromptDA vs LiDAR (conf 2) median % | signed cm |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| easy | 0.492 | 0.449 | 0.798 | 0.76 | 0.92 | 0.134 | 0.51 | 0.86 | 1.05 | 1.31 | 1.34 |
| medium | 0.544 | 0.410 | 0.756 | 0.54 | 0.74 | 0.094 | 0.41 | 0.64 | 0.93 | 0.94 | 1.03 |
| hard | 0.499 | 0.375 | 0.789 | 0.77 | 1.14 | 0.177 | 0.44 | 0.74 | 1.25 | 1.14 | 1.26 |

## Per-pair attribution (default run)

Every solved frame pair has an error against ARKit's relative pose and its own track, depth
and motion measures. Spearman rank correlation with the pair's translation / rotation error;
"keyframe pairs" are the keyframe-to-keyframe pairs (equal frame gap). Correlation is not
cause: fast motion raises the error and several measures at once.

### easy (449 pairs, 89 keyframe pairs)

| input | measure | rho, trans err, all pairs | rho, rot err, all pairs | rho, trans err, keyframe pairs | rho, rot err, keyframe pairs |
|---|---|---:|---:|---:|---:|
| track | sampson_median_px | 0.16 | 0.40 | 0.05 | 0.31 |
| track | sampson_p90_px | 0.19 | 0.40 | 0.04 | 0.31 |
| track | sampson_gross_frac | 0.04 | 0.19 | -0.05 | 0.10 |
| track | sampson_used_median_px | 0.16 | 0.40 | 0.07 | 0.31 |
| track | n_shared | -0.02 | -0.03 | -0.03 | 0.02 |
| track | track_age_median | -0.20 | 0.09 | -0.12 | 0.28 |
| depth | warp_rel_median_pct | 0.27 | 0.41 | 0.14 | 0.27 |
| depth | warp_outlier_frac | 0.11 | 0.18 | -0.06 | -0.10 |
| depth | conf2_frac | -0.11 | -0.10 | -0.13 | -0.10 |
| depth | usable_of_visible_frac | -0.13 | -0.09 | -0.10 | -0.08 |
| depth | depth_median_m | 0.13 | -0.15 | 0.04 | -0.33 |
| both | inlier_ratio | -0.23 | -0.16 | -0.09 | 0.03 |
| both | solver_residual_median_mm | 0.41 | 0.34 | 0.27 | 0.16 |
| both | residual_along_ray_median_mm | 0.39 | 0.20 | 0.30 | -0.01 |
| both | residual_lateral_median_mm | 0.30 | 0.45 | 0.17 | 0.31 |
| motion | ref_rot_deg_per_s | -0.02 | 0.07 | 0.08 | 0.25 |
| motion | ref_trans_cm_per_s | 0.04 | 0.07 | 0.02 | 0.13 |

### medium (449 pairs, 89 keyframe pairs)

| input | measure | rho, trans err, all pairs | rho, rot err, all pairs | rho, trans err, keyframe pairs | rho, rot err, keyframe pairs |
|---|---|---:|---:|---:|---:|
| track | sampson_median_px | 0.36 | 0.39 | 0.28 | 0.32 |
| track | sampson_p90_px | 0.37 | 0.44 | 0.22 | 0.32 |
| track | sampson_gross_frac | 0.27 | 0.35 | 0.10 | 0.27 |
| track | sampson_used_median_px | 0.38 | 0.40 | 0.35 | 0.35 |
| track | n_shared | -0.23 | -0.27 | -0.01 | -0.05 |
| track | track_age_median | 0.39 | 0.34 | 0.43 | 0.36 |
| depth | warp_rel_median_pct | 0.30 | 0.31 | 0.10 | 0.15 |
| depth | warp_outlier_frac | 0.21 | 0.22 | 0.07 | 0.06 |
| depth | conf2_frac | -0.23 | -0.20 | -0.14 | -0.08 |
| depth | usable_of_visible_frac | 0.01 | -0.05 | 0.21 | 0.17 |
| depth | depth_median_m | 0.32 | 0.23 | 0.40 | 0.31 |
| both | inlier_ratio | -0.31 | -0.27 | -0.27 | -0.26 |
| both | solver_residual_median_mm | 0.58 | 0.50 | 0.54 | 0.49 |
| both | residual_along_ray_median_mm | 0.59 | 0.48 | 0.64 | 0.49 |
| both | residual_lateral_median_mm | 0.51 | 0.48 | 0.63 | 0.51 |
| motion | ref_rot_deg_per_s | 0.33 | 0.31 | 0.48 | 0.53 |
| motion | ref_trans_cm_per_s | 0.35 | 0.26 | 0.42 | 0.37 |

### hard (449 pairs, 89 keyframe pairs)

| input | measure | rho, trans err, all pairs | rho, rot err, all pairs | rho, trans err, keyframe pairs | rho, rot err, keyframe pairs |
|---|---|---:|---:|---:|---:|
| track | sampson_median_px | 0.42 | 0.54 | 0.36 | 0.55 |
| track | sampson_p90_px | 0.42 | 0.54 | 0.34 | 0.52 |
| track | sampson_gross_frac | 0.36 | 0.42 | 0.34 | 0.45 |
| track | sampson_used_median_px | 0.42 | 0.53 | 0.33 | 0.54 |
| track | n_shared | -0.19 | -0.21 | -0.24 | -0.28 |
| track | track_age_median | 0.17 | 0.21 | 0.14 | 0.30 |
| depth | warp_rel_median_pct | 0.19 | 0.23 | 0.16 | 0.16 |
| depth | warp_outlier_frac | 0.07 | 0.08 | -0.10 | -0.09 |
| depth | conf2_frac | 0.05 | -0.02 | 0.10 | -0.02 |
| depth | usable_of_visible_frac | -0.18 | -0.14 | -0.19 | -0.17 |
| depth | depth_median_m | 0.24 | 0.16 | 0.18 | 0.14 |
| both | inlier_ratio | -0.41 | -0.43 | -0.25 | -0.36 |
| both | solver_residual_median_mm | 0.54 | 0.53 | 0.55 | 0.51 |
| both | residual_along_ray_median_mm | 0.59 | 0.50 | 0.59 | 0.49 |
| both | residual_lateral_median_mm | 0.47 | 0.58 | 0.35 | 0.61 |
| motion | ref_rot_deg_per_s | 0.20 | 0.29 | 0.22 | 0.42 |
| motion | ref_trans_cm_per_s | 0.21 | 0.22 | 0.21 | 0.26 |

## Worst one-second stretches

The two stretches of each segment with the largest relative-pose error against ARKit across
the stretch, with the median of the per-pair measures inside and, in brackets, that value
divided by the segment's median over all stretches.

| segment | frames | error cm | error deg | our / ARKit translation | rotation in stretch deg | Sampson median px | gross frac | depth cross-view % | shared points | residual along ray mm | residual across ray mm |
|---|---|---:|---:|---:|---:|---|---|---|---|---|---|
| easy | 360-390 | 2.23 | 1.36 | 0.926 | 1.3 | 0.79 (1.2x) | 0.000 | 0.65 (1.1x) | 560 (1.0x) | 3.3 (0.7x) | 1.6 (0.9x) |
| easy | 390-420 | 2.08 | 1.49 | 0.936 | 3.7 | 0.86 (1.3x) | 0.000 | 0.69 (1.2x) | 686 (1.3x) | 3.7 (0.8x) | 1.9 (1.1x) |
| medium | 120-150 | 5.50 | 1.99 | 1.045 | 27.7 | 1.06 (1.3x) | 0.009 (3.2x) | 0.71 (1.4x) | 232 (0.8x) | 6.9 (1.0x) | 3.3 (1.4x) |
| medium | 60-90 | 4.69 | 1.01 | 1.109 | 21.4 | 0.95 (1.1x) | 0.001 (0.3x) | 0.53 (1.1x) | 900 (3.3x) | 6.8 (1.0x) | 3.1 (1.3x) |
| hard | 60-90 | 5.06 | 0.95 | 0.845 | 3.4 | 0.62 (0.8x) | 0.000 | 0.51 (0.8x) | 1078 (2.0x) | 7.2 (0.9x) | 3.0 (0.9x) |
| hard | 210-240 | 4.47 | 1.65 | 0.861 | 44.2 | 1.43 (1.7x) | 0.030 | 0.73 (1.2x) | 330 (0.6x) | 11.5 (1.5x) | 5.4 (1.7x) |

## Files

`segments.csv`, `swap_tests.csv`, `epipolar_by_age.csv`, `epipolar_by_gap.csv`,
`depth_scale_test.csv`, `sample_pairs.csv`, `frames.csv`, `pairs.csv`, `correlations.csv`,
`windows.csv`; figures `swap_tests.png` and per segment
`tracks_*.png`, `depth_*.png`, `attribution_*.png`, `timeline_*.png`.
