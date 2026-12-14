# cap02_tabletop1: failure analysis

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
| full | tracks | ATE vs pseudo-GT: default 5.60 cm; depth_swap 6.37, track_swap_pair 1.07, both_swap_pair 1.70; noise floor 0.42 cm |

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
| full | LiDAR depth + tracker tracks (default) | 5.60 | 0.92 | 2.872 | 7.26 | 5.37 | 0.987 | 0.798 | 1.21 | 5.215 | 795 |
| full | PromptDA depth + tracker tracks | 6.37 | 1.10 | 3.221 | 8.52 | 6.11 | 0.955 | 0.762 | 1.19 | 5.757 | 797 |
| full | LiDAR depth + reference-projected tracks (anchored at the query frame) | 1.09 | 0.37 | 0.882 | 0.99 | 0.80 | 1.035 | 0.994 | 0.42 | 0.853 | 711 |
| full | PromptDA depth + reference-projected tracks (anchored at the query frame) | 1.13 | 0.54 | 0.877 | 0.97 | 0.90 | 0.972 | 0.997 | 0.61 | 0.998 | 713 |
| full | LiDAR depth + reference-projected second pixel of each pair | 1.07 | 0.39 | 0.908 | 1.12 | 0.82 | 1.037 | 0.996 | 0.50 | 0.917 | 782 |
| full | PromptDA depth + reference-projected second pixel of each pair | 1.70 | 0.72 | 1.446 | 1.68 | 1.68 | 1.000 | 0.997 | 0.85 | 1.785 | 786 |

Noise floor (headline pseudo-GT vs ARKit, Sim3 ATE): full 0.42 cm.

Query-anchored tracks: full: 100.0 % of points anchored, 99.3 % of those at their query frame, 91 % as many usable observations as the default run. Points that never pass the filters have no anchor and are unused in both runs.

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
| full | 0.987 | 0.798 | 1.003 | 0.952-1.048 | 1.074 | 1.021-1.095 | 26 |

## Track quality, measured without depth

Epipolar (Sampson) error of the tracker's 2D positions for frame pairs about 10 frames
apart, under the reference's relative pose, over points the tracker marks visible in both
frames. "Gross" = above 7.5 px (2 px at the tracker's 512-px input; the RGB frame
is 1920 px wide). It sees only the error across the epipolar line.

| segment | visible tracks / frame (median) | min | usable 3D points / frame (median) | min | visible track length (median frames) | Sampson median px (ARKit) | p90 px | gross frac | Sampson median px (pseudo-GT) | p90 px | gross frac |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| full | 1004 | 165 | 884 | 134 | 323 | 3.20 | 21.10 | 0.258 | 2.39 | 12.37 | 0.173 |

By track age (frames since the point was queried), all sample pairs pooled:

| segment | reference motion | track age | observations | median px | p90 px | gross frac |
|---|---|---|---:|---:|---:|---:|
| full | arkit | 0-29 | 813 | 4.19 | 15.19 | 0.271 |
| full | arkit | 30-89 | 5734 | 3.60 | 13.08 | 0.236 |
| full | arkit | 90-179 | 3815 | 4.77 | 22.88 | 0.356 |
| full | arkit | 180+ | 17886 | 2.73 | 27.33 | 0.244 |
| full | pi3x_k | 0-29 | 3896 | 1.43 | 6.72 | 0.092 |
| full | pi3x_k | 30-89 | 7762 | 3.01 | 13.02 | 0.216 |
| full | pi3x_k | 90-179 | 4811 | 4.63 | 19.43 | 0.338 |
| full | pi3x_k | 180+ | 38900 | 2.29 | 11.20 | 0.152 |

Against the frame gap of the pair (ARKit motion; a pair starts every 15 frames). A track that still follows the same physical point keeps a small error
at any gap; "usable" = points that also pass the point filters in both frames:

| segment | gap (frames) | points | pairs | observations | median px | p90 px | gross frac |
|---|---:|---|---:|---:|---:|---:|---:|
| full | 5 | visible | 57 | 20637 | 2.39 | 13.71 | 0.187 |
| full | 5 | usable | 57 | 17567 | 2.42 | 14.84 | 0.201 |
| full | 10 | visible | 56 | 24795 | 2.99 | 18.43 | 0.241 |
| full | 10 | usable | 56 | 21081 | 3.00 | 20.27 | 0.247 |
| full | 30 | visible | 55 | 41956 | 2.93 | 20.61 | 0.261 |
| full | 30 | usable | 55 | 36185 | 2.86 | 20.60 | 0.255 |
| full | 60 | visible | 53 | 40214 | 3.76 | 31.96 | 0.324 |
| full | 60 | usable | 53 | 34262 | 3.67 | 30.61 | 0.317 |
| full | 120 | visible | 49 | 27738 | 4.77 | 68.18 | 0.399 |
| full | 120 | usable | 49 | 23273 | 4.48 | 66.44 | 0.379 |

## Depth quality, measured without tracks

Cross-view test: depth map a warped into frame b (~10 frames later) with the ARKit motion
and compared with depth map b; medians over pixels, depth edges excluded; "outliers" = pixels
differing by more than 5 % (occlusion or gross depth error). An ARKit translation error along
the viewing direction adds directly to this number.

| segment | LiDAR pixels at confidence 2 (median) | min | visible tracks passing depth filters | LiDAR cross-view median % | cm | outliers | LiDAR conf-2 cross-view % | PromptDA cross-view % | cm | PromptDA vs LiDAR (conf 2) median % | signed cm |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| full | 0.814 | 0.721 | 0.895 | 1.19 | 0.34 | 0.122 | 1.02 | 1.37 | 0.40 | 2.32 | -0.57 |

## Per-pair attribution (default run)

Every solved frame pair has an error against ARKit's relative pose and its own track, depth
and motion measures. Spearman rank correlation with the pair's translation / rotation error;
"keyframe pairs" are the keyframe-to-keyframe pairs (equal frame gap). Correlation is not
cause: fast motion raises the error and several measures at once.

### full (845 pairs, 169 keyframe pairs)

| input | measure | rho, trans err, all pairs | rho, rot err, all pairs | rho, trans err, keyframe pairs | rho, rot err, keyframe pairs |
|---|---|---:|---:|---:|---:|
| track | sampson_median_px | 0.38 | 0.31 | 0.44 | 0.37 |
| track | sampson_p90_px | 0.40 | 0.44 | 0.45 | 0.48 |
| track | sampson_gross_frac | 0.40 | 0.38 | 0.46 | 0.41 |
| track | sampson_used_median_px | 0.36 | 0.33 | 0.43 | 0.38 |
| track | n_shared | -0.58 | -0.72 | -0.65 | -0.77 |
| track | track_age_median | -0.27 | -0.40 | -0.34 | -0.46 |
| depth | warp_rel_median_pct | 0.66 | 0.62 | 0.60 | 0.57 |
| depth | warp_outlier_frac | 0.53 | 0.52 | 0.55 | 0.54 |
| depth | conf2_frac | 0.03 | 0.08 | -0.01 | 0.06 |
| depth | usable_of_visible_frac | -0.35 | -0.38 | -0.35 | -0.39 |
| depth | depth_median_m | -0.07 | -0.07 | -0.09 | -0.09 |
| both | inlier_ratio | -0.41 | -0.42 | -0.39 | -0.39 |
| both | solver_residual_median_mm | 0.81 | 0.77 | 0.83 | 0.79 |
| both | residual_along_ray_median_mm | 0.73 | 0.68 | 0.71 | 0.66 |
| both | residual_lateral_median_mm | 0.77 | 0.79 | 0.83 | 0.80 |
| motion | ref_rot_deg_per_s | 0.64 | 0.75 | 0.76 | 0.83 |
| motion | ref_trans_cm_per_s | 0.62 | 0.67 | 0.74 | 0.74 |

## Worst one-second stretches

The two stretches of each segment with the largest relative-pose error against ARKit across
the stretch, with the median of the per-pair measures inside and, in brackets, that value
divided by the segment's median over all stretches.

| segment | frames | error cm | error deg | our / ARKit translation | rotation in stretch deg | Sampson median px | gross frac | depth cross-view % | shared points | residual along ray mm | residual across ray mm |
|---|---|---:|---:|---:|---:|---|---|---|---|---|---|
| full | 480-510 | 2.92 | 2.77 | 0.901 | 27.4 | 6.61 (2.6x) | 0.492 (3.4x) | 0.64 (1.1x) | 549 (0.7x) | 2.3 (1.6x) | 3.4 (2.8x) |
| full | 450-480 | 2.49 | 15.23 | 0.659 | 30.7 | 3.14 (1.2x) | 0.282 (2.0x) | 0.58 (1.0x) | 304 (0.4x) | 2.3 (1.6x) | 3.0 (2.5x) |

## Files

`segments.csv`, `swap_tests.csv`, `epipolar_by_age.csv`, `epipolar_by_gap.csv`,
`depth_scale_test.csv`, `sample_pairs.csv`, `frames.csv`, `pairs.csv`, `correlations.csv`,
`windows.csv`; figures `swap_tests.png` and per segment
`tracks_*.png`, `depth_*.png`, `attribution_*.png`, `timeline_*.png`.
