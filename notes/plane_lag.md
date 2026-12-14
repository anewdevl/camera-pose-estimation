# Why tracked points on the table lag, and why that shortens rotation

**In short.** The evidence that table-plane tracks lag behind the image motion, why a
coherent in-plane lag passes RANSAC and biases the rotation about the table normal, and
what remains unproven.

Script: `scripts/analyze_plane_lag.py <capture>` writes `results/<capture>/plane_lag/`
(CSV tables, `plane_lag.md` with every table, four figures). Tests:
`tests/test_dtp_plane_lag.py` (synthetic). All numbers below come from those outputs
unless marked "exploratory check" (those were run once during the analysis and are
not part of the script).

## Reproducibility

`python scripts/analyze_plane_lag.py cap02_tabletop1 cap03_tabletop2 cap04_tabletop3` (also the
`plane_lag` step of `scripts/run_all.py`; 4 to 6 minutes per clip on the laptop CPU, deterministic)
regenerates, per capture, every CSV in `results/<capture>/plane_lag/` (`lag_by_group`,
`lag_vs_texture`, `lag_vs_structure_distance`, `matched_texture_far`, `spatial_correlation`,
`appearance_asymmetry`, `lag_vs_sheen_shade`, `lag_vs_query_and_age`, `lag_vs_flow_and_gap`,
`lag_vs_rotation_speed`, `q2_rotation_vs_translation`), `plane_lag.md` and the four figures
(`fig_lag_map.png`, `fig_lag_crops.png`, `fig_lag_vs_texture.png`, `fig_q2.png`). Every table
and number below comes from those files, except the ones marked **exploratory check**: these
were one-off analyses run once during the work, and the code for them is **not included in the
repository**. They are:
- the texture-matched table / off-plane gap (H1);
- neighbour density within 60 px (H4);
- the photometric four-position test (patch costs at the surface, tracked, unmoved and random
  positions);
- the symmetric best-fraction line search (121 px window);
- the cap01 flow comparison at matched flow magnitude (H5);
- the GOP / I-frame test of video compression (H5);
- the yaw share of the rotation, 79 to 81 % (Q2).

The visual observations (side-by-side crops, the codec-block patches) are descriptions of
inspected frames; `fig_lag_map.png` and `fig_lag_crops.png` are the regenerated examples.
The analysis has not been independently recomputed.

## Question

On the close-range tabletop clips the default pipeline under-recovers rotation (over 1 s,
0.833 / 0.870 / 0.982 of ARKit's on cap02 / cap03 / cap04) while the path length over 1 s
is right (1.010 / 0.983 / 0.979). The independent verification (`notes/verification.md`, 6a) located the error: tracked
points on the dominant table plane move less in the image than ARKit motion and LiDAR
depth predict (median observed / predicted flow over 5 frames 0.878 / 0.938 / 0.947
on-plane, 0.930 / 1.004 / 0.997 off-plane), RANSAC keeps them, and using off-plane points
only repairs cap03 and cap04. It left two questions open:

- **Q1**: why do the tracker's points lag on the table?
- **Q2**: why does under-reported image motion shorten the rotation but not the translation?

## Measurements used throughout

- **Plane.** For every frame, a plane is fitted to the 3D points the default pipeline uses
  (RANSAC, 6 mm, then least squares on the inliers). A point is "table" when its frame-a
  point is within 6 mm of the plane. Off-plane points are split into "objects" (above the
  plane) and "background" (behind / below it: floor, black cloth, room).
- **2D prediction.** With the ARKit relative motion `X_b = R X_a + t` and the plane
  `n.X_a = d`, the plane induces the homography `H_ab = K_b (R + t n^T / d) K_a^-1`. A
  table point tracked at `p_a` should appear at `H_ab p_a`. This uses no per-pixel depth.
  Its flow splits into a rotational part `K_b R K_a^-1 p_a - p_a` and a translational
  remainder. Off-plane points are predicted from their lifted LiDAR point and ARKit, as
  in the independent verification.
- **Lag.** `lag = f_obs.f_pred / |f_pred|^2` per point and pair (gap 5 frames, every
  frame a, predicted flow > 3 px). 1 means the point moves with the surface; 0 means it
  does not move. `across` is the same with the cross product.
- **Image structure at the tracked pixel in frame a.** These are measured at the
  tracker's 384x512 input (area resize) unless stated:
  - Shi-Tomasi score (minimum eigenvalue of the structure tensor, 5x5, grey in [0, 1]).
  - The same score at full resolution (19x19).
  - Local contrast.
  - Low-pass saturation and value.
  - "Distance to strong structure": distance in 384x512 pixels to the nearest pixel with
    a Shi-Tomasi score > 1e-4 (roughly the top quarter of tracked points). One such pixel
    is 3.75 full-resolution pixels.
- **Intervals.** 95 % intervals are cluster bootstraps over tracks (200 resamples), so
  repeated observations of one track are not counted as independent.
- **Trackers.** Online CoTracker3 (the default), offline CoTracker3, BootsTAPIR and
  LocoTrack, all on the same query points.

## Looking at the images first

At full resolution the table is not textureless everywhere. It is painted with an
orange-peel relief. Under the ceiling lights, that relief is visible only inside the
broad specular sheen, as many small glints and shading on the bumps. Elsewhere the
surface is nearly uniform cyan, with an occasional dust speck or a soft dark smudge.

The 384x512 version keeps the glint texture but not much else (a side-by-side crop was
inspected during the analysis). The bottle on cap02 is dark and glossy. The game
controller (cap03, cap04) is matte white plastic with printed symbols.

`fig_lag_map.png` (cap02, frame 659) shows the pattern:
- The red (lagging) points cover the open, uniform table away from the bottle.
- Points on the bottle rim and inside the glint-covered sheen region are close to 1.
- The distance-to-structure panel is dark (near structure) exactly where points do not
  lag.

`fig_lag_crops.png` follows lagging points over 10 frames in contrast-stretched full
resolution crops:
- Around a lagging point the stretched crop shows only low-contrast noise and smooth
  shading, with no feature for the eye to follow.
- The tracked position drifts steadily away from the homography-predicted surface
  position, a few pixels per frame, towards where the point started.
- The control row (a point next to strong texture) shows clear relief texture, and the
  tracked and predicted positions coincide over all 10 frames.

On cap03 the stretched crops of lagging points show only smooth shading. In one case
they show blocky, piecewise-constant patches with straight edges, which look like the
block structure of the video codec rather than surface texture. In the cap03 lag map
(frame 82), many points inside the bright sheen lag although the glints there count as
"structure" by the Shi-Tomasi threshold. Points on the open table near the controller
do not lag.

## H6: the lag is in 2D (checked first, because everything else builds on it)

The homography prediction and the LiDAR + ARKit prediction agree to a median of 0.06 to
0.14 px on table points. The table lag with the 2D homography is identical to the 3D
version to three decimals:

| | cap02 | cap03 | cap04 |
|---|---|---|---|
| online table lag, median [95 % CI] | 0.885 [0.878, 0.890] | 0.921 [0.914, 0.927] | 0.944 [0.941, 0.946] |
| same with the LiDAR prediction | 0.885 | 0.921 | 0.944 |
| objects | 0.891 | 0.994 | 0.996 |
| background | 0.959 | 0.993 | 0.986 |

The lag is therefore a property of the 2D tracks; depth and lifting play no part in it.
The lag is along the predicted flow: the median `across` component is -0.01 on all
three clips, and `|across|` has a median of 0.09 to 0.11, which is scatter, not rotation
of the flow.

## H1: texture at the point

Lag decreases monotonically with the Shi-Tomasi score at the tracked pixel. For online
table points, from the lowest to the highest octile of the score:
- cap02: 0.813 [0.803, 0.824] to 0.965 [0.957, 0.972]
- cap03: 0.859 [0.846, 0.871] to 1.007 [1.002, 1.011]
- cap04: 0.911 [0.905, 0.915] to 0.994 [0.988, 0.999]

All four trackers follow the same monotone curve (`fig_lag_vs_texture.png`, left).
Spearman correlation of lag with the 384x512 score on table points is 0.19 / 0.24 /
0.15. The full-resolution score gives the same (0.19 / 0.21 / 0.15). So nothing is
gained by full resolution, which says the relevant texture is absent at both scales.

**Texture at the point does not explain everything.** At equal texture octile, table
points still lag more than off-plane points (cap03 lowest octile: 0.86 against 0.97).
Matching table and off-plane points on texture removes about half of the table/off-plane
gap on cap02, a quarter on cap04, and none on cap03 (gap -0.053 to -0.024, -0.048 to
-0.037, -0.073 to -0.081; exploratory check).

## H4: context, i.e. distance to strong structure, is the stronger predictor

A tracker matches a neighbourhood, not a pixel. **Distance to the nearest strong
structure** predicts the lag better than the score at the point (Spearman -0.25 / -0.28
/ -0.17 on table points). It does so for every tracker
(`lag_vs_structure_distance.csv`, `fig_lag_vs_texture.png` right).

Table, median lag at distance 0-2 px against 40+ px (384x512 pixels):

| tracker | cap02 | cap03 | cap04 |
|---|---|---|---|
| online | 0.955 -> 0.801 | 0.970 -> 0.795 | 0.978 -> 0.895 |
| offline | 0.849 -> 0.386 | 0.734 -> 0.154 | 0.970 -> 0.861 |
| BootsTAPIR | 0.920 -> 0.509 | 0.970 -> 0.408 | 0.967 -> 0.622 |
| LocoTrack | 0.896 -> 0.472 | 0.914 -> 0.614 | 0.971 -> 0.741 |
| *background, 40+ px, all four* | 0.92 to 0.94 | 0.97 to 0.99 | 0.97 to 0.99 |

The background row is the important control. Background points that are equally far
from structure, and at equal low texture, barely lag
(`matched_texture_far.csv`, online, lowest three table-texture quintiles, distance >= 20):

| | cap02 table / objects / background | cap03 table / objects / background | cap04 table / objects / background |
|---|---|---|---|
| quintile 0 | 0.80 / 0.63 / 0.88 | 0.85 / 0.96 / 0.95 | 0.90 / 0.86 / 0.95 |
| quintile 1 | 0.82 / 0.70 / 0.93 | 0.80 / 0.94 / 0.98 | 0.90 / 0.91 / 0.96 |
| quintile 2 | 0.82 / 0.76 / 0.94 | 0.85 / 0.96 / 0.99 | 0.91 / 0.92 / 0.97 |

For TAPIR, LocoTrack and offline CoTracker3 the gap is far larger. For example, on cap02
quintile 1 the table is at 0.53 / 0.51 / 0.45 and the background at 0.89 / 0.91 / 0.89.

So "low Shi-Tomasi score, far from structure" is not sufficient for lag. Glossy
near-surfaces lag: the table on all clips and the glossy bottle on cap02. Matte,
distant, dark background does not.

That background differs in several ways at once:
- it is dark (luminance 0.2 against 0.8),
- it is matte,
- it is about 1.2 m away against 0.25 to 0.5 m,
- its flow is dominated by rotation.

Which of these matters is not separated by this test.

**Spatial structure.** After removing the texture and distance effects and each pair's
common component, a point's residual lag is correlated with its 8 nearest table
neighbours (Spearman 0.73 / 0.68 / 0.78 / 0.61 for online / offline / TAPIR / LocoTrack
on cap02, 0.62 to 0.78 on cap03 and cap04). For a random 8 it is 0.00 to 0.01. The
correlation decays over 120 to 250 full-resolution px.

BootsTAPIR tracks each query independently. It shows the strongest local correlation
of the four, so the spatial smoothness does not require joint tracking. It reflects
something smooth in the image or the scene.

Density of other used points within 60 px has no consistent effect on the lag
(exploratory check). The "many static neighbours pull a point along" form of H4 is
therefore not supported.

## The image itself: does appearance determine where the surface went?

**Photometric test (exploratory check, cap02 / cap03).** For table points, frame a was
warped onto frame b with the plane homography. The patch costs were then compared at
four positions:
- the surface-predicted position,
- the tracked position,
- the unmoved position,
- a random offset as long as the lag.

For lagging points far from structure, at 15 px the four costs are identical within
noise (mean-removed SSD about 0.05e-4). The image contains no information that separates
the true position from the lagging one, or from no motion at all. Near structure the
surface position is clearly best (4.9 against 8.5 tracked and 14.6 unmoved).

**Asymmetry test (in the script, `appearance_asymmetry.csv`).** Frame b's patch cost is
taken against frame a's patch at `p_a + s f_pred` for s = 0, 0.5, 1, 1.5, 2, and at ±0.5
|f| across. Window 61x61 full-resolution px. A surface whose appearance moves with it,
plus noise, gives costs symmetric about s = 1.

| | cap02 | cap03 | cap04 |
|---|---|---|---|
| table far from structure: surface position (s = 1) is the lowest of 7 (SSD) | 0.18 | 0.25 | 0.18 |
| same, mean-removed SSD | 0.30 | 0.36 | 0.35 |
| table far: P(cost(0.5) < cost(1.5)), SSD / mean-removed | 0.64 / 0.64 | 0.60 / 0.57 | 0.61 / 0.59 |
| table near structure: P(cost(0.5) < cost(1.5)), mean-removed | 0.51 | 0.52 | 0.53 |
| background far: surface position lowest (SSD) | 0.55 | 0.75 | 0.68 |
| background far: P(cost(0.5) < cost(1.5)), mean-removed | 0.59 | 0.55 | 0.48 |
| objects near: P(cost(0.5) < cost(1.5)), mean-removed | 0.43 | 0.48 | 0.51 |

Two facts follow:
1. On the table far from structure, the true position is rarely the best match. The image
   barely constrains the motion there.
2. What weak signal exists favours *less* motion than the surface makes. About 60 % of
   points have a lower cost at half the motion than at one and a half times the motion,
   with or without the patch mean. Near structure, and on objects near structure, the
   cost is symmetric (0.43 to 0.53).

A line search on a grid symmetric about s = 1 (exploratory check, 121 px window) puts
the image's own best fraction for lagging table points at 0.70 / 0.70 / 0.80 (SSD) and
0.80 / 0.90 / 0.80 (mean-removed). That is below 1 but above the tracker's 0.60 / 0.64
/ 0.68 for the same points. Per point the correlation with the tracker's lag is weak
(Spearman 0.18 to 0.27), as expected when cost curves are flat.

## H2: view-dependent appearance (sheen, shadows, reflections)

- **Sheen.** A sheen index is defined as 1 minus the low-pass saturation relative to the
  table's 90th percentile in that frame. It is not monotonically related to lag
  (Spearman -0.03 / -0.06 / 0.02). Its effect depends on texture:
  - High-texture table points inside the sheen lag more than high-texture points outside
    it (cap02 0.89 to 0.94 against 0.97; cap03 0.94 to 0.95 against 1.00; cap04 0.95 to
    0.96 against 0.98).
  - Low-texture points lag outside the sheen as well (0.83 / 0.91 / 0.92).
  - On cap03, low-texture points in moderate sheen lag most (0.665 [0.613, 0.710]).
  - Inside the sheen, the "texture" is largely the glints of the paint relief. The glint
    pattern depends on the viewpoint, which plausibly makes it weaker evidence of surface
    motion than real texture. That last step is an interpretation, not a separate test.
- **Following a distant reflection is excluded as the main mechanism.** A highlight of a
  distant light moves like a point at large virtual depth: full rotational flow, little
  translational flow. The fit `f_obs = alpha f_rot + beta f_trans` on table points gives:

  | | all table points, alpha / beta | far from structure, alpha / beta |
  |---|---|---|
  | cap02 | 0.80 / 0.81 | 0.76 / 0.74 |
  | cap03 | 0.72 / 0.74 | 0.58 / 0.50 |
  | cap04 | 0.92 / 0.91 | 0.87 / 0.84 |

  The same holds for the other trackers (`lag_by_group.csv`). The tracked motion is a
  shrunken copy of the full surface motion (alpha ≈ beta), not "rotation kept,
  translation lost" (alpha ≈ 1). cap03 far from structure shows a modest extra loss of
  the translational part. The two regressors are anti-correlated (median cosine -0.2 to
  -0.8), so alpha and beta are not independent estimates. Q2 below gives a second,
  independent exclusion.
- **Shadows.** Dark regions (low-pass luminance below 0.8 of the table median) do not
  lag: 1.04 / 0.99 / 0.99. They are mostly object shadows and edges, which are strong
  structure. A moving shadow of the phone or hand was seen in some cap03 frames, but no
  lag excess is attached to dark regions.
- **The phone's own reflection** was not identified in the frames, and was not tested
  separately.

## H3: query selection

Most query points on the table start without structure:
- At their query frame, 61 / 43 / 48 % of the used table query points have no strong
  structure within 20 px (384x512).
- 76 / 66 / 83 % have a Shi-Tomasi score below 1e-4.

Lag by query category and track age (online, table points):

| | cap02 near / far | cap03 near / far | cap04 near / far |
|---|---|---|---|
| age 0-5 frames | 0.86 / **0.72** | 0.94 / **0.85** | 1.01 / 0.93 |
| age 5-30 | 0.94 / 0.85 | 0.98 / 0.89 | 0.98 / 0.93 |
| age 30-120 | 0.92 / 0.84 | 0.91 / 0.84 | 0.96 / 0.94 |
| age 400+ | 0.97 / 0.84 | 0.98 / 0.89 | 0.96 / 0.90 |

Queries placed far from structure lag from the very first frames and keep lagging. So
the point never followed a surface feature, rather than drifting off one.

The median ratio is nearly the same at gaps of 1, 2, 5, 10 and 30 frames (cap02 0.84 /
0.87 / 0.88 / 0.89 / 0.89; cap03 0.90 to 0.93; cap04 0.91 to 0.94). The position error
therefore grows in proportion to the motion, and nothing pulls the point back to the
surface. Flow-weighted (pooled) ratios fall with the gap on cap02 (0.83 to 0.61), so
the largest motions lag most.

For online CoTracker3 the lag does not grow with track age. Offline CoTracker3 does
grow with age (`notes/verification.md`, "Later additions", A.4); that was not re-analysed here.

## H5: motion magnitude and resolution

- **Flow magnitude.** Table lag does not grow with predicted flow. On cap02 it is 0.88 /
  0.89 / 0.89 / 0.85 / 0.90 for 3-8 / 8-15 / 15-30 / 30-60 / 60+ px per 5 frames, and
  cap03 and cap04 are equally flat.
- **cap01 comparison (exploratory check).** At matched flow magnitude (15-30 px per 5
  frames) the room clips show no lag:
  - all used points 1.035 / 1.009 / 0.990 (easy / medium / hard),
  - their dominant plane (29 to 41 % of points) 1.01 to 1.02 at gap 5 on easy and medium,
    0.98 on hard,
  - against 0.90 / 0.96 / 0.96 on the tabletops.

  Large image motion at the 384x512 input is therefore not the cause.
- **Video compression.** The clips are HEVC at about 21 KB per frame (I-frames every 28
  samples, with B-frames), which is low for 1920x1440. A codec smoothing flat regions in
  predicted frames would leave a GOP-locked signature. In an exploratory check (reading
  the container's sync-sample and sample-size tables), table texture at I-frames
  relative to other frames was 1.06 / 1.00 / 0.91. Pairs containing an I-frame lagged
  0.90 to 0.92 against 0.88 (cap02), and showed no difference on cap03 and cap04. No
  GOP-locked effect was found. Compression as a uniform loss of fine texture cannot be
  tested without the uncompressed frames. The block-like patches seen in contrast-stretched crops around
  some lagging points (above) show that, far from structure, part of what little "texture"
  the decoded frames contain is codec structure.

## H7: tracker-specific or scene-specific

All four trackers show the same structure:
- monotone in texture,
- strongly dependent on distance to structure,
- spatially smooth,
- table and the glossy cap02 bottle lag while the matte background does not.

The amplitude differs a lot: far-from-structure table lag on cap02 is 0.80 online, 0.51
TAPIR, 0.47 LocoTrack and 0.39 offline. Near strong structure all four are at 0.85 to
0.98.

So the cause sits in the scene and image: appearance does not determine motion there.
How strongly each tracker falls back towards too little motion in such regions is
tracker-specific. Online CoTracker3 is the least affected of the four on cap02 and cap03.
On cap04 offline CoTracker3 is close to it (0.861 against 0.895 far from structure).

## Q2: why rotation and not translation

**Degrees of freedom (derivation).** Take a table point at `X_a` on `n.X = d`. The
pipeline reads frame b's depth at the lagging pixel `p_b' = p_a + s (p_b - p_a)`, so the
lifted point `X_b'` lies on the *true* plane in frame b. To first order in the motion
`u = omega x X_a + t`:

    X_b' - X_a = u - (1 - s) P u,   P = I - r n^T / (n.r)

Here r is the viewing ray and P projects along the ray onto the plane. The component
of the displacement along the ray, which sets the depth, is kept. Only the visible
in-plane part is scaled by s.

The table points therefore still fix the pose of the plane in camera b exactly: its two
tilts and its distance. They are wrong only in the three in-plane degrees of freedom:
the rotation about the plane normal (yaw) and the translation parallel to the plane.

The rigid fit is the least-squares solution of `sum |J_i xi' - d_i|^2` with
`J_i = [-[X_i]x, I]`, giving

    xi' = (sum_i J_i^T J_i)^-1 sum_i J_i^T A_i J_i xi,
    A_i = I - (1 - s) P_i  (table points),   A_i = I  (others)

This is `linearised_prediction` in the script. In these orbits 79 to 81 % of the
rotation is yaw about the table normal (exploratory check). Yaw is exactly a degree of
freedom the table points corrupt.

**Measured split of the error (keyframe steps, `q2_rotation_vs_translation.csv`).**

| estimate / ARKit | cap02 | cap03 | cap04 |
|---|---|---|---|
| yaw about the table normal | **0.831** | **0.862** | 0.981 |
| tilt (rest of the rotation) | 1.13 | 1.14 | 1.00 |
| camera step parallel to the table | 1.035 | 0.991 | 0.982 |
| camera step along the normal | 1.17 | 1.08 | 1.04 |
| yaw, plane points made homography-consistent | 0.951 | 0.977 | 0.998 |

The tilt ratios above 1 are sums of absolute values of small, noisy angles. They are
biased upwards and do not show that tilt is over-estimated. The rotation deficit is a
yaw deficit.

**Synthetic experiment.** It uses the real lifted 3D points, real table membership
(plane share 0.61 / 0.57 / 0.48), real intrinsics and real ARKit keyframe motions.
Table points are re-lifted at the lagging pixel on the true plane; all other points move
exactly. The pipeline's RANSAC-Kabsch and keyframe chaining are then run. No pair failed.

| s (uniform, table points) | cap02 rot / path | cap03 rot / path | cap04 rot / path |
|---|---|---|---|
| 0.9 | 0.978 / 0.991 | 0.973 / 1.002 | 0.988 / 0.993 |
| 0.8 | 0.956 / 0.983 | 0.948 / 1.003 | 0.976 / 0.986 |
| 0.5 | 0.894 / 0.966 | 0.878 / 1.011 | 0.942 / 0.966 |
| 0.0 | 0.785 / 0.922 | 0.763 / 0.991 | 0.863 / 0.915 |
| *translational flow only, beta = 0* | 0.971 / **0.317** | 0.932 / **0.505** | 0.918 / **0.464** |
| s = 0.5, plane share 0.3 / 0.8 | 0.937 / 0.843 (rot) | 0.920 / 0.777 | 0.965 / 0.833 |

The linearised formula gives the same rotation ratios to within 0.01 to 0.065 (rotation
0.981 / 0.963 / 0.913 / 0.850 on cap02 for s = 0.9 / 0.8 / 0.5 / 0).

Readings:
1. A uniform lag of table points removes rotation 1.7 to several times faster than path
   length, and more so the larger the table share. On cap03's geometry the path does
   not change at all, even at s = 0. This reproduces the *direction* of the measured
   signature.
2. The reflection-type lag (rotational flow kept, translational flow lost) does the
   opposite: it collapses the path (0.32 / 0.51 / 0.46) and leaves rotation nearly
   intact. Together with alpha ≈ beta above, this excludes "points follow a distant
   reflection" as the mechanism behind the measured signature.
3. The *size* does not match. A uniform s at the measured median lag (0.885 / 0.921 /
   0.944) predicts a rotation loss of only 1 to 3 %, against the measured 17 / 13 / 2 %.

   Two measured facts reduce the gap:
   - On cap02 and cap03 the lag is worst when the camera turns fast. Spearman between
     per-step pooled lag and rotation is -0.40 / -0.41 (cap04 -0.09), and the
     rotation-weighted lag is 0.66 / 0.71 against a per-step median of 0.78 / 0.78.
   - On cap02 the off-plane points lag too.

   That these fully account for the size was not shown.

**Real-data experiments (pipeline solver and chaining, `chain_pairs`).** The plain run
reproduces the default pipeline exactly (0.833 / 1.010 on cap02).

| | cap02 rot / path | cap03 rot / path | cap04 rot / path |
|---|---|---|---|
| real tracks | 0.833 / 1.010 | 0.870 / 0.983 | 0.982 / 0.979 |
| **only table points made homography-consistent** | **0.955 / 1.028** | **0.981 / 1.001** | **0.999 / 0.990** |
| all points predicted (table: homography; others: LiDAR + ARKit) | 1.000 / 1.042 | 0.999 / 1.010 | 1.000 / 1.006 |
| real table displacement x 0.9 | 0.818 / 1.000 | 0.852 / 0.980 | 0.970 / 0.973 |
| x 0.8 | 0.799 / 0.979 | 0.837 / 0.981 | 0.959 / 0.969 |
| x 0.5 | 0.751 / 0.925 | 0.778 / 0.959 | 0.926 / 0.954 |

- Replacing only the table points' pixels removes 73 / 85 / 93 % of the rotation deficit
  on cap02 / cap03 / cap04 (from the unrounded ratios of `q2_rotation_vs_translation.csv`;
  the rounded table values give 94 % on cap04), and leaves the path within 3 % of before. The remainder on
  cap02 matches its lagging off-plane points.
- The converse on cap04, the clip where the pipeline works, scales the real table
  displacements:
  - Rotation falls faster than path (s = 0.5: 0.926 against 0.954).
  - The direction of the cap02/03 signature is reproduced, but not its size: even s = 0.5
    brings cap04 only to 0.93, not 0.83 to 0.87.

**Why the path stays about right (exact per-step split).** For Kabsch on the inliers,
the camera-b centre in frame a is `C = mu_a - R^T mu_b` (mu = inlier centroids).
Therefore

    C' - C = -R'^T (mu_b' - mu_b) - (R'^T - R^T) mu_b

which is a centroid term plus a rotation-error-times-lever-arm term. Summed over gap-5
steps, in units of the true step length:

| | cap02 | cap03 | cap04 |
|---|---|---|---|
| per-step rotation / step ratio (before chaining) | 0.867 / 1.052 | 0.887 / 1.001 | 0.983 / 0.986 |
| rotation-lever term: magnitude / signed along the step | 0.245 / -0.062 | 0.191 / -0.013 | 0.082 / -0.009 |
| centroid term: magnitude / signed along the step | 0.253 / +0.053 | 0.124 / -0.018 | 0.118 / -0.018 |

Each step's camera position is off by 10 to 25 % of a step. These errors are not
systematically along the direction of travel (signed along-step sums of -6 % and less),
and on cap02 the centroid term offsets the rotation term. The yaw error, by contrast,
always has the same sign along an orbit.

Chained, the result is the picture of `notes/verification.md` (6a): right step lengths, too
little turning, a wider arc. The near-unity path ratio on the real data is a balance of
these terms, not a structural invariance. In the synthetic runs the path does fall with
s on cap02 and cap04 (0.92 at s = 0).

**Alternative explanations.**
- (i) *Rotation / translation ambiguity of near-planar scenes.* The classical ambiguity
  pairs a tilt with a lateral translation. The deficit is in yaw, not tilt, and tilt is
  not reduced. It is also present when the off-plane points are exact (synthetic). Not
  the mechanism.
- (ii) *Keyframe chaining.* The rotation deficit is present in the individual gap-5
  solves before any chaining (0.867 / 0.887 / 0.983). The chaining adds nothing
  qualitative.
- (iii) *Lag not along the flow.* The across component has median -0.01, so the lag is
  along the predicted flow. The only measured deviation from a uniform shrink is the
  modest alpha > beta on cap03 far from structure.

## Conclusions

### Established (each supported by a test that could have failed)

1. **The lag is a 2D tracking effect, along the flow.**
   - The homography-predicted and LiDAR-predicted lag agree to three decimals; the two
     predictions differ by 0.06 to 0.14 px.
   - The median across component is -0.01.
2. **Lag is concentrated where the image has no strong structure nearby.**
   - On the table it falls from 0.96 / 0.97 / 0.98 next to strong structure to 0.80 /
     0.80 / 0.90 at 40+ px (384x512) away (online, intervals of ±0.01 to 0.02).
   - All four trackers show the same dependence, with larger amplitude (0.39 to 0.62 far
     from structure on cap02 / cap03).
   - Monotone in texture at the point as well.
3. **Where table points lag, the frames do not determine the surface motion.**
   - Far from structure the true position is the lowest-cost of seven candidate
     positions for only 18 to 25 % of table points (SSD), against 55 to 75 % for
     background points.
   - At 15 px the patch costs at the true, tracked and unmoved positions are equal within
     noise.
4. **The weak appearance that exists there favours less motion than the surface makes.**
   - P(cost at half the motion < cost at 1.5 times) is 0.60 to 0.64 (SSD) and 0.57 to
     0.64 (mean-removed) for table points far from structure.
   - It is 0.43 to 0.53 (mean-removed) near structure.
   - The lag is a property of these images, which every tracker inherits, not only of
     one model.
5. **At equal low texture and equal distance from structure, glossy near surfaces lag
   and the matte distant background does not.**
   - Online: table 0.80 to 0.91 against background 0.88 to 0.99.
   - The other trackers: table 0.41 to 0.58 against background 0.76 to 0.95 on cap02.
   - The glossy cap02 bottle lags like the table (0.63 to 0.76).
6. **The tracked motion is a shrunken copy of the surface motion, not the motion of a
   distant reflection.**
   - alpha ≈ beta (0.80 / 0.81, 0.72 / 0.74, 0.92 / 0.91).
   - In the synthetic test a reflection-type lag would collapse the path (0.32 / 0.51 /
     0.46), the opposite of what is measured.
7. **Lagging table queries were never on a surface feature.**
   - 43 to 61 % of table queries start with no strong structure within 20 px.
   - Those lag from the first frames (0.72 / 0.85 / 0.93 at age 0 to 5).
   - The ratio is constant from gap 1 to gap 30, so there is no re-locking.
8. **Not the cause:**
   - motion magnitude (no trend with flow, none on cap01 at matched flow);
   - shadows (dark regions do not lag);
   - density of neighbouring points;
   - joint tracking: the per-point tracker BootsTAPIR has the same spatially smooth lag.
9. **Q2: the rotation deficit is a yaw deficit caused mainly by the table points.**
   - Yaw about the table normal is 0.831 / 0.862 / 0.981; tilt and step are not reduced.
   - Making only the table points homography-consistent removes 73 / 85 / 93 % of the
     rotation deficit, with path ratios moving by less than 0.02.
   - The deficit is present per pair before chaining.
10. **Q2 mechanism (derivation + synthetic + converse on cap04).** Lagging table points
    are lifted onto the true plane, so they corrupt only the in-plane degrees of freedom
    (yaw and in-plane translation). A uniform lag on them removes rotation faster than
    path length on the real geometry of all three clips.

### Consistent with, but not proven

- That the camera-following component of the table's appearance comes from its gloss:
  the specular sheen and the view-dependent glints of the orange-peel paint.
  - Supporting: the glossy surfaces lag and the matte background does not; high-texture
    points inside the sheen lag more than outside it; the image's best-match fraction
    for lagging points is below 1.
  - The background also differs in brightness, distance and flow composition. The test
    cannot separate gloss from other patterns that stay fixed relative to the camera
    (vignetting, ISP processing, compression of flat regions). Codec block patches are visible in flat regions of the
    decoded frames.
- That the trackers, when appearance is uninformative, fall back towards too little
  motion. They lag more (0.60 to 0.68 for lagging points) than the image's own
  best-match fraction (0.70 to 0.90). How much of this comes from a learned prior
  rather than the weak image bias was not separated.
- That the larger-than-uniform rotation loss on cap02 / cap03 comes from the lag being
  worst during fast turns and, on cap02, from the off-plane lag. The rotation-weighted
  lag is 0.66 / 0.71, and the synthetic needs s of about 0.25 (cap02) and 0.45 (cap03)
  to reach the measured rotation ratios.
- That the near-unity path ratio is a cancellation. Per step, the camera-position errors
  are 10 to 25 % of a step but not systematically along it.

### Not established

- Which physical appearance component (specular sheen, glint pattern, residual
  vignetting, image processing or compression) produces the "less than surface" bias in
  the table image. No uncompressed frames were available, and no capture with a matte
  table or controlled lighting.
- Why offline CoTracker3, TAPIR and LocoTrack fall back so much further than online
  CoTracker3 in the same regions (model internals were not examined).
- The exact quantitative link from the measured lag distribution to the 17 / 13 %
  rotation loss. Uniform lag at the measured mean under-predicts it, and the real-data
  swap is the only test that reproduces it.
- Whether the phone's own reflection or the hand's moving shadow contributes; neither
  was isolated.

## Files

- `scripts/analyze_plane_lag.py` and `tests/test_dtp_plane_lag.py`.
- `results/<capture>/plane_lag/` for cap02_tabletop1, cap03_tabletop2 and
  cap04_tabletop3:
  - tables: `lag_by_group.csv`, `lag_vs_texture.csv`, `lag_vs_structure_distance.csv`,
    `matched_texture_far.csv`, `spatial_correlation.csv`, `appearance_asymmetry.csv`,
    `lag_vs_sheen_shade.csv`, `lag_vs_query_and_age.csv`, `lag_vs_flow_and_gap.csv`,
    `lag_vs_rotation_speed.csv`, `q2_rotation_vs_translation.csv`, and `plane_lag.md`
    (all of them);
  - figures: `fig_lag_map.png` (lag map, highlight / shadow mask, distance to structure),
    `fig_lag_crops.png` (crops over 10 frames), `fig_lag_vs_texture.png` (per tracker),
    `fig_q2.png`.
