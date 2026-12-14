# Independent verification of the results

**In short.** Three independent passes re-derived the published numbers with separate code.
The note lists what was checked, what was not, and the fixes the passes led to.

Three independent verification passes whose aim was to find errors, not to confirm them.
Nothing in the package, scripts or results was edited by them. All checks were run on the
laptop CPU with separate code (its own odometry reader, Umeyama alignment, ATE and RPE)
in ad-hoc analysis scripts that are not part of the repository, so the numbers below
cannot be regenerated from it; every number comes from one of those runs, and
"published" names the file in this repository a value was compared with. The report
marks values taken from this note with [V].

The note has three parts: the first pass (all headline metrics, the solver, the
conventions, the experiment tables), "Later additions" (a second pass over the offline
CoTracker3 tracks, Video Depth Anything Large and the from-scratch tracking, and report
sections 8, 9 and Appendix C), and "Depth rows and figures" (a third pass over all depth
variants and all report figures). The three passes were made with the same aim and
independently of the pipeline code. No published number was found wrong by any of them.

**No reference is ground truth.** Pi3X / VGGT / MapAnything are model predictions on
sampled frames, ARKit is the phone's own odometry.

## First pass

The first pass checked the default pipeline, the solver, the conventions, the experiment
tables and the readings in the notes (sections 1 to 7 below).

### Summary of the first pass

- **No numerical discrepancy was found** between any published metric and an independent
  recomputation: all default metrics (36 rows), 21 re-run experiment rows, 12 ICP rows and
  the pooled means / medians / wins-losses agree to better than 1e-11 cm and 1e-11 deg.
- **The Sim3 scale ours -> ARKit on cap02 / cap03 (0.692 / 0.824) is not a size ratio.**
  Path length over one second is within 1 to 2 % of ARKit's; what is wrong is rotation
  (83 % / 87 % of ARKit's), which bends the orbit into a wider arc. See 6a.
- 6a: tracking problem (points on the table plane slide), not depth, not ARKit, not the
  pipeline's geometry. 6b: the ICP gain is real as a number against three references and
  has no leakage, but on cap02 it comes partly from two errors cancelling. 6c: tables are
  correct; no TAPIR-vs-CoTracker3 difference exceeds the reference noise floor. 6d: zero
  fallbacks in every headline number.

## 1. Metrics (own Umeyama, own ATE / RPE, own odometry reader)

`traj_default.npz` of every segment was scored against the cached Pi3X, VGGT and both
MapAnything references and against ARKit read by an independent parser from
`data/<capture>/odometry.csv`. The units rule was applied as documented (non-metric
reference: errors x Sim3 scale of reference -> ARKit). Compared with
`results/<capture>/evaluation/metrics.csv` (`kind = estimate`), which carries the same
values as `summary_default.md` at full precision.

| segment | ATE Pi3X Sim3 (cm) | ATE VGGT Sim3 (cm) | ATE ARKit SE3 (cm) | ATE ARKit Sim3 (cm) | RPE step vs Pi3X (cm / deg) | RPE 1 s vs Pi3X (cm / deg) | scale -> ARKit | metric factor Pi3X / VGGT |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| cap01 easy | 4.3917 | 7.1497 | 2.4762 | 2.1109 | 1.5903 / 0.3313 | 2.8396 / 0.8107 | 1.0118 | 1.2330 / 8.0143 |
| cap01 medium | 3.3089 | 3.3764 | 3.7073 | 3.6681 | 1.4155 / 0.4703 | 2.7499 / 0.9768 | 1.0072 | 1.1136 / 2.8872 |
| cap01 hard | 3.8630 | 42.0278 | 8.6477 | 2.7356 | 2.2804 / 0.4554 | 3.4031 / 0.8249 | 1.0804 | 1.1828 / 2.3240 |
| cap02 full | 5.6015 | 5.5129 | 7.2571 | 5.3737 | 0.9242 / 2.8720 | 1.5341 / 5.1616 | 0.6924 | 0.0874 / 0.2164 |
| cap03 full | 4.4326 | 4.3975 | 5.3988 | 4.3130 | 0.6101 / 1.7276 | 1.5381 / 4.4157 | 0.8244 | 0.1237 / 0.3093 |
| cap04 full | 1.6670 | 1.6838 | 1.6935 | 1.6506 | 0.3880 / 0.4589 | 0.7168 / 0.9026 | 0.9851 | 0.2392 / 0.5056 |

All 36 rows (6 references x alignment per segment, including the MapAnything rows and the
ARKit RPE columns): largest difference to `metrics.csv` 1.7e-13 cm, 4.0e-12 deg, 2.7e-15
in the fitted scale, 1.8e-15 in the metric factor. **Differences above 0.01 cm / 0.001
deg: none.** The timestamps in the npz equal odometry row k+1 exactly.

Observation, not an error in the code: on the tabletop clips the references flagged
`metric` (MapAnything) are far from metric (scale onto ARKit 0.106 / 0.137 / 0.221 for
the K variant, 1.91 / 0.86 / 0.92 for K+depth; `metrics.csv` cross rows), so the "ours vs
mapanything_k" rows of `summary_default.md` (63.44 / 33.77 / 12.10 cm, units "metres") are
not centimetres in any useful sense (`notes/evaluation_failure_analysis.md`).

## 2. Pose solver

Per segment: 20 random solved pairs. Stored relative pose `inv(T[b]) @ T[a]` from
`traj_default.npz`; inliers re-derived with the 3 cm threshold on the pipeline's lifted
points; an independent SVD rigid fit on those inliers.

| segment | max translation difference | max rotation difference | recomputed inlier count minus stored | re-run vs stored trajectory |
|---|---:|---:|---|---:|
| all six | 5.8e-12 mm | 2.7e-6 deg (arccos rounding) | 0 on 120 of 120 pairs | 0.0 exactly |

The lifted 3D points were also rebuilt from scratch (independent PNG read, intrinsics
scaling and bilinear sampling) on 5 random frames per segment: largest difference to the
pipeline's points 1.4e-6 m (float32 interpolation). Consistent.

## 3. Conventions

Reprojection test: a tracked pixel in video frame i is lifted with the LiDAR depth and
ARKit pose of row i+off and reprojected into frame i+10 with the pose of row i+10+off;
the error is the distance to the tracker's pixel there (40 frame pairs per segment,
visible tracks, confidence 2, edge guard). Median px:

| segment | off = -1 | off = 0 | **off = +1** | off = +2 | T as world-to-camera | y/z flipped (OpenGL) |
|---|---:|---:|---:|---:|---:|---:|
| cap01 easy | 16.35 | 9.61 | **4.72** | 11.21 | 277 | 66 |
| cap01 medium | 19.00 | 10.84 | **4.68** | 12.72 | 648 | 143 |
| cap01 hard | 21.83 | 11.49 | **4.76** | 12.75 | 326 | 136 |
| cap02 | 12.67 | 7.94 | **5.82** | 8.76 | 36 | 41 |
| cap03 | 23.47 | 12.52 | **5.56** | 12.51 | 230 | 123 |
| cap04 | 19.77 | 10.08 | **5.07** | 10.68 | 207 | 117 |

- Pairing video frame k with row k+1 is the best of the four shifts on all six segments.
  Frame counts decoded independently: 4025 / 846 / 624 / 640 video frames for 4026 / 847 /
  625 / 641 odometry rows.
- `T_wc` is camera-to-world and unflipped: both alternatives are 7 to 140 times worse.
  Rotation RPE per frame against ARKit is 0.10 to 0.39 deg, which a flipped convention
  could not give.
- Intrinsics: scaling the focal length by 0.95 / 0.98 / 1.02 / 1.05 gives the minimum at
  1.00 on cap01 hard, cap03, cap04; cap01 easy and medium are slightly better at 1.02
  (4.14 vs 4.72 and 3.78 vs 4.68 px) and cap02 at 0.98 (5.79 vs 5.82). No gross error; a
  1 to 2 % focal or timing effect cannot be excluded by this test.
- **Not resolved:** the half-pixel convention of `scale_K` (pixel-centre mapping vs plain
  `u * s`) changes the median by less than 0.1 px in either direction; this test cannot
  tell them apart.

## 4. Experiment tables

21 rows re-run through `dtp.pipeline.run_segment` with the override reconstructed from the
variant name and scored with the independent code (ATE Pi3X, RPE step cm / deg, ATE ARKit SE3, failed
pairs). All agree; largest difference 2.0e-12.

| file | capture / segment | variant | ATE Pi3X (cm) | ATE ARKit SE3 (cm) | failed pairs |
|---|---|---|---:|---:|---:|
| design/points.csv | cap01 easy | F0_all_tracked__ransac | 7.6871 | 16.0232 | 0 |
| design/points.csv | cap01 medium | L_no_visibility__ransac | 6.9518 | 12.2598 | 4 |
| design/points.csv | cap01 hard | F5_edge_band__kabsch | 5.0877 | 6.6056 | 0 |
| design/points.csv | cap02 | F1_visibility__kabsch | 3.8294 | 6.4567 | 0 |
| design/points.csv | cap04 | A_raw_conf__ransac | 1.6670 | 1.6935 | 0 |
| design/solvers.csv | cap01 easy | kabsch__all_points | 88.0578 | 97.9371 | 0 |
| design/solvers.csv | cap03 | ransac_norefit__default_filters | 5.9648 | 9.3656 | 0 |
| design/solvers.csv | cap04 | ransac_refit__all_points | 10.0602 | 10.2186 | 5 |
| design/chaining.csv | cap01 hard | consecutive | 8.6246 | 13.4319 | 0 |
| design/chaining.csv | cap02 | keyframe_10 | 6.4577 | 8.1503 | 0 |
| design/chaining.csv | cap03 | keyframe_10 | 4.5533 | 5.2265 | 1 |
| design/chaining.csv | cap01 medium | keyframe_3 | 3.2363 | 3.5180 | 0 |
| optional/depth.csv | cap01 medium | promptda | 2.9724 | 3.0755 | 0 |
| optional/depth.csv | cap01 hard | promptda+lidarconf | 4.9952 | 7.2561 | 0 |
| optional/depth.csv | cap02 | promptda | 6.2912 | 9.8095 | 0 |
| optional/depth.csv | cap01 hard | vda_raw | 16.0146 | 66.5612 | 4 |
| optional/trackers.csv | cap01 easy | tapir | 3.6083 | 1.3426 | 0 |
| optional/trackers.csv | cap01 hard | tapir | 3.0850 | 4.5090 | 0 |
| optional/trackers.csv | cap02 | locotrack | 8.2057 | 11.8208 | 0 |
| optional/trackers.csv | cap03 | tapir | 4.5677 | 5.9092 | 0 |
| optional/trackers.csv | cap04 | tapir | 1.4020 | 1.5035 | 0 |

`optional/icp.csv`: ICP re-run on all six segments; both rows of each segment agree in 8
columns (largest difference 5.6e-14 cm) and the accepted counts are identical (427 / 434 /
421 / 717 / 559 / 575).

Pooled: `results/_pooled/design/{points,solvers,chaining}.csv` are the exact
concatenation of the per-capture CSVs (132 / 36 / 24 rows, numeric difference 0.0). Every
n / mean / median / W-L-T cell of `points.md` (44 cell groups), `solvers.md` (12) and
`chaining.md` (16) was recomputed from the CSV rows: 0 mismatches.
`results/_pooled/optional/*.md` were checked only through the numbers the notes quote
from them (all consistent with the per-capture CSVs).

## 5. Statements in the notes (cap01)

Every table in the cap01 parts of `design_questions.md`, `optional.md`,
`evaluation_failure_analysis.md`, `demo.md` and `core.md` was compared with the CSV / MD
files: no wrong cell found. Precise values established by the check, where a statement
in the notes needs them:

| topic | what the files say |
|---|---|
| (a) LiDAR confidence with RANSAC | changes the Pi3X ATE by at most 0.23 cm (medium: F2 3.09 -> F3 3.32; leave-one-out 3.08 vs 3.31), `design/points.csv` |
| (a) depth range, kept share | lowers the kept share by 0.02 / 0.11 / 0.15 percentage points (39.38 -> 39.36, 30.68 -> 30.57, 36.61 -> 36.46) |
| (a) depth range, effect | <= 0.08 cm with RANSAC; with plain Kabsch in the ladder it moves medium by 1.4 cm (F1 10.54 -> F2 9.17) and easy by +0.3 cm |
| (b) failed pairs with unfiltered points | every failed pair in every re-run table has `failure_reason = "RANSAC inlier re-fit did not converge"` (the 20-round cap of the re-fit loop), not "too few points" or "no consensus": the pair had a consensus and was discarded. This is the only kind of failure that occurs in the result tables |
| `optional.md` 1: points kept by `promptda` | 27 / 29 / 18 % more (790 / 620, 404 / 312, 681 / 576) |
| `optional.md` 4: ICP on cap01 | the ATE gain holds; on the accepted pairs ICP moves the relative pose closer to ARKit in translation on only 20 / 44 / 36 % of pairs (easy / medium / hard), and on easy the gain (1.36 cm) is below the reference floor (2.81 cm). Medium is the only cap01 segment where the ICP gain exceeds the floor (1.41 vs 0.88 cm). See 6b |
| cap01 path lengths | 3.10 to 4.59 m (`results/_pooled/evaluation.md`) |
| `design_questions.md` test count | 12 synthetic tests collected in `test_dtp_experiments.py` (10 functions) |

Confirmed among the less obvious cap01 claims: the cross-reference table; VGGT on hard
(first 20 steps 0.05 to 0.24 deg and step lengths within 0.89 to 1.09 of the typical
ratio; from 3579 on 0.31 to 1.93 deg and 0.35 to 13.0x; 14 of 44 steps off by more than
1.5x; ARKit turn 21.9 deg in step 3589-3600); MapAnything (rotation RMSE per step 0.63 to
1.18 deg on easy / medium, 9 to 22 of 44 steps off, 6.43 deg and 9.4x / 24.6x in step
3804-3814); swap-test table; epipolar-by-gap and by-age tables; depth-only scale medians
and IQRs; correlations; ICP averages (+19 % rotation RPE, 0 % translation); VDA ratios;
demo inlier / rejected counts (recomputed from the npz: 249,242 / 14,141; 189,015 /
12,918; 229,810 / 27,593; 729,288 / 5,714; 372,139 / 5,759; 447,182 / 5,659).

On the tabletop clips: the Sim3 scale is not a size ratio when the shapes differ.
Measured (6a): path length per second is 1.01 / 0.98 / 0.98 of ARKit's on cap02 / cap03 /
cap04; the spread of the camera centres is 30 % / 17 % / 1.3 % larger than ARKit's (not
the 44 / 21 / 1.5 % that 1 / scale would suggest). The cap02 numbers used here from
`results/cap02_tabletop1/failure_analysis/failure_analysis.md` (translation ratio 0.987,
rotation ratio 0.798, LiDAR depth-only scale 1.003) are those of the published file.

## 6a. Why the Sim3 scale is below 1 on the tabletop clips

**Conclusion: a tracking problem. Tracked points on the textureless table plane move
less in the image than the scene geometry requires (they slide), which makes the solver
under-report rotation. The LiDAR depth scale, ARKit and the pipeline's geometry are not
the cause. The Sim3 scale below 1 is the signature of an under-rotated orbit, not of
over-long steps.**

Evidence:

1. *It is not a uniform size error.* If our trajectory were ARKit's times a constant, the
   Sim3 scale ours -> ARKit times the scale ARKit -> ours would be 1.

   | segment | scale ours -> ARKit | scale ARKit -> ours | product | spread ratio ARKit / ours | path over 1 s, ours / ARKit | rotation over 1 s, ours / ARKit | median rotation error over 1 s (deg) |
   |---|---:|---:|---:|---:|---:|---:|---:|
   | cap01 easy | 1.012 | 0.988 | 1.000 | 1.012 | 0.987 | 1.011 | 0.52 |
   | cap01 medium | 1.007 | 0.990 | 0.998 | 1.008 | 1.018 | 1.009 | 0.72 |
   | cap01 hard | 1.080 | 0.925 | 0.999 | 1.081 | 0.931 | 1.007 | 0.53 |
   | cap02 | 0.692 | 1.165 | **0.807** | 0.771 | **1.010** | **0.833** | 1.17 |
   | cap03 | 0.824 | 1.123 | **0.926** | 0.857 | **0.983** | **0.870** | 2.75 |
   | cap04 | 0.985 | 1.011 | 0.996 | 0.987 | 0.979 | 0.982 | 0.45 |

   On cap01 hard the product is 0.999 and the path ratio 0.931: that one *is* a size
   difference (7 % too short). On cap02 / cap03 the steps have the
   right length and the rotation is 13 to 17 % short. The camera orbits the objects; an
   orbit with the right step length and too little turning has a larger radius, so the
   centres spread out more (30 % and 17 %) and Sim3 shrinks them. The rotation ratio
   against Pi3X, which uses neither ARKit nor the LiDAR, is the same (0.840 / 0.873 /
   0.983), and ARKit against Pi3X is 0.998 to 1.000, so ARKit's rotation is not what is
   off.

2. *It does not grow with closeness inside a clip.* Over 1 s windows the Spearman
   correlation between the path ratio and the median point depth is 0.15 (cap02), -0.39
   (cap03), 0.09 (cap04).

3. *The LiDAR depth scale is consistent with ARKit's translation.* Track-free cross-view
   test, independent implementation: warp depth map a into frame a+30 with ARKit's rotation and
   s x ARKit's translation, find the s with the smallest median relative depth
   difference (confidence 2 pixels).

   | segment | best s, median (IQR) | residual at best s | at s = 1 | at s = 1 / (Sim3 scale) |
   |---|---|---:|---:|---:|
   | cap02 | 1.000 (0.806-1.194) | 1.31 % | 1.54 % | 1.90 % (s = 1.444) |
   | cap03 | 1.013 (0.969-1.075) | 0.60 % | 0.64 % | 0.91 % (s = 1.213) |
   | cap04 | 1.025 (0.981-1.113) | 0.47 % | 0.52 % | 0.52 % (s = 1.015) |
   | cap01 easy / medium / hard | 1.025 / 1.025 / 0.975 | | | |

   This agrees with the published `depth_scale_test.csv` (medians 1.003 / 1.001 / 0.998;
   cap01 1.035 / 0.997 / 0.979; the grid step here is 0.025). A depth map that were 1.44 times
   too deep would need s = 1.44. The test is weak on cap02 (wide IQR: one flat table has
   little relief), so by itself it excludes a 44 % error but not a 5 % one.
   PromptDA / LiDAR depth at the points used: median 0.978 / 0.987 / 0.993 (cap02 / 03 /
   04), i.e. 1 to 2 %, not tens of percent; the PromptDA-depth run has the same problem
   (scale 0.641 / 0.836 / 0.963).

4. *The pipeline's geometry is fine.* Same LiDAR depth, same lifting, same filters, same
   solver, same chaining, but each point's pixel replaced by the ARKit reprojection of
   its first lifted 3D position: Sim3 scale 0.954 / 0.985 / 1.033 and SE3 ATE 0.99 / 0.38
   / 1.08 cm against ARKit (cap02 / 03 / 04), no failed pairs. Depth sampling, intrinsics
   scaling and the absence of a depth floor therefore account for at most the remaining
   0.95 on cap02. (This run is built from ARKit; it shows what depth + pipeline leave,
   not that ARKit is right. Item 1 covers that with Pi3X.) The published pair-level swap
   says the same (`swap_tests.csv`: 0.941 / 1.000 / 0.988).

5. *The tracks under-report image motion, mostly on the table plane.* For every point
   shared by a frame pair, the flow the tracker reports was projected onto the flow that
   LiDAR depth + ARKit motion predict (slope 1 = the point moves as a scene point should;
   below 1 = it lags). A dominant plane was fitted to the used 3D points of each frame
   (RANSAC, 6 mm); gap 5 frames, the gap the default pipeline uses:

   | segment | share of used points on the plane | slope, plane points | slope, off-plane points | plane points with slope < 0.8 | off-plane with slope < 0.8 |
   |---|---:|---:|---:|---:|---:|
   | cap01 easy | (room) | 1.013 | 1.017 | 1.9 % | 6.8 % |
   | cap01 medium | (room) | 1.018 | 1.015 | 1.2 % | 1.6 % |
   | cap01 hard | (room) | 0.981 | 0.996 | 16.2 % | 6.0 % |
   | cap02 | 60 % | **0.878** | 0.930 | **39.0 %** | 28.6 % |
   | cap03 | 57 % | **0.938** | 1.004 | **28.5 %** | 8.6 % |
   | cap04 | 47 % | **0.947** | 0.997 | **21.0 %** | 7.8 % |

   At a gap of 30 frames the numbers are the same (0.885 / 0.929 / 0.940 on the plane;
   0.939 / 0.991 / 0.995 off it). The solver keeps these points: they are inliers at 3 cm
   because a point that slides along a plane still lies on the plane.

6. *Removing the plane points repairs cap03 and cap04, not cap02.* Default pipeline with
   the validity mask restricted (same lifted points, `dtp.chaining.chain`):

   | segment | points | Sim3 scale -> ARKit | ATE ARKit SE3 (cm) | ATE Pi3X (cm) | rotation ratio vs ARKit / vs Pi3X | path ratio | median inliers |
   |---|---|---:|---:|---:|---|---:|---:|
   | cap02 | all (default) | 0.692 | 7.26 | 5.60 | 0.833 / 0.840 | 1.010 | 795 |
   | cap02 | off-plane only | 0.662 | 7.68 | 5.37 | 0.869 / 0.906 | 1.081 | 259 |
   | cap02 | plane only | 0.540 | 11.53 | 9.61 | 0.586 / 0.623 | 0.742 | 394 |
   | cap03 | all (default) | 0.824 | 5.40 | 4.43 | 0.870 / 0.873 | 0.983 | 456 |
   | cap03 | **off-plane only** | **1.009** | **1.90** | **1.81** | 0.988 / 1.018 | 1.003 | 205 |
   | cap03 | plane only | 0.788 | 9.91 | 9.63 | 0.670 / 0.896 | 0.795 | 239 (4 failed) |
   | cap04 | all (default) | 0.985 | 1.69 | 1.67 | 0.982 / 0.983 | 0.979 | 558 |
   | cap04 | **off-plane only** | **1.008** | **1.25** | **1.11** | 0.997 / 0.997 | 0.982 | 249 |
   | cap04 | plane only | 0.958 | 6.16 | 6.26 | 0.884 / 0.894 | 0.887 | 250 |

   On all three clips the plane points alone give the worst trajectory, with both
   rotation and translation under-reported (0.59 to 0.88 and 0.74 to 0.89). On cap03 and
   cap04 the off-plane points alone remove the scale and rotation error. On cap02 they do
   not: there the off-plane points lag too (slope 0.930, 29 % below 0.8), at every depth
   (slope 0.866 below 0.20 m, 0.884 at 0.20-0.25 m, 0.923 at 0.25-0.35 m, 0.946 beyond).

7. *A depth floor does not help on cap02.* 28 % of the points used on cap02 have LiDAR
   depth below 0.20 m (5th percentile 0.174 m; 0.3 % on cap03, none on cap04). With
   `depth_min` = 0.20 / 0.25 / 0.30 m the rotation ratio rises (0.880 / 0.933 / 1.014) but
   the path ratio rises with it (1.158 / 1.358 / 1.734), the Sim3 scale gets worse (0.676
   / 0.558 / 0.492) and the SE3 ATE against ARKit goes from 7.26 to 6.83 / 10.26 / 12.58
   cm (7 failed pairs at 0.30 m). So the missing floor is not the cause; with only far
   points the translation is over-estimated instead.

What is established: where the error enters (2D positions of points on the plain table,
and on cap02 of nearly all points), that depth scale, ARKit and intrinsics are not it, and
that "larger" means "wider arc from too little rotation". What is not established: why
the tracker slides there (no texture, specular highlights, the 512 px input) - no image
evidence was examined - and why under-reported flow shortens rotation but not
translation in the all-points run (in the plane-only run both shrink).

## 6b. Is the ICP gain real?

**Conclusion: real as a number, no leakage, but not because ICP makes each pose more
accurate; on cap02 the gain is partly two errors cancelling, and the cap04 loss is a real
loss.**

- No leakage: `dtp/icp.py` takes depth, intrinsics, confidence, the solved trajectory and
  timestamps; no reference appears in the module. The gain shows against Pi3X, VGGT and
  ARKit alike.
- The gain comes from the translations. Re-chaining with ICP's rotations and the default
  translations, and the reverse:

  | segment | floor Pi3X-ARKit | default | + ICP | R from ICP, t default | R default, t from ICP | ATE VGGT default -> ICP | ARKit SE3 default -> ICP |
  |---|---:|---:|---:|---:|---:|---|---|
  | cap01 easy | 2.81 | 4.39 | 3.03 | 4.33 | 3.19 | 7.15 -> 5.61 | 2.48 -> 1.61 |
  | cap01 medium | 0.88 | 3.31 | 1.90 | 3.49 | 2.10 | 3.38 -> 2.16 | 3.71 -> 2.13 |
  | cap01 hard | 2.13 | 3.86 | 3.79 | 3.73 | 3.68 | 42.03 -> 42.15 | 8.65 -> 3.87 |
  | cap02 | 0.42 | 5.60 | 2.56 | 5.32 | 2.59 | 5.51 -> 2.65 | 7.26 -> 3.43 |
  | cap03 | 0.28 | 4.43 | 3.01 | 4.05 | 3.57 | 4.40 -> 3.01 | 5.40 -> 3.09 |
  | cap04 | 0.59 | 1.67 | 2.16 | 1.68 | 2.19 | 1.68 -> 2.18 | 1.69 -> 2.91 |

  (ATE vs Pi3X, Sim3, cm, unless the header says otherwise.)
- Per pair ICP is not more accurate. Among accepted pairs, the relative pose is closer to
  ARKit's after ICP in only 20 / 44 / 36 / 16 / 35 / 21 % of pairs for translation and 15
  / 46 / 30 / 26 / 47 / 17 % for rotation (easy / medium / hard / cap02 / cap03 / cap04);
  median translation difference to ARKit 3.4 -> 5.7, 5.2 -> 5.7, 5.9 -> 7.3, 1.2 -> 2.6,
  1.3 -> 1.7, 1.3 -> 2.3 mm. ARKit's own per-pair noise is of that size, so this is not
  proof that ICP is worse per pair, but it rules out "each pose got better".
- What ICP changes is the amount of translation, and not always in the right direction:

  | segment | path over 1 s, ours / ARKit: default -> ICP | rotation ratio: default -> ICP | scale -> ARKit x scale back: default -> ICP | rotation error over 1 s vs ARKit (deg RMS) |
  |---|---|---|---|---|
  | cap01 easy | 0.987 -> 1.008 | 1.011 -> 0.992 | 1.000 -> 1.000 | 0.76 -> 0.84 |
  | cap01 medium | 1.018 -> 1.007 | 1.009 -> 0.999 | 0.998 -> 0.999 | 1.02 -> 0.65 |
  | cap01 hard | 0.931 -> 0.966 | 1.007 -> 0.977 | 0.999 -> 0.999 | 0.83 -> 0.71 |
  | cap02 | **1.010 -> 0.801** | 0.833 -> 0.846 | 0.807 -> 0.954 | 5.22 -> 4.67 |
  | cap03 | 0.983 -> 0.951 | 0.870 -> 0.893 | 0.926 -> 0.967 | 4.24 -> 3.55 |
  | cap04 | **0.979 -> 1.037** | 0.982 -> 0.979 | 0.996 -> 0.992 | 0.58 -> 1.15 |

  cap02: after ICP the translation is 20 % short while the rotation is still 15 % short.
  Too little rotation widens the arc, too little translation shrinks it, so the shape
  comes closer to the reference (product of scales 0.81 -> 0.95, ATE 5.60 -> 2.56 cm) and
  the Sim3 scale flips to 1.225. The lower ATE is real, but the trajectory now has two
  compensating errors instead of one; rotation RPE barely moves (2.87 -> 2.77 deg per
  step, 5.16 -> 4.64 deg per second, `icp.csv`).
  cap03: a modest genuine improvement (rotation ratio and rotation error both better,
  both hybrids gain) plus a smaller dose of the same shortening (0.983 -> 0.951).
  cap01 medium: genuine (path and rotation ratio both move to 1, rotation error falls,
  gain 1.41 cm against a 0.88 cm floor).
  cap01 easy: ATE gain 1.36 cm, below the 2.81 cm floor; both ratios were already within
  1.3 % of 1.
  cap01 hard: nothing against Pi3X (3.86 -> 3.79 cm); the ARKit SE3 gain (8.65 -> 3.87)
  is the path ratio moving from 0.931 to 0.966, half-way to ARKit. A gain on all three
  cap01 segments holds against ARKit SE3 only.
  cap04: ICP over-lengthens the path (0.979 -> 1.037) and doubles the 1 s rotation
  error. It loses against all three references: by 0.50 cm against Pi3X and VGGT, which
  is just below the 0.59 cm floor, and by 1.22 cm against ARKit SE3, which also counts
  the size. A floor-sized loss in shape and a clear loss in size.
- Guard: accepted 95.1 / 96.7 / 93.8 / 84.9 / 89.7 / 90.0 %; rejections are overlap drops
  (22 / 13 / 27 / 111 / 54 / 63), pose jumps only on cap02 (13) and cap03 (9), RMSE rises
  0 / 2 / 1 / 4 / 1 / 1. A rejected pair keeps the solved pose, so the guard cannot
  itself move the scale.
- Not established: why point-to-plane ICP shortens the translation on cap02 (a table top
  leaves in-plane sliding weakly constrained is the obvious candidate; it was not
  tested).

## 6c. Trackers

- Correctness: `tracks_tapir.npz` and `tracks_locotrack.npz` have the same number of
  points, the same `query_frame` and the same pixel at the query frame (maximum
  difference 0.000 px) and the same `frame_idx` as `tracks.npz`, on all six segments.
  `exp_trackers.py` changes only the `tracks` entry of the config. Five tracker rows were
  re-run and re-scored (section 4): identical. No tracker row has a failed pair.
- Against the noise floor (Pi3X vs ARKit Sim3 ATE, `metrics.csv` cross rows):

  | segment | CoTracker3 | TAPIR | difference | floor | exceeds floor |
  |---|---:|---:|---:|---:|---|
  | cap01 easy | 4.39 | 3.61 | -0.78 | 2.81 | no |
  | cap01 medium | 3.31 | 3.28 | -0.03 | 0.88 | no |
  | cap01 hard | 3.86 | 3.09 | -0.78 | 2.13 | no |
  | cap02 | 5.60 | 5.59 | -0.01 | 0.42 | no |
  | cap03 | 4.43 | 4.57 | +0.14 | 0.28 | no |
  | cap04 | 1.67 | 1.40 | -0.26 | 0.59 | no |

  No TAPIR-vs-CoTracker3 difference in Pi3X ATE exceeds the floor on any segment, so the
  5 / 1 count in `optional.md` is a count of sub-floor differences. Against ARKit SE3
  (no floor applies; it also counts size) TAPIR is better on easy (2.48 -> 1.34) and hard
  (8.65 -> 4.51) and worse on cap02 (7.26 -> 9.44) and cap03 (5.40 -> 5.91). The only
  tracker difference above the floor is LocoTrack being worse on cap02 (+2.60 cm, floor
  0.42) and cap03 (+0.70 cm, floor 0.28).
- The comparison is confounded by the input resolution (384x512 for CoTracker3, 256x256 for the other two) and, for these two trackers, by online against offline mode.
- All three trackers show the tabletop rotation problem (scale -> ARKit 0.692 / 0.586 /
  0.515 on cap02), so it is not specific to CoTracker3.

## 6d. Failed pairs replaced by a constant-velocity prediction

- Default trajectories (`traj_default.npz`, all six): 0 failed pairs, `fallback` is None
  on every pair; smallest inlier count of any pair 211 / 107 / 73 / 113 / 208 / 228.
  `icp_pairs.csv`: `solver_failed` is False on all rows. **No headline number, no
  evaluation number, no ICP / tracker / PromptDA number depends on a fallback.**
- Rows that do contain fallbacks (all listed):
  `design/points.csv` and `design/solvers.csv`: all tracked points with RANSAC + re-fit:
  cap01 medium 2, cap01 hard 1, cap03 1, cap04 5; default without visibility: cap01
  medium 4, cap04 5. `design/chaining.csv`: cap03 keyframe_10, 1.
  `optional/depth.csv`: cap01 medium vda_raw 3, vda_clip 2; cap01 hard vda_raw 4,
  vda_clip 3, vda_frame 1, vda_frame_affine 4; cap02 vda_raw 6; cap03 vda_frame_affine 1;
  cap04 vda_raw 1, vda_frame_affine 2.
- Sensitivity (fallback replaced by "hold the previous pose"; ATE Pi3X / ARKit SE3, cm):
  cap04 all-tracked 10.06 / 10.22 -> 10.33 / 10.48; cap01 medium without visibility 6.95
  / 12.26 -> 7.09 / 12.45; cap01 medium all-tracked unchanged (6.44 / 12.92); cap03
  keyframe_10 4.55 / 5.23 -> 4.48 / 5.07. At most 0.27 cm. The only comparison this can
  touch is cap03 keyframe 10 vs keyframe 5 (4.55 vs 4.43 cm; with "hold" 4.48), which the
  note already calls level. Every other row with fallbacks loses to the default by 3 cm
  or more.
- The reason for every one of these failures is the re-fit loop hitting its 20-round
  limit ("RANSAC inlier re-fit did not converge"), see section 5.

## 7. Tests and the check against an earlier implementation

- `python -m pytest -q`: 139 passed in 8.6 s at the time of the check (the suite now has
  161 tests, which pass).
- The comparison of the default pipeline with an earlier implementation of the same
  baseline on cap01 (`notes/core.md`) was re-run: all six rows reproduce (largest
  translation difference 1.9e-11 mm, rotation 5.9e-13 deg; SE3 ATE against ARKit equal to
  six decimals: 2.476198 / 4.925893 / 3.707270 / 2.756282 / 8.647740 / 13.431879 cm for
  easy / medium / hard, keyframe / consecutive; pair counts equal). That comparison needs
  the earlier implementation's output and is not part of the repository.

## Not verified in the first pass

- The half-pixel convention of the intrinsics scaling and a focal / timing error below
  about 2 % (section 3).
- `core.md` / `data_and_cache.md`: "1287 of the 1500 first-frame queries" and the
  `select_points` spot check against the earlier selection code; timings.
- `design_questions.md`: "the drift curves separate ... earliest on hard, after about
  4 s" (`chaining_drift_curves.csv` not analysed); drift columns were checked against the
  CSVs but not recomputed independently.
- The VDA scale-aligned variants (`vda_clip`, `vda_frame`, `vda_frame_affine`) were not
  re-run (only `vda_raw`); `depth_accuracy.csv` was read, not recomputed.
- `results/_pooled/optional/*.md` beyond the numbers quoted in the notes.
- Per-pair correlation tables and the "worst one-second stretches" paragraphs were
  compared with the CSVs for cap01 only in part (correlations yes, windows no).
- Figures and videos were not opened.
- Why the tracker slides on the table, and why ICP shortens the translation on cap02
  (6a, 6b): mechanisms not tested.

## Later additions: second verification pass

A second independent verification pass, with the same aim (to find errors, not to
confirm them), checked three things added after the first pass: the offline CoTracker3
tracks, Video Depth Anything Large, and the cap04 run tracked from scratch, and
cross-checked report sections 8 and 9 and Appendix C against their source files. Nothing
was modified by it. Its metric code is that of the first pass (its own odometry CSV
reader, Umeyama, ATE and RPE, and the units rule applied independently; no `dtp`
imports); the trajectories were produced by the pipeline itself (`dtp.pipeline.load_segment`
+ `run_on_data`, default config, only the tracks or depth changed, exactly as
`scripts/exp_trackers.py` / `scripts/exp_depth.py` do) and scored independently. The
ad-hoc analysis scripts are not part of the repository. **No reference is ground truth.**

### Summary of the second pass


- **No numerical discrepancy** in any published cell that was re-run: 25 tracker rows
  (all 6 segments x online, offline, BootsTAPIR, LocoTrack, plus the from-scratch row)
  and 14 VDA-Large rows. In each row it compared ATE vs Pi3X, ATE vs VGGT, ATE vs ARKit
  (SE3 and Sim3), RPE per step and over 1 s (cm and deg), the scale onto ARKit and the
  failed pairs. The largest difference was 3.0e-12 cm and 1e-12 deg; nothing exceeded the
  0.01 cm / 0.001 deg tolerance. The noise floors (6), every bold/non-bold floor marking
  and every lower/higher/within count (6 tracker pairs, 4 depth pairs) match.
- **Tie rule.** `dtp/experiments.py::wins_losses` rounds both values to 2 decimals and
  compares them (for the degree columns too); the generated tables now state exactly this
  rule ("ties are decided after rounding both values to two decimals, also for degree
  columns, which are printed with three"). With a tolerance
  rule of 0.01 instead, three W/L/T cells of `results/_pooled/optional/trackers.md` would
  read differently:
  - `cotracker3_offline` vs `cotracker3`, RPE cm: 1/4/1 instead of 2/4/0 (cap04 differs by -0.0068).
  - `locotrack` vs `cotracker3`, RPE deg: 1/4/1 instead of 1/5/0 (cap04, +0.0080).
  - `locotrack` vs `cotracker3_offline`, RPE deg: 3/2/1 instead of 3/3/0.

  With the implemented rule, all cells match.
- **A.4 conclusion.** On cap02 and cap03 the offline tracks have a real defect: points on
  the table plane lag the scene motion strongly. This is not a coordinate-convention
  artefact of the 384x512 -> 1920x1440 mapping. Whether the cause is the model's offline
  mode itself or the way this run was made (forward-only tracking from late query frames,
  fp16, query batches, support grid) is **not** established. Details are in A.4.
- Tests: all passed at the time of the check (154 then; the suite now has 161).

### A. CoTracker3 offline tracks

**A.1 Inputs**. On all six segments `query_frame`, `frame_idx` and shapes are
identical to `tracks.npz`, and `frame_idx` = the segment range. The pixel at the query frame
differs by at most 0.000 px (exactly equal, which suggests the query pixel was written back
at the query frame). `uv` and `conf` are finite. `conf` lies in [0, 1]. No observation is
visible before its query frame, and every point is visible at its query frame.

| segment | visible share, online / offline | share of post-query uv outside the image, online / offline |
|---|---|---|
| cap01 easy | 0.270 / 0.203 | 0.084 / 0.287 |
| cap01 medium | 0.197 / 0.204 | 0.142 / 0.629 |
| cap01 hard | 0.261 / 0.202 | 0.049 / 0.028 |
| cap02 | 0.354 / 0.458 | 0.027 / 0.051 |
| cap03 | 0.230 / 0.295 | 0.044 / 0.117 |
| cap04 | 0.281 / 0.282 | 0.085 / 0.166 |

The SHA-256 of all six files matches `notes/provenance/PROVENANCE_colab.json`. `meta` records:
offline (whole clip, forward from the query frame), model_hw [384, 512], query_batch 120,
vis rule `vis*conf>0.6`, same queries, half_precision true. The query_batch of 120 in
`meta` is the cap02 value. The report JSON gives 500 / 250 / 120 per clip, so `meta` was
not updated per segment, or it was written from the last batch size.

**A.2 Pose metrics** (published in `results/<capture>/optional/trackers.csv`, identical
row for row to `results/_pooled/optional/trackers.csv`, 25 rows).

| segment | ATE Pi3X | ATE VGGT | ARKit SE3 | ARKit Sim3 | RPE step cm / deg | scale -> ARKit | failed |
|---|---:|---:|---:|---:|---|---:|---:|
| cap01 easy | 4.037 | 7.013 | 1.558 | 1.552 | 1.684 / 0.308 | 0.9988 | 0 |
| cap01 medium | 3.051 | 3.276 | 3.568 | 3.285 | 1.278 / 0.394 | 1.0189 | 0 |
| cap01 hard | 3.494 | 41.839 | 9.041 | 3.058 | 2.786 / 0.724 | 1.0837 | 0 |
| cap02 | 10.732 | 10.734 | 12.002 | 10.636 | 1.789 / 6.753 | 0.5201 | 0 |
| cap03 | 9.732 | 9.699 | 10.682 | 9.642 | 1.414 / 4.097 | 0.7323 | 0 |
| cap04 | 1.380 | 1.469 | 1.755 | 1.519 | 0.381 / 0.463 | 1.0365 | 0 |

All values are in cm, with the units rule applied. Every published cell, including
RPE over 1 s, agrees to at most 3e-12. The online, BootsTAPIR and LocoTrack rows were
re-run as well and also agree. Pooled means and medians recomputed from the independent scores agree
(offline: 5.40 / 3.77, 6.43 / 6.30, 1.56 / 1.55, 2.12 / 0.59).

**A.3 Floor**: Pi3X aligned Sim3 onto ARKit at the Pi3X frames gives
2.8121 / 0.8803 / 2.1331 / 0.4214 / 0.2759 / 0.5890 cm, equal to `floor_ate_cm` in
`results/_pooled/evaluation.csv`. The reverse direction (ARKit onto Pi3X, x metric scale)
gives values within 0.0008 cm. All six floor rows of the pooled trackers markdown match
character for character, counts included. Borderline
cases: tapir - cotracker3 on cap02 is -0.0129 cm, which only narrowly avoids being a tie.

**A.4 Is "offline is ~5 cm worse on cap02 / cap03" an artefact?**

(i) *Coordinate convention*. This compares offline and online positions of the same
points, visible in both, at 1 / 5 / 30 frames after the query frame.
- The median difference is 1.0-1.4 px at 1 frame, 1.6-2.7 px at 5 frames and 2.2-3.7 px at
  30 frames, on every segment. The 95th percentiles at 5 frames are 7.6-18 px on cap01
  and cap04 and 44-55 px on cap02 and cap03.
- A regression d = a + b*x + c*y (x, y normalised to [-1, 1] about the image centre) on
  |d| < 5 px at 1 frame was fitted. Constant terms: |a_u| <= 0.68 px, |a_v| <= 0.56 px. Slopes:
  |b|, |c| <= 0.56 px at the image edge. The signs are inconsistent across segments, and
  the terms do not grow from 1 to 30 frames.
- The two convention errors would leave clear signatures. A `u*s` versus `(u+0.5)*s-0.5`
  mix-up gives a constant 1.375 px shift in both axes. A scale error of the 1919/511 kind
  gives about 1.9 px at the edge, growing linearly.
- Neither appears, and neither could give the effect seen: the median 5-frame displacement
  ratio offline / online is 0.996 / 0.990 / 0.988 / **0.894** / 0.985 / 1.001.

(ii) *Visibility and inliers*. On cap02 and cap03 the offline run flags more
points visible:
- Visible points per frame: 1319 vs 1004 (cap02), 795 vs 534 (cap03).
- Usable points per frame: 1220 vs 884 and 736 vs 496.
- Inlier ratio: 0.9949 vs 0.9951 and 0.9915 vs 0.9908, essentially the same.
- No failed pairs.

The pairs are therefore not starved of points. The extra visible points are mostly plane
points: the plane share of the used points is 0.67 vs 0.60 (cap02) and 0.69 vs 0.57
(cap03).

(iii) *Rotation, and the plane points.*
- Rotation over 1 s is 0.400 of ARKit's (online 0.833) on cap02 and 0.593 (online 0.870)
  on cap03. Against Pi3X the same ratios are 0.457 / 0.608. Path over 1 s is 0.585 / 0.692
  (online 1.010 / 0.983). The median rotation error over 1 s is 6.99 / 8.60 deg (online
  1.17 / 2.75).
- The flow-slope test of `verification.md` 6a, re-implemented (observed / predicted image
  motion, LiDAR + ARKit, gap 5, dominant plane at 6 mm), gives:

| segment | plane slope, online -> offline | off-plane slope, online -> offline | plane points with slope < 0.8, online -> offline |
|---|---|---|---|
| cap02 | 0.879 -> **0.548** | 0.929 -> 0.876 | 0.39 -> 0.66 |
| cap03 | 0.939 -> **0.356** | 1.004 -> 1.006 | 0.29 -> 0.69 |
| cap04 | 0.947 -> 0.943 | 0.997 -> 0.996 | 0.21 -> 0.29 |

  The online values reproduce `verification.md` (0.878 / 0.938 / 0.947) to within 0.001.
- The offline plane tracks are not stationary: fewer than 0.2 % moved less than 0.5 px
 . They move about a third to a half as much as the scene requires. The
  lag grows with track age: plane slope 0.88 / 0.56 / 0.11 / 0.24 on cap03 at 0-30 /
  30-120 / 120-400 / 400+ frames after the query frame. It is worse for reseeded queries
  than for frame-0 queries (0.28 vs 0.45 on cap03, 0.34 vs 0.68 on cap02).
- Re-chaining the offline lifted points:
  - cap03, off-plane only: ATE Pi3X 5.58 cm, scale onto ARKit 1.017, rotation ratio 0.970.
    Plane only: 12.30 cm, rotation ratio 0.23.
  - cap02, off-plane only: 7.45 cm. Plane only: 10.20 cm, rotation ratio 0.16.
  - So most of the degradation enters through the plane points. On cap03 the off-plane
    points still give 5.58 cm against 1.73 cm for online off-plane.

(iv) *Against the other references*: offline - online is +5.22 / +5.30 cm vs VGGT,
+4.75 / +5.28 cm vs ARKit SE3 and +5.26 / +5.33 cm vs ARKit Sim3 (cap02 / cap03). The
effect does not depend on the reference.

**Conclusion on A.4.**

What is established:
- The degradation is a real property of these track files.
- It is not caused by a pixel-convention or scale error in mapping 384x512 back to
  1920x1440, or by the import (hashes match, inputs identical).
- It is not caused by too few points or by failed pairs.
- It is a rotation under-estimate, driven by table-plane tracks that lag far more than
  online CoTracker3's. The lag grows with track age and is worst for queries that start
  late in the clip. It is the same mechanism as 6a, much stronger.

What is not established:
- Whether this is how offline CoTracker3 behaves on such scenes, or a consequence of how
  this run was made. Candidates: forward-only tracking from late query frames, fp16, the
  query batch sizes (120 on cap02, 250 on cap03 and cap04), and a 6x6 support grid per
  batch. cap03 and cap04 share batch size 250, so batch size alone does not explain it.
  The producing script is not part of the repository, so this cannot be tested here.
- The report and `notes/optional.md` state the finding with this bound.

### B. Video Depth Anything Large

**B.1**: on all six segments, `frame_idx` = the tracks' `frame_idx` = the Base
folder's. Depth is (N, 378, 504) float16, finite, with no zero pixels. `K.npy` is identical
to the Base folder's (max difference 0) and equals the odometry K scaled to 378x504 with
the pixel-centre rule (difference 0). `notes.json`:
"Metric-Video-Depth-Anything-Large (vitl)", `metric_video_depth_anything_vitl.pth`,
streaming, fp16.

**B.2** An independent implementation: PNG read, odometry K scaled to the LiDAR grid, LiDAR pixel
centres mapped into the prediction through the two K's, bilinear sampling (invalid if any
neighbour is 0), conf >= 2, 0 < z < 4.5 m, median-ratio scale per frame. It agrees with
`depth_accuracy.csv` to 4 decimals on every segment, including n:

| segment | raw ratio (pub) | per-frame ratio range | abs rel raw | abs rel clip | abs rel frame |
|---|---:|---|---:|---:|---:|
| cap01 easy | 1.2409 (1.2409) | 1.176-1.376 | 0.2615 | 0.0485 | 0.0396 |
| cap01 medium | 1.2943 (1.2943) | 1.103-1.443 | 0.2948 | 0.0655 | 0.0427 |
| cap01 hard | 1.2938 (1.2938) | 1.058-1.552 | 0.3230 | 0.0960 | 0.0763 |
| cap02 | 3.2985 (3.2985) | 2.502-4.009 | 2.0715 | 0.2407 | 0.2185 |
| cap03 | 2.6720 (2.6720) | 2.015-3.057 | 1.5275 | 0.1660 | 0.1463 |
| cap04 | 1.7630 (1.7630) | 1.466-2.079 | 0.6371 | 0.1906 | 0.1746 |

The `median_ratio_to_lidar` values in `notes/provenance/colab_extra_report.json` (D: 1.759 / 2.662 /
3.291 / 1.294 hard) differ from the CSV in the third decimal. They are the every-10th-frame
figures of `notes.json`; recomputed: 1.7593 / 2.6623 / 3.2909 / 1.2940. They are
consistent, just a different subsample.

**B.3** Large variants re-run through the pipeline as `exp_depth.py` does (package
`align_to_lidar` for clip and frame): raw and frame on all 6 segments, clip on cap01 medium
and cap02. All 14 rows agree with `depth.csv` to at most 3.9e-13, failed
pairs included (raw 0/0/1/1/0/3, frame 0/1/4/0/0/0).
- Floor markings and counts of the 4 depth pairs in `results/_pooled/optional/depth.md`
  match. The independent scores were used for the 14 re-run Large rows and the published CSV for the Base,
  PromptDA and LiDAR rows (Base was not re-run here; only `vda_raw` on cap01 hard was
  re-run earlier). Borderline: `vda_large_frame` - `vda_frame` on cap01 medium is -0.921
  against a floor of 0.880.

**B.4** Stated readings:
- "LiDAR beats every Large variant on 6 of 6 in ATE vs Pi3X, ATE vs ARKit SE3 and both
  RPE columns": **true**. Each of these is 0/6/0 for every Large variant. Not claimed, and
  not true for ARKit Sim3: `vda_large_frame` wins on cap01 medium (3.52 vs 3.67).
- "Raw Large is better than raw Base on 5 of 6 (4 above the floor)": **true** (5/1/0; floor
  4 / 0 / 2).
- "Level once scaled to LiDAR": **true for ATE only**. Per frame it is 3/3/0 in ATE vs Pi3X
  and ARKit SE3, floor 2 / 2 / 2. In RPE per step Large wins 5/1/0 (cm) and 4/1/1 (deg).
  The report and `notes/optional.md` state both.

### C. From-scratch tracking (cap04)

- Points: 2947 vs 2923 (`uv` shapes). Both files have 1500 queries at frame 0 and 21
  distinct query frames.
- Shared first-frame queries, matching each from-scratch frame-0 query to the nearest
  cached frame-0 query (queries are integer pixels in both files):

| tolerance | shared queries |
|---|---:|
| 0 to 0.5 px | **1063** |
| 1 px | 1138 |
| 2 px | 1171 |
| 4 px | 1226 |
| 8 px | 1291 |

  So 1063 is the exact-match count, and it is stable for any tolerance below 1 px.
- Trajectory (independent metrics): ATE Pi3X 1.782 cm against 1.667 cm cached (difference 0.115,
  floor 0.589). ARKit SE3 1.804, Sim3 1.755. RPE 0.390 cm / 0.465 deg. Scale 0.9836. No
  failed pairs. All agree with the CSV to 2.6e-12.
- Note: the file is listed as *rejected* in `PROVENANCE_colab.json` (shape check) and has
  no recorded hash. Its SHA-256 now is
  `e5e72061f3bdd1e95ff2321d3dbcfabc2e52fbb3c982b03a9a1bfaa21a597572` (now recorded in
  `notes/provenance/tracks_fromscratch_sha256.json`); it was copied by hand.

### D. Report cross-check

This historical check covered sections 8.1-8.3, section 9 and Appendix C of the separate
course report, along with the source records for those claims.

Every number on the three additions matches its source:
- Tables 8 and 9, and C1 and C2: every ATE, RPE, SE3, scale, failed-pair, ratio,
  ratio-range and abs-rel cell, every mean and every W/L/T.
- The floor row and the difference rows.
- "12 and 19 times the floor" (12.2, 19.2).
- 150 s, 3,796 MiB, 1.78 / 1.67, 2947 / 2923, 1063.
- Base 1.27-1.34 / 1.7 / 3.2 / 5.9; Large 1.24-1.29 / 1.8 / 2.7 / 3.3.
- 4-22 % (Base 5-20 %).

Section 8.3 and Table C3 equal the ICP numbers of `verification.md` 6b. **No number
mismatch found.**

Wording issues:
- "Level once scaled to LiDAR" holds for ATE only (B.4); the report and notes now say
  so.
- The tie-rule wording (Summary); now fixed in the generated tables.

GPU memory table (C4 and section 9) against `notes/provenance/colab_extra_report.json`,
`PROVENANCE_colab.json` and the tracks' `meta`:
- Every figure matches: 4.49-6.39 GB MPS; 3,796 / 27,884 / 4,266 / 6,791 MiB;
  16.71 / 27.43 / 23.39 and 17.48 / 28.46 / 23.94 GB; 26.23-28.52 allocated and
  36.22-41.84 reserved; 11.20 / 17.42 / 25.85 GB.
- Units are internally consistent if the JSON's `*_gb` are decimal GB (1e9 bytes), and
  only then:
  - The cap02 offline reserve of 41.84 would be impossible as GiB on a 40 GiB A100.
  - The device-wide 27,884 MiB (= 29.2 GB) exceeds the reserved 28.46 GB as it must; as
    GiB it would be 27.2, below the reserve.
  - The 24 GB cap was `24e9` bytes.
- `notes/colab.md` and Table C4 of the report now state the units: GB = 10^9 bytes for
  PyTorch-reported figures, MiB = 2^20 bytes for nvidia-smi figures.
- MiB is used only for nvidia-smi figures, consistently.
- The MPS `mps_peak_gb` unit cannot be checked: the producing code is an earlier
  implementation of the tracking step that is not part of the repository.

### E. Tests

`python -m pytest -q`: 154 passed in 16.18 s at the time of the check (the suite now has 161 tests, which pass).

### Not verified in the second pass

- The Base VDA, PromptDA and LiDAR depth rows were not re-run. They enter only the floor
  and W/L/T checks, taken from the CSV.
- `vda_large_clip` was re-run on two segments only.
- The median inlier residual (mm) and the track-length statistics of the trackers tables.
- Why the offline tracks lag on the plane. The producing Colab script is not part of the
  repository, and no image evidence was examined.
- The MPS memory unit.
- Figures were not opened.

## Depth rows and figures: third verification pass

A third independent verification pass closed the two gaps left by the first two: the
PromptDA and VDA Base depth rows had not been recomputed, and the report figures had not
been opened. Nothing was modified by it. Its metric code is that of the first pass
(numpy / scipy / OpenCV only: its own odometry reader, Umeyama, ATE, RPE), extended by an
independent depth-accuracy implementation; the ad-hoc analysis scripts are not part of
the repository. Every number below comes from a command run in this pass.

### Summary of the third pass


- **Discrepancies in the results: none.** The pass recomputed 270 depth-accuracy cells, 630 pose cells
  (42 runs: 7 variants x 6 segments), the per-clip / per-frame / affine scale factors on 6 segments,
  944 cells of the pooled depth table and report Tables 8 / C1, and 15 534 values drawn in 10 figures.
  All agree within the tolerances (4 decimals; 0.01 cm / 0.001 deg; integers exactly).
- **The published PNGs are pixel-identical** to the ones the instrumented copy of
  the original figure generator wrote (0 differing pixels in all 13), so the dumped arrays are what the
  published files show.
- **Findings on wording and presentation (not errors in numbers; all six were addressed
  in the report and the notes):**
  1. Figures 5, 6 and 7 are never cited in the report body (only their captions exist); Figure A3
     is cited only from the caption of Figure 6.
  2. `notes/optional.md`: "no gain on any tabletop clip with either PromptDA variant" holds for
     ATE vs Pi3X, ATE vs ARKit Sim3 and RPE, but not literally for ATE vs ARKit SE3: `promptda`
     on cap03 is 5.35 cm against LiDAR's 5.40 cm (a 0.05 cm "win").
  3. The tie rule rounds to 2 decimals for every column, including RPE in degrees, which the tables
     print with 3 decimals. So `promptda+lidarconf` RPE-deg is printed 0/5/1 although the table shows
     0.469 against 0.470 on cap01 medium (a tie after rounding to 0.47). The rule is kept and now stated
     precisely in every generated table; a reader comparing the 3-decimal numbers would
     count 1/5/0.
  4. Borderline floor call: `promptda+lidarconf` minus `lidar` on cap03 is +0.249 cm against a
     floor of 0.276 cm (margin 0.027 cm), marked "no". Correct, but close.
  5. Figure 4 caption names only the orange estimated trajectory; the violet line in panels (a)
     and (b) is the Pi3X pseudo-GT (`dtp/viz.py` COLORS) and is not explained.
  6. `vda_frame_affine` on the tabletop clips fits large negative shifts (median shift -25.4 / -99.5 /
     -81.4 cm on cap02 / cap03 / cap04, with scales 0.34 / 1.36 / 1.51); 75 371 / 191 851 / 20 226
     LiDAR samples are lost because the shift pushes model depth to <= 0. The numbers are correctly
     computed; the variant is a poor fit at 0.25-0.5 m (now stated in `notes/optional.md`).

### Part 1. Depth-source rows

##### 1.1 Inputs

Independent code (no `dtp` import): the first pass's metric library (numpy / scipy / OpenCV
only; its own odometry reader, Umeyama, ATE, RPE) plus an independent depth-accuracy
implementation.

For `depth_promptda` and `depth_vda` on all 6 segments:
- `frame_idx.npy` equals the tracks' `frame_idx` and the segment range (True on 12/12).
- Depth (N, 378, 504) float16, N = 450 / 450 / 450 / 846 / 624 / 640; all finite; zero fraction
  0.000000 everywhere.
- `K.npy` equals the odometry K scaled from 1920x1440 (read from the video) to 504x378 with
  c' = (c + 0.5) s - 0.5: max difference 0.00e+00 on 12/12.
- `notes.json`: "depth-anything/prompt-depth-anything-vitl" and
  "Metric-Video-Depth-Anything-Base (vitb)" on every segment.
- Ranges: PromptDA 0.139-19.6 m; VDA Base 0.323-153.6 m (cap02 max 153.6 m).

#### 1.2 Depth accuracy

Independent implementation from the docstrings: LiDAR PNG / 1000, conf >= 2, 0 < z < 4.5 m (capture
configs), LiDAR pixel centres mapped through the two K's, bilinear sampling invalid if any neighbour
<= 0, prediction > 1e-3; clip scale = median(LiDAR / pred) over the clip; per-frame scale = same per
frame (clip scale if < 100 pixels); affine = an independent IRLS line fit (Huber width 1.5 x 1.4826 x median
residual, 10 rounds), resampled on the shifted map so that pixels pushed <= 0 are invalid.

Result: **30 rows (promptda, vda_raw, vda_clip, vda_frame, vda_frame_affine x 6 segments) x 9
columns (n, abs_rel, delta_105, delta_125, bias_cm, ratio, rmse_cm, ratio_frame_min, ratio_frame_max)
= 270 cells, all equal to `depth_accuracy.csv` at 4 decimals**; largest absolute difference 6.8e-6
(n exact, including the affine rows whose n drops by the lost samples).

#### 1.3 Pose rows

Every variant was built exactly as `scripts/exp_depth.py` (`load_segment` with the
`depth_promptda` / `lidar_confidence_with_model_depth` overrides; `align_to_lidar` for the aligned VDA
variants; `run_on_data(data)` with the default config). Trajectories were scored with the independent metric code only.
One process at a time; all 7 variants on all 6 segments.

- **Anchor:** `lidar` matches the published row on all 6 segments to 7e-15 cm.
- **42 rows x 15 columns = 630 cells** (ATE vs Pi3X; RPE step and 1 s, cm and deg; ATE vs VGGT,
  MapAnything-K, MapAnything-KD; ATE vs ARKit SE3 and Sim3; scale vs ARKit; failed pairs; median
  inliers; median points per frame; kept %): **0 over tolerance**. Max absolute differences: ATE
  7.1e-15 cm, RPE 4.0e-14 cm / 3.0e-12 deg, scale 1.1e-15, counts 0. (Inliers, points per frame and
  kept % come from the package run itself; they show the run reproduces, not an independent
  computation.)
- **Alignment helpers vs an independent robust-median implementation, all 6 segments:**
  clip scale identical to 6 decimals (e.g. 0.743893 hard, 0.169545 cap02); per-frame scales max
  relative difference 5.8e-8, 0 fallback frames in both; affine scale max difference 1.05e-7, shift
  max difference 1.2e-5 cm. `scale_median / min / max` and `shift_median_cm` in `depth.csv` equal the
  helper output at 4 decimals on all 6 segments.

#### 1.4 Pooled table

Recomputed from the independent scores (Base / PromptDA / LiDAR from this pass; Large from the
second pass; `vda_large_clip` on cap01 easy,
cap01 hard, cap03, cap04 taken from the CSV because it was never re-run):
- summary table (n, mean, median, W/L/T for 4 measures, 10 variants): 160 cells, all equal;
- the 7 matrices (ATE Pi3X, ATE ARKit SE3 / Sim3, RPE cm / deg, scale, failed pairs, with means and
  W/L/T): 540 cells, all equal;
- "Differences against the reference noise floor" rows and the counts table: 52 cells, all equal
  (floors recomputed: Pi3X Sim3-aligned onto ARKit, 2.812 / 0.880 / 2.133 / 0.421 / 0.276 / 0.589 cm);
- report Table 8 and Table C1 pose rows: 232 cells, all equal; C1 depth-ratio rows equal the
  independent values (PromptDA 1.012 / 1.007 / 1.009 / 0.977 / 0.986 / 0.991; VDA Base 1.27 / 1.32 /
  1.34 / 5.90 / 3.19 / 1.70, ranges 1.17-1.43 / 1.09-1.70 / 1.15-1.65 / 3.58-8.44 / 2.20-3.91 /
  1.43-2.15; `vda_frame` abs rel 0.058 / 0.049 (0.04945) / 0.099 / 0.172 / 0.153 / 0.198).

#### 1.5 Stated readings

| statement (where) | verdict | evidence (independent numbers) |
|---|---|---|
| PromptDA with the same point selection is worse than LiDAR on 6 of 6 (report 8.1, optional.md) | true | ATE Pi3X diff +0.26 / +0.27 / +1.13 / +0.77 / +0.25 / +0.68 cm; ARKit Sim3 also 6/6 worse |
| mean 4.44 against 3.88 cm (report 8.1) | true | 4.437 / 3.877 |
| no pose gain on any tabletop clip with either PromptDA variant (optional.md) | true for ATE Pi3X, ARKit Sim3, RPE; not for ARKit SE3 (the note now says so) | `promptda` cap03 SE3 5.35 vs 5.40 |
| `promptda` 1/5 vs Pi3X, win on cap01 medium; ARKit SE3 4/2 (optional.md) | true | medium -0.34 cm; SE3 wins easy, medium, hard, cap03 |
| promptda+lidarconf RPE 1/5 (cm), 0/5/1 (deg) | true under the 2-decimal tie rule | medium 0.469 vs 0.470 is the tie |
| PromptDA reads 0.4 to 0.6 cm closer on the tabletop; ratio 0.977 / 0.986 / 0.991; 83.9 / 92.7 / 93.8 % within 5 % | true | bias -0.57 / -0.42 / -0.56 cm; delta_105 0.839 / 0.927 / 0.938 |
| cap01: PromptDA abs rel 0.015-0.021, 94-98 % within 5 %, about 1 cm farther | true | 0.0153-0.0214; 0.940-0.976; bias 0.94-1.38 cm |
| cap01: promptda+lidarconf +14 % on average, differences 0.3 to 1.1 cm; promptda keeps 27 / 29 / 18 % more points | true | +5.9 / +8.2 / +29.3 % (mean 14.5); 0.26-1.13 cm; 790/620.5, 404/312, 681/576 |
| raw VDA reads 1.7x / 3.2x / 5.9x farther on cap04 / cap03 / cap02 and about 1.3x (27-34 %) on cap01 | true | 1.704 / 3.186 / 5.898; 1.270 / 1.321 / 1.344 |
| ratio moves by more than a factor of two within cap02 | true | 8.44 / 3.58 = 2.36 |
| raw VDA Sim3 scale onto ARKit 0.52 / 0.38 / 0.10 | true | 0.515 / 0.377 / 0.099 |
| LiDAR better than every VDA (Base) variant on RPE on 6 of 6 | true | strictly lower on RPE step and 1 s, cm and deg, on all 6 for all 4 variants |
| ... and on ATE on 5 of 6 | true | only exception cap01 easy: `vda_raw` 4.25, `vda_clip` 4.08 vs 4.39 |
| per-frame scaling within 0.3 / 0.8 cm of LiDAR on cap02 / cap03, 2.2 cm on cap04; RPE 1.7 to 3.8 times LiDAR's | true (tabletop) | +0.31 / +0.82 / +2.22 cm; RPE ratio 1.67 / 2.12 / 3.83 (cap01: 1.59 / 2.12 / 4.18) |
| after the per-frame fit VDA differs from LiDAR by 15-20 % on tabletop, 5-10 % on cap01; report: Base 5 to 20 % | true | 0.172 / 0.153 / 0.198; 0.058 / 0.049 / 0.099 |
| cap01: `vda_raw` 3.4 and 4.1 times worse on medium and hard; about twice the RPE on easy; per-frame within about 1.2 cm on easy and medium; hard 19-21 cm; 10 % disagreement after fit on hard | true | 3.37 / 4.15; 1.90; +0.43 / +1.21; 19.19 / 21.37; 0.099 |
| `vda_clip` as bad as `vda_raw` after Sim3 on medium and hard | true (approximately) | 10.29 vs 11.16; 16.28 vs 16.01 |
| failed pairs `vda_raw` 0 / 3 / 4 / 6 / 0 / 1 | true | independent runs |
| Raw Large better than raw Base, mean 7.63 vs 8.66, 5/1/0; per frame level 3/3/0 (report 8.1) | true | from the pooled recomputation (Large rows: second pass's scores) |

### Part 2. Report figures

#### Method

An instrumented copy of the original figure generator wrote its figures to a separate folder
and, before saving, walked every axes of the finished figure and writes bar heights / centres / colours / hatches, line data, error-bar
segments, texts, tick labels, axis labels, limits and legend entries to JSON. An independent script
computed the values: the per-capture CSVs (the figures read the pooled CSVs, so a
pooling error would also show), independent ATE / floor / path length / alignments, an independent parser of
the `notes/verification.md` tables, and a comparison of the two.

The 13 regenerated PNGs are pixel-identical to `results/figures/*.png`.

#### Per-figure checklist

| figure | source (verified selection) | values compared | mismatches | visual / caption check |
|---|---|---:|---:|---|
| 1 pipeline | text only | - | - | every stated setting matches `configs/default.json`, `dtp/solvers.py` (3-point samples, 256, 3 cm, re-fit) and the tracks' `meta` (online, 512 px, Shi-Tomasi grid, re-seed every 30); chaining formula matches `dtp/chaining.py` |
| 2 trajectories | `traj_default.npz`, refs; text from `evaluation.csv` | 14 500 (ARKit, Pi3X, ours x/y per segment; start; header numbers) | 0 (max 1e-6 m) | own SE3 / Sim3 alignment and own PCA give the same curves; headers equal own ATE 4.39 ... 1.67, SE3 2.48 ... 1.69, scale 1.012 ... 0.985; legend matches; "wider arc on cap02 / cap03" visible |
| 3 headline | `evaluation.csv` `pgt_ate_cm`, `floor_ate_cm`, `arkit_path_length_m` | 30 | 0 | bars = own ATE; floor lines = own floors; labels "x floor" 1.6 / 3.8 / 1.8 / 13.3 / 16.1 / 2.8; panel (b) = cm / m = %; "floors differ by a factor of ten": 2.81 / 0.28 = 10.2. The cap02 label nearly touches the legend, not overlapping |
| 4 demo | `results/<cap>/demo/still_full_*.png`, crops | - | - | images only; orange = estimate (viz COLORS); violet = pseudo-GT, not named in the caption |
| 5 points | `design/points.csv`, `pi3x_k__ate_sim3_cm`, 7 sets x 2 solvers | 210 | 0 | x offsets keep segment pairing; means 9.8 / 3.8 / 3.9 / 3.9 / 4.0 / 10.0 / 3.8 and 41.2 / 8.5 / 4.3 / 4.3 / 4.0 / 29.3 / 7.5; all values inside the 1-130 log range (1.38-88.1); not cited in the body |
| 6 chaining | `design/chaining.csv` `pi3x_k__drift_pct`, `pi3x_k__drift_final_deg` | 60 | 0 | labels equal data; "65 and 50 degrees against 6 to 8" true; not cited in the body |
| 7 swap tests | `failure_analysis/swap_tests.csv` `pgt_ate_cm` | 54 | 0 | 24 value labels equal; floors at the right heights; not cited in the body |
| 8 close range | `notes/verification.md` tables (shape, flow, plane) + floors | 50 | 0 | labels 0.83 / 0.87 and 60 / 57 / 47 %; see 2.5 |
| 9 trackers / ICP | `optional/trackers.csv`, `optional/icp.csv` `ate_pgt_cm`; panel (c) verification.md `icp_ratio` | 54 | 0 | legends match; 0.80 on cap02 (c) as stated in 8.3 |
| A1 captures | raw PNG depth / confidence | 12 (frames, colour-bar ranges) | 0 | middle frames 2475 / 1800 / 3600 / 423 / 312 / 320; ranges equal own 1st / 99th percentiles of conf-2 depth; yellow = near matches the label |
| A2 solvers | `design/solvers.csv` | 54 (36 heights, 18 labels) | 0 | log panel range 4-130 holds 6.4-88.1 |
| A3 drift curves | `design/chaining_drift_curves.csv`, reference `pi3x_k` | 420 | 0 | "segment where keyframes help most (cap01 hard)": largest cut, 15.41 -> 6.14 % |
| C1 depth | `optional/depth.csv` `ate_pgt_cm`; `depth_accuracy.csv` ratio / min / max | 102 | 0 | bars also equal the independently recomputed ATEs (lidar, promptda+lidarconf, vda_raw from this pass; Large raw / frame from the second pass) within 0.005 cm; error bars = per-frame range; legend and hatches match |

One reported mismatch (fig07 labels) was the comparison's filter picking up the two group
labels "cap01: room" / "tabletop"; the 24 value labels are equal.

#### 2.4 Numbering and references

All 13 files are referenced exactly once as images and every image path resolves. Numbering
follows the order of appearance (1-9 in the body, A1-A3 and C1 in the appendices). Figures 5, 6
and 7 have no reference in the text; Figure A3 is referenced only from the Figure 6 caption. Other
references in the text (2, 3, 4, 4c, 8a-c, 9c, A1, A2, C1) point at the right content.

#### 2.5 Figures fed from the verification notes

Figure 8 (all panels) and Figure 9 (c) plot numbers parsed from `notes/verification.md`, not from
results files. The parser selects the right table, row and column: 47 note-derived values in
Figure 8 (its other 3 compared values are floors) and 12 in Figure 9 (c), 0 mismatches against
an independent parser. **Re-computation:** The first pass's analyses of section 6a (rotation / path
ratios, flow slopes; plane / off-plane subsets) were re-run; the outputs are byte-identical to
the first pass's stored outputs. Every Figure 8 value equals the re-run: 42 shape and flow
values, 9 subset ATEs (5.60 / 5.37 / 9.61, 4.43 / 1.81 / 9.63, 1.67 / 1.11 / 6.26) and the plane
shares 0.599 / 0.569 / 0.474. These scripts use the package to produce the trajectories and their
own code to measure. For Figure 9 (c) ICP was not re-run; the 1 s chord ratio was recomputed independently from
`traj_default.npz` and the first pass's saved ICP trajectories: 0.987 -> 1.008, 1.018 -> 1.007, 0.931 -> 0.966,
1.010 -> 0.801, 0.983 -> 0.951, 0.979 -> 1.037. These equal the note. The ICP trajectories
themselves were checked against `icp.csv` by the first pass, not by this one.

### Not verified in the third pass

- `vda_large_clip` on cap01 easy, cap01 hard, cap03 and cap04 has still never been re-run. The
  pooled check uses the CSV for those 4 rows.
- The ICP trajectories behind Figure 9 (b, c) were not regenerated (see 2.5).
- Figure 4 is checked only visually: the crops and the claim that "nearly all are inliers" in (c)
  were not quantified.
- Median inliers, points per frame and kept % come from the package's own run. Their agreement
  shows reproducibility, not an independent computation.
- The plane-lag analysis (`scripts/analyze_plane_lag.py`, `notes/plane_lag.md`,
  `results/<capture>/plane_lag/`) has not been independently recomputed by any of the three
  passes.
