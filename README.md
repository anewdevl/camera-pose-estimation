# Camera Pose Estimation from Depth and Point Tracking

Course project by **Adil Mohammed Ul Haq** and **Ismail Ahmed Ansari**.

The camera motion of a short iPhone video is recovered from two inputs: the phone's
per-frame LiDAR depth and 2D point tracks from an off-the-shelf tracker. Tracked pixels are
lifted to 3D with the depth, the relative pose between two frames is the rigid transform
that aligns the two matched 3D point sets, and the relative poses are chained into a
trajectory. No IMU, no image features, no joint optimisation over many frames.

On top of the pipeline the project compares the three design choices in the proposal
(which points, which solver, how to chain), evaluates against pseudo ground truth from 3D
foundation models, and diagnoses whether the failures come from the tracks or the depth.

[![Progressive LiDAR reconstruction with the estimated camera path and RGB input](results/figures/reconstruction.gif)](results/cap04_tabletop3/demo/demo_full_fusion.mp4)

[Full reconstruction](results/cap04_tabletop3/demo/demo_full_fusion.mp4) · [3D point tracks](results/cap04_tabletop3/demo/demo_full_tracks.mp4)

- **Figures** - See the [pipeline diagram](results/figures/fig01_pipeline.png),
  [trajectory comparisons](results/figures/fig02_trajectories.png) and [all 13 figures](results/figures/).
- **Proposal:** [PROPOSAL.md](PROPOSAL.md). **Status per proposal item:**
  [STATUS.md](STATUS.md).
- **Demo videos:** `results/<capture>/demo/demo_<segment>_fusion.mp4` (progressive
  reconstruction with the trajectory) and `demo_<segment>_tracks.mp4` (the 3D points the
  solver used), plus stills, for all six segments. Start with
  `results/cap04_tabletop3/demo/demo_full_fusion.mp4` (working) and
  `results/cap02_tabletop1/demo/demo_full_fusion.mp4` (failing).

## Start here

- **New to the code:** the [repository map](#repository-map) below, then
  [notes/core.md](notes/core.md) for the API and the default setting.
- **Want the result:** the [headline table](#headline-results) and the two demo videos.
- **Want to rerun:** [Quick start](#quick-start). Everything after the model outputs runs
  on a laptop CPU.

## Quick start

Python 3.12 with the packages in [requirements.txt](requirements.txt) (no install step;
`python` below is the environment's interpreter). Run from the repository root.

```
python -m pytest -q                                    # 161 tests, synthetic data, about 10 s
python scripts/run_all.py cap04_tabletop3              # every step for one capture
python scripts/run_pipeline.py cap01_14pro             # just the default pipeline
```

`run_all.py` accepts several captures and `--only` / `--skip` step names:

```
python scripts/run_all.py cap01_14pro cap02_tabletop1 cap03_tabletop2 cap04_tabletop3
python scripts/run_all.py cap04_tabletop3 --skip demo
python scripts/run_all.py cap04_tabletop3 --dry-run    # show what would run
```

Each step writes its own log to `results/_logs/` (git-ignored). A missing optional input
(model depth, alternative tracks, pseudo-GT) skips only the step that needs it; the run
ends with a summary of what ran, what was skipped and why.

**Re-running needs the raw captures in `data/` and the cached model outputs in `cache/`;
these are not in the repository** (size, and the captures are the team's own recordings).
The committed results, figures and demo videos can be read without them. The expected
layout and the origin of every cached file are in
[notes/data_and_cache.md](notes/data_and_cache.md).

## How it works

```
RGB video ------> CoTracker3 ----> 2D tracks --+
                                               +--> lift tracked points to 3D
LiDAR depth + confidence ----------------------+        |
                                                        v
                    point filters (visibility, depth range, LiDAR confidence, edges)
                                                        |
                                                        v
                    relative pose per frame pair: RANSAC-Kabsch + re-fit on the inliers
                                                        |
                                                        v
                    chain against keyframes  -->  camera trajectory T_wc
                                                        |
                          +-----------------------------+------------------------------+
                          v                                                            v
     ATE / RPE vs Pi3X, VGGT, MapAnything (pseudo-GT), ARKit           TSDF fusion: demo video
```

The default setting ([configs/default.json](configs/default.json), fixed before any result
was looked at):

| block | value |
|---|---|
| tracks | `tracks.npz` (CoTracker3 online, up to 3000 points) |
| depth | LiDAR, bilinear sampling; confidence at the nearest pixel |
| filters | tracker visible flag (visibility x confidence > 0.6); 0 < z < 4.5 m; LiDAR confidence >= 2; edge guard: the 4 interpolation neighbours agree within 5 % |
| solver | RANSAC-Kabsch with inlier re-fit, 3 cm threshold, 256 iterations, at least 6 inliers, seed 0 |
| chaining | keyframe, every 5th frame |

Each choice is a config override; [notes/core.md](notes/core.md) lists every variant and
the full API.

## Data

Four Stray Scanner captures, all with one iPhone 14 Pro: RGB 1920 x 1440 at 30 fps, LiDAR
depth 256 x 192 with a confidence map. The raw recordings are not in the repository; they
live in `data/<capture>/` locally.

| capture | what it is | recording | segments used |
|---|---|---|---|
| `cap01_14pro` | walking through a room with desks and chairs | 4025 frames, 134 s | one recording cut into three 450-frame (15 s) segments: `easy` (smooth translation), `medium` (76 degree turn), `hard` (fast motion, up to 93 deg/s) |
| `cap02_tabletop1` | one object on a plain table, camera about 0.25 m away | 846 frames, 28 s | `full` |
| `cap03_tabletop2` | two objects on a plain table, about 0.3 m | 624 frames, 21 s | `full` |
| `cap04_tabletop3` | three objects on a table with room background, 0.5 to 0.8 m | 640 frames, 21 s | `full` |

So: four clips, six evaluated segments, two recording sessions, one device. Segments are
defined by frame range in `configs/<capture>.json`; the iPhone's one-frame video / depth
offset is detected automatically.

## Headline results

From [results/_pooled/evaluation.md](results/_pooled/evaluation.md). Pi3X and ARKit are
**references, not ground truth**: Pi3X is a model prediction on 45 or 60 sampled frames and
takes its metric unit from ARKit; ARKit is the phone's own visual-inertial odometry.
"Floor" is how far Pi3X and ARKit are from each other; an error below it cannot be
resolved. "Scale" is the Sim3 scale that maps our trajectory onto ARKit's; it is a size
ratio only when the two paths have the same shape (true on cap01, not on cap02 / cap03).

| segment | frames | path (m) | median depth of used points (m) | ATE vs Pi3X, Sim3 (cm) | RPE per step (cm / deg) | floor (cm) | ATE / floor | ATE vs ARKit, SE3 (cm) | ATE vs ARKit, Sim3 (cm) | scale | failed pairs |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| cap01 easy | 450 | 3.96 | 0.99 | 4.39 | 1.59 / 0.331 | 2.81 | 1.6 | 2.48 | 2.11 | 1.012 | 0 |
| cap01 medium | 450 | 3.10 | 1.39 | 3.31 | 1.42 / 0.470 | 0.88 | 3.8 | 3.71 | 3.67 | 1.007 | 0 |
| cap01 hard | 450 | 4.59 | 1.88 | 3.86 | 2.28 / 0.455 | 2.13 | 1.8 | 8.65 | 2.74 | 1.080 | 0 |
| cap02 full | 846 | 1.28 | 0.25 | 5.60 | 0.92 / 2.872 | 0.42 | 13.3 | 7.26 | 5.37 | 0.692 | 0 |
| cap03 full | 624 | 1.31 | 0.30 | 4.43 | 0.61 / 1.728 | 0.28 | 16.1 | 5.40 | 4.31 | 0.824 | 0 |
| cap04 full | 640 | 1.83 | 0.49 | 1.67 | 0.39 / 0.459 | 0.59 | 2.8 | 1.69 | 1.65 | 0.985 | 0 |

On cap02 and cap03 the step lengths are right (path over one second 1.010 and 0.983 of
ARKit's) but only 0.833 and 0.870 of the rotation is recovered, so the orbit around the
object becomes a wider arc. That, not over-long steps, is why the Sim3 scale is 0.69 and
0.82. The failure analysis attributes the failures to the point tracks; the independent
verification narrows it to tracked points on the plain table plane lagging behind the true
image motion ([notes/verification.md](notes/verification.md), 6a).

## Design questions

One comparison per proposal question, on the same six segments. Full tables and readings:
[notes/design_questions.md](notes/design_questions.md).

| question | comparison | result |
|---|---|---|
| Which points? | all tracked vs filters | mean ATE 9.78 cm with all points, 3.82 cm with the tracker's visible flag alone, 3.88 cm with the full default set |
| How to solve? | plain Kabsch / RANSAC / RANSAC + re-fit | 4.31 / 5.91 / 3.88 cm; the re-fit is the part that matters, and Kabsch vs RANSAC + re-fit is 3 wins each |
| How to chain? | consecutive vs keyframe every 5 | end-point drift 9.54 % vs 6.96 % of the path; keyframes win on 5 of 6 |

## Failure analysis

cap02 and cap03 fail although no pair fails and more than 99 % of the points are RANSAC
inliers. Swapping the depth never helps (cap02 5.60 -> 6.37 cm with PromptDA); replacing
the tracked pixel in the second frame with a reference-consistent one drops cap02 to
1.07 cm. The cause is the tracks, not the depth: tracked points on the plain table lag the
true image motion far from strong image structure, and because they stay on the plane the
solver cannot reject them. The rotation about the table normal comes out 13 to 17 % short.

The full argument is in
[notes/evaluation_failure_analysis.md](notes/evaluation_failure_analysis.md) and
[notes/plane_lag.md](notes/plane_lag.md); the per-segment numbers are under
`results/<capture>/failure_analysis/`.

## Verification

Three independent passes, with separate code and without editing anything, re-checked the
published numbers: all 36 default-pipeline metric rows to better than 1e-11, the solver's
relative poses and inlier counts on 120 sampled pairs, the frame pairing and pose
convention on all six segments, the pooled design tables cell by cell, the tracker / depth
/ ICP rows, and all 13 summary figures (15,534 plotted values). No published number was
found wrong. What the passes did **not** verify is listed in
[notes/verification.md](notes/verification.md).

## Limitations

- **The references are not ground truth.** Pi3X, VGGT and MapAnything are model
  predictions on sampled frames; ARKit is the phone's own estimate and uses the same
  camera and LiDAR. Pi3X and VGGT have no metric scale and get their unit from ARKit, so
  they are independent of ARKit in path shape, not in size.
- **Small sample.** Four clips, six segments, two sessions, one device; three of the
  segments are cuts of one recording. All comparisons are per-segment values and
  wins / losses. No significance is claimed.
- **Two of six segments fail, and the cause is established only in part.** Rotation is
  under-recovered on cap02 / cap03 while step length is right; the effect is stronger the
  closer the camera is to the table (three clips, not a law). The plane-lag analysis
  establishes the lag as a 2D effect far from image structure and shows that it corrupts
  the in-plane degrees of freedom, but which appearance component causes it (gloss is
  consistent, not proven) and the full size of the rotation loss are open.
- **ICP is not a fix.** It lowers ATE on 5 of 6, but on cap02 partly by cancelling two
  errors, and it is a real loss on cap04.
- **"No failed pairs" and a high inlier ratio do not indicate a good trajectory.** cap02
  has an inlier ratio of 0.995 and the worst result.
- **Tracks.** All results use cached CoTracker3 tracks computed with an earlier
  implementation of the same tracking step; for cap01 the query points were seeded before
  the one-frame video / depth offset was handled (1287 of 1500 first-frame points shared
  with a correctly seeded run). `scripts/track.py` has been run end to end once, on a
  cloud GPU, for cap04: 1.78 cm against 1.67 cm, inside the 0.59 cm floor.
- **Tracker comparison is like for like in mode, not in everything.** BootsTAPIR and
  LocoTrack ran at 256x256, CoTracker3 at 384x512; the offline CoTracker3 run is forward
  only, in half precision, and was not made with a script in this repository.
- **Video Depth Anything** ran as Base and Large metric models in streaming mode; the raw
  depth rows use a pipeline configured for metric depth, so they are not the best that
  monocular depth can do.
- **PromptDA is not an independent depth source** (it is prompted by the same LiDAR).
- **GPU budget.** Everything the pipeline and the required evaluation need was measured
  within 24 GB. MapAnything at 60 frames (25.85 GB) and offline CoTracker3 at the query
  batches used (26.2 to 28.5 GB) were not re-run smaller.
- RANSAC uses one seed; seed-to-seed variation was not measured, so sub-centimetre
  differences between RANSAC variants may be seed noise.
- The raw captures and cached model outputs are not in the repository, so a fresh clone
  can read the results but cannot re-run them.
- The verdict rules of the failure analysis were written after the first cap01 run; the
  default keyframe step was fixed beforehand and not changed although step 10 was better
  on cap01 (it is worse on cap02).

Each area note has its own limitations section: [notes/core.md](notes/core.md),
[notes/design_questions.md](notes/design_questions.md),
[notes/evaluation_failure_analysis.md](notes/evaluation_failure_analysis.md),
[notes/optional.md](notes/optional.md), [notes/demo.md](notes/demo.md),
[notes/plane_lag.md](notes/plane_lag.md), [notes/colab.md](notes/colab.md),
[notes/data_and_cache.md](notes/data_and_cache.md).

## Repository map

| path | contents |
|---|---|
| `PROPOSAL.md` | the proposal text |
| `STATUS.md` | proposal checklist and how to add a capture |
| `dtp/` | the package: `io` (Stray Scanner loader), `geometry` (back-projection), `tracks`, `filters`, `solvers` (Kabsch, RANSAC), `chaining`, `metrics` (alignment, ATE, RPE, drift), `pipeline`, `experiments` (sweeps and tables), `diagnose` (failure measures), `fusion` + `viz` (demo), `depth_sources`, `trackers`, `icp`, `tracking` |
| `scripts/` | one command-line script per stage; `run_all.py` runs them all; `pool_optional.py` pools; `analyze_plane_lag.py` is the plane-lag analysis; `colab/` holds the two helper scripts shipped to Colab |
| `configs/` | `default.json` (the one default setting) and one file per capture |
| `tests/` | 161 fast tests on synthetic data |
| `notes/` | one note per area: `core`, `design_questions`, `evaluation_failure_analysis`, `optional`, `demo`, `plane_lag`, `colab`, `data_and_cache`; `verification.md` is the independent re-check; `provenance/` holds versioned provenance records of the cache |
| `notebooks/` | `colab_pseudogt.ipynb` (pseudo-GT poses) and `colab_gpu_jobs.ipynb` (alternative trackers, model depth), both for Google Colab |
| `results/figures/` | Pipeline diagram and summary figures across captures |
| `results/<capture>/` | `summary_default.md`, `evaluation/`, `design/`, `failure_analysis/`, `optional/`, `plane_lag/` (tabletop clips), `demo/` (videos, stills, JSON), `<segment>/traj_default.npz` |
| `results/_pooled/` | tables over all six segments: `evaluation.md`, `design/*.md`, `optional/*.md` |
| `data/`, `cache/`, `third_party/` | not in the repository (git-ignored): raw captures, cached model outputs, model code and checkpoints for the GPU scripts |

## How the GPU work was run

Everything after the model outputs runs on a laptop CPU. The models themselves need a GPU:
pseudo-GT poses (Pi3X, VGGT, MapAnything), alternative trackers (BootsTAPIR, LocoTrack),
model depth (PromptDA, Video Depth Anything), and CoTracker3 when the laptop is too slow.
They were run on **Google Colab, NVIDIA A100 40 GB**, with the two notebooks in
`notebooks/`; the procedure, memory figures and pitfalls are in
[notes/colab.md](notes/colab.md), and the provenance records are in
`notes/provenance/`.

## Timing

| what | where | time |
|---|---|---|
| `run_all.py` | laptop CPU | 7 min 45 s for `cap04_tabletop3` with `--skip demo`; 53 min for all four captures |
| demo videos | laptop CPU | 1.5 to 2 min per cap01 segment; 6.5 / 11 / 17 min for cap04 / cap03 / cap02 |
| CoTracker3 tracks | GPU or Apple MPS | 12 to 31 min per segment on the laptop's MPS; 150 s for the 640 frames of cap04 on an A100 |
| alternative trackers / model depth | Colab A100 | 39 to 60 s per tracker on the longest clip; PromptDA 0.19 s and VDA Base 0.06 s per frame |
| pseudo-GT poses | Colab A100 | 2 to 16 s per model and clip |

## Proposal checklist

Status: done / partly / not done. Every number is in the file named in the last column.
"6 of 6" counts segments; none of this is a significance claim.

| proposal item | status | finding | open this |
|---|---|---|---|
| **Data**: 2 to 3 videos of about 10 s, static scenes, iPhone LiDAR via Stray Scanner | done | 4 captures (one 134 s recording cut into three 15 s segments, three 21 to 28 s tabletop clips), one iPhone 14 Pro | `configs/*.json`, table above |
| **Approach 1**: LiDAR depth, optionally refined with PromptDA | done | LiDAR is the default; PromptDA gave no pose gain (worse on 6 of 6 with the same points) | `dtp/io.py`, `dtp/geometry.py`; `results/_pooled/optional/depth.md` |
| **Approach 2**: point tracking, CoTracker3 first, others kept open | done | CoTracker3 (online) is the default; offline CoTracker3, BootsTAPIR and LocoTrack were compared on the same query points. `scripts/track.py` was run end to end on a GPU for cap04 (1.78 cm against 1.67 cm with the cached tracks, inside the 0.59 cm floor; its own query points) | `dtp/tracking.py`, `scripts/track.py`; `results/_pooled/optional/trackers.md` |
| **Approach 3**: back-project, solve the rigid transform per pair, chain to a trajectory | done | runs on all 6 segments with 0 failed pairs; ATE vs Pi3X 1.67 to 5.60 cm | `dtp/solvers.py`, `dtp/chaining.py`, `dtp/pipeline.py`; `results/_pooled/evaluation.md` |
| **Question (a)**: all tracked points vs filters | done | using all points is worse on 6 of 6 (mean ATE 9.78 vs 3.88 cm); the tracker's visible flag does nearly all of it with RANSAC (3.82 cm alone) | `results/_pooled/design/points.md`, `notes/design_questions.md` |
| **Question (b)**: plain Kabsch vs RANSAC with a final re-fit | done | RANSAC without the re-fit is worse than with it on 6 of 6 (5.91 vs 3.88 cm); plain Kabsch vs RANSAC + re-fit is 3 wins each (4.31 vs 3.88 cm mean) | `results/_pooled/design/solvers.md`, `notes/design_questions.md` |
| **Question (c)**: consecutive vs keyframe chaining, drift | done | keyframe chaining drifts less on 5 of 6 (mean end-point drift 6.96 vs 9.54 % of the path) | `results/_pooled/design/chaining.md`, `results/<capture>/design/chaining.png` |
| **Evaluation**: pseudo-GT poses from MapAnything, VGGT or Pi3 | done | all three were run on every segment; Pi3X is primary; Pi3X and ARKit agree to 0.3 to 2.8 cm, VGGT breaks on cap01 hard, MapAnything is the least consistent and breaks on cap02 | `results/<capture>/evaluation/evaluation.md` |
| **Evaluation**: similarity alignment, ATE and RPE | done | table above; RPE per step 0.39 to 2.28 cm | `dtp/metrics.py`; `results/_pooled/evaluation.md` |
| **Evaluation**: compare the variants on the same clips | done | same rows as questions (a) to (c), every variant on every segment against every reference | `results/<capture>/design/*.md`, `results/_pooled/design/*.md` |
| **Evaluation**: failure analysis, tracks or depth or both | done | tracks: swapping in PromptDA depth never helps (6 of 6); replacing the tracked pixels by reference-consistent ones lowers the error on 6 of 6 (cap02 5.60 -> 1.07 cm, cap03 4.43 -> 0.65 cm, cap04 1.67 -> 0.65 cm against floors of 0.42 / 0.28 / 0.59 cm); "both" is not supported; the plane-lag analysis narrows it to tracked points on the table plane lagging behind the image motion | `results/<capture>/failure_analysis/failure_analysis.md`, `notes/evaluation_failure_analysis.md`, `notes/verification.md` (6a), `notes/plane_lag.md` |
| **Deliverable**: working pipeline on our own clips | done | one command per capture, 161 tests | `scripts/run_all.py`, `scripts/run_pipeline.py` |
| **Deliverable**: demo video of progressive reconstruction with the trajectory overlaid | done | two videos and three stills per segment for all 6 segments; cap04 and cap01 show a clean reconstruction, cap02 and cap03 show the pose error as overlapping copies of the table | `results/<capture>/demo/`, `notes/demo.md` |
| **Deliverable**: quantitative comparison against pseudo-GT, including the three comparisons | done | see the rows above | `results/_pooled/` |
| **Deliverable**: failure analysis | done | see the row above | `results/<capture>/failure_analysis/` |
| **Optional**: PromptDA refinement and its effect on pose | done | no consistent gain: with the same point selection worse than LiDAR on 6 of 6 (mean 4.44 vs 3.88 cm) | `results/_pooled/optional/depth.md`, `notes/optional.md` |
| **Optional**: visualisation of the 3D tracks used | done | second demo video per segment: inliers green, rejected red, on the reconstruction | `results/<capture>/demo/demo_<segment>_tracks.mp4` |
| **Optional**: other trackers against CoTracker3 | done | four trackers on the same query points. Against the online default no BootsTAPIR difference exceeds the reference noise floor (mean 3.59 vs 3.88 cm); LocoTrack is worse above the floor on cap02 (+2.60 cm) and cap03 (+0.70 cm), and so is offline CoTracker3 (+5.13 and +5.30 cm). No tracker fixes the close-range clips | `results/_pooled/optional/trackers.md`, `notes/optional.md` (section 3) |
| **Optional**: Video Depth Anything baseline vs LiDAR | done, Base and Large | raw depth reads 1.3x (room) to 1.7x / 3.2x / 5.9x (cap04 / cap03 / cap02) as far as the LiDAR with Base, 1.2 to 1.3x / 1.8x / 2.7x / 3.3x with Large; LiDAR is better on RPE on 6 of 6 against every VDA variant | `results/_pooled/optional/depth.md`, `notes/optional.md` (section 2) |
| **Optional**: ICP refinement after the first solve | done | ATE vs Pi3X is lower on 5 of 6 (mean 2.74 vs 3.88 cm), but the gain is genuine only on cap01 medium and modest on cap03; on cap02 partly two errors cancelling; a real loss on cap04 (1.67 -> 2.16). Not part of the default | `results/_pooled/optional/icp.md`, `notes/optional.md`, `notes/verification.md` (6b) |
| **"What we will add"**: back-projection, Kabsch / RANSAC, filtering, chaining, metrics, fusion, visualisation | done | all in `dtp/`, no external pose or SLAM library | `dtp/*.py`, `tests/` |
| **Resources**: one GPU with at most 24 GB | done for the pipeline and required evaluation | CoTracker3 4.5 to 6.4 GB on the laptop's MPS, 3 796 MiB on an A100; Pi3X 17.42 GB; VGGT 11.2 GB; PromptDA + VDA Base 4 266 MiB; VDA Large 6 791 MiB; BootsTAPIR and LocoTrack 16.7 and 17.5 GB. MapAnything at 60 frames (25.85 GB) and offline CoTracker3 (26.2 to 28.5 GB) were not re-run smaller | `notes/colab.md`, `notes/provenance/` |
| **Resources**: no data beyond what we record | done | only the four captures are used | `configs/` |

