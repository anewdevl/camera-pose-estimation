# Core package: what it does and how to use it

**In short.** The API reference for the core pipeline: load a capture, lift tracks, filter,
solve pairs, chain, evaluate. Read the commands and the default setting first; the rest is
lookup material.

The foundation of the pipeline: read a Stray Scanner capture, lift CoTracker3 tracks to
3D with depth, filter the points, solve relative poses, chain them into a trajectory,
and evaluate it. The other modules (fusion, visualisation, depth sources, other
trackers, ICP, failure diagnosis) build on this API.

## Layout and how imports work

```
<repository root>/
  PROPOSAL.md            the proposal text
  conftest.py            puts the repository root on sys.path for pytest
  pytest.ini             test paths
  dtp/                   the package
  scripts/               one command-line script per stage; run_all.py runs them all
  configs/               default.json (the default setting) and one file per capture
  tests/                 161 tests, synthetic data only, about 10 s
  notes/                 one note per area; provenance/ holds the cache's provenance records
  notebooks/             the two Colab notebooks
  results/<capture>/     small committed outputs
  results/figures/       pipeline diagram and summary figures
  data/                  raw captures (git-ignored; notes/data_and_cache.md)
  cache/                 cached model outputs (git-ignored; notes/data_and_cache.md)
  third_party/           model code and checkpoints for the GPU scripts (git-ignored)
```

There is no install step. Scripts start with
`sys.path.insert(0, str(Path(__file__).resolve().parents[1]))` and tests get the same path
from `conftest.py`, after which `import dtp` works. A new script in `scripts/` should copy
those lines. `dtp.io.REPO_ROOT` is the repository root; `configs/`, `data/`, `cache/`,
`results/` and `third_party/` are resolved under it.

## Commands (from the repository root)

```
python scripts/run_pipeline.py cap01_14pro                      # default pipeline, all segments (~25 s)
python scripts/run_pipeline.py cap01_14pro --segment hard --config my.json
python scripts/track.py <capture>                               # CoTracker3 tracks for a new capture (GPU or MPS)
python scripts/run_all.py <capture> [<capture> ...]             # every step (README.md, "How to run")
python -m pytest -q
```

`python` is the repository's virtual environment (`.venv/bin/python`, Python 3.12,
packages in `requirements.txt`).

For a new capture: put the Stray Scanner folder under `data/<name>/`, write
`configs/<name>.json` (same keys as `cap04_tabletop3.json`), run `track.py <name>`, then
`run_pipeline.py <name>`. Pseudo-GT files `traj_pgt_<model>.npz` in
`cache/<name>/<segment>/` are picked up automatically; without them the run evaluates
against ARKit only and says so. The full procedure is in `STATUS.md`, "How to add a
capture".

## The default setting (`configs/default.json`)

| block | value |
|---|---|
| tracks | `tracks.npz` (CoTracker3 online, up to 3000 points) |
| depth | LiDAR, bilinear sampling (invalid if any of the 4 neighbours is 0); confidence read at the nearest pixel |
| filters | tracker visible flag (vis x conf > 0.6); 0 < z < 4.5 m; LiDAR confidence >= 2; edge guard: the 4 neighbours agree within 5 %. Raw-confidence filter and the 5x5 / 10 cm edge band are available but off |
| solver | RANSAC-Kabsch with inlier re-fit, threshold 0.03 m, 256 iterations, min 6 inliers, seed 0 |
| chaining | keyframe, `kf_step` 5 |

`depth_max` and `lidar_conf_min` are written as `"capture"` in the file and resolved from
`configs/<capture>.json` (`depth.max_depth`, `depth.min_conf`).

Every proposal variant is a config override, for example:

```python
{"filters": {"visibility": False, "depth_max": None, "lidar_conf_min": None, "edge_tol": None}}  # all tracked points
{"filters": {"edge_band_m": 0.10}}                 # add the wider discontinuity band
{"filters": {"track_conf_min": 0.6}}               # add the raw-confidence filter
{"solver": {"method": "kabsch"}}                   # plain closed form
{"solver": {"refit": False}}                       # RANSAC without the re-fit
{"chaining": {"mode": "consecutive"}}              # consecutive pairs
{"depth": {"source": "depth_promptda"}}            # a model-depth folder in the segment cache
{"tracks": "tracks_other.npz"}                     # another tracks file in the segment cache
```

## API reference

### `dtp.io`
- `REPO_ROOT`, `CONFIG_DIR`: paths.
- `load_capture_config(capture) -> dict`: read `configs/<capture>.json` (or a path); adds `name` and absolute `path`.
- `segment_names(capture_cfg) -> list[str]`; `segment_frames(capture_cfg, segment) -> ndarray`: global frame indices `start..end-1`.
- `cache_dir(capture, segment=None) -> Path`; `results_dir(capture, segment=None) -> Path`.
- `read_odometry(path) -> dict(timestamp, frame, T_wc, K)`: poses exactly as stored (already OpenCV).
- `count_video_frames(path) -> (n, H, W)`.
- `class VideoFrames`: lazy `(N,H,W,3)` uint8 RGB; `frames[i]`, slices, index arrays; `.shape`, `.hw`.
- `class Capture`: `name, frame_idx, timestamps, depth (N,h,w) m, conf (N,h,w)|None, K_rgb, K_depth, T_wc_arkit, rgb, video_offset`; `len()`, `.rgb_hw`, `.depth_hw`.
- `load_stray(path, frames=None, video_offset="auto", name=None) -> Capture`: loads only the requested global frames; handles the dropped first video frame.
- `load_model_depth(directory, frame_idx) -> (depth, K)`: `depth.npy / K.npy / frame_idx.npy` folder (memory-mapped when contiguous).
- `class Reference`: `name, T_wc (M,4,4), frame_idx (M,), metric, kind ("pseudo_gt" | "arkit"), metric_scale, metric_scale_source ("metric" | "arkit_sim3" | "none")`; `.translation_units`.
- `load_reference(path, name=None) -> Reference`; `list_pseudo_gt(capture, segment) -> {name: path}`.

### `dtp.tracks`
- `class Tracks`: `uv (N,P,2) float32 RGB pixels, vis (N,P) bool, conf (N,P) float32, query_frame (P,), frame_idx (N,), meta dict`; `.n_frames`, `.n_points`, `.subset(points)`.
- `load_tracks(path) -> Tracks`; `save_tracks(path, tracks)`.

### `dtp.geometry`
- `scale_K(K, sx, sy=None) -> K`: intrinsics of a resized image (pixel-centre convention).
- `map_uv(uv, K_src, K_dst) -> uv`: pixels between two resolutions of the same camera.
- `unproject(uv, z, K) -> (P,3)`; `project(X, K) -> (uv, z)`; `backproject_depth(depth, K) -> (h*w,3)`.
- `inside_image(uv, hw) -> bool (P,)`; `sample_nearest(image, uv)`; `sample_depth(depth, uv, sampling="bilinear") -> z (P,)`.
- `class Lifted`: `X (N,P,3)` (NaN without depth), `tracked`, `has_depth`, `nb_min`, `nb_max`, `depth_conf`, `local_range` (all `(N,P)`), `has_conf_map`; `.z`.
- `lift_tracks(tracks, depth, K_depth, K_rgb, conf=None, K_conf=None, sampling="bilinear") -> Lifted`: every observation lifted once, no filtering.

### `dtp.filters` (each returns an `(N,P)` bool mask, True = keep)
- `all_tracked(lifted)`: started, inside the image, valid depth ("all tracked points").
- `visibility(tracks)`; `track_confidence(tracks, min_conf=0.6)`.
- `depth_range(lifted, z_min=0.0, z_max=4.5)`; `lidar_confidence(lifted, min_conf=2)`.
- `edge_guard(lifted, edge_tol=0.05)`; `edge_band(lifted, band_m=0.10)`.
- `DEFAULT_FILTERS`, `NO_FILTERS`: filter specs (dicts).
- `filter_masks(tracks, lifted, spec=None) -> {name: mask}`; `combine(tracks, lifted, spec=None) -> mask`; `kept_fractions(tracks, lifted, spec=None) -> dict`.

### `dtp.solvers`
- `kabsch(Xa, Xb) -> T_ab (4,4)`: closed-form rigid fit, never a reflection.
- `umeyama(Xa, Xb, with_scale=False) -> (R, t, s)`.
- `ransac_kabsch(Xa, Xb, thresh=0.03, iters=256, refit=True, seed=0, min_inliers=6) -> (T_ab, inlier_mask, info)`.
- `residuals(T_ab, Xa, Xb) -> (P,)` metres.
- `solve_pair(Xa, Xb, method="ransac_kabsch", refit=True, thresh=0.03, iters=256, min_inliers=6, seed=0) -> (T_ab, inlier_mask)`: one entry point for all variants (`method="kabsch"` = plain).
- Failures raise `ValueError` (bad / degenerate input) or `RuntimeError` (no consensus).

### `dtp.chaining`
- `pair_list(n_frames, mode="keyframe", kf_step=5, step=1) -> [(a, b), ...]`.
- `solve_frame_pair(X, valid, a, b, solver=None) -> (T_ab | None, record)`; record keys: `a, b, n_points, inlier_count, inlier_ratio, residual_median, failed, failure_reason`.
- `predict_pose(T_wc, timestamps, b) -> (T, "constant_velocity" | "hold")`.
- `chain(X, valid, mode="keyframe", kf_step=5, step=1, solver=None, timestamps=None) -> (T_wc (N,4,4), info)`; `T_wc[0] = I`; `info`: `pairs` (records + `fallback`), `failed_frames`, `n_failed_pairs`, `failed_pair_fraction`, `median_inliers`, `valid_per_frame`.

### `dtp.metrics`
- `match_frames(frames_est, frames_ref) -> (i_est, i_ref)`.
- `align(T_est, T_ref, mode="sim3") -> (T_aligned, scale)`; `mode` is `"se3"` or `"sim3"`.
- `ate_rmse(T_est, T_ref, mode="sim3") -> float`: in the reference's units (metres for a metric reference).
- `rpe(T_est, T_ref, delta=1) -> dict(n_pairs, trans_rmse, rot_rmse_deg, ...)`: no alignment inside; `delta` in array positions.
- `path_length(T_wc) -> metres`; `align_on_prefix(T_est, T_ref, k, scale=1.0) -> T`.
- `drift(T_est, T_ref, k, scale=1.0, metric_scale=1.0) -> dict`: curves + `final_trans_cm, final_rot_deg, final_trans_pct, max_trans_cm, path_length_m`; `scale` = estimate -> reference, lengths = reference-frame lengths x `metric_scale`.
- `reference_metric_scale(T_ref, frames_ref, T_metric, frames_metric) -> float | None`: Sim3 scale that maps a reference onto metric poses (ARKit) on common frames.
- `evaluate_trajectory(T_est, frames_est, T_ref, frames_ref, mode="sim3", fps=30.0, metric_scale=1.0, translation_units="metres") -> dict`: `alignment, n_frames, scale, metric_scale, translation_units, ate_rmse_cm, rpe_step, rpe_1s, drift`; translation errors = reference-frame error x `metric_scale`.

### `dtp.pipeline`
- `load_config(config=None) -> dict`: default merged with a dict or JSON path; unknown keys raise `KeyError`.
- `resolve_config(cfg, capture_cfg) -> dict`: fills the `"capture"` placeholders.
- `class SegmentData`: `capture, segment, capture_cfg, frame_idx, timestamps, tracks, depth, K_depth, K_rgb, conf, K_conf, T_wc_arkit, depth_source, rgb`.
- `load_segment(capture, segment, cfg=None) -> SegmentData`.
- `class Result`: `capture, segment, config, frame_idx, timestamps, T_wc, info, kept, lifted, valid`.
- `run_on_data(data, cfg=None) -> Result`: no file access; replace fields of `data` first to swap depth or tracks.
- `run_segment(capture, segment, cfg=None) -> Result`.
- `load_references(capture, segment, data=None) -> {name: Reference}`: pseudo-GT in the cache (`pi3x_k` first) + `"arkit"`, with metric scales set.
- `set_metric_scales(references) -> references`: fills `Reference.metric_scale` / `metric_scale_source` in place (metric: 1; non-metric: Sim3 scale onto the `"arkit"` entry; no ARKit: 1, source `"none"`).
- `evaluate(result, references) -> {name: {"sim3": ..., ["se3": ...], "kind": ..., "metric_scale_source": ...}}`.
- `save_result(result, metrics=None, tag="default") -> Path`: `traj_<tag>.npz`, `metrics_<tag>.json`.

### `dtp.tracking` (torch is imported only when tracking runs)
- `depth_valid_mask(depth, conf=None, edge_px=2, max_depth=4.5, edge_rel=0.05, min_conf=2) -> (h,w) bool`.
- `select_points(rgb, depth=None, conf=None, K_rgb=None, K_depth=None, n=1500, nms_radius=16, edge_px=2, max_depth=4.5, border=8) -> (P,2)`.
- `model_size(H, W, resize_long) -> (h, w)`; `load_cotracker_online(device="auto")`.
- `cotracker_online(frames, queries, device="auto") -> (uv, vis, conf)`.
- `track_segment(rgb, depth, conf, K_rgb, K_depth, n_points=1500, reseed_every=30, min_alive_frac=0.6, resize_long=512, grid=(8,6), max_points=3000, min_sep=12.0, target_floor_frac=0.25, edge_px=2, max_depth=4.5, device="auto", verbose=True) -> Tracks`.

## Default-pipeline numbers

From `results/_pooled/evaluation.md` (all six segments; full tables per capture in
`results/<capture>/summary_default.md`). Pi3X is a model prediction on 45 (cap01) or 60
(tabletop) sampled frames and ARKit is the phone's own odometry: references, not ground
truth.

| segment | ATE vs Pi3X, Sim3 (cm) | RPE step (cm / deg) | ATE vs ARKit, SE3 (cm) | scale, ours -> ARKit | failed pairs | observations kept (%) | median inliers |
|---|---:|---:|---:|---:|---:|---:|---:|
| cap01 easy | 4.39 | 1.59 / 0.331 | 2.48 | 1.012 | 0 | 31.1 | 518 |
| cap01 medium | 3.31 | 1.42 / 0.470 | 3.71 | 1.007 | 0 | 24.6 | 272 |
| cap01 hard | 3.86 | 2.28 / 0.455 | 8.65 | 1.080 | 0 | 28.6 | 463 |
| cap02_tabletop1 / full | 5.60 | 0.92 / 2.872 | 7.26 | 0.692 | 0 | 43.9 | 795 |
| cap03_tabletop2 / full | 4.43 | 0.61 / 1.728 | 5.40 | 0.824 | 0 | 30.5 | 456 |
| cap04_tabletop3 / full | 1.67 | 0.39 / 0.459 | 1.69 | 0.985 | 0 | 37.4 | 558 |

RPE over one second on cap01 is 2.84 / 0.811, 2.75 / 0.977 and 3.40 / 0.825 (cm / deg,
easy / medium / hard). The Pi3X errors are measured in Pi3X's frame and made metric with
the factor that maps Pi3X onto ARKit: 1.2330 / 1.1136 / 1.1828 on cap01 easy / medium /
hard (see "Units of translation errors" below).

cap04 is the best of the six segments; cap02 and cap03 are failures (13 and 16 times the
reference noise floor and several degrees of rotation error per second) although no pair
fails and the inlier ratio is above 0.99. Too little rotation is recovered there, which
turns the orbit into a wider arc and gives a Sim3 scale onto ARKit of 0.69 and 0.82
although the step lengths are within 2 % of ARKit's (`notes/verification.md`, 6a). The
per-pair health numbers of `chain` do not reveal this; the analysis is in
`notes/evaluation_failure_analysis.md`.

Timing: the pipeline takes about 8 s per 450-frame segment and 13 s on the 640-frame
cap04 clip on the laptop CPU, nearly all of it in the 256 RANSAC hypotheses per pair.

**Check against an earlier implementation.** On cap01 the default pipeline was compared,
pose by pose, with an earlier implementation of the same baseline (both chaining modes,
all three segments): trajectories agree to at most 1.9e-11 mm and 5.9e-13 deg, the SE3 ATE
against ARKit is equal to six decimals, and all 449 pairs per run have identical
shared-point and inlier counts. The ARKit poses and frame indices loaded here equal those
of the earlier implementation exactly.

## Choices worth knowing

- **Units of translation errors.** The estimate is Sim3-aligned *onto* the reference
  (the proposal's protocol) and errors are measured in the reference's frame. Pi3X and
  VGGT have no metric scale, so that frame is made metric once per (segment, reference)
  with `metric_scale`: the scale of the Sim3 alignment of the reference onto the ARKit
  poses of the same frames (`set_metric_scales`, source `"arkit_sim3"`). Metric
  references (ARKit, MapAnything) have factor 1. The factor is a property of the
  reference and is never computed from the trajectory being scored, so every variant
  scored against one reference is multiplied by the same constant: rankings are those
  of the raw reference-frame errors, and a trajectory of the wrong size is not
  rewarded (tested: an estimate shrunk to 0.4 gets the same Sim3 error). Consequences
  to state wherever these numbers are shown: (1) Pi3X and VGGT supply the *shape* of
  the reference path; their unit comes from the phone's poses, so the centimetre
  values are independent of ARKit in shape but not in scale; (2) when a reference is
  broken (VGGT on cap01 hard) its factor is as meaningless as the reference; the same
  holds for a reference that is flagged metric but is not: on the tabletop clips
  MapAnything's scale onto ARKit is 0.106 / 0.137 / 0.221 (K variant) and 1.91 / 0.86 /
  0.92 (K + depth) (`notes/verification.md`, section 1), so the MapAnything rows of
  `results/cap0{2,3,4}_*/summary_default.md` and `evaluation/evaluation.md` (for example
  "ours vs mapanything_k" 63.44 / 33.77 / 12.10 cm, units column "metres") are not
  centimetres in any useful sense; (3) without ARKit the factor is 1 and
  `translation_units` says `"reference (non-metric)"`. A variant's own size error shows
  in the fitted `scale` (`<ref>__sim3_scale` in the experiment CSVs) and in the ARKit
  SE3 error, not in the Sim3 columns.
- **Frame indices are video frame indices.** The video has one frame fewer than there
  are odometry rows and depth maps (cap01: 4025 frames, 4026 rows; 846 / 847, 624 / 625,
  640 / 641 on the tabletop clips); frame k is paired with row k+1 (`video_offset = 1`,
  detected automatically, tested on a synthetic capture).
- **RPE on a sampled reference** is taken between neighbouring reference samples
  ("step") and 3 samples apart ("1 s"). The pseudo-GT samples are 10 to 14 frames apart.
  RPE uses the aligned estimate.
- **Drift** aligns on the first second only (rotation from the orientations, translation
  from the centroids) and reports the end-point translation error as a percentage of the
  reference path length. For a non-metric reference the scale used is the
  whole-trajectory Sim3 scale, because a few early frames cannot fix a scale.
- **Model depth sources** have no confidence map, so by default the LiDAR-confidence
  filter does nothing with them. Setting `depth.lidar_confidence_with_model_depth: true`
  samples the LiDAR confidence at the LiDAR resolution instead. No scale alignment of
  model depth is done in the core.
- **A failed pair** (fewer than `max(3, min_inliers)` shared points, no consensus, or
  the RANSAC inlier re-fit not converging within its 20 rounds; the last is the only
  kind that occurs in the result tables, `notes/verification.md` section 5) keeps the
  frame: its pose is extrapolated at constant velocity and the pair is flagged.
- The RANSAC sampler draws with an explicit uniform probability vector. That fixes the
  random stream to the one the results were produced with; do not "simplify" it.

## Limitations and things not verified

- **The cached CoTracker3 tracks** were produced with an earlier implementation of the
  same tracking step, and for cap01 their query points were seeded before the one-frame
  video / depth offset was handled (1287 of 1500 first-frame query points shared with a
  correctly seeded selection). Every number in this repository except one row uses
  these tracks. Details: `notes/data_and_cache.md`.
- **`scripts/track.py` / `dtp.tracking` have been run end to end on a GPU, not on the
  laptop.** On a Colab A100 the script tracked the 640 frames of cap04 from scratch in
  150 s with a device-wide peak of 3 796 MiB (`notes/provenance/colab_extra_report.json`,
  entry E). It gives 2947 points against 2923 in the cached tracks; 1063 of the 1500
  first-frame query points coincide. The resulting trajectory is the separate row in
  `results/cap04_tabletop3/optional/trackers.md`: ATE against Pi3X 1.78 against 1.67 cm
  with the cached tracks (a difference of 0.11 cm, below that segment's 0.59 cm
  reference noise floor), ATE against ARKit (SE3) 1.80 against 1.69 cm, RPE per step
  0.39 cm / 0.465 deg against 0.39 cm / 0.459 deg, no failed pair in either. One clip,
  one run: it shows that the script works, not how much re-tracking varies. On the
  laptop it was checked that the module imports, `--help` works, the script skips an
  existing `tracks.npz`, and `select_points` returns exactly what the earlier selection
  code returns on the first frame of cap01 easy.
- The offline CoTracker3 mode and other point-selection methods are not implemented in
  `dtp.tracking` (the cached tracks use online mode with Shi-Tomasi-per-cell selection).
- `load_stray` trusts the per-frame intrinsics in `odometry.csv`; it does not rescale
  implausible intrinsics.
- The references disagree among themselves on cap01 hard (see the VGGT and MapAnything
  rows of its summary); that is a property of those references
  (`notes/evaluation_failure_analysis.md`).
