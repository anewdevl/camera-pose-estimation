# Data, cached model outputs, and where they come from

**In short.** What is missing from the repository (`data/`, `cache/`), the folder layout,
and the origin of every cached file the results use.

The repository contains the code, configurations and results, including figures under
`results/`. It does not contain the raw captures (`data/`) or the cached model outputs
(`cache/`): the captures are the team's own recordings and several gigabytes in size,
and the cache is about 3 GB. Both folders are git-ignored. Without them the committed
tables, figures and demo videos can still be read, but nothing can be re-run.

## Raw captures: `data/<capture>/`

Each capture is one Stray Scanner export (iPhone with LiDAR), placed under `data/` at
the repository root and referenced by `configs/<capture>.json` (key `capture`, a path
relative to the repository root, e.g. `"data/cap04_tabletop3"`):

```
data/<capture>/
  rgb.mp4               HEVC video, 1920 x 1440 at 30 fps
  depth/000000.png ...  uint16 LiDAR depth in millimetres, 256 x 192, 0 = invalid
  confidence/000000.png uint8 ARKit confidence, 0 / 1 / 2 (2 = high)
  odometry.csv          timestamp, frame, x, y, z, qx, qy, qz, qw, fx, fy, cx, cy (ARKit poses, per-frame intrinsics)
  camera_matrix.csv     3 x 3 intrinsics at RGB resolution (fallback only)
  imu.csv               written by the app; not read by this code
```

The four captures used here (`cap01_14pro`, `cap02_tabletop1`, `cap03_tabletop2`,
`cap04_tabletop3`) were recorded with one iPhone 14 Pro. In all four the video has one
frame fewer than there are depth maps and odometry rows (4025 / 846 / 624 / 640 video
frames for 4026 / 847 / 625 / 641 rows); video frame `k` belongs to row `k + 1`, which
`dtp.io.load_stray` detects automatically. A quick check of a new capture:

```
python -c "from dtp import io; c = io.load_stray('data/<capture>'); print(len(c), c.video_offset)"
```

## Cached model outputs: `cache/<capture>/<segment>/`

Everything that needs a GPU model is computed once and cached per segment. The
pipeline, the experiments, the evaluation and the demo then run on a
laptop CPU.

| file | what | needed by |
|---|---|---|
| `tracks.npz` | CoTracker3 online tracks: `uv`, `vis`, `conf`, `query_frame`, `frame_idx`, `meta` (settings, runtime, peak memory) | every step |
| `traj_pgt_{pi3x_k,vggt,mapanything_k,mapanything_kd}.npz` | pseudo ground-truth camera poses on sampled frames (`T_wc`, `frame_idx`, `metric`, `info`) | evaluation; without them a segment is evaluated against ARKit only |
| `depth_promptda/`, `depth_vda/`, `depth_vda_large/` | model depth (`depth.npy`, `K.npy`, `frame_idx.npy`, `notes.json`) | `exp_depth.py`, the depth swap of `failure_analysis.py` |
| `tracks_tapir.npz`, `tracks_locotrack.npz`, `tracks_cotracker3_offline.npz` | other trackers on the same query points as `tracks.npz` | `exp_trackers.py` |
| `tracks_fromscratch.npz` (cap04 only) | `scripts/track.py` run end to end, with its own query points | `exp_trackers.py` (reported apart) |
| `traj_arkit.npz` (cap01 only) | a copy of the ARKit poses; not read by this code (ARKit poses are read from `odometry.csv`) | - |

## How each is produced with this repository

| output | script / notebook | where it runs |
|---|---|---|
| `tracks.npz` | `scripts/track.py <capture>` | GPU or Apple MPS |
| `traj_pgt_*.npz` | `notebooks/colab_pseudogt.ipynb` (writes `dtp_pgt_<capture>.zip`), then `scripts/import_colab.py` | Colab GPU |
| `depth_promptda/`, `depth_vda/`, `depth_vda_large/` | `scripts/infer_depth.py` (`--vda-encoder vitl` for Large) | GPU |
| `tracks_tapir.npz`, `tracks_locotrack.npz` | `scripts/track_alt.py` | GPU |
| GPU jobs on Colab | `scripts/make_colab_bundle.py <capture>` -> `notebooks/colab_gpu_jobs.ipynb` (runs `track.py`, `track_alt.py`, `infer_depth.py`) -> `scripts/import_colab.py <zip> ...` | laptop, then Colab, then laptop |

`scripts/import_colab.py` checks every item before it moves it into the cache (same
query points and frames as the local tracks, orthonormal poses, valid depth) and
appends hashes to `cache/PROVENANCE_colab.json`. The procedure, the checks and the
measured memory are in [colab.md](colab.md).

## How the cached files used for the results were in fact produced

Not everything in the cache was produced by the scripts above. Some files were
produced earlier with an equivalent earlier implementation of the same steps and copied
into the cache; the copy records (file sizes and SHA-256 hashes) are versioned in
[provenance/](provenance/).

| files | segments | produced by | record |
|---|---|---|---|
| `tracks.npz` (CoTracker3 online, the tracks every headline number uses) | all six | an earlier implementation of the same tracking step (CoTracker3 online, 512 px long side, Shi-Tomasi per grid cell, 1500 query points, re-seeding every 30 frames, at most 3000 points), run on the laptop's Apple MPS: 736 to 1846 s and 4.49 to 6.39 GB per segment (`meta` of each file) | `provenance/<capture>_PROVENANCE.json` |
| `traj_pgt_*.npz` | cap01 (45 frames per segment) | an earlier version of the pseudo-GT notebook (`info`: "colab_pseudogt.ipynb segment mode, 45 frames"; no memory or model-commit record) | `provenance/cap01_14pro_PROVENANCE.json` |
| `traj_pgt_*.npz` | cap02, cap03, cap04 (60 frames over each clip) | `notebooks/colab_pseudogt.ipynb` on a Colab A100 (`info` records model, source, frame count and runtime); copied into the cache from the folder the notebook's output was first saved to | `provenance/<capture>_PROVENANCE.json` |
| `depth_promptda/`, `depth_vda/` (PromptDA, VDA Base) | cap01 | an earlier implementation of the same inference, on the laptop's Apple MPS (`notes.json`: PromptDA 1011 to 2040 s, VDA Base 166 to 172 s per segment) | `provenance/cap01_14pro_PROVENANCE.json` (`linked`) |
| `depth_promptda/`, `depth_vda/` | cap02, cap03, cap04 | `scripts/infer_depth.py` on a Colab A100 | `provenance/PROVENANCE_colab.json` (top part) |
| `depth_vda_large/` | all six | `scripts/infer_depth.py --vda-encoder vitl` on a Colab A100, imported with `scripts/import_colab.py` | `provenance/PROVENANCE_colab.json` (`imports`), `provenance/colab_extra_report.json` (D) |
| `tracks_tapir.npz`, `tracks_locotrack.npz` | all six | `scripts/track_alt.py` on a Colab A100; query points verified equal to those of `tracks.npz` | `provenance/PROVENANCE_colab.json` (top part) |
| `tracks_cotracker3_offline.npz` | all six | a Colab script that is not part of the repository (official `scaled_offline.pth`, window 60, whole clip in one pass, forward from each query frame, 384 x 512 input, half precision); imported with `scripts/import_colab.py`. The files' `meta` records `query_batch` 120 for every segment, although the run used 500 / 250 / 120 depending on clip length (per-clip values in `provenance/colab_extra_report.json`, C) | `provenance/colab_extra_report.json` (C), `provenance/PROVENANCE_colab.json` (`imports`) |
| `tracks_fromscratch.npz` | cap04 | `scripts/track.py` end to end on a Colab A100 (exit status 0, 149.8 s, 3 796 MiB device-wide). `import_colab.py` rejected it, as designed, because it is not on the same query points as `tracks.npz` (2947 against 2923 points); it was copied by hand; its SHA-256, computed later from the cached file, is in `provenance/tracks_fromscratch_sha256.json` | `provenance/colab_extra_report.json` (E), `provenance/PROVENANCE_colab.json` (`rejected`), `provenance/tracks_fromscratch_sha256.json` |
| `traj_arkit.npz` | cap01 | the earlier implementation; not read by this code | `provenance/cap01_14pro_PROVENANCE.json` |

`provenance/cap01_14pro_PROVENANCE_optional.json` records an attempt to copy
BootsTAPIR / LocoTrack tracks for cap01 from the earlier implementation that found none;
those files were produced with `scripts/track_alt.py` instead (row above). In the copies
under `provenance/` local paths are replaced by `<earlier implementation>/...`.

**Caveats that follow from this.**

- **The cached CoTracker3 tracks cannot be regenerated exactly by `scripts/track.py`.**
  For cap01 their query points were seeded before the one-frame video / depth offset
  was handled: they were chosen with the depth mask of the neighbouring depth frame.
  Selecting with the correct pairing shares 1287 of the 1500 first-frame query points
  with the cache; selecting with `video_offset=0` reproduces all 1500. The tracks
  themselves are computed from RGB only, so they are valid tracks; only where they
  start differs slightly. This was established for cap01 only.
- `scripts/track.py` has been run end to end once, on a Colab A100, for cap04: 1063 of
  the 1500 first-frame query points coincide with the cached tracks, and the trajectory
  differs from the cached one by 0.11 cm in ATE against Pi3X (1.78 against 1.67 cm),
  below that segment's 0.59 cm reference noise floor
  (`results/cap04_tabletop3/optional/trackers.md`). It was not run on the laptop, on
  the other clips, or twice.
- Whether the two Colab notebooks run cell by cell exactly as they stand is not
  recorded; see [colab.md](colab.md), "Validation and limits".
