# Status

Where each proposal item stands, what is still open, and how to add a capture. Numbers are
from `results/_pooled/` unless a file is named. Pi3X and ARKit are references, not ground
truth. Six segments; no significance claims.

## Proposal checklist

| item | status | evidence |
|---|---|---|
| Own clips with iPhone LiDAR through Stray Scanner (4 captures, 6 segments) | done | `configs/*.json`, `notes/data_and_cache.md` |
| Depth: LiDAR by default | done | `dtp/io.py`, `dtp/geometry.py` |
| Point tracking: CoTracker3 by default | done | `dtp/tracking.py`, `scripts/track.py`; `notes/data_and_cache.md` |
| Pose solving and chaining to a trajectory | done | `dtp/solvers.py`, `dtp/chaining.py`, `dtp/pipeline.py`; `results/_pooled/evaluation.md` |
| Design question (a): which points (all points worse on 6 of 6; the visibility flag does nearly all the work) | done | `results/_pooled/design/points.md`, `notes/design_questions.md` |
| Design question (b): which solver (RANSAC without re-fit worse on 6 of 6; Kabsch vs RANSAC + re-fit 3:3) | done | `results/_pooled/design/solvers.md`, `notes/design_questions.md` |
| Design question (c): how to chain (keyframe drifts less on 5 of 6) | done | `results/_pooled/design/chaining.md`, `notes/design_questions.md` |
| Pseudo-GT from Pi3X (primary), VGGT, MapAnything on every segment | done | `results/<capture>/evaluation/evaluation.md` |
| Sim3 alignment, ATE and RPE | done | `dtp/metrics.py`, `results/_pooled/evaluation.md` |
| Variants compared on the same clips | done | `results/<capture>/design/`, `results/_pooled/design/` |
| Failure analysis: tracks, not depth, on every segment where a verdict is reached | done | `results/<capture>/failure_analysis/failure_analysis.md`, `notes/evaluation_failure_analysis.md` |
| Mechanism on cap02 / cap03: rotation under-recovered (0.83 / 0.87 of ARKit's) with step lengths right, traced to tracked points on the plain table plane lagging behind the image motion; the lag is a 2D effect far from strong image structure that corrupts the rotation about the table normal; the physical appearance component and the full size of the rotation loss are not established | partly | `notes/verification.md` (6a), `notes/plane_lag.md`, `results/<capture>/plane_lag/` |
| Working pipeline, one command per capture, 161 tests | done | `scripts/run_all.py`, `tests/` |
| Demo video: progressive reconstruction with trajectory, all 6 segments | done | `results/<capture>/demo/demo_<segment>_fusion.mp4`, `notes/demo.md` |
| Quantitative comparison against pseudo-GT with the three design comparisons | done | `results/_pooled/` |
| Presentation | prepared outside this repository | - |
| Optional: PromptDA refinement (no consistent pose gain; with the same points worse than LiDAR on 6 of 6) | done | `results/_pooled/optional/depth.md` |
| Optional: visualisation of the 3D tracks used | done | `results/<capture>/demo/demo_<segment>_tracks.mp4` |
| Optional: other trackers (offline CoTracker3, BootsTAPIR, LocoTrack on the same query points); `scripts/track.py` run end to end on cap04 | done | `results/_pooled/optional/trackers.md`, `results/cap04_tabletop3/optional/trackers.md` |
| Optional: Video Depth Anything baseline, Base and Large | done | `results/_pooled/optional/depth.md` |
| Optional: ICP refinement (not a fix, not in the default) | done | `results/_pooled/optional/icp.md`, `notes/verification.md` (6b) |
| Own implementation of back-projection, solvers, filters, chaining, metrics, fusion, visualisation | done | `dtp/` |
| One GPU with at most 24 GB for everything the pipeline and the required evaluation need | done | `notes/colab.md`, `notes/provenance/` |
| Two optional steps exceeded 24 GB as run and were not re-run smaller: MapAnything at 60 frames (25.85 GB allocated), offline CoTracker3 at the query batches used (26.2 to 28.5 GB allocated) | partly | `notes/colab.md` |
| No data beyond our own recordings | done | `configs/` |

## Open questions

- Which physical appearance component makes table points lag far from image structure
  (gloss is consistent with the data, not proven); why BootsTAPIR, LocoTrack and offline
  CoTracker3 fall back further there than online CoTracker3; whether the phone's
  reflection or the hand's shadow contributes; why the rotation loss is larger than a
  uniform lag predicts (`notes/plane_lag.md`).
- Why point-to-plane ICP shortens the translation on cap02.
- Whether offline CoTracker3's much stronger table-plane lag on cap02 and cap03 (about
  5 cm worse than online; `notes/verification.md`, "Later additions", A.4) belongs to the
  offline mode or to the particular run; whether BootsTAPIR / LocoTrack change at
  CoTracker3's input resolution (they ran at 256x256).

Possible further work, none blocking: a capture on a matte, textured table under the same
motion, which would separate gloss from the other camera-fixed appearance components;
fewer MapAnything frames and a smaller query batch for offline CoTracker3 to stay under
24 GB; a second RANSAC seed to size seed noise; re-tracking all clips with
`scripts/track.py` (done for cap04 only); a cell-by-cell run of the two Colab notebooks as
they stand (`notes/colab.md`).

## How to add a capture

All commands from the repository root, with the repository's Python (`.venv/bin/python`).
`<name>` is the capture name.

1. **Data.** Copy the Stray Scanner export to `data/<name>/` (`rgb.mp4`, `odometry.csv`,
   `depth/`, `confidence/`, `camera_matrix.csv`; layout in `notes/data_and_cache.md`).
2. **Config.** Write `configs/<name>.json` with the keys of `configs/cap04_tabletop3.json`:
   `capture` (path relative to the repository root), `device`, `segments` (name -> `start`,
   `end` video frame, `note`), `depth` (`min_conf`, `max_depth`, `edge_px`). The one-frame
   video / depth offset of iPhone exports is detected automatically.
3. **CoTracker3 tracks.** `python scripts/track.py <name>` writes
   `cache/<name>/<segment>/tracks.npz` (GPU or Apple MPS; run end to end on a Colab A100 in
   150 s for 640 frames; not yet run on the laptop). It can also run on Colab as the
   `cotracker` job of step 4.
4. **Colab (GPU) steps**, each optional; without them the matching step is skipped or
   evaluated against ARKit only. The procedure, measured memory and pitfalls are in
   [notes/colab.md](notes/colab.md). In short:
   - *Pseudo-GT*: run `notebooks/colab_pseudogt.ipynb` on the capture (60 frames over the
     clip or per segment) and download `dtp_pgt_<name>.zip`.
   - *Model depth and alternative trackers*: `python scripts/make_colab_bundle.py <name>`,
     upload `colab_bundle.zip`, run `notebooks/colab_gpu_jobs.ipynb`, download
     `dtp_tracks.zip` and `dtp_depth.zip`.
   - *Import*: `python scripts/import_colab.py <zip> ...` checks every item (query points,
     frames, orthonormal poses), moves it into `cache/<name>/<segment>/` and records hashes
     in `cache/PROVENANCE_colab.json`.
5. **Everything else.** `python scripts/run_all.py <name>` (add `--skip demo` for a first
   look; add `--dry-run` to see what would run and what would be skipped for lack of
   inputs).
6. **Pooled design tables over all captures**: name all captures in one command, e.g.
   `python scripts/run_all.py cap01_14pro cap02_tabletop1 cap03_tabletop2 cap04_tabletop3 <name> --only points,solvers,chaining,pool`.
   `results/_pooled/optional/` and `results/_pooled/evaluation.md` always cover every
   capture found under `results/`.
7. Read `results/<name>/summary_default.md` first, then `results/_pooled/evaluation.md`;
   update the notes and the tables in `README.md` by hand (numbers only from files).
