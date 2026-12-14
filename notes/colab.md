# The Colab path: heavy models on a cloud GPU

**In short.** How to produce the GPU model outputs on Colab (A100 40 GB) and import them
into `cache/`. Everything after the model outputs runs on a laptop CPU.

Everything in this repository after the model outputs runs on a laptop CPU. The model outputs
themselves need a GPU: pseudo ground truth poses (Pi3X, VGGT, MapAnything), the
alternative trackers (BootsTAPIR, LocoTrack), model depth (PromptDA, Video Depth
Anything), and CoTracker3 if the laptop is too slow for it. This note is the procedure
for producing them on Google Colab and bringing them back, written for a teammate with a
new recording.

## What is in the repository for this

| file | where it runs | what it does |
|---|---|---|
| `notebooks/colab_pseudogt.ipynb` | Colab | one capture folder on Drive in; `traj_pgt_{pi3x_k,vggt,mapanything_k,mapanything_kd}.npz` per segment out, already in the cache format, zipped as `dtp_pgt_<capture>.zip` |
| `scripts/make_colab_bundle.py` | laptop | writes `colab_bundle.zip`: the repository's code, the captures' configs, and per segment the query points of the CoTracker3 tracks |
| `scripts/colab/setup_colab.py` | Colab (from the bundle) | copies the captures from Drive, clones the model code at pinned commits, installs the missing pip packages, writes stub `tracks.npz` files |
| `scripts/colab/run_colab.py` | Colab (from the bundle) | runs `track_alt.py` / `infer_depth.py` (/ `track.py`) per capture, records runtime and peak GPU memory, zips the outputs to Drive |
| `notebooks/colab_gpu_jobs.ipynb` | Colab | mounts Drive, unpacks the bundle, calls the two scripts above, says what to download |
| `scripts/import_colab.py` | laptop | unpacks the downloaded zips, checks every item, moves it into `cache/`, records hashes in `cache/PROVENANCE_colab.json` |
| `tests/test_dtp_colab.py` | laptop | bundle -> stub round trip, the checks of the importer, on synthetic data |

Why a bundle of query points and not the tracks: `track_alt.py` only needs to know where
and when each CoTracker3 track started, and `infer_depth.py` only needs the segment's
frame list. That is a few hundred kilobytes for all six segments; the tracks are about
20 MB per segment. On Colab the query points are written back as a *stub* `tracks.npz`
(marked in its `meta`), which is never downloaded and never accepted by the importer.

## Procedure for a new capture

All laptop commands from the repository root with the repository's Python (`.venv/bin/python`); `<name>` is the capture name.

1. **Record** with Stray Scanner on an iPhone with LiDAR; export the recording folder
   (`rgb.mp4`, `odometry.csv`, `depth/`, `confidence/`).
2. **Data and config.** Copy the folder to `data/<name>/` and write
   `configs/<name>.json` with the keys of `configs/cap04_tabletop3.json`: `capture`
   (path relative to the repository root), `device`, `segments` (name -> `start`
   inclusive, `end` exclusive, in video frames), `depth` limits. For one segment over the
   whole clip call it `full` with `start` 0 and `end` the number of video frames; check
   that number with

   ```
   python -c "from dtp import io; c = io.load_stray('data/<name>'); print(len(c), c.video_offset)"
   ```

   It also prints the first-frame offset (1 for iPhone exports), which the pseudo-GT
   notebook must report as well.
3. **Upload the capture to Google Drive**, as a folder or as `<folder>.zip`. The Drive
   name may differ from `<name>` (ours did: `cap02_14pro` on Drive for `cap02_tabletop1`).
4. **CoTracker3 tracks**, one of:
   - on the laptop: `python scripts/track.py <name>` (GPU or Apple MPS; the cached
     tracks, made with an earlier implementation of the same step, took 12 to 31 minutes
     per segment on MPS, `runtime_s` in their `meta`; the script itself has been run end
     to end on a Colab A100 only, 150 s for 640 frames, and not on the laptop);
   - on Colab: the `cotracker` job in step 7. Then `colab_bundle.zip` is made before any
     tracks exist, and the segment is listed in it without a query set.
5. **Pseudo ground truth.** Open `notebooks/colab_pseudogt.ipynb` in Colab (A100). In the
   configuration cell set `CAPTURE = "<name>"`, `DRIVE_CAPTURE` to the Drive path, and
   either leave `SEGMENTS_JSON` empty (60 frames over the whole clip, written as segment
   `full`) or paste the contents of `configs/<name>.json` (60 frames inside each
   segment). Run all cells. Look at the reference-against-reference ATE matrix and the
   top view at the end. Download `dtp_colab_out/dtp_pgt_<name>.zip` from Drive.
6. **Bundle.** `python scripts/make_colab_bundle.py <name>` (several captures can be
   named) and upload `colab_bundle.zip` (written at the repository root) to Drive.
7. **GPU jobs.** Open `notebooks/colab_gpu_jobs.ipynb` in Colab. In the configuration
   cell set `DRIVE_NAMES = {"<name>": "<Drive folder>"}` if the names differ and `JOBS`
   (`trackers,depth`; add `cotracker` if step 4 was skipped). Run all cells. Download
   `dtp_colab_out/dtp_tracks.zip` and `dtp_colab_out/dtp_depth.zip` from Drive
   (`colab_report.json` is inside both).
8. **Import.**

   ```
   python scripts/import_colab.py ~/Downloads/dtp_pgt_<name>.zip ~/Downloads/dtp_tracks.zip ~/Downloads/dtp_depth.zip
   ```

   Add `--dry-run` first to see the verdicts without moving anything. Items that fail a
   check are listed with the reason and left out; items already in the cache are refused
   unless `--overwrite` is given; the exit code is 1 if anything was rejected or refused.
   If the tracks came from Colab (`cotracker` job), `tracks.npz` is in `dtp_tracks.zip`
   and is imported first, so the other items are checked against it.
9. **Everything else.** `python scripts/run_all.py <name>`
   (`--dry-run` shows what would run and what would be skipped for lack of inputs;
   `--skip demo` for a first look). For pooled design tables over all captures name them
   all in one command.

Each Colab step is optional. Without pseudo-GT the evaluation falls back to ARKit only;
without model depth or alternative tracks `run_all.py` skips the matching experiment.

## What the importer checks

| item | check |
|---|---|
| `tracks_<tracker>.npz` (`tapir`, `locotrack`, `cotracker3_offline`) | same shape, same frames, same query frames and same query pixels (within 0.001 px) as the local `tracks.npz`; finite |
| `tracks.npz` (from the `cotracker` job) | not a stub; frames equal to the segment in the capture config |
| `depth_<model>/` (`depth_promptda`, `depth_vda`, `depth_vda_large`) | `frame_idx` equal to the frames of the segment's tracks (of the config if there are no tracks); one float depth map and one 3x3 K per frame; finite, non-negative, not all zero (about 20 frames sampled) |
| `traj_pgt_*.npz` | `T_wc` (M,4,4) finite, last row 0 0 0 1, rotations orthonormal within 1e-6 with determinant +1; `frame_idx` increasing and inside the config's segment; `metric` present |

Run on the cached files of the four captures (12 tracker files, 24 pose files, 12 depth
folders), the importer's checks pass on all of them.

## What was measured in this project

Every figure is from a file: `notes/provenance/colab_extra_report.json` ("extra"; one
Colab A100 40 GB session), `notes/provenance/PROVENANCE_colab.json` ("provenance"; the
earlier A100 session; both are versioned copies of the files in `cache/`),
the `meta` of `cache/<capture>/<segment>/tracks.npz`, the `info` of `traj_pgt_*.npz`
and the `notes.json` of the depth folders.

**Units and how each figure was measured.** GB = 10^9 bytes for PyTorch-reported
figures; MiB = 2^20 bytes for nvidia-smi figures (device-wide); the laptop figure
(`mps_peak_gb` in the tracks' `meta`) is given as recorded, its unit was not recorded.
The figures are not the same quantity:

- *allocated* / *reserved*: `torch.cuda.max_memory_allocated` / `max_memory_reserved`
  inside the process, in the unit of the JSON keys (`allocated_gb`, `reserved_gb`).
  Allocated is what the tensors needed; reserved also contains blocks PyTorch keeps
  cached and could give back, so it is an upper bound.
- *device-wide*: the peak that `nvidia-smi` showed for the whole GPU, in **MiB**
  (1 MiB = 2^20 bytes). It is close to "reserved". 27 884 MiB = 27.2 GiB = 29.2 GB;
  4 266 MiB = 4.17 GiB = 4.47 GB; 6 791 MiB = 6.63 GiB = 7.12 GB; 3 796 MiB = 3.71 GiB
  = 3.98 GB.
- *MPS*: `mps_peak_gb` in `meta["stats"]` of the cached CoTracker3 tracks, recorded by
  the tracking run on the laptop, as recorded (unit not recorded).

| model (as run) | clip | peak memory | how measured | runtime | device | fits 24 GB |
|---|---|---|---|---|---|---|
| CoTracker3 online, the cached tracks of all six segments (pipeline default; earlier implementation, `notes/data_and_cache.md`) | 450 to 846 frames, 2863 to 3000 points | 4.49 to 6.39 GB (4.49 hard, 4.70 cap03, 4.86 cap04, 5.11 easy, 5.57 medium, 6.39 cap02) | MPS (`mps_peak_gb`, tracks `meta`) | 736 to 1846 s (`runtime_s`, same place) | laptop, Apple MPS | yes |
| CoTracker3 online, `scripts/track.py` end to end | cap04, 640 frames, 2947 points | 3 796 MiB | device-wide (extra, E) | 149.8 s | A100 | yes |
| BootsTAPIR (`track_alt.py`) | cap02, 846 frames, 2863 points (the longest clip) | 16.71 GB allocated; reserved 27.43 GB uncapped, 23.39 GB with the process capped at 24 GB | torch (extra, A and F) | 59.9 s | A100 | yes: the capped run finished and reproduced the saved tracks (largest difference 0.00061 px, no visibility flag differs) |
| LocoTrack (`track_alt.py`) | same clip | 17.48 GB allocated; reserved 28.46 GB uncapped, 23.94 GB capped at 24 GB | torch (extra, A and F) | 38.9 s | A100 | yes: capped run identical to the saved tracks (0.0 px) |
| BootsTAPIR + LocoTrack, the original job over all six segments | peak from the longest clip | 27 884 MiB | device-wide (provenance) | not recorded | A100 | this is PyTorch's reserve, see the two rows above |
| CoTracker3 offline, same queries | six segments, query batch 500 (cap01), 250 (cap03, cap04), 120 (cap02) | 26.23 to 28.52 GB allocated, 36.22 to 41.84 GB reserved | torch (extra, C) | 19.1 to 67.6 s | A100 | **no** as run; a smaller query batch was not tested |
| PromptDA (ViT-L, 1008x756, LiDAR prompt) + Video Depth Anything Base, one job | cap02 to cap04 | 4 266 MiB, both models together | device-wide (provenance) | PromptDA 0.19 s per frame (117 to 158 s per clip), VDA Base 0.06 s per frame (36 to 49 s per clip) (`notes.json`) | A100 | yes |
| Video Depth Anything Large (ViT-L), metric, streaming | all four captures | 6 791 MiB | device-wide (extra, D) | 69.6 / 78.5 / 89.4 s for cap03 / cap04 / cap02, 181.1 s for the three cap01 segments | A100 | yes |
| VGGT-1B, pseudo-GT | 60 frames at 518x392 | 11.2 GB allocated | torch, in the notebook kernel (extra, `pseudo_gt_peak_gpu_gb_60_frames`) | 4.1 s per clip (`info` of the pose files) | A100 | yes |
| Pi3X (images + K), pseudo-GT | 60 frames | 17.42 GB allocated | same | 3.3 s | A100 | yes |
| MapAnything (each of its two modes), pseudo-GT | 60 frames | 25.85 GB allocated | same | 15.6 to 15.8 s | A100 | **no** as run; fewer frames were not tried on the new clips |

Reading these numbers:

- **What fits.** Every model that the main pipeline and the proposal's required
  evaluation use fits in 24 GB as measured: CoTracker3 online, Pi3X, VGGT, PromptDA,
  Video Depth Anything (Base and Large), BootsTAPIR and LocoTrack. Two things did
  **not** fit as run and were not re-run smaller: MapAnything at 60 frames (25.85 GB
  allocated) and offline CoTracker3 at the query batches used (26.2 to 28.5 GB
  allocated).
- **The 27 884 MiB recorded for the two trackers is PyTorch's reserve, not what they
  need.** It is the device-wide peak (27.43 and 28.46 GB reserved in the
  re-measurement). The tensors need 16.7 and 17.5 GB, and with the process limited to
  24 GB (`torch.cuda.set_per_process_memory_fraction`, default batches) both trackers
  ran on the longest clip and reproduced the saved tracks.
- A point batch of 64 does not lower the allocation (16.72 and 17.82 GB) and, for
  LocoTrack, does not reproduce the saved tracks exactly (99th percentile of the
  difference 0.21 px, largest 131 px, 0.007 % of visibility flags differ), so the
  default batch stays.
- The offline CoTracker3 run halved its query batch whenever it ran out of memory, so
  its batch sizes (500 / 250 / 120) are what a 40 GB card allowed, not a tuned setting.
- `scripts/track.py` end to end took 150 s for 640 frames on the A100, against 1171 s
  for the cached tracks of the same clip on the laptop's MPS.
- The cap01 pose files (45 frames per segment) come from an earlier session without a
  memory record; the three pseudo-GT figures are for the new clips at 60 frames.

The numbers are recorded with the outputs: every `traj_pgt_*.npz` written by the
notebook as it stands carries model, weights, code commit, frame count, runtime and
`torch.cuda.max_memory_allocated` in `info` (the existing pose files predate the last
three fields), and `colab_report.json` carries GPU, model commits, runtime and
device-wide peak memory per job and capture.

Pinned model code (`scripts/colab/setup_colab.py`): tapnet `730cda1c`, LocoTrack
`3385a233`, PromptDA `9161547c`, Video-Depth-Anything `4f5ae231`, co-tracker `82e02e80`
(pip). Extra pip packages Colab lacked: `einops`, `easydict`, `einshape` (from GitHub).
The pseudo-GT notebook installs MapAnything, VGGT and Pi3 from the head of their
repositories and records the commit it got.

## Pitfalls we hit

- **Drive mount needs a click.** `drive.mount` opens a consent dialog; after every
  runtime restart it has to be confirmed again, so a notebook cannot be left to restart
  and continue by itself.
- **A restarted runtime is empty.** `/content` is wiped: the cloned model code, the pip
  installs, the copied captures and any output not yet on Drive are gone. Run every cell
  again; `setup_colab.py` skips what is already there, and `run_colab.py` copies the zips
  to Drive as its last step, so do not stop it before that.
- **Folders that do not exist.** Unzipping into a folder that does not exist yet fails;
  `setup_colab.py` creates every folder it writes to (tested).
- **`pkill -f` kills its own shell.** `!pkill -f track_alt.py` in a Colab cell matches
  the shell that runs the command, because the pattern is in that shell's command line.
  Interrupt the cell instead, or write the pattern so that it does not match itself:
  `pkill -f "[t]rack_alt.py"`.
- **zsh does not split variables.** On the laptop, `CAPS="cap02 cap03"; run_all.py $CAPS`
  passes one argument `"cap02 cap03"` in zsh (bash would pass two). Type the names out,
  or use an array: `caps=(cap02 cap03); run_all.py $caps`.
- **One capture or several.** `run_all.py`, `evaluate.py`, `failure_analysis.py`,
  `pool_optional.py` and `make_colab_bundle.py` take several captures; `track.py`,
  `track_alt.py`, `infer_depth.py`, `run_pipeline.py` and `make_demo.py` take exactly
  one, so loop over captures for those
  (`run_colab.py` does that on Colab). `import_colab.py` takes zip files, not captures.
- **Half-precision poses are not rotations.** Pi3X output deviated from orthonormal by up
  to 1e-3. The notebook projects every rotation onto the nearest rotation matrix before
  saving and records the deviation; the importer rejects a pose file that is not
  orthonormal within 1e-6.
- **The first video frame.** iPhone exports have one video frame fewer than depth maps;
  video frame `k` belongs to depth / odometry row `k + 1`. The notebook applies the rule
  of `dtp.io.load_stray` and prints the offset; compare it with the laptop's (step 2).
- **Reading a capture straight from Drive is slow** (thousands of small PNGs).
  `setup_colab.py` copies it to the runtime's disk once; a `.zip` on Drive is faster.

## Validation and limits

- Run on the laptop: the tests; the bundle for all four captures (query sets identical to
  the ones used on Colab for the cached outputs, same `tracks.npz` hashes);
  `setup_colab.py` and `run_colab.py` in a scratch folder with the model steps skipped;
  the non-model cells of the pseudo-GT notebook on `cap04_tabletop3` (whole clip, 60
  frames) and `cap01_14pro` (segment `easy`, 45 frames) with stand-in poses: the sampled
  frames equal those of the cached pose files, and offset, ARKit poses, intrinsics and
  LiDAR maps equal what `dtp.io.load_stray` returns; the importer in `--dry-run` on the
  resulting zips and on the cached files.
- **Run on a GPU (Colab A100), with this repository's scripts:** `track_alt.py` for the
  BootsTAPIR / LocoTrack tracks of all four captures and `infer_depth.py` for the
  PromptDA / VDA Base depth of the three tabletop captures
  (`notes/provenance/PROVENANCE_colab.json`), `infer_depth.py --vda-encoder vitl` for
  `depth_vda_large/`, and `track.py` end to end on cap04
  (`notes/provenance/colab_extra_report.json`, entry E: exit status 0, tracks written,
  shipped as `tracks_fromscratch.npz`). The offline CoTracker3 tracks were made in the
  same session with code that is not part of the repository. Which cached files were
  produced how is listed in `notes/data_and_cache.md`.
- **Not established from the files:** whether the two notebooks were run cell by cell
  exactly as they stand. Their Drive paths, the `cotracker` job of `run_colab.py`, the
  commit lookup for pip-installed models and the `nvidia-smi` polling are therefore
  to be treated as untested; expect to fix small things on the first run.
- `tracks_fromscratch.npz` is listed as *rejected* in the import record
  (`PROVENANCE_colab.json`: its 2947 points differ from the 2923 of the local
  tracks, which the importer's same-shape check for alternative tracks refuses, as it
  should for a file that is not on the same query points). The file is in the cache
  all the same, so it was copied by hand and has no hash in the import record; its SHA-256 is in
  `notes/provenance/tracks_fromscratch_sha256.json`.
- The BootsTAPIR / LocoTrack tracks and the tabletop PromptDA / VDA Base depth were
  brought into the cache by hand before `import_colab.py` existed; their record is the
  top part of `PROVENANCE_colab.json`. Imports made with the script are appended under
  `imports`.
