# Demo videos: progressive reconstruction and 3D tracks

**In short.** How the two demo videos per segment are rendered, and what the stills show:
cap04 and cap01 demonstrate the pipeline working, cap02 and cap03 make the pose failure
visible as overlapping copies of the table.

Proposal items covered: "a video demo showing progressive 3D reconstruction by fusing depth
maps with the estimated poses, with the camera trajectory overlaid on the reconstructed
scene" and the optional "visualization of the 3D tracks used for pose estimation".

## Files

| file | what it is |
|---|---|
| `dtp/fusion.py` | `clean_depth` (the default range / confidence / edge masks as dense maps), `auto_voxel_size`, `TSDFVolume` (sparse TSDF in numpy: `integrate` one frame, `surface` returns oriented coloured points) |
| `dtp/viz.py` | software renderer: `ViewCamera`, `look_at`, `ViewPath` (view fitted to the scene), `Renderer` (splats, lines, frustum, 3D tracks, inset, text), `draw_tracks_2d`, `title_card`, `solver_point_labels`, `scene_up`, `scene_heading`, `to_world`, `lambert`, `frustum_segments` |
| `scripts/make_demo.py` | the one command |
| `tests/test_dtp_fusion_viz.py` | 14 synthetic tests |
| `results/<capture>/demo/` | the two videos per segment, three stills per segment, `demo_<segment>.json` (all committed) |

## Commands (from the repository root)

```
python scripts/make_demo.py cap01_14pro                    # all segments, both videos (1.5 to 2 min per cap01 segment)
python scripts/make_demo.py cap01_14pro --segment hard --variants fusion
python scripts/make_demo.py <capture> --max-frames 60      # quick look
```

Options: `--segment a b`, `--variants fusion,tracks`, `--size 1280x720`, `--stride n`,
`--voxel metres`, `--up gravity|camera`, `--max-frames n`. A new capture needs only its
`configs/<capture>.json` and tracks in the cache (as for `run_pipeline.py`). Without any
pseudo-GT the script prints a message, shows ARKit only and says so on the title card; a
segment without tracks is skipped with a message.

## Which poses are used

The script calls `load_segment` and `run_on_data` with the default config, the same code
path as `run_pipeline.py`. Those poses, and only those, place the depth maps. Each
`demo_<segment>.json` records the resolved config, the path and SHA-256 of
`results/<capture>/<segment>/traj_default.npz` and the largest absolute difference between
that file and the poses used: 0.0 in all six JSON files.

References are drawn as thin lines on top of the thick orange estimate: the primary
pseudo-GT (Pi3X) in violet with a dot per sampled frame, Sim3-aligned to the estimate, and
ARKit in cyan, SE3-aligned. The alignment is for display only. Neither is ground truth and
neither touches the fusion. The numbers on the card and in the legend come from
`dtp.pipeline.evaluate` (pseudo-GT after Sim3, ARKit after SE3) and equal
`results/<capture>/summary_default.md`.

## What each output shows

* `demo_<seg>_fusion.mp4` (1280x720, 15 fps): 3 s title card (capture, segment, method,
  ATE and 1 s RPE against every available reference, fusion settings); then the
  reconstruction growing while the estimated trajectory and current camera pyramid move
  through it, RGB frame inset top right, the view turning slowly from -15 to +15 degrees;
  then a 1 s hold and a 5 s swing of +/-40 degrees around the finished reconstruction
  (24 s for a 450-frame cap01 segment).
* `demo_<seg>_tracks.mp4`: the same reconstruction in grey. At each frame b, the points
  shared by the pair (a, b) that gave that frame's pose are drawn at their 3D position
  (LiDAR-lifted camera point moved to the world with the estimated pose): green if RANSAC
  kept them, red if RANSAC rejected them, with the last 8 frames as a 3D tail. The inset
  shows the same points and colours with 8-frame 2D tails. Points that failed the filters
  are not drawn at all. The legend gives the counts for the current pair.
* `still_<seg>_progress.png`: the fusion frame at 25, 50, 75 and 100 % of the clip.
* `still_<seg>_final.png`: finished reconstruction with the whole trajectory, no inset.
* `still_<seg>_tracks.png`: the tracks view at 60 % of the clip.
* `demo_<seg>.json`: trajectory provenance, config, metrics, fusion / view / video settings,
  inlier statistics, output names.

How the inlier colours are obtained: the pipeline stores only inlier counts, so
`viz.solver_point_labels` solves every pair again with the same points, settings and seed.
The recomputed inlier count equals the pipeline's on every pair of every segment
(`tracks.pairs_with_inlier_count_equal_to_pipeline` in the JSON; table below).

## Settings and the rules that replace hard-coded scene scale

| quantity | rule |
|---|---|
| depth masks | pipeline defaults from the configs: LiDAR confidence >= 2, depth < 4.5 m, 3x3 neighbourhood agrees within 5 % (grown by `edge_px` = 2) |
| voxel | 1.5 depth-pixel footprints at the median valid depth (`median z / fx`), rounded to 1 mm, clipped to 3 mm .. 5 cm; 24 evenly spaced frames are sampled |
| truncation | max(4 voxels, 2 cm) |
| far pixels | a pixel whose footprint exceeds the voxel sends up to 4 x 4 rays when voxels are allocated |
| surface | zero crossings between neighbouring voxels, both seen at least twice |
| view | looks along the mean camera heading, 38 degrees down; distance = smallest that keeps 96 % of a coarse cloud and all trajectory positions inside the overlay-free area for every azimuth used |
| camera pyramid | 5 % of the view distance |
| stride | every `round(fps / 15)`-th frame is rendered (2 at 30 fps); every frame is fused |

"Up" for the picture: the pipeline's world is the first camera frame and has no gravity
direction. By default (`--up gravity`) the up direction is the phone's gravity vector at
the first frame, read from the first row of the capture's odometry. This is one direction
used to orient the picture; no reference pose enters the reconstruction. `--up camera`
uses only the estimate (mean top-of-image direction of the cameras), which is tilted by
the mean camera pitch (about 17 degrees on cap01_14pro).

## Numbers per segment

From the six `demo_<segment>.json` files. Render time on the laptop CPU.

| capture / segment | voxel (mm) | truncation (cm) | median depth (m) | surface points | view distance (m) | video frames (15 fps) | render time (s) | inlier / rejected observations | pairs whose recomputed inlier count equals the pipeline's |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| cap01_14pro / easy | 10 | 4.0 | 1.19 | 297k | 7.32 | 361 | 93 | 249,242 / 14,141 | 449 of 449 |
| cap01_14pro / medium | 11 | 4.4 | 1.33 | 511k | 8.62 | 361 | 115 | 189,015 / 12,918 | 449 of 449 |
| cap01_14pro / hard | 13 | 5.2 | 1.57 | 386k | 10.11 | 361 | 96 | 229,810 / 27,593 | 449 of 449 |
| cap02_tabletop1 / full | 3 | 2.0 | 0.26 | 4,049k | 4.36 | 559 | 1026 | 729,288 / 5,714 | 845 of 845 |
| cap03_tabletop2 / full | 3 | 2.0 | 0.30 | 3,112k | 4.24 | 448 | 667 | 372,139 / 5,759 | 623 of 623 |
| cap04_tabletop3 / full | 5 | 2.0 | 0.55 | 1,348k | 5.15 | 456 | 391 | 447,182 / 5,659 | 639 of 639 |

Numbers on the cards (references, not ground truth): ATE vs Pi3X after Sim3 / vs ARKit
after SE3 of 4.39 / 2.48, 3.31 / 3.71, 3.86 / 8.65 cm on cap01 easy / medium / hard;
5.60 / 7.26 on cap02; 4.43 / 5.40 on cap03; 1.67 / 1.69 on cap04.

- The scale rules give voxels of 10 to 13 mm on the room clip and 3 / 3 / 5 mm on the
  tabletop clips (cap02 and cap03 sit on the 3 mm lower clip); no scene scale was
  hard-coded or adjusted per clip.
- **Cost.** With 3 mm voxels and everything within the 4.5 m depth limit fused, cap02
  produces 4.0 million surface points and takes 17 minutes to render (cap03 11 minutes,
  cap04 6.5 minutes) against about 1.5 to 2 minutes per cap01 segment. Start-up takes 40
  to 60 s per cap01 segment, mostly sequential decoding of the video up to the segment's
  first frame.
- **The view rule fits the whole fused cloud, not the table.** The background of the
  room is within the depth limit, so the view distance is 4.2 to 5.2 m for scenes whose
  subject is 0.25 to 0.5 m from the camera; the table and the trajectory fill only the
  middle of the frame. A tighter depth limit in `configs/<capture>.json` would change the
  pipeline's point filter as well, so it was not touched.
- The 3D-tracks videos have far fewer red (rejected) points on the tabletop clips: 0.8 /
  1.5 / 1.2 % of the shared observations are rejected by RANSAC on cap02 / cap03 / cap04
  against 5.4 / 6.4 / 10.7 % on cap01 easy / medium / hard.

## What the stills show

The demo shows the pose errors, as intended: cap04 and cap01 demonstrate the pipeline
working, cap02 and cap03 demonstrate the failure. A viewer should be told which is which.

* cap04 (`still_full_final.png`): the table top with the three objects is clean and
  readable, the camera loop sits above it, and the Pi3X and ARKit lines lie on the
  estimate. This matches its numbers (1.67 cm).
* cap02: the table top appears as several overlapping, mutually tilted sheets rather
  than one plane, and the Pi3X line visibly leaves the estimate. This is the rotation
  drift measured in `results/_pooled/design/chaining.csv` (65 degrees at the end of the
  clip) made visible; there is no free-space carving, so every wrongly placed copy stays.
  In cap02's `still_full_tracks.png` (frame 509, pair 505 -> 508) 551 of 552 shared
  points are inliers; most of them sit on the uniformly coloured table mat and on a
  strip of background at the image edge. That is a description of one frame, not a
  diagnosis: the view does not by itself show why the pose is off.
* cap03: the same effect, weaker (two to three sheets; end rotation drift 50 degrees).
* cap01 easy: a row of chairs, the table top and the carpet are clearly recognisable;
  the trajectory runs along the chairs. The far wall is a broken strip (LiDAR confidence
  filter). The scene is long and thin, so it fills only a band of the frame. The Pi3X
  line leaves the estimate visibly at the start; the ARKit line mostly hides inside the
  orange line.
* cap01 hard: three rows of desks with chairs, clearly readable; the floor under the
  desks is dotted (surfaces seen at a grazing angle).
* cap01 medium: the camera turns by 76 degrees, so the oblique view shows a wall, a desk
  and floor from an unusual side; it is the least easy to read, and part of the scene
  runs under the title bar in the final still.

## Limitations

* The surface is drawn as points (splats), not a mesh; close up it looks blocky.
* No free-space carving: a surface placed wrongly by a bad pose stays as a ghost. That
  is deliberate, the demo should show pose errors, but nothing removes sensor outliers.
* Colour is the RGB frame resized to the depth map, assuming both share one field of
  view (true for Stray Scanner).
* The 3D track points use the per-frame LiDAR depth, so their tails show depth noise as
  well as pose error; the two cannot be told apart in the picture.
* With `--max-frames` the metrics on screen are still those of the whole segment.
* Fonts are OpenCV's built-in ones (ASCII only).
* Video encoding uses `imageio-ffmpeg` from the venv (falls back to OpenCV's mp4v). The
  videos were not re-encoded or edited after rendering.
