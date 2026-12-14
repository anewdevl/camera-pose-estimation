# Optional deliverables: depth sources, other trackers, ICP refinement

**In short.** Four optional studies — PromptDA, Video Depth Anything, other trackers, ICP.
None changes the default pipeline; each is a comparison with its own caveats.

Covers four of the proposal's optional items (the fifth, visualising the 3D tracks, is
part of the demo, `notes/demo.md`):

1. PromptDA refinement of the LiDAR depth, and its effect on pose accuracy.
2. A monocular depth baseline (Video Depth Anything, Base and Large) on the same clips,
   compared with LiDAR.
3. Other point trackers (BootsTAPIR, LocoTrack, and CoTracker3 in offline mode) against
   the online CoTracker3 default, plus one run of `scripts/track.py` from scratch.
4. ICP refinement of the solved poses, as an extra step after the first solve.

Every number is copied from a file under `results/<capture>/optional/` or
`results/_pooled/optional/` (written by `scripts/pool_optional.py`: per-variant mean,
median, wins / losses / ties against the default row, one matrix per metric with all six
segments, and for chosen pairs of variants the per-segment ATE difference next to that
segment's reference noise floor). **Pseudo-GT (Pi3X) and ARKit are references, not
ground truth.** Six segments, no significance claims; read per-segment values and
wins / losses. The reference noise floor (Sim3 ATE between Pi3X and ARKit) is 2.81 /
0.88 / 2.13 / 0.42 / 0.28 / 0.59 cm on cap01 easy / medium / hard, cap02, cap03, cap04
(`results/_pooled/evaluation.md`).

## Files

| file | what |
|---|---|
| `dtp/depth_sources.py` | scale alignment of model depth to LiDAR (clip / frame / frame + shift), depth accuracy against LiDAR, model-depth folder format |
| `dtp/icp.py` | guarded point-to-plane ICP between two depth maps; refinement of a whole trajectory |
| `dtp/trackers.py` | BootsTAPIR / LocoTrack wrappers on the CoTracker3 query points |
| `scripts/exp_depth.py` | items 1 and 2 |
| `scripts/exp_trackers.py` | item 3 |
| `scripts/exp_icp.py` | item 4 |
| `scripts/infer_depth.py` | run PromptDA / VDA (Base by default, `--vda-encoder vitl` for Large) on a capture; run on a Colab A100 |
| `scripts/track_alt.py` | run BootsTAPIR / LocoTrack on a capture; run on a Colab A100 |
| `scripts/optional_common.py` | table / figure helpers shared by the three `exp_*.py` scripts |
| `tests/test_dtp_optional.py` | 18 synthetic tests |

## Commands (from the repository root)

```
python scripts/exp_depth.py    cap01_14pro   # ~11 min on the laptop
python scripts/exp_icp.py      cap01_14pro   # ~1 min
python scripts/exp_trackers.py cap01_14pro   # ~30 s per tracker

# model outputs for a new capture (GPU; run on a Colab A100, see notes/colab.md)
python scripts/infer_depth.py <capture>      # writes cache/<capture>/<seg>/depth_{promptda,vda}
python scripts/track_alt.py   <capture>      # needs cache/<capture>/<seg>/tracks.npz
```

All take `--segments`. A missing model-depth folder, tracks file or pseudo-GT is skipped
with a message and the rest still runs. Outputs: `results/<capture>/optional/
{depth,depth_accuracy,icp,icp_pairs,trackers}.csv`, `{depth,icp,trackers}.md`, `.png`.
Which cached model outputs were produced how is in `notes/data_and_cache.md`.

## What was fixed before looking at results

- Depth variants: `lidar`, `promptda`, `promptda+lidarconf`, `vda_raw`, `vda_clip`,
  `vda_frame`, `vda_frame_affine` (definitions at the top of `exp_depth.py`). No VDA
  variant uses a confidence map. Alignment uses LiDAR pixels with confidence 2 and depth
  below the capture's limit; a frame with fewer than 100 such pixels would fall back to
  the clip scale (this never happened).
- Tracker variants: the tracks files in the cache, default pipeline, same query points.
- ICP: point-to-plane with projective association, every 2nd pixel, 5 cm / 30 degree
  match gates, at most 20 iterations, directions with an eigenvalue below 1 % of the
  largest not updated. Guard: overlap >= 0.30, overlap may drop by at most 0.02, plane
  RMSE may rise by at most 5 %, pose change at most 5 cm and 2 degrees. The guard values
  were taken from an earlier ICP implementation and not changed.
- Nothing was changed after seeing results, with one exception in the *tests*: the
  synthetic ICP scene is rendered at the LiDAR's 256x192 (at 128x96 depth-map creases
  bias a correct pose by about 1 mm). No experiment parameter was touched.
- Added after the first results were known: the offline CoTracker3 tracks, the
  Video Depth Anything Large variants (`vda_large_*`) and the `track.py` run from
  scratch.

## 1. PromptDA refinement

ATE vs Pi3X, Sim3, cm (`results/_pooled/optional/depth.md`):

| variant | cap01 easy | medium | hard | cap02 | cap03 | cap04 | mean | W/L/T vs lidar |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| lidar | 4.39 | 3.31 | 3.86 | 5.60 | 4.43 | 1.67 | 3.88 | reference |
| promptda | 4.47 | 2.97 | 5.18 | 6.29 | 4.59 | 2.04 | 4.26 | 1/5/0 |
| promptda+lidarconf | 4.65 | 3.58 | 5.00 | 6.37 | 4.68 | 2.35 | 4.44 | 0/6/0 |

cap01 detail (`results/cap01_14pro/optional/depth.md`):

| segment | variant | ATE pgt Sim3 cm | RPE step cm / deg | ATE ARKit SE3 cm | ATE ARKit Sim3 cm | points / frame |
|---|---|---:|---:|---:|---:|---:|
| easy | lidar | 4.39 | 1.59 / 0.331 | 2.48 | 2.11 | 620 |
| easy | promptda | 4.47 | 1.69 / 0.406 | 2.38 | 2.33 | 790 |
| easy | promptda+lidarconf | 4.65 | 1.65 / 0.367 | 2.51 | 2.49 | 621 |
| medium | lidar | 3.31 | 1.42 / 0.470 | 3.71 | 3.67 | 312 |
| medium | promptda | 2.97 | 1.35 / 0.424 | 3.08 | 3.06 | 404 |
| medium | promptda+lidarconf | 3.58 | 1.39 / 0.469 | 3.80 | 3.78 | 314 |
| hard | lidar | 3.86 | 2.28 / 0.455 | 8.65 | 2.74 | 576 |
| hard | promptda | 5.18 | 2.46 / 0.495 | 6.93 | 3.61 | 681 |
| hard | promptda+lidarconf | 5.00 | 2.49 / 0.533 | 7.26 | 3.47 | 573 |

Reading:

- **PromptDA gives no consistent pose gain.** On cap02 / cap03 / cap04 neither variant is better than LiDAR against the
  pseudo ground truth, against ARKit after Sim3, or in RPE; the one exception is ARKit
  SE3 on cap03 (`promptda` 5.35 against 5.40 cm), a 0.05 cm difference far below the
  noise floor. The fair test of "refined depth values" is `promptda+lidarconf` (same point selection as LiDAR, about the same number of
  points): it is worse than LiDAR against Pi3X on 6 of 6 segments and against ARKit
  after Sim3 on 6 of 6; on RPE over one step it is 1 win / 5 losses (translation) and
  0 / 5 / 1 (rotation). The differences are small on cap01 (0.3 to 1.1 cm).
- `promptda` without the confidence filter keeps more points (on cap01 27 / 29 / 18 %
  more: 790 / 620, 404 / 312, 681 / 576 per frame). It wins only on cap01 medium against
  Pi3X (the segment with the fewest points). Against ARKit SE3 it is 4 wins / 2 losses,
  but that column is not shape alone: on cap01 hard it wins (8.65 -> 6.93 cm) because
  LiDAR's trajectory is about 7 % too small against ARKit and PromptDA's about 5 %
  (`scale vs ARKit` 1.080 vs 1.057); on cap02 it is clearly worse (9.81 against 7.26 cm)
  and its Sim3 scale onto ARKit is further from 1 than LiDAR's (0.579 against 0.692; on
  this clip that scale reflects under-recovered rotation, not path length,
  `notes/evaluation_failure_analysis.md`).
- PromptDA agrees with the LiDAR to about 2 % on cap01 (abs rel 0.015 to 0.021, 94 to
  98 % of pixels within 5 %) and reads about 1 cm farther (median ratio 1.007 to
  1.012). On the tabletop clips it reads *closer*: median ratio 0.977 / 0.986 / 0.991,
  bias -0.57 / -0.42 / -0.56 cm on cap02 / cap03 / cap04, with 83.9 / 92.7 / 93.8 % of
  pixels within 5 % of the LiDAR (`results/<capture>/optional/depth_accuracy.csv`). This
  is agreement with its own prompt, not accuracy.

## 2. Video Depth Anything baseline (Base and Large)

`vda_*` is the metric Base model, `vda_large_*` the metric Large model (ViT-L), both in
streaming mode; `raw` is the depth as predicted (monocular), `clip` / `frame` /
`frame_affine` are scaled to the LiDAR per clip, per frame, or per frame with a shift
(not run for Large). From `results/_pooled/optional/depth.md` and
`results/<capture>/optional/depth_accuracy.csv`:

| | cap01 easy | medium | hard | cap02 | cap03 | cap04 | mean |
|---|---:|---:|---:|---:|---:|---:|---:|
| raw depth / LiDAR depth, median: Base | 1.270 | 1.321 | 1.344 | 5.898 | 3.186 | 1.704 | |
| Large | 1.241 | 1.294 | 1.294 | 3.299 | 2.672 | 1.763 | |
| per-frame range of the Base ratio | 1.17-1.43 | 1.09-1.70 | 1.15-1.65 | 3.58-8.44 | 2.20-3.91 | 1.43-2.15 | |
| `vda_raw` scale, trajectory -> ARKit | 0.749 | 0.730 | 0.627 | 0.099 | 0.377 | 0.515 | |
| ATE vs Pi3X, Sim3, cm: lidar | 4.39 | 3.31 | 3.86 | 5.60 | 4.43 | 1.67 | 3.88 |
| vda_raw (Base) | 4.25 | 11.16 | 16.01 | 9.61 | 5.86 | 5.04 | 8.66 |
| vda_large_raw | 6.48 | 6.51 | 15.09 | 9.00 | 4.73 | 3.96 | 7.63 |
| vda_clip (Base) | 4.08 | 10.29 | 16.28 | 6.24 | 6.10 | 4.51 | 7.92 |
| vda_large_clip | 7.60 | 6.23 | 13.73 | 7.41 | 6.09 | 4.11 | 7.53 |
| vda_frame (Base) | 4.82 | 4.52 | 19.19 | 5.91 | 5.25 | 3.89 | 7.26 |
| vda_large_frame | 5.13 | 3.60 | 14.87 | 7.59 | 6.06 | 3.40 | 6.78 |
| RPE step, cm: lidar | 1.59 | 1.42 | 2.28 | 0.92 | 0.61 | 0.39 | 1.20 |
| vda_raw (Base) | 3.02 | 8.40 | 6.32 | 2.48 | 2.23 | 2.77 | 4.20 |
| vda_large_raw | 4.46 | 5.13 | 6.83 | 1.97 | 1.85 | 2.56 | 3.80 |
| vda_frame (Base) | 2.52 | 3.01 | 9.54 | 1.55 | 1.29 | 1.48 | 3.23 |
| vda_large_frame | 1.88 | 2.76 | 6.24 | 1.40 | 1.25 | 1.70 | 2.54 |
| ATE vs ARKit, SE3, cm: lidar | 2.48 | 3.71 | 8.65 | 7.26 | 5.40 | 1.69 | |
| vda_raw (Base) | 37.26 | 29.68 | 66.56 | 72.57 | 25.08 | 23.60 | 42.46 |
| vda_large_raw | 18.37 | 28.99 | 53.30 | 30.77 | 22.62 | 20.67 | 29.12 |
| failed pairs (lidar: 0 everywhere): vda_raw (Base) / vda_large_raw | 0 / 0 | 3 / 0 | 4 / 1 | 6 / 1 | 0 / 0 | 1 / 3 | |
| depth vs LiDAR after the per-frame fit, abs rel: Base / Large | 0.058 / 0.040 | 0.049 / 0.043 | 0.099 / 0.076 | 0.172 / 0.219 | 0.153 / 0.146 | 0.198 / 0.175 | |

Large minus Base in ATE against Pi3X, **bold** where it exceeds the segment's floor
(`results/_pooled/optional/depth.md`, last section):

| difference | cap01 easy | medium | hard | cap02 | cap03 | cap04 | above the floor: lower / higher; within |
|---|---:|---:|---:|---:|---:|---:|---:|
| vda_large_raw minus vda_raw | +2.22 | **-4.66** | -0.92 | **-0.62** | **-1.13** | **-1.07** | 4 / 0 / 2 |
| vda_large_clip minus vda_clip | **+3.52** | **-4.06** | **-2.55** | **+1.17** | -0.01 | -0.40 | 2 / 2 / 2 |
| vda_large_frame minus vda_frame | +0.31 | **-0.92** | **-4.32** | **+1.69** | **+0.81** | -0.49 | 2 / 2 / 2 |

cap01 detail, Base model (`results/cap01_14pro/optional/depth.md`):

| segment | variant | uses LiDAR | ATE pgt Sim3 cm | RPE step cm / deg | ATE ARKit SE3 cm | ATE ARKit Sim3 cm | scale vs ARKit | failed pairs |
|---|---|---|---:|---:|---:|---:|---:|---:|
| easy | lidar | - | 4.39 | 1.59 / 0.331 | 2.48 | 2.11 | 1.012 | 0 |
| easy | vda_raw | no | 4.25 | 3.02 / 0.752 | 37.26 | 3.14 | 0.749 | 0 |
| easy | vda_clip | 1 scale / clip | 4.08 | 3.00 / 0.671 | 5.73 | 2.97 | 0.958 | 0 |
| easy | vda_frame | 1 scale / frame | 4.82 | 2.52 / 0.646 | 6.13 | 2.95 | 0.954 | 0 |
| easy | vda_frame_affine | scale + shift / frame | 4.67 | 2.09 / 0.616 | 2.56 | 2.40 | 0.992 | 0 |
| medium | lidar | - | 3.31 | 1.42 / 0.470 | 3.71 | 3.67 | 1.007 | 0 |
| medium | vda_raw | no | 11.16 | 8.40 / 2.308 | 29.68 | 11.26 | 0.730 | 3 |
| medium | vda_clip | 1 scale / clip | 10.29 | 7.24 / 1.144 | 10.45 | 10.45 | 0.997 | 2 |
| medium | vda_frame | 1 scale / frame | 4.52 | 3.01 / 0.971 | 4.93 | 4.79 | 0.985 | 0 |
| medium | vda_frame_affine | scale + shift / frame | 4.00 | 3.01 / 0.966 | 4.53 | 4.07 | 0.974 | 0 |
| hard | lidar | - | 3.86 | 2.28 / 0.455 | 8.65 | 2.74 | 1.080 | 0 |
| hard | vda_raw | no | 16.01 | 6.32 / 1.632 | 66.56 | 15.00 | 0.627 | 4 |
| hard | vda_clip | 1 scale / clip | 16.28 | 6.64 / 1.641 | 23.54 | 15.23 | 0.859 | 3 |
| hard | vda_frame | 1 scale / frame | 19.19 | 9.54 / 1.791 | 20.28 | 17.28 | 0.911 | 1 |
| hard | vda_frame_affine | scale + shift / frame | 21.37 | 6.46 / 1.574 | 20.04 | 19.89 | 1.023 | 4 |

Depth against the LiDAR on cap01 (not ground truth), from `depth_accuracy.csv`:

| segment | source | abs rel | within 5 % | median source / LiDAR | per-frame ratio range |
|---|---|---:|---:|---:|---:|
| easy | vda_raw | 0.292 | 0.2 % | 1.270 | 1.170 - 1.426 |
| medium | vda_raw | 0.343 | 1.8 % | 1.321 | 1.093 - 1.697 |
| hard | vda_raw | 0.357 | 2.8 % | 1.344 | 1.154 - 1.650 |
| easy | vda_frame | 0.058 | 54.6 % | 1.000 | (fitted) |
| medium | vda_frame | 0.049 | 70.6 % | 1.000 | (fitted) |
| hard | vda_frame | 0.099 | 31.7 % | 1.000 | (fitted) |

Units: every run's trajectory is Sim3-aligned onto the reference and the error is
measured in the reference's frame, in centimetres (Pi3X's frame is made metric with its
Sim3 scale onto ARKit, the same factor for every variant). A wrongly sized trajectory
such as `vda_raw`'s is therefore compared in the same centimetres as the others; its
size error is in the SE3 column and in `scale vs ARKit`.

Reading:

- **Which metric is fair.** A constant scale error gives a trajectory of the right shape
  and the wrong size. Sim3 alignment fits one scale before measuring, so the Sim3 columns
  are the fair ones for the unscaled `raw` variants; the SE3 column also charges for the
  wrong size, which is the monocular scale problem itself.
- **The monocular scale problem is large, not constant, and larger at close range.** Raw
  Base depth reads 27 to 34 % too far on the room clip and 1.7x (cap04), 3.2x (cap03)
  and 5.9x (cap02) as far as the LiDAR on the tabletop clips; the ratio moves between
  1.09 and 1.70 within one 15 s cap01 segment (medium) and by more than a factor of two
  within cap02. The Sim3 scale of the resulting trajectories onto ARKit is 0.63 to 0.75
  on cap01 and 0.52 / 0.38 / 0.10 on cap04 / cap03 / cap02 (depth that is too large by a
  constant factor enlarges the path; on cap02 and cap03 the rotation problem of those
  clips is mixed in). Why the metric model is this far off at 0.25 to 0.5 m was not
  investigated.
- **The scale problem is not a property of the small model.** Raw Large depth reads 1.24
  to 1.29 times the LiDAR on the room clip and 1.76 / 2.67 / 3.30 times on cap04 / cap03
  / cap02: closer than Base on cap02 and cap03, about the same elsewhere, still far from
  metric at close range.
- **One scale per clip fixes the size but not the shape**: `vda_clip` is as bad as
  `vda_raw` after Sim3 on cap01 medium and hard. After the per-frame fit the depth still
  disagrees with the LiDAR by 4 to 10 % (abs rel) on cap01 and 15 to 22 % on the
  tabletop clips, with either model.
- **LiDAR is better on RPE than every VDA variant of both models on 6 of 6 segments**,
  translation and rotation, including the LiDAR-scaled variants. **On ATE LiDAR is
  better than every Base variant on 5 of 6** (the exception is cap01 easy: `vda_raw`
  4.25 and `vda_clip` 4.08 against 4.39) **and better than every Large variant on 6 of
  6.** The best Large variant, `vda_large_frame`, has a mean ATE of 6.78 cm against
  LiDAR's 3.88 cm and a mean RPE per step of 2.54 cm against 1.20 cm. Per-frame LiDAR
  scaling brings Base to within 0.3 and 0.8 cm of LiDAR on cap02 and cap03 and 2.2 cm
  on cap04 in ATE, but its RPE stays 1.7 to 3.8 times LiDAR's; on cap01 hard no
  scaling helps (19 to 21 cm), because there VDA disagrees with the LiDAR by 10 % even
  after per-frame alignment, i.e. the error is in the shape of the depth, not its scale.
- **Large against Base as a purely monocular source: somewhat better, not uniformly.**
  Lower ATE on 5 of 6 segments, 4 of them by more than the floor (mean 7.63 against
  8.66 cm), a smaller size error (ATE vs ARKit SE3 lower on 6 of 6, mean 29.12 against
  42.46 cm) and fewer failed pairs on cap01 medium, hard and cap02; but worse on cap01
  easy (6.48 against 4.25 cm, inside that segment's 2.81 cm floor) and with 3 failed
  pairs on cap04 against 1. **With LiDAR scaling the two models are level on trajectory
  error; Large is better on frame-to-frame error (5 of 6).** Per-frame scaling gives 3
  wins and 3 losses in ATE against Pi3X and against ARKit SE3 (2 lower and 2 higher above
  the floor), per-clip scaling 4 and 2 (2 and 2). In RPE per step `vda_large_frame`
  against `vda_frame` is 5 / 1 / 0 (cm) and 4 / 1 / 1 (deg) (`results/_pooled/optional/depth.csv`;
  ties are decided after rounding both values to two decimals, also for degree columns,
  which are printed with three).
- The proposal's claim "with real LiDAR depth we avoid the monocular scale-alignment
  problem" is supported on all four captures, and more strongly on the close-range
  ones.
- `vda_frame_affine` is a poor fit at close range: on the tabletop clips the per-frame
  affine fit takes large negative shifts (median -25.4 / -99.5 / -81.4 cm on cap02 /
  cap03 / cap04, scale 0.34 / 1.36 / 1.51), which push part of the model depth to zero or
  below, so 75,371 / 191,851 / 20,226 LiDAR-confident samples are lost
  (`shift_median_cm` in `depth.csv`; `n` in `depth_accuracy.csv`). It is therefore worse
  than per-frame scaling alone on all three clips and the worst LiDAR-scaled variant on
  cap02 and cap04 (7.22 and 7.29 cm).
- Caveats: the fixed 3 cm RANSAC threshold and the 4.5 m depth limit are applied to the
  raw variants' own wrongly scaled metres, so with depth 1.2 to 5.9 times too large the
  3 cm threshold is correspondingly tighter in true units. The `raw` rows therefore
  measure "monocular depth dropped into a pipeline configured for metric depth", not the
  best that monocular depth can do. "Disagreement with LiDAR" for the fitted variants is
  measured on the pixels they were fitted to.
- Cost (`notes/provenance/colab_extra_report.json`): the Large model in streaming mode
  peaked at 6 791 MiB device-wide and took 70 to 89 s per tabletop clip and 181 s for
  the three cap01 segments on an A100.

## 3. Other trackers

All four tracker runs follow the same query points (those of the cached CoTracker3
tracks), default pipeline otherwise. `cotracker3` is the online default (384x512 input,
past frames only); `cotracker3_offline` is the same model in offline mode (official
`scaled_offline.pth`, window 60, the whole clip in one pass, forward from each query
frame, 384x512 input, half precision, the same visibility rule `vis*conf > 0.6`);
BootsTAPIR (`tapir`) and LocoTrack run offline (bidirectional, whole clip) at 256x256.
Numbers from `results/_pooled/optional/trackers.md`.

| ATE vs Pi3X, Sim3, cm | cap01 easy | medium | hard | cap02 | cap03 | cap04 | mean | W/L/T vs cotracker3 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| cotracker3 (online, 384x512) | 4.39 | 3.31 | 3.86 | 5.60 | 4.43 | 1.67 | 3.88 | reference |
| cotracker3_offline (384x512) | 4.04 | 3.05 | 3.49 | 10.73 | 9.73 | 1.38 | 5.40 | 4/2/0 |
| tapir (offline, 256x256) | 3.61 | 3.28 | 3.09 | 5.59 | 4.57 | 1.40 | 3.59 | 5/1/0 |
| locotrack (offline, 256x256) | 3.84 | 2.81 | 4.02 | 8.21 | 5.13 | 1.46 | 4.25 | 3/3/0 |
| reference noise floor | 2.81 | 0.88 | 2.13 | 0.42 | 0.28 | 0.59 | | |

Differences in that ATE, with **bold** where the difference exceeds the segment's floor:

| difference | cap01 easy | medium | hard | cap02 | cap03 | cap04 | above the floor: lower / higher; within |
|---|---:|---:|---:|---:|---:|---:|---:|
| cotracker3_offline minus cotracker3 | -0.35 | -0.26 | -0.37 | **+5.13** | **+5.30** | -0.29 | 0 / 2 / 4 |
| tapir minus cotracker3 | -0.78 | -0.03 | -0.78 | -0.01 | +0.14 | -0.26 | 0 / 0 / 6 |
| locotrack minus cotracker3 | -0.55 | -0.50 | +0.16 | **+2.60** | **+0.70** | -0.20 | 0 / 2 / 4 |
| tapir minus cotracker3_offline | -0.43 | +0.22 | -0.41 | **-5.14** | **-5.16** | +0.02 | 2 / 0 / 4 |
| locotrack minus cotracker3_offline | -0.20 | -0.24 | +0.53 | **-2.53** | **-4.60** | +0.08 | 2 / 0 / 4 |
| locotrack minus tapir | +0.23 | -0.47 | +0.94 | **+2.62** | **+0.57** | +0.06 | 0 / 2 / 4 |

Wins / losses / ties of the first tracker of each pair (same file):

| pair | ATE vs Pi3X | ATE vs ARKit SE3 | RPE step cm | RPE step deg |
|---|---:|---:|---:|---:|
| cotracker3_offline vs cotracker3 | 4/2/0 | 2/4/0 | 2/4/0 | 2/3/1 |
| tapir vs cotracker3 | 5/1/0 | 4/2/0 | 2/3/1 | 4/2/0 |
| locotrack vs cotracker3 | 3/3/0 | 2/4/0 | 1/5/0 | 1/5/0 |
| tapir vs cotracker3_offline | 4/2/0 | 5/0/1 | 4/2/0 | 4/2/0 |
| locotrack vs cotracker3_offline | 4/2/0 | 3/3/0 | 3/3/0 | 3/3/0 |
| locotrack vs tapir | 1/5/0 | 1/5/0 | 1/4/1 | 0/6/0 |

Other columns (`results/_pooled/optional/trackers.md`, `results/<capture>/optional/trackers.csv`):

| | cap01 easy | medium | hard | cap02 | cap03 | cap04 |
|---|---:|---:|---:|---:|---:|---:|
| ATE vs ARKit, SE3, cm: cotracker3 | 2.48 | 3.71 | 8.65 | 7.26 | 5.40 | 1.69 |
| cotracker3_offline | | | | 12.00 | 10.68 | |
| tapir | 1.34 | 3.57 | 4.51 | 9.44 | 5.91 | 1.50 |
| locotrack | 1.87 | 3.36 | 11.03 | 11.82 | 6.54 | 1.86 |
| scale, trajectory -> ARKit: cotracker3 | 1.012 | 1.007 | 1.080 | 0.692 | 0.824 | 0.985 |
| cotracker3_offline | | | | 0.520 | 0.732 | |
| tapir | 1.002 | 0.997 | 1.038 | 0.586 | 0.796 | 1.009 |
| locotrack | 1.011 | 1.004 | 1.107 | 0.515 | 0.782 | 1.039 |
| rotation RPE per step, deg: cotracker3 | | | | 2.872 | 1.728 | |
| cotracker3_offline | | | | 6.753 | 4.097 | |
| tapir | | | | 3.032 | 1.612 | |
| locotrack | | | | 4.513 | 1.748 | |
| median inlier residual, mm: cotracker3 | 4.88 | 5.96 | 7.40 | 2.17 | 2.17 | 2.72 |
| cotracker3_offline | | | | 2.40 | 3.21 | |
| tapir | 5.84 | 7.32 | 9.57 | 2.70 | 2.69 | 3.55 |
| locotrack | 6.94 | 8.74 | 10.61 | 2.85 | 2.99 | 4.01 |

Mean ATE vs ARKit SE3: 4.86 (cotracker3), 4.38 (tapir), 6.08 cm (locotrack). The
offline CoTracker3 result on cap02 / cap03 does not depend on the reference: its ATE
against VGGT is 10.73 / 9.70 cm and against ARKit after Sim3 10.63 / 9.64 cm.

Reading:

- **BootsTAPIR against the online default: no difference exceeds the reference noise
  floor on any segment** (`notes/verification.md`, 6c). At the same time, far from
  strong image structure BootsTAPIR's table points move with only 0.51 / 0.41 / 0.62 of
  the true motion against 0.80 / 0.80 / 0.90 for online CoTracker3 on cap02 / cap03 /
  cap04 (`results/<capture>/plane_lag/lag_vs_structure_distance.csv`, 40+ px bin). Both
  statements are true and measure different things: the whole-trajectory error after the
  solver, and the per-point motion of a subset of the points. The files do not explain
  the difference. The "5/1/0" in the table is a
  count of sub-floor differences and must not be read as "BootsTAPIR is better". Against
  ARKit SE3 (no floor applies; that column also counts the size of the path) it is
  better on cap01 easy and hard and worse on cap02 and cap03, where its Sim3 scale is
  further from 1 than CoTracker3's (0.586 and 0.796 against 0.692 and 0.824).
- **LocoTrack is worse above the floor on cap02 (+2.60 cm) and cap03 (+0.70 cm)**; its
  other differences are below the floor. It is worse on RPE on 5 of 6 segments.
- **Online against offline CoTracker3 (same model, same points, same resolution):
  offline is not better.** On cap01 and cap04 the differences are 0.26 to 0.37 cm in
  favour of offline, all inside the floor. On the two close-range clips offline is much
  worse, by 5.13 and 5.30 cm (12 and 19 times the floor), with more than twice the
  rotation error per step and a Sim3 scale further from 1. So "the offline trackers gain
  from seeing the future" is not supported.
- **The offline degradation on cap02 / cap03 is a real property of those track files**
  (second verification pass, `notes/verification.md`, "Later additions", A.4). It is not
  a coordinate or import artefact: the query points are identical, the positions differ
  from the online tracks by 1 to 4 px in the median with no systematic offset or scale
  term, the hashes match the import record, and the run keeps more usable points (1220
  against 884, 736 against 496) with the same inlier ratio. It is a rotation error
  entering through the table-plane points: rotation over one second is 0.40 / 0.59 of
  ARKit's (0.83 / 0.87 online); the image-motion ratio of the plane points falls from
  0.879 to 0.548 on cap02 and from 0.939 to 0.356 on cap03, while off-plane points barely
  change (0.929 -> 0.876, 1.004 -> 1.006) and cap04 is unchanged (0.947 -> 0.943); the lag
  grows with track age and is worse for queries that start late in the clip. It holds
  against VGGT and ARKit too (offline minus online +5.22 / +5.30 cm vs VGGT, +4.75 / +5.28
  cm vs ARKit SE3). It is the mechanism of the online failure, much stronger. **Not
  established:** whether this is how the model's offline mode behaves on such scenes or a
  consequence of this particular run (forward-only tracking from late query frames, half
  precision, query batching, a 6x6 support grid per batch); the script that produced the
  run is not part of the repository.
- **Among the three offline trackers the only resolved differences are on cap02 and
  cap03**, and they give one order: BootsTAPIR (5.59 / 4.57 cm) better than LocoTrack
  (8.21 / 5.13) better than offline CoTracker3 (10.73 / 9.73). On cap01 and cap04 no pair
  differs by more than the floor.
- **No tracker fixes the close-range clips**: the best ATE of any tracker is 5.59 cm on
  cap02 and 4.43 cm on cap03, 13 and 16 times the floor, and every Sim3 scale onto ARKit
  there is between 0.52 and 0.82. The under-recovered rotation described in
  `notes/evaluation_failure_analysis.md` is not specific to CoTracker3.
- **Per-pair health is not trajectory quality.** CoTracker3 online has the smallest 3D
  inlier residual on 6 of 6 segments, although BootsTAPIR has the lower ATE on most.
  Offline CoTracker3 keeps more usable points per frame than online on cap02 and cap03
  (1220 against 884, 736 against 496) and fewer on cap01 easy and hard (312 against 620,
  385 against 576); its inlier ratio is the same on the close-range clips (0.995 /
  0.991) and its median inlier residual larger on every segment. More points and the
  same inlier ratio went with a much worse trajectory. The visible flag is each run's
  own rule, so point counts are not the same quantity across trackers.
- **Remaining confounds**: the input resolution (256x256 for BootsTAPIR and LocoTrack,
  384x512 for CoTracker3) and two properties of the offline CoTracker3 run that the
  other two do not share: it tracks forward from each query frame only (the other two
  in both directions) and ran in half precision. "Offline CoTracker3 is worse on the
  close-range clips" is a statement about that run, not about the model in general. One
  run per tracker.
- **The choice of the default stands.** Online CoTracker3 is not beaten above the
  reference noise by any alternative on any segment, it needs the least memory (4.5 to
  6.4 GB on the laptop's MPS against 16.7 to 28.5 GB allocated for the offline runs,
  `notes/colab.md`), and it is the only one that runs causally.

cap01, CoTracker3 online, reference-free statistics (`results/cap01_14pro/optional/trackers.md`):

| segment | ATE pgt Sim3 cm | ATE ARKit SE3 cm | visible / frame (median, min) | usable / frame (median, min) | track length (median frames) | inlier ratio | inlier residual mm |
|---|---:|---:|---:|---:|---:|---:|---:|
| easy | 4.39 | 2.48 | 805, 406 | 620, 258 | 94 | 0.948 | 4.88 |
| medium | 3.31 | 3.71 | 414, 217 | 312, 129 | 77 | 0.934 | 5.96 |
| hard | 3.86 | 8.65 | 716, 259 | 576, 104 | 95 | 0.899 | 7.40 |

Cost: the figure recorded for the BootsTAPIR / LocoTrack job, 27 884 MiB, is the
device-wide `nvidia-smi` peak, i.e. PyTorch's reserve, not what the trackers need.
Re-measured on the longest clip, BootsTAPIR allocates 16.71 GB and LocoTrack 17.48 GB,
and both ran with the process capped at 24 GB and reproduced the saved tracks
(`notes/provenance/colab_extra_report.json`; `notes/colab.md`).

### `scripts/track.py` from scratch (cap04)

Reported apart from the tables above because it is not on the same query points: 2947
points against 2923 in the cached tracks, and 1063 of the 1500 first-frame query points
coincide (compared from the two files). The cached tracks were made with an earlier
implementation of the same tracking step (`notes/data_and_cache.md`).

| cap04 | ATE vs Pi3X, Sim3 (cm) | RPE step (cm / deg) | RPE 1 s (cm / deg) | ATE vs ARKit, SE3 (cm) | ATE vs ARKit, Sim3 (cm) | failed pairs | usable points / frame | inlier ratio |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| cotracker3 (cached) | 1.67 | 0.39 / 0.459 | 0.72 / 0.903 | 1.69 | 1.65 | 0 | 600 | 0.992 |
| cotracker3 online, re-tracked from scratch with `scripts/track.py` (different query points) | 1.78 | 0.39 / 0.465 | 0.74 / 0.894 | 1.80 | 1.76 | 0 | 564 | 0.992 |

Source: `results/cap04_tabletop3/optional/trackers.md`, last section.

- What it shows: `scripts/track.py` runs end to end on a GPU from a raw capture (exit
  status 0, 150 s for 640 frames, 3 796 MiB device-wide) and its tracks give a
  trajectory that differs from the cached one by 0.11 cm in ATE against Pi3X, below
  that segment's 0.59 cm floor.
- What it does not show: that the script reproduces the cached tracks (it does not:
  437 of the first-frame queries differ), how much the result varies between
  re-trackings (one run on one clip, the clip where the pipeline works best), or
  anything about the close-range clips or cap01. It was not run on the laptop.

## 4. ICP refinement

| | cap01 easy | medium | hard | cap02 | cap03 | cap04 | W/L/T |
|---|---:|---:|---:|---:|---:|---:|---:|
| ATE vs Pi3X, Sim3, cm: default | 4.39 | 3.31 | 3.86 | 5.60 | 4.43 | 1.67 | |
| default + ICP | 3.03 | 1.90 | 3.79 | 2.56 | 3.01 | 2.16 | 5/1/0 |
| ATE vs ARKit, SE3, cm: default | 2.48 | 3.71 | 8.65 | 7.26 | 5.40 | 1.69 | |
| default + ICP | 1.61 | 2.13 | 3.87 | 3.43 | 3.09 | 2.91 | 5/1/0 |
| scale, trajectory -> ARKit: default | 1.012 | 1.007 | 1.080 | 0.692 | 0.824 | 0.985 | |
| default + ICP | 0.997 | 1.008 | 1.027 | 1.225 | 0.934 | 0.930 | |
| RPE step, cm: default | 1.59 | 1.42 | 2.28 | 0.92 | 0.61 | 0.39 | |
| default + ICP | 1.72 | 1.40 | 2.09 | 1.20 | 0.50 | 0.54 | 3/3/0 |
| RPE step, deg: default | 0.331 | 0.470 | 0.455 | 2.872 | 1.728 | 0.459 | |
| default + ICP | 0.537 | 0.381 | 0.523 | 2.774 | 1.435 | 0.767 | 3/3/0 |
| pairs accepted by the guard, % | 95.1 | 96.7 | 93.8 | 84.9 | 89.7 | 90.0 | |
| rejected for a pose jump (> 5 cm or 2 deg) | 0 | 0 | 0 | 13 | 9 | 0 | |

Sources: `results/_pooled/optional/icp.md`; the last two rows
`results/<capture>/optional/icp.csv` (`accepted_pct`, `rejected`).

The ATE numbers are real, are confirmed against Pi3X, VGGT and ARKit, and ICP uses no
reference (no leakage). What they mean differs by segment; the ratios below are
measurements of the independent verification (`notes/verification.md`, 6b), made with
ad-hoc analysis scripts that are not part of the repository:

| segment | ATE vs Pi3X, default -> ICP (cm) | floor (cm) | path over 1 s, ours / ARKit: default -> ICP | rotation over 1 s, ours / ARKit: default -> ICP | reading |
|---|---|---:|---|---|---|
| cap01 easy | 4.39 -> 3.03 | 2.81 | 0.987 -> 1.008 | 1.011 -> 0.992 | gain of 1.36 cm is below the floor |
| cap01 medium | 3.31 -> 1.90 | 0.88 | 1.018 -> 1.007 | 1.009 -> 0.999 | genuine: gain 1.41 cm above the floor, both ratios move to 1 |
| cap01 hard | 3.86 -> 3.79 | 2.13 | 0.931 -> 0.966 | 1.007 -> 0.977 | nothing against Pi3X; the ARKit SE3 gain (8.65 -> 3.87 cm) is a size correction (scale 1.080 -> 1.027; Sim3 ATE only 2.74 -> 2.52 cm) |
| cap02 | 5.60 -> 2.56 | 0.42 | 1.010 -> 0.801 | 0.833 -> 0.846 | partly two errors cancelling (below) |
| cap03 | 4.43 -> 3.01 | 0.28 | 0.983 -> 0.951 | 0.870 -> 0.893 | modest genuine improvement plus a smaller dose of the same shortening |
| cap04 | 1.67 -> 2.16 | 0.59 | 0.979 -> 1.037 | 0.982 -> 0.979 | a real loss: path over-lengthened, 1 s rotation error doubled (0.58 -> 1.15 deg) |

Reading:

- **ICP lowers the ATE on 5 of 6 segments, but "ICP helps" is not a safe summary.** The
  gain is genuine only on cap01 medium and, modestly, cap03; below the floor on cap01
  easy; nothing against Pi3X on cap01 hard; partly two errors cancelling on cap02; a
  real loss on cap04. ICP is **not** part of the default pipeline; every headline number
  is without ICP.
- **The gain comes from the translations, and on cap02 it is partly two errors
  cancelling.** Re-chaining with ICP's translations and the default rotations gives
  almost the whole gain (cap02 2.59 cm), with ICP's rotations and the default
  translations almost none (5.32 cm). On cap02 the default run has steps of the right
  length (1.010 of ARKit's) and too little rotation (0.833); after ICP the rotation is
  still short (0.846) and the translation is now 20 % short as well (0.801). Too little
  rotation widens the arc, too little translation shrinks it, so the shape comes closer
  to the reference and the ATE falls, while the Sim3 scale onto ARKit flips from 0.692
  to 1.225 (the Sim3 scale is not a size ratio when the shapes differ). The rotation
  error barely moves (RPE 2.87 -> 2.77 deg per step, `icp.csv`).
- **Per pair ICP is not more accurate**: among accepted pairs the relative pose is
  closer to ARKit's after ICP in only 16 to 44 % of pairs for translation (20 / 44 / 36 %
  on cap01 easy / medium / hard). ARKit's own per-pair noise is of that size, so this
  does not prove ICP is worse per pair, but it rules out "each pose got better".
- **Short-range error does not improve**: 3 wins / 3 losses on RPE over one step, both
  translation and rotation; on cap01 rotation RPE per step rises by 19 % on average
  (easy 0.331 -> 0.537 deg). ICP on smooth LiDAR depth adds a little frame-to-frame
  rotation jitter while removing slow drift.
- **The guard.** On cap01 ICP changed almost every pair (94 to 97 % accepted) by about
  5 mm and 0.2 to 0.3 degrees; the pose-jump bound was never hit there and rejections
  were nearly all "overlap dropped". On cap02 and cap03 it rejects 13 and 9 pairs for a
  pose jump, the largest accepted rotation change is 2.00 and 1.97 degrees (at the
  2-degree bound), and fewer pairs are accepted (85 to 90 %): on these clips ICP is
  asked for corrections as large as the guard allows. A rejected pair keeps the solved
  pose. The guard values were not changed.
- Not established: why point-to-plane ICP shortens the translation on cap02 (not
  tested).
- Cost: 6 to 9 s of ICP per 450-frame cap01 segment on the laptop CPU and 10 to 28 s per
  tabletop clip (`icp_runtime_s` in `icp.csv`; the time varies with the load of the
  machine between runs), the same order as the first solve.

cap01 detail (`results/cap01_14pro/optional/icp.md`):

| segment | variant | ATE pgt Sim3 cm | RPE step cm / deg | RPE 1 s cm / deg | ATE ARKit SE3 cm | ATE ARKit Sim3 cm |
|---|---|---:|---:|---:|---:|---:|
| easy | default | 4.39 | 1.59 / 0.331 | 2.84 / 0.811 | 2.48 | 2.11 |
| easy | default+icp | 3.03 | 1.72 / 0.537 | 2.73 / 0.846 | 1.61 | 1.57 |
| medium | default | 3.31 | 1.42 / 0.470 | 2.75 / 0.977 | 3.71 | 3.67 |
| medium | default+icp | 1.90 | 1.40 / 0.381 | 2.12 / 0.637 | 2.13 | 2.05 |
| hard | default | 3.86 | 2.28 / 0.455 | 3.40 / 0.825 | 8.65 | 2.74 |
| hard | default+icp | 3.79 | 2.09 / 0.523 | 3.47 / 0.824 | 3.87 | 2.52 |

| segment | pairs | accepted | rejected | median / max change | plane RMSE before -> after |
|---|---:|---:|---|---:|---:|
| easy | 449 | 95.1 % | overlap drop 22 | 4.9 / 19.1 mm, 0.30 / 1.03 deg | 6.22 -> 5.86 mm |
| medium | 449 | 96.7 % | overlap drop 13, RMSE rise 2 | 5.5 / 23.3 mm, 0.19 / 1.01 deg | 5.68 -> 5.25 mm |
| hard | 449 | 93.8 % | overlap drop 27, RMSE rise 1 | 6.6 / 38.1 mm, 0.23 / 1.38 deg | 5.98 -> 5.48 mm |

The largest difference between the default and the ICP trajectory at any frame is 11 /
19 / 21 cm on cap01.

Why point-to-plane: two depth maps never sample the same surface points, so
point-to-point pulls the pose towards the sampling pattern; point-to-plane only
penalises distance from the matched surface. Its weakness (a single plane leaves sliding
unconstrained) is handled by not updating weakly constrained directions (tested).

## Conclusions from the first capture alone that did not hold on the tabletop clips

| cap01 conclusion | on all six segments |
|---|---|
| PromptDA reads about 1 cm farther than LiDAR | 0.4 to 0.6 cm closer on the tabletop clips |
| raw VDA is 27 to 34 % too far | 1.7x / 3.2x / 5.9x on cap04 / cap03 / cap02 (Base) |
| LiDAR beats or equals every VDA variant on ATE in 2 of 3 | 5 of 6 (Base), 6 of 6 (Large) |
| ICP improves ATE on 3 of 3 | lower ATE on 5 of 6, genuine only on cap01 medium and modestly cap03 (see section 4) |
| the ICP pose-jump guard is never hit | 13 and 9 rejections on cap02 and cap03 |

## Limitations

- Each model output comes from one run (BootsTAPIR and LocoTrack were re-run on the
  longest clip for the memory measurement and reproduced the saved tracks to 0.001 px);
  nothing was re-run with a second seed or setting.
- Depth accuracy has no ground truth: every depth number is relative to the LiDAR.
- On cap02 and cap03 every variant is compared on trajectories that are far from their
  reference (13 and 16 times the noise floor for the default), so small differences
  there should not be over-read.
- ICP uses the LiDAR depth only, so it shares the LiDAR's errors with the first solve; it
  was not tried with consecutive chaining or with model depth.
- The offline CoTracker3 tracks were not produced by a script in this repository (the
  settings are in `notes/provenance/colab_extra_report.json` and in the `meta` of the
  files); the from-scratch tracking covers one clip.
- `infer_depth.py` and `track_alt.py` have been run on a Colab A100, not on the laptop;
  on the laptop their pure parts (coordinate mapping, track assembly, depth folder
  format, resize) are unit tested.
- `exp_depth.py` is slow (about 25 s per model-depth run) because the model depth maps
  are four times larger than the LiDAR's.
