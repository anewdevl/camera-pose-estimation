# cap04_tabletop3: depth sources (PromptDA refinement, Video Depth Anything baseline)

Written by `scripts/exp_depth.py`. Only the depth changes; tracks, point filters, solver and
chaining are the default setting.

**The references are not ground truth.** `pgt` columns compare with the Pi3X pseudo-GT (poses predicted by a 3D model on about every 10th frame) after Sim3 alignment; `ARKit` is the phone's own visual-inertial odometry. With three segments nothing here is a significance claim: read the per-segment values and the wins / losses.

| variant | uses the LiDAR? |
|---|---|
| lidar | yes (it is the LiDAR) |
| promptda | yes (LiDAR is the model's prompt) |
| promptda+lidarconf | yes (prompt and confidence filter) |
| vda_raw | no |
| vda_clip | yes (1 scale per clip) |
| vda_frame | yes (1 scale per frame) |
| vda_frame_affine | yes (scale + shift per frame) |
| vda_large_raw | no |
| vda_large_clip | yes (1 scale per clip) |
| vda_large_frame | yes (1 scale per frame) |

`vda_*` is the Base (ViT-B) metric Video Depth Anything model, `vda_large_*` the Large
(ViT-L) one, both in streaming mode; a variant is listed only if its depth is in the cache.

**Which metric is fair for which source.** A depth source whose scale is wrong by a constant
factor gives a trajectory of the right shape and the wrong size. Sim3 alignment fits one
scale for the whole trajectory before measuring, so the Sim3 columns (ATE pgt, ATE ARKit
Sim3) judge the shape and are the fair ones for an unscaled monocular source (`vda_raw`,
`vda_large_raw`). The SE3 column keeps the size, so it also charges a source for a wrong
scale. Sim3 does not forgive a scale that changes from frame to frame. For the raw VDA
variants the fixed thresholds of the default setting (depth range below the capture's
limit, 3 cm RANSAC threshold) are applied to their own, wrongly scaled metres.

**Units.** Every Sim3 error is measured after scaling the run's trajectory onto the
reference, in that reference's frame, and converted to centimetres with one factor per
reference that does not depend on the run (1 for ARKit; for Pi3X the Sim3 scale that maps
Pi3X onto ARKit). So a wrongly sized trajectory such as `vda_raw`'s is compared in the same
centimetres as the others.

**Reading `scale vs ARKit`.** `scale vs ARKit` is the Sim3 scale that maps the run's trajectory onto ARKit's. It is a size ratio only when the two paths have the same shape: with depth that is wrong by a constant factor the path is that factor too long or too short and the scale shows it (below 1 = the path must be shrunk). It must not be read that way when the shapes differ. On the close-range tabletop clips (cap02, cap03) the default run's step lengths are within 2 % of ARKit's, but too little rotation is recovered, which bends the orbit into a wider arc, and the Sim3 fit then shrinks it: the scale is below 1 although the steps are not too long (`notes/verification.md`, 6a).

**PromptDA: which comparison is fair.** `promptda+lidarconf` selects points with the same
rule as `lidar`, so it isolates the effect of the refined depth *values*. `promptda` (no
confidence filter, because the model gives no confidence) is how PromptDA would be used on
its own, and changes two things at once: the depth values and which points are used.

## Pose accuracy

| segment | variant | ATE pgt Sim3 cm | RPE step cm | RPE step deg | RPE 1 s cm | RPE 1 s deg | ATE ARKit SE3 cm | ATE ARKit Sim3 cm | scale vs ARKit | failed pairs | median inliers | points / frame |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| full | lidar | 1.67 | 0.39 | 0.459 | 0.72 | 0.903 | 1.69 | 1.65 | 0.985 | 0 | 558 | 600 |
| full | promptda | 2.04 | 0.85 | 0.538 | 1.13 | 1.077 | 2.10 | 1.96 | 0.971 | 0 | 602 | 651 |
| full | promptda+lidarconf | 2.35 | 0.83 | 0.560 | 1.15 | 1.164 | 2.45 | 2.25 | 0.963 | 0 | 570 | 610 |
| full | vda_raw | 5.04 | 2.77 | 2.185 | 5.37 | 4.271 | 23.60 | 4.90 | 0.515 | 1 | 513 | 645 |
| full | vda_clip | 4.51 | 2.65 | 1.718 | 4.98 | 3.296 | 5.60 | 4.42 | 0.877 | 0 | 561 | 645 |
| full | vda_frame | 3.89 | 1.48 | 1.622 | 2.45 | 3.027 | 4.54 | 3.71 | 0.905 | 0 | 578 | 645 |
| full | vda_frame_affine | 7.29 | 2.67 | 2.382 | 4.55 | 4.169 | 8.76 | 7.18 | 0.827 | 2 | 361 | 535 |
| full | vda_large_raw | 3.96 | 2.56 | 1.887 | 4.11 | 3.419 | 20.67 | 4.16 | 0.549 | 3 | 531 | 636 |
| full | vda_large_clip | 4.11 | 2.40 | 1.679 | 3.96 | 3.196 | 4.58 | 4.31 | 0.941 | 0 | 568 | 636 |
| full | vda_large_frame | 3.40 | 1.70 | 1.529 | 2.81 | 2.830 | 3.36 | 3.33 | 0.981 | 0 | 570 | 636 |

## Wins / losses against `lidar` (lower is a win)

| variant vs `lidar` | ATE pgt: wins / losses (mean change) | RPE step cm: wins / losses (mean change) | RPE step deg: wins / losses (mean change) | ATE ARKit SE3: wins / losses (mean change) | ATE ARKit Sim3: wins / losses (mean change) |
|---|---|---|---|---|---|
| promptda | 0 / 1 of 1 (+23 %) | 0 / 1 of 1 (+119 %) | 0 / 1 of 1 (+17 %) | 0 / 1 of 1 (+24 %) | 0 / 1 of 1 (+19 %) |
| promptda+lidarconf | 0 / 1 of 1 (+41 %) | 0 / 1 of 1 (+115 %) | 0 / 1 of 1 (+22 %) | 0 / 1 of 1 (+44 %) | 0 / 1 of 1 (+37 %) |
| vda_raw | 0 / 1 of 1 (+202 %) | 0 / 1 of 1 (+614 %) | 0 / 1 of 1 (+376 %) | 0 / 1 of 1 (+1294 %) | 0 / 1 of 1 (+197 %) |
| vda_clip | 0 / 1 of 1 (+170 %) | 0 / 1 of 1 (+584 %) | 0 / 1 of 1 (+274 %) | 0 / 1 of 1 (+231 %) | 0 / 1 of 1 (+168 %) |
| vda_frame | 0 / 1 of 1 (+133 %) | 0 / 1 of 1 (+283 %) | 0 / 1 of 1 (+253 %) | 0 / 1 of 1 (+168 %) | 0 / 1 of 1 (+125 %) |
| vda_frame_affine | 0 / 1 of 1 (+338 %) | 0 / 1 of 1 (+588 %) | 0 / 1 of 1 (+419 %) | 0 / 1 of 1 (+417 %) | 0 / 1 of 1 (+335 %) |
| vda_large_raw | 0 / 1 of 1 (+138 %) | 0 / 1 of 1 (+559 %) | 0 / 1 of 1 (+311 %) | 0 / 1 of 1 (+1121 %) | 0 / 1 of 1 (+152 %) |
| vda_large_clip | 0 / 1 of 1 (+147 %) | 0 / 1 of 1 (+518 %) | 0 / 1 of 1 (+266 %) | 0 / 1 of 1 (+170 %) | 0 / 1 of 1 (+161 %) |
| vda_large_frame | 0 / 1 of 1 (+104 %) | 0 / 1 of 1 (+338 %) | 0 / 1 of 1 (+233 %) | 0 / 1 of 1 (+99 %) | 0 / 1 of 1 (+102 %) |

## Depth of each source against the LiDAR

Measured at LiDAR pixels with full confidence inside the depth range, pooled over all frames.
**The LiDAR is itself not ground truth**, so these numbers are disagreement with the LiDAR,
not error. PromptDA is prompted with this LiDAR depth, and the aligned VDA variants were
fitted to these same pixels, so their agreement is partly by construction. "bias" is the
median of source minus LiDAR; "per-frame ratio" is the range of the per-frame median ratio.

| segment | source | abs rel | delta < 1.05 | delta < 1.25 | bias cm | median source / LiDAR | per-frame ratio min | per-frame ratio max | RMSE cm |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| full | promptda | 0.0206 | 0.938 | 0.992 | -0.56 | 0.991 | 0.976 | 1.043 | 4.98 |
| full | vda_raw | 0.6172 | 0.074 | 0.273 | 35.39 | 1.704 | 1.429 | 2.154 | 37.33 |
| full | vda_clip | 0.2294 | 0.174 | 0.592 | 0.00 | 1.000 | 0.839 | 1.264 | 41.99 |
| full | vda_frame | 0.1980 | 0.336 | 0.639 | 0.00 | 1.000 | 1.000 | 1.000 | 43.62 |
| full | vda_frame_affine | 0.1701 | 0.226 | 0.732 | 0.08 | 1.001 | 0.945 | 1.214 | 19.60 |
| full | vda_large_raw | 0.6371 | 0.085 | 0.253 | 38.60 | 1.763 | 1.466 | 2.079 | 38.98 |
| full | vda_large_clip | 0.1906 | 0.178 | 0.680 | 0.00 | 1.000 | 0.832 | 1.179 | 36.93 |
| full | vda_large_frame | 0.1746 | 0.288 | 0.686 | 0.00 | 1.000 | 1.000 | 1.000 | 37.67 |

## Scale fitted to the LiDAR (aligned VDA variants)

The factor the model depth was multiplied by; 1 / factor is how many times too far the
model reads.

| segment | variant | scale median | scale min | scale max | shift median cm |
|---|---|---:|---:|---:|---:|
| full | vda_clip | 0.587 | 0.587 | 0.587 | 0.0 |
| full | vda_frame | 0.567 | 0.464 | 0.700 | 0.0 |
| full | vda_frame_affine | 1.506 | 0.915 | 2.647 | -81.4 |
| full | vda_large_clip | 0.567 | 0.567 | 0.567 | 0.0 |
| full | vda_large_frame | 0.547 | 0.481 | 0.682 | 0.0 |
