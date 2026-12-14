# cap03_tabletop2: depth sources (PromptDA refinement, Video Depth Anything baseline)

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
| full | lidar | 4.43 | 0.61 | 1.728 | 1.54 | 4.416 | 5.40 | 4.31 | 0.824 | 0 | 456 | 496 |
| full | promptda | 4.59 | 0.75 | 2.018 | 1.78 | 4.866 | 5.35 | 4.48 | 0.839 | 0 | 498 | 532 |
| full | promptda+lidarconf | 4.68 | 0.73 | 1.989 | 1.76 | 4.830 | 5.45 | 4.56 | 0.836 | 0 | 470 | 504 |
| full | vda_raw | 5.86 | 2.23 | 2.510 | 4.17 | 5.119 | 25.08 | 5.84 | 0.377 | 0 | 450 | 524 |
| full | vda_clip | 6.10 | 2.08 | 2.619 | 4.06 | 5.468 | 6.10 | 6.08 | 1.039 | 0 | 497 | 524 |
| full | vda_frame | 5.25 | 1.29 | 2.475 | 2.54 | 5.281 | 5.22 | 5.15 | 1.060 | 0 | 499 | 524 |
| full | vda_frame_affine | 5.98 | 2.86 | 4.953 | 4.50 | 8.055 | 5.90 | 5.88 | 1.040 | 1 | 392 | 482 |
| full | vda_large_raw | 4.73 | 1.85 | 2.401 | 3.10 | 4.636 | 22.62 | 4.61 | 0.406 | 0 | 454 | 518 |
| full | vda_large_clip | 6.09 | 1.76 | 2.593 | 3.35 | 5.687 | 6.05 | 5.99 | 0.945 | 0 | 486 | 518 |
| full | vda_large_frame | 6.06 | 1.25 | 2.556 | 2.68 | 5.625 | 5.93 | 5.91 | 0.968 | 0 | 488 | 518 |

## Wins / losses against `lidar` (lower is a win)

| variant vs `lidar` | ATE pgt: wins / losses (mean change) | RPE step cm: wins / losses (mean change) | RPE step deg: wins / losses (mean change) | ATE ARKit SE3: wins / losses (mean change) | ATE ARKit Sim3: wins / losses (mean change) |
|---|---|---|---|---|---|
| promptda | 0 / 1 of 1 (+4 %) | 0 / 1 of 1 (+22 %) | 0 / 1 of 1 (+17 %) | 1 / 0 of 1 (-1 %) | 0 / 1 of 1 (+4 %) |
| promptda+lidarconf | 0 / 1 of 1 (+6 %) | 0 / 1 of 1 (+20 %) | 0 / 1 of 1 (+15 %) | 0 / 1 of 1 (+1 %) | 0 / 1 of 1 (+6 %) |
| vda_raw | 0 / 1 of 1 (+32 %) | 0 / 1 of 1 (+265 %) | 0 / 1 of 1 (+45 %) | 0 / 1 of 1 (+365 %) | 0 / 1 of 1 (+35 %) |
| vda_clip | 0 / 1 of 1 (+38 %) | 0 / 1 of 1 (+240 %) | 0 / 1 of 1 (+52 %) | 0 / 1 of 1 (+13 %) | 0 / 1 of 1 (+41 %) |
| vda_frame | 0 / 1 of 1 (+19 %) | 0 / 1 of 1 (+112 %) | 0 / 1 of 1 (+43 %) | 1 / 0 of 1 (-3 %) | 0 / 1 of 1 (+19 %) |
| vda_frame_affine | 0 / 1 of 1 (+35 %) | 0 / 1 of 1 (+369 %) | 0 / 1 of 1 (+187 %) | 0 / 1 of 1 (+9 %) | 0 / 1 of 1 (+36 %) |
| vda_large_raw | 0 / 1 of 1 (+7 %) | 0 / 1 of 1 (+203 %) | 0 / 1 of 1 (+39 %) | 0 / 1 of 1 (+319 %) | 0 / 1 of 1 (+7 %) |
| vda_large_clip | 0 / 1 of 1 (+37 %) | 0 / 1 of 1 (+188 %) | 0 / 1 of 1 (+50 %) | 0 / 1 of 1 (+12 %) | 0 / 1 of 1 (+39 %) |
| vda_large_frame | 0 / 1 of 1 (+37 %) | 0 / 1 of 1 (+105 %) | 0 / 1 of 1 (+48 %) | 0 / 1 of 1 (+10 %) | 0 / 1 of 1 (+37 %) |

## Depth of each source against the LiDAR

Measured at LiDAR pixels with full confidence inside the depth range, pooled over all frames.
**The LiDAR is itself not ground truth**, so these numbers are disagreement with the LiDAR,
not error. PromptDA is prompted with this LiDAR depth, and the aligned VDA variants were
fitted to these same pixels, so their agreement is partly by construction. "bias" is the
median of source minus LiDAR; "per-frame ratio" is the range of the per-frame median ratio.

| segment | source | abs rel | delta < 1.05 | delta < 1.25 | bias cm | median source / LiDAR | per-frame ratio min | per-frame ratio max | RMSE cm |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| full | promptda | 0.0233 | 0.927 | 0.993 | -0.42 | 0.986 | 0.973 | 1.033 | 6.30 |
| full | vda_raw | 1.9836 | 0.028 | 0.111 | 65.26 | 3.186 | 2.197 | 3.910 | 64.51 |
| full | vda_clip | 0.1813 | 0.236 | 0.773 | -0.00 | 1.000 | 0.689 | 1.227 | 34.57 |
| full | vda_frame | 0.1533 | 0.312 | 0.844 | 0.00 | 1.000 | 1.000 | 1.000 | 34.13 |
| full | vda_frame_affine | 0.2221 | 0.261 | 0.645 | 0.08 | 1.002 | 0.928 | 1.124 | 18.47 |
| full | vda_large_raw | 1.5275 | 0.014 | 0.096 | 50.50 | 2.672 | 2.015 | 3.057 | 50.00 |
| full | vda_large_clip | 0.1660 | 0.271 | 0.807 | 0.00 | 1.000 | 0.754 | 1.144 | 32.65 |
| full | vda_large_frame | 0.1463 | 0.340 | 0.843 | 0.00 | 1.000 | 1.000 | 1.000 | 32.59 |

## Scale fitted to the LiDAR (aligned VDA variants)

The factor the model depth was multiplied by; 1 / factor is how many times too far the
model reads.

| segment | variant | scale median | scale min | scale max | shift median cm |
|---|---|---:|---:|---:|---:|
| full | vda_clip | 0.314 | 0.314 | 0.314 | 0.0 |
| full | vda_frame | 0.316 | 0.256 | 0.455 | 0.0 |
| full | vda_frame_affine | 1.365 | 0.374 | 2.148 | -99.4 |
| full | vda_large_clip | 0.374 | 0.374 | 0.374 | 0.0 |
| full | vda_large_frame | 0.367 | 0.327 | 0.496 | 0.0 |
