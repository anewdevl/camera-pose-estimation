# cap02_tabletop1: depth sources (PromptDA refinement, Video Depth Anything baseline)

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
| full | lidar | 5.60 | 0.92 | 2.872 | 1.53 | 5.162 | 7.26 | 5.37 | 0.692 | 0 | 795 | 884 |
| full | promptda | 6.29 | 1.13 | 3.253 | 1.79 | 5.814 | 9.81 | 6.03 | 0.579 | 0 | 864 | 999 |
| full | promptda+lidarconf | 6.37 | 1.10 | 3.221 | 1.76 | 5.683 | 8.52 | 6.11 | 0.641 | 0 | 775 | 886 |
| full | vda_raw | 9.61 | 2.48 | 7.002 | 3.81 | 11.228 | 72.57 | 9.35 | 0.099 | 6 | 403 | 990 |
| full | vda_clip | 6.24 | 2.58 | 3.847 | 3.68 | 5.840 | 6.31 | 5.96 | 0.837 | 0 | 818 | 990 |
| full | vda_frame | 5.91 | 1.55 | 4.331 | 2.14 | 6.139 | 6.01 | 5.67 | 0.845 | 0 | 811 | 990 |
| full | vda_frame_affine | 7.22 | 2.46 | 5.566 | 3.45 | 8.153 | 6.99 | 6.99 | 0.991 | 0 | 671 | 926 |
| full | vda_large_raw | 9.00 | 1.97 | 4.705 | 3.10 | 8.522 | 30.77 | 8.76 | 0.224 | 1 | 696 | 988 |
| full | vda_large_clip | 7.41 | 1.89 | 3.360 | 2.83 | 5.515 | 7.92 | 7.21 | 0.750 | 0 | 949 | 988 |
| full | vda_large_frame | 7.59 | 1.40 | 3.369 | 2.32 | 5.575 | 8.12 | 7.42 | 0.747 | 0 | 937 | 988 |

## Wins / losses against `lidar` (lower is a win)

| variant vs `lidar` | ATE pgt: wins / losses (mean change) | RPE step cm: wins / losses (mean change) | RPE step deg: wins / losses (mean change) | ATE ARKit SE3: wins / losses (mean change) | ATE ARKit Sim3: wins / losses (mean change) |
|---|---|---|---|---|---|
| promptda | 0 / 1 of 1 (+12 %) | 0 / 1 of 1 (+22 %) | 0 / 1 of 1 (+13 %) | 0 / 1 of 1 (+35 %) | 0 / 1 of 1 (+12 %) |
| promptda+lidarconf | 0 / 1 of 1 (+14 %) | 0 / 1 of 1 (+19 %) | 0 / 1 of 1 (+12 %) | 0 / 1 of 1 (+17 %) | 0 / 1 of 1 (+14 %) |
| vda_raw | 0 / 1 of 1 (+72 %) | 0 / 1 of 1 (+169 %) | 0 / 1 of 1 (+144 %) | 0 / 1 of 1 (+900 %) | 0 / 1 of 1 (+74 %) |
| vda_clip | 0 / 1 of 1 (+11 %) | 0 / 1 of 1 (+180 %) | 0 / 1 of 1 (+34 %) | 1 / 0 of 1 (-13 %) | 0 / 1 of 1 (+11 %) |
| vda_frame | 0 / 1 of 1 (+5 %) | 0 / 1 of 1 (+67 %) | 0 / 1 of 1 (+51 %) | 1 / 0 of 1 (-17 %) | 0 / 1 of 1 (+6 %) |
| vda_frame_affine | 0 / 1 of 1 (+29 %) | 0 / 1 of 1 (+166 %) | 0 / 1 of 1 (+94 %) | 1 / 0 of 1 (-4 %) | 0 / 1 of 1 (+30 %) |
| vda_large_raw | 0 / 1 of 1 (+61 %) | 0 / 1 of 1 (+114 %) | 0 / 1 of 1 (+64 %) | 0 / 1 of 1 (+324 %) | 0 / 1 of 1 (+63 %) |
| vda_large_clip | 0 / 1 of 1 (+32 %) | 0 / 1 of 1 (+104 %) | 0 / 1 of 1 (+17 %) | 0 / 1 of 1 (+9 %) | 0 / 1 of 1 (+34 %) |
| vda_large_frame | 0 / 1 of 1 (+36 %) | 0 / 1 of 1 (+51 %) | 0 / 1 of 1 (+17 %) | 0 / 1 of 1 (+12 %) | 0 / 1 of 1 (+38 %) |

## Depth of each source against the LiDAR

Measured at LiDAR pixels with full confidence inside the depth range, pooled over all frames.
**The LiDAR is itself not ground truth**, so these numbers are disagreement with the LiDAR,
not error. PromptDA is prompted with this LiDAR depth, and the aligned VDA variants were
fitted to these same pixels, so their agreement is partly by construction. "bias" is the
median of source minus LiDAR; "per-frame ratio" is the range of the per-frame median ratio.

| segment | source | abs rel | delta < 1.05 | delta < 1.25 | bias cm | median source / LiDAR | per-frame ratio min | per-frame ratio max | RMSE cm |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| full | promptda | 0.0345 | 0.839 | 0.981 | -0.57 | 0.977 | 0.957 | 1.051 | 4.17 |
| full | vda_raw | 4.7729 | 0.000 | 0.003 | 119.52 | 5.898 | 3.583 | 8.437 | 183.35 |
| full | vda_clip | 0.2667 | 0.103 | 0.514 | 0.00 | 1.000 | 0.607 | 1.431 | 32.89 |
| full | vda_frame | 0.1723 | 0.344 | 0.755 | 0.00 | 1.000 | 1.000 | 1.000 | 33.24 |
| full | vda_frame_affine | 0.2580 | 0.247 | 0.631 | -0.12 | 0.995 | 0.895 | 1.028 | 24.26 |
| full | vda_large_raw | 2.0715 | 0.041 | 0.137 | 55.55 | 3.299 | 2.502 | 4.009 | 53.72 |
| full | vda_large_clip | 0.2407 | 0.159 | 0.643 | 0.00 | 1.000 | 0.759 | 1.215 | 37.96 |
| full | vda_large_frame | 0.2185 | 0.196 | 0.722 | 0.00 | 1.000 | 1.000 | 1.000 | 38.34 |

## Scale fitted to the LiDAR (aligned VDA variants)

The factor the model depth was multiplied by; 1 / factor is how many times too far the
model reads.

| segment | variant | scale median | scale min | scale max | shift median cm |
|---|---|---:|---:|---:|---:|
| full | vda_clip | 0.170 | 0.170 | 0.170 | 0.0 |
| full | vda_frame | 0.159 | 0.119 | 0.279 | 0.0 |
| full | vda_frame_affine | 0.340 | 0.096 | 0.877 | -25.4 |
| full | vda_large_clip | 0.303 | 0.303 | 0.303 | 0.0 |
| full | vda_large_frame | 0.298 | 0.249 | 0.400 | 0.0 |
