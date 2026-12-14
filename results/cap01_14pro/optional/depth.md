# cap01_14pro: depth sources (PromptDA refinement, Video Depth Anything baseline)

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
| easy | lidar | 4.39 | 1.59 | 0.331 | 2.84 | 0.811 | 2.48 | 2.11 | 1.012 | 0 | 518 | 620 |
| easy | promptda | 4.47 | 1.69 | 0.406 | 3.04 | 0.869 | 2.38 | 2.33 | 1.004 | 0 | 635 | 790 |
| easy | promptda+lidarconf | 4.65 | 1.65 | 0.367 | 2.97 | 0.878 | 2.51 | 2.49 | 1.003 | 0 | 513 | 621 |
| easy | vda_raw | 4.25 | 3.02 | 0.752 | 4.51 | 1.175 | 37.26 | 3.14 | 0.749 | 0 | 561 | 784 |
| easy | vda_clip | 4.08 | 3.00 | 0.671 | 4.42 | 1.035 | 5.73 | 2.97 | 0.958 | 0 | 609 | 784 |
| easy | vda_frame | 4.82 | 2.52 | 0.646 | 4.39 | 1.021 | 6.13 | 2.95 | 0.954 | 0 | 610 | 784 |
| easy | vda_frame_affine | 4.67 | 2.09 | 0.616 | 3.60 | 0.968 | 2.56 | 2.40 | 0.992 | 0 | 606 | 784 |
| easy | vda_large_raw | 6.48 | 4.46 | 1.549 | 5.74 | 1.925 | 18.37 | 5.68 | 0.863 | 0 | 558 | 778 |
| easy | vda_large_clip | 7.60 | 5.05 | 1.119 | 5.67 | 1.484 | 9.10 | 5.62 | 1.069 | 0 | 593 | 780 |
| easy | vda_large_frame | 5.13 | 1.88 | 0.533 | 3.39 | 1.247 | 7.22 | 3.21 | 1.062 | 0 | 597 | 780 |
| medium | lidar | 3.31 | 1.42 | 0.470 | 2.75 | 0.977 | 3.71 | 3.67 | 1.007 | 0 | 272 | 312 |
| medium | promptda | 2.97 | 1.35 | 0.424 | 2.65 | 0.869 | 3.08 | 3.06 | 0.996 | 0 | 334 | 404 |
| medium | promptda+lidarconf | 3.58 | 1.39 | 0.469 | 3.00 | 1.071 | 3.80 | 3.78 | 1.006 | 0 | 277 | 314 |
| medium | vda_raw | 11.16 | 8.40 | 2.308 | 15.40 | 2.556 | 29.68 | 11.26 | 0.730 | 3 | 251 | 384 |
| medium | vda_clip | 10.29 | 7.24 | 1.144 | 14.91 | 1.931 | 10.45 | 10.45 | 0.997 | 2 | 292 | 404 |
| medium | vda_frame | 4.52 | 3.01 | 0.971 | 5.07 | 1.604 | 4.93 | 4.79 | 0.985 | 0 | 302 | 404 |
| medium | vda_frame_affine | 4.00 | 3.01 | 0.966 | 4.86 | 1.530 | 4.53 | 4.07 | 0.974 | 0 | 300 | 402 |
| medium | vda_large_raw | 6.51 | 5.13 | 1.421 | 9.58 | 2.169 | 28.99 | 5.71 | 0.725 | 0 | 254 | 378 |
| medium | vda_large_clip | 6.23 | 4.92 | 1.188 | 9.50 | 1.995 | 6.93 | 5.62 | 0.948 | 0 | 286 | 400 |
| medium | vda_large_frame | 3.60 | 2.76 | 0.974 | 4.34 | 1.513 | 4.84 | 3.52 | 0.957 | 1 | 302 | 400 |
| hard | lidar | 3.86 | 2.28 | 0.455 | 3.40 | 0.825 | 8.65 | 2.74 | 1.080 | 0 | 463 | 576 |
| hard | promptda | 5.18 | 2.46 | 0.495 | 3.79 | 0.856 | 6.93 | 3.61 | 1.057 | 0 | 550 | 681 |
| hard | promptda+lidarconf | 5.00 | 2.49 | 0.533 | 3.56 | 0.777 | 7.26 | 3.47 | 1.061 | 0 | 482 | 573 |
| hard | vda_raw | 16.01 | 6.32 | 1.632 | 11.49 | 3.196 | 66.56 | 15.00 | 0.627 | 4 | 346 | 640 |
| hard | vda_clip | 16.28 | 6.64 | 1.641 | 11.70 | 3.016 | 23.54 | 15.23 | 0.859 | 3 | 429 | 677 |
| hard | vda_frame | 19.19 | 9.54 | 1.791 | 13.28 | 2.513 | 20.28 | 17.28 | 0.911 | 1 | 436 | 681 |
| hard | vda_frame_affine | 21.37 | 6.46 | 1.574 | 12.05 | 2.491 | 20.04 | 19.89 | 1.023 | 4 | 424 | 674 |
| hard | vda_large_raw | 15.09 | 6.83 | 1.936 | 10.40 | 2.787 | 53.30 | 13.45 | 0.680 | 1 | 386 | 655 |
| hard | vda_large_clip | 13.73 | 6.32 | 1.506 | 10.14 | 2.279 | 14.14 | 12.17 | 0.938 | 2 | 450 | 678 |
| hard | vda_large_frame | 14.87 | 6.24 | 1.342 | 10.87 | 2.333 | 14.16 | 13.45 | 0.961 | 4 | 457 | 680 |

## Wins / losses against `lidar` (lower is a win)

| variant vs `lidar` | ATE pgt: wins / losses (mean change) | RPE step cm: wins / losses (mean change) | RPE step deg: wins / losses (mean change) | ATE ARKit SE3: wins / losses (mean change) | ATE ARKit Sim3: wins / losses (mean change) |
|---|---|---|---|---|---|
| promptda | 1 / 2 of 3 (+9 %) | 1 / 2 of 3 (+3 %) | 1 / 2 of 3 (+7 %) | 3 / 0 of 3 (-14 %) | 1 / 2 of 3 (+9 %) |
| promptda+lidarconf | 0 / 3 of 3 (+14 %) | 1 / 2 of 3 (+4 %) | 1 / 2 of 3 (+9 %) | 1 / 2 of 3 (-4 %) | 0 / 3 of 3 (+16 %) |
| vda_raw | 1 / 2 of 3 (+183 %) | 0 / 3 of 3 (+254 %) | 0 / 3 of 3 (+259 %) | 0 / 3 of 3 (+925 %) | 0 / 3 of 3 (+235 %) |
| vda_clip | 1 / 2 of 3 (+175 %) | 0 / 3 of 3 (+230 %) | 0 / 3 of 3 (+169 %) | 0 / 3 of 3 (+162 %) | 0 / 3 of 3 (+227 %) |
| vda_frame | 0 / 3 of 3 (+148 %) | 0 / 3 of 3 (+163 %) | 0 / 3 of 3 (+165 %) | 0 / 3 of 3 (+105 %) | 0 / 3 of 3 (+201 %) |
| vda_frame_affine | 0 / 3 of 3 (+160 %) | 0 / 3 of 3 (+109 %) | 0 / 3 of 3 (+146 %) | 0 / 3 of 3 (+52 %) | 0 / 3 of 3 (+217 %) |
| vda_large_raw | 0 / 3 of 3 (+145 %) | 0 / 3 of 3 (+214 %) | 0 / 3 of 3 (+298 %) | 0 / 3 of 3 (+613 %) | 0 / 3 of 3 (+206 %) |
| vda_large_clip | 0 / 3 of 3 (+139 %) | 0 / 3 of 3 (+214 %) | 0 / 3 of 3 (+207 %) | 0 / 3 of 3 (+139 %) | 0 / 3 of 3 (+188 %) |
| vda_large_frame | 0 / 3 of 3 (+104 %) | 0 / 3 of 3 (+96 %) | 0 / 3 of 3 (+121 %) | 0 / 3 of 3 (+95 %) | 1 / 2 of 3 (+146 %) |

## Depth of each source against the LiDAR

Measured at LiDAR pixels with full confidence inside the depth range, pooled over all frames.
**The LiDAR is itself not ground truth**, so these numbers are disagreement with the LiDAR,
not error. PromptDA is prompted with this LiDAR depth, and the aligned VDA variants were
fitted to these same pixels, so their agreement is partly by construction. "bias" is the
median of source minus LiDAR; "per-frame ratio" is the range of the per-frame median ratio.

| segment | source | abs rel | delta < 1.05 | delta < 1.25 | bias cm | median source / LiDAR | per-frame ratio min | per-frame ratio max | RMSE cm |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| easy | promptda | 0.0214 | 0.940 | 0.991 | 1.38 | 1.012 | 1.005 | 1.016 | 7.90 |
| easy | vda_raw | 0.2922 | 0.002 | 0.425 | 29.46 | 1.270 | 1.170 | 1.426 | 36.81 |
| easy | vda_clip | 0.0656 | 0.475 | 0.975 | 0.00 | 1.000 | 0.922 | 1.123 | 10.91 |
| easy | vda_frame | 0.0577 | 0.546 | 0.987 | 0.00 | 1.000 | 1.000 | 1.000 | 10.23 |
| easy | vda_frame_affine | 0.0518 | 0.626 | 0.981 | 0.09 | 1.001 | 0.988 | 1.020 | 10.39 |
| easy | vda_large_raw | 0.2615 | 0.001 | 0.566 | 28.35 | 1.241 | 1.176 | 1.376 | 39.40 |
| easy | vda_large_clip | 0.0485 | 0.715 | 0.978 | 0.00 | 1.000 | 0.948 | 1.109 | 12.57 |
| easy | vda_large_frame | 0.0396 | 0.805 | 0.983 | 0.00 | 1.000 | 1.000 | 1.000 | 11.84 |
| medium | promptda | 0.0177 | 0.942 | 0.995 | 0.94 | 1.007 | 1.000 | 1.013 | 5.81 |
| medium | vda_raw | 0.3431 | 0.018 | 0.314 | 44.45 | 1.321 | 1.093 | 1.697 | 59.22 |
| medium | vda_clip | 0.0976 | 0.379 | 0.918 | 0.00 | 1.000 | 0.828 | 1.285 | 20.61 |
| medium | vda_frame | 0.0495 | 0.706 | 0.963 | 0.00 | 1.000 | 1.000 | 1.000 | 12.26 |
| medium | vda_frame_affine | 0.0456 | 0.719 | 0.972 | -0.31 | 0.998 | 0.974 | 1.024 | 10.98 |
| medium | vda_large_raw | 0.2948 | 0.010 | 0.352 | 39.84 | 1.294 | 1.103 | 1.443 | 55.12 |
| medium | vda_large_clip | 0.0655 | 0.436 | 0.984 | 0.00 | 1.000 | 0.852 | 1.115 | 14.13 |
| medium | vda_large_frame | 0.0427 | 0.755 | 0.972 | 0.00 | 1.000 | 1.000 | 1.000 | 11.44 |
| hard | promptda | 0.0153 | 0.976 | 0.998 | 1.19 | 1.009 | 0.998 | 1.020 | 7.43 |
| hard | vda_raw | 0.3567 | 0.028 | 0.303 | 47.16 | 1.344 | 1.154 | 1.650 | 63.83 |
| hard | vda_clip | 0.1082 | 0.265 | 0.915 | 0.00 | 1.000 | 0.859 | 1.228 | 25.21 |
| hard | vda_frame | 0.0989 | 0.317 | 0.906 | 0.00 | 1.000 | 1.000 | 1.000 | 25.89 |
| hard | vda_frame_affine | 0.0966 | 0.259 | 0.963 | 2.14 | 1.018 | 0.962 | 1.083 | 22.77 |
| hard | vda_large_raw | 0.3230 | 0.011 | 0.388 | 44.89 | 1.294 | 1.058 | 1.552 | 57.73 |
| hard | vda_large_clip | 0.0960 | 0.305 | 0.950 | 0.00 | 1.000 | 0.818 | 1.200 | 20.82 |
| hard | vda_large_frame | 0.0763 | 0.483 | 0.934 | 0.00 | 1.000 | 1.000 | 1.000 | 21.81 |

## Scale fitted to the LiDAR (aligned VDA variants)

The factor the model depth was multiplied by; 1 / factor is how many times too far the
model reads.

| segment | variant | scale median | scale min | scale max | shift median cm |
|---|---|---:|---:|---:|---:|
| easy | vda_clip | 0.787 | 0.787 | 0.787 | 0.0 |
| easy | vda_frame | 0.789 | 0.701 | 0.854 | 0.0 |
| easy | vda_frame_affine | 0.840 | 0.717 | 0.913 | -8.1 |
| easy | vda_large_clip | 0.806 | 0.806 | 0.806 | 0.0 |
| easy | vda_large_frame | 0.808 | 0.727 | 0.850 | 0.0 |
| medium | vda_clip | 0.757 | 0.757 | 0.757 | 0.0 |
| medium | vda_frame | 0.758 | 0.589 | 0.915 | 0.0 |
| medium | vda_frame_affine | 0.761 | 0.525 | 1.038 | 1.4 |
| medium | vda_large_clip | 0.773 | 0.773 | 0.773 | 0.0 |
| medium | vda_large_frame | 0.765 | 0.693 | 0.907 | 0.0 |
| hard | vda_clip | 0.744 | 0.744 | 0.744 | 0.0 |
| hard | vda_frame | 0.741 | 0.606 | 0.866 | 0.0 |
| hard | vda_frame_affine | 0.749 | 0.579 | 1.117 | 1.7 |
| hard | vda_large_clip | 0.773 | 0.773 | 0.773 | 0.0 |
| hard | vda_large_frame | 0.770 | 0.644 | 0.945 | 0.0 |
