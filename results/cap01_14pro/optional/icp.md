# cap01_14pro: ICP refinement of the solved poses

Written by `scripts/exp_icp.py`. `default` is the default pipeline; `default+icp` refines
each solved pair `(a, b)` with guarded point-to-plane ICP between the two LiDAR depth maps,
starting from the solved relative pose, and chains the pairs the same way.

**The references are not ground truth.** `pgt` columns compare with the Pi3X pseudo-GT (poses predicted by a 3D model on about every 10th frame) after Sim3 alignment; `ARKit` is the phone's own visual-inertial odometry. With three segments nothing here is a significance claim: read the per-segment values and the wins / losses.

Declared before any result: ICP parameters `{'stride': 2, 'max_corr_m': 0.05, 'max_normal_deg': 30.0, 'edge_rel': 0.05, 'max_iter': 20, 'tol_m': 1e-05, 'tol_deg': 0.001, 'min_eig_ratio': 0.01, 'min_conf': 2, 'max_depth_m': 4.5, 'min_pairs': 500}`; guard
`{'min_overlap': 0.3, 'max_overlap_drop': 0.02, 'max_rmse_ratio': 1.05, 'max_dt_m': 0.05, 'max_dr_deg': 2.0}` (a refinement that fails any check is discarded and the solved
pose is kept).

## Pose accuracy

| segment | variant | ATE pgt Sim3 cm | RPE step cm | RPE step deg | RPE 1 s cm | RPE 1 s deg | ATE ARKit SE3 cm | ATE ARKit Sim3 cm | runtime s |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| easy | default | 4.39 | 1.59 | 0.331 | 2.84 | 0.811 | 2.48 | 2.11 | 10.3 |
| easy | default+icp | 3.03 | 1.72 | 0.537 | 2.73 | 0.846 | 1.61 | 1.57 | 19.4 |
| medium | default | 3.31 | 1.42 | 0.470 | 2.75 | 0.977 | 3.71 | 3.67 | 10.1 |
| medium | default+icp | 1.90 | 1.40 | 0.381 | 2.12 | 0.637 | 2.13 | 2.05 | 18.6 |
| hard | default | 3.86 | 2.28 | 0.455 | 3.40 | 0.825 | 8.65 | 2.74 | 10.7 |
| hard | default+icp | 3.79 | 2.09 | 0.523 | 3.47 | 0.824 | 3.87 | 2.52 | 17.8 |

## Wins / losses against `default` (lower is a win)

| variant vs `default` | ATE pgt: wins / losses (mean change) | RPE step cm: wins / losses (mean change) | RPE step deg: wins / losses (mean change) | ATE ARKit SE3: wins / losses (mean change) |
|---|---|---|---|---|
| default+icp | 3 / 0 of 3 (-25 %) | 2 / 1 of 3 (-0 %) | 1 / 2 of 3 (+19 %) | 3 / 0 of 3 (-44 %) |

## What ICP did

"change" is how far ICP moved the relative pose of a pair (accepted pairs only);
"largest pose shift" is the biggest difference between the two trajectories at any frame;
"plane RMSE" is the point-to-plane distance over the matched points before and after.

| segment | variant | pairs | ICP accepted % | rejected (reason count) | median change mm | max change mm | median change deg | max change deg | median overlap | plane RMSE before mm | plane RMSE after mm | largest pose shift cm | ICP s |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| easy | default+icp | 449 | 95.1 | overlap_drop 22 | 4.92 | 19.1 | 0.296 | 1.03 | 0.86 | 6.22 | 5.86 | 10.6 | 9.0 |
| medium | default+icp | 449 | 96.7 | overlap_drop 13, rmse_rise 2 | 5.53 | 23.3 | 0.193 | 1.01 | 0.88 | 5.68 | 5.25 | 18.6 | 8.5 |
| hard | default+icp | 449 | 93.8 | overlap_drop 27, rmse_rise 1 | 6.63 | 38.1 | 0.229 | 1.38 | 0.90 | 5.98 | 5.48 | 21.0 | 7.1 |
