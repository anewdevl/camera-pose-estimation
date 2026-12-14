# cap04_tabletop3: ICP refinement of the solved poses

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
| full | default | 1.67 | 0.39 | 0.459 | 0.72 | 0.903 | 1.69 | 1.65 | 16.0 |
| full | default+icp | 2.16 | 0.54 | 0.767 | 0.97 | 1.440 | 2.91 | 2.23 | 31.2 |

## Wins / losses against `default` (lower is a win)

| variant vs `default` | ATE pgt: wins / losses (mean change) | RPE step cm: wins / losses (mean change) | RPE step deg: wins / losses (mean change) | ATE ARKit SE3: wins / losses (mean change) |
|---|---|---|---|---|
| default+icp | 0 / 1 of 1 (+30 %) | 0 / 1 of 1 (+39 %) | 0 / 1 of 1 (+67 %) | 0 / 1 of 1 (+72 %) |

## What ICP did

"change" is how far ICP moved the relative pose of a pair (accepted pairs only);
"largest pose shift" is the biggest difference between the two trajectories at any frame;
"plane RMSE" is the point-to-plane distance over the matched points before and after.

| segment | variant | pairs | ICP accepted % | rejected (reason count) | median change mm | max change mm | median change deg | max change deg | median overlap | plane RMSE before mm | plane RMSE after mm | largest pose shift cm | ICP s |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| full | default+icp | 639 | 90.0 | overlap_drop 63, rmse_rise 1 | 2.18 | 18.1 | 0.181 | 1.43 | 0.90 | 3.89 | 3.65 | 6.6 | 15.2 |
