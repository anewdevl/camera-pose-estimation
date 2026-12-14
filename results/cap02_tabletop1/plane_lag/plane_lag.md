# Plane-lag analysis: cap02_tabletop1

Written by `scripts/analyze_plane_lag.py`; interpretation in `notes/plane_lag.md`. Lag = tracked flow / predicted flow over 5 frames (plane points: plane homography from ARKit; other points: LiDAR + ARKit). Medians with 95 % cluster-bootstrap intervals (resampling tracks).

## Lag by surface group

| tracker | group | n | median | ci_lo | ci_hi | pooled_ratio | median_abs_across | median_lag_lidar_prediction | median_px_homography_vs_lidar | alpha_rot | beta_trans | alpha_rot_far | beta_trans_far |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| online | table | 418126 | 0.885 | 0.878 | 0.890 | 0.804 | 0.107 | 0.885 | 0.105 | 0.802 | 0.807 | 0.762 | 0.735 |
| online | objects | 77149 | 0.891 | 0.884 | 0.897 | 0.821 |  |  |  |  |  |  |  |
| online | background | 193364 | 0.959 | 0.955 | 0.963 | 0.918 |  |  |  |  |  |  |  |
| offline | table | 644492 | 0.555 | 0.532 | 0.576 | 0.350 | 0.163 | 0.555 | 0.140 | 0.348 | 0.353 | 0.250 | 0.283 |
| offline | objects | 109426 | 0.676 | 0.632 | 0.714 | 0.385 |  |  |  |  |  |  |  |
| offline | background | 202672 | 0.935 | 0.927 | 0.943 | 0.765 |  |  |  |  |  |  |  |
| tapir | table | 425735 | 0.691 | 0.675 | 0.704 | 0.738 | 0.158 | 0.690 | 0.100 | 0.718 | 0.787 | 0.619 | 0.604 |
| tapir | objects | 69139 | 0.804 | 0.790 | 0.814 | 0.767 |  |  |  |  |  |  |  |
| tapir | background | 188903 | 0.936 | 0.930 | 0.942 | 0.953 |  |  |  |  |  |  |  |
| locotrack | table | 455399 | 0.704 | 0.687 | 0.720 | 0.624 | 0.227 | 0.704 | 0.121 | 0.627 | 0.619 | 0.504 | 0.475 |
| locotrack | objects | 98390 | 0.779 | 0.761 | 0.791 | 0.639 |  |  |  |  |  |  |  |
| locotrack | background | 213472 | 0.928 | 0.921 | 0.935 | 0.889 |  |  |  |  |  |  |  |

## Lag vs distance to strong structure (384x512 px)

| tracker | group | dist_lo | dist_hi | n | median | ci_lo | ci_hi |
|---|---|---|---|---|---|---|---|
| online | table | 0 | 2 | 86990 | 0.955 | 0.949 | 0.960 |
| online | table | 2 | 5 | 16051 | 0.955 | 0.943 | 0.967 |
| online | table | 5 | 10 | 21649 | 0.945 | 0.933 | 0.955 |
| online | table | 10 | 20 | 39874 | 0.923 | 0.915 | 0.931 |
| online | table | 20 | 40 | 76793 | 0.865 | 0.855 | 0.875 |
| online | table | 40 | 1000000000.000 | 176769 | 0.801 | 0.790 | 0.809 |
| online | background | 0 | 2 | 43399 | 0.997 | 0.987 | 1.007 |
| online | background | 2 | 5 | 7040 | 1.000 | 0.969 | 1.021 |
| online | background | 5 | 10 | 7966 | 0.999 | 0.976 | 1.018 |
| online | background | 10 | 20 | 11713 | 0.958 | 0.940 | 0.973 |
| online | background | 20 | 40 | 35339 | 0.955 | 0.947 | 0.962 |
| online | background | 40 | 1000000000.000 | 87907 | 0.943 | 0.938 | 0.949 |
| offline | table | 0 | 2 | 114623 | 0.849 | 0.813 | 0.873 |
| offline | table | 2 | 5 | 23894 | 0.801 | 0.714 | 0.849 |
| offline | table | 5 | 10 | 30423 | 0.814 | 0.772 | 0.852 |
| offline | table | 10 | 20 | 61141 | 0.730 | 0.678 | 0.760 |
| offline | table | 20 | 40 | 118870 | 0.573 | 0.541 | 0.603 |
| offline | table | 40 | 1000000000.000 | 295541 | 0.386 | 0.368 | 0.408 |
| offline | background | 0 | 2 | 49192 | 0.917 | 0.878 | 0.943 |
| offline | background | 2 | 5 | 8128 | 0.940 | 0.888 | 0.983 |
| offline | background | 5 | 10 | 8516 | 0.970 | 0.935 | 0.992 |
| offline | background | 10 | 20 | 12813 | 0.933 | 0.903 | 0.951 |
| offline | background | 20 | 40 | 36609 | 0.937 | 0.928 | 0.944 |
| offline | background | 40 | 1000000000.000 | 87414 | 0.936 | 0.930 | 0.943 |
| tapir | table | 0 | 2 | 95381 | 0.920 | 0.908 | 0.931 |
| tapir | table | 2 | 5 | 17787 | 0.900 | 0.880 | 0.917 |
| tapir | table | 5 | 10 | 24514 | 0.865 | 0.843 | 0.884 |
| tapir | table | 10 | 20 | 39176 | 0.759 | 0.738 | 0.778 |
| tapir | table | 20 | 40 | 72740 | 0.634 | 0.615 | 0.655 |
| tapir | table | 40 | 1000000000.000 | 176137 | 0.509 | 0.495 | 0.521 |
| tapir | background | 0 | 2 | 44233 | 0.968 | 0.950 | 0.982 |
| tapir | background | 2 | 5 | 7493 | 0.944 | 0.907 | 0.975 |
| tapir | background | 5 | 10 | 9177 | 0.974 | 0.947 | 0.993 |
| tapir | background | 10 | 20 | 11496 | 0.947 | 0.928 | 0.965 |
| tapir | background | 20 | 40 | 34111 | 0.931 | 0.920 | 0.940 |
| tapir | background | 40 | 1000000000.000 | 82393 | 0.923 | 0.916 | 0.930 |
| locotrack | table | 0 | 2 | 126786 | 0.896 | 0.884 | 0.909 |
| locotrack | table | 2 | 5 | 20514 | 0.883 | 0.850 | 0.910 |
| locotrack | table | 5 | 10 | 24369 | 0.862 | 0.833 | 0.885 |
| locotrack | table | 10 | 20 | 40398 | 0.797 | 0.763 | 0.823 |
| locotrack | table | 20 | 40 | 75228 | 0.643 | 0.615 | 0.669 |
| locotrack | table | 40 | 1000000000.000 | 168104 | 0.472 | 0.457 | 0.492 |
| locotrack | background | 0 | 2 | 56251 | 0.897 | 0.857 | 0.927 |
| locotrack | background | 2 | 5 | 8682 | 0.957 | 0.917 | 0.984 |
| locotrack | background | 5 | 10 | 9551 | 0.966 | 0.934 | 0.990 |
| locotrack | background | 10 | 20 | 13023 | 0.921 | 0.900 | 0.938 |
| locotrack | background | 20 | 40 | 37931 | 0.926 | 0.915 | 0.935 |
| locotrack | background | 40 | 1000000000.000 | 88034 | 0.934 | 0.929 | 0.940 |

## Equal low texture, far from structure (table texture quintiles)

| tracker | table_texture_quintile | group | n | median | ci_lo | ci_hi |
|---|---|---|---|---|---|---|
| online | 0 | table | 75087 | 0.799 | 0.787 | 0.809 |
| online | 0 | objects | 3862 | 0.635 | 0.601 | 0.673 |
| online | 0 | background | 3723 | 0.875 | 0.855 | 0.890 |
| online | 1 | table | 74034 | 0.816 | 0.805 | 0.824 |
| online | 1 | objects | 5036 | 0.704 | 0.670 | 0.737 |
| online | 1 | background | 13037 | 0.925 | 0.916 | 0.933 |
| online | 2 | table | 71033 | 0.821 | 0.809 | 0.832 |
| online | 2 | objects | 7302 | 0.763 | 0.734 | 0.794 |
| online | 2 | background | 36152 | 0.938 | 0.931 | 0.944 |
| online | 3 | table | 33310 | 0.881 | 0.869 | 0.895 |
| online | 3 | objects | 6310 | 0.851 | 0.825 | 0.870 |
| online | 3 | background | 70313 | 0.956 | 0.952 | 0.960 |
| online | 4 | table | 98 | 0.982 | 0.872 | 1.005 |
| online | 4 | objects | 32 |  |  |  |
| online | 4 | background | 21 |  |  |  |
| offline | 0 | table | 115360 | 0.407 | 0.384 | 0.427 |
| offline | 0 | objects | 4619 | 0.342 | 0.301 | 0.374 |
| offline | 0 | background | 3166 | 0.760 | 0.714 | 0.810 |
| offline | 1 | table | 113913 | 0.447 | 0.426 | 0.465 |
| offline | 1 | objects | 7587 | 0.377 | 0.338 | 0.430 |
| offline | 1 | background | 10824 | 0.889 | 0.873 | 0.905 |
| offline | 2 | table | 112012 | 0.434 | 0.412 | 0.454 |
| offline | 2 | objects | 12046 | 0.366 | 0.334 | 0.407 |
| offline | 2 | background | 26960 | 0.920 | 0.909 | 0.927 |
| offline | 3 | table | 72205 | 0.463 | 0.423 | 0.504 |
| offline | 3 | objects | 14427 | 0.408 | 0.355 | 0.465 |
| offline | 3 | background | 82273 | 0.948 | 0.943 | 0.953 |
| offline | 4 | table | 921 | 0.836 | 0.615 | 0.909 |
| offline | 4 | objects | 341 | 0.915 | 0.839 | 0.950 |
| offline | 4 | background | 800 | 0.960 | 0.934 | 0.970 |
| tapir | 0 | table | 76918 | 0.477 | 0.464 | 0.490 |
| tapir | 0 | objects | 2531 | 0.485 | 0.464 | 0.514 |
| tapir | 0 | background | 3093 | 0.804 | 0.774 | 0.832 |
| tapir | 1 | table | 74676 | 0.529 | 0.516 | 0.545 |
| tapir | 1 | objects | 4066 | 0.534 | 0.512 | 0.555 |
| tapir | 1 | background | 12508 | 0.894 | 0.881 | 0.908 |
| tapir | 2 | table | 70755 | 0.584 | 0.568 | 0.604 |
| tapir | 2 | objects | 6650 | 0.584 | 0.562 | 0.605 |
| tapir | 2 | background | 36002 | 0.914 | 0.905 | 0.921 |
| tapir | 3 | table | 26525 | 0.717 | 0.686 | 0.744 |
| tapir | 3 | objects | 4659 | 0.688 | 0.656 | 0.712 |
| tapir | 3 | background | 64900 | 0.940 | 0.934 | 0.946 |
| tapir | 4 | table | 3 |  |  |  |
| tapir | 4 | objects | 1 |  |  |  |
| tapir | 4 | background | 1 |  |  |  |
| locotrack | 0 | table | 82067 | 0.477 | 0.459 | 0.495 |
| locotrack | 0 | objects | 5967 | 0.425 | 0.389 | 0.461 |
| locotrack | 0 | background | 4409 | 0.851 | 0.829 | 0.873 |
| locotrack | 1 | table | 80454 | 0.512 | 0.497 | 0.528 |
| locotrack | 1 | objects | 9317 | 0.463 | 0.433 | 0.493 |
| locotrack | 1 | background | 19007 | 0.909 | 0.898 | 0.917 |
| locotrack | 2 | table | 69054 | 0.553 | 0.528 | 0.577 |
| locotrack | 2 | objects | 14114 | 0.532 | 0.497 | 0.568 |
| locotrack | 2 | background | 69819 | 0.928 | 0.921 | 0.933 |
| locotrack | 3 | table | 11757 | 0.866 | 0.814 | 0.896 |
| locotrack | 3 | objects | 3121 | 0.732 | 0.673 | 0.787 |
| locotrack | 3 | background | 32730 | 0.954 | 0.949 | 0.960 |
| locotrack | 4 | table | 0 |  |  |  |
| locotrack | 4 | objects | 0 |  |  |  |
| locotrack | 4 | background | 0 |  |  |  |

## Spatial correlation of the texture-controlled residual lag

| tracker | rho_own_vs_8nn | rho_own_vs_random8 | corr_0_30px | corr_30_60px | corr_60_120px | corr_120_250px | corr_250_500px |
|---|---|---|---|---|---|---|---|
| online | 0.731 | 0.004 | 0.597 | 0.590 | 0.513 | 0.307 | 0.074 |
| offline | 0.680 | 0.003 | 0.481 | 0.502 | 0.451 | 0.289 | 0.098 |
| tapir | 0.780 | 0.007 | 0.733 | 0.643 | 0.505 | 0.222 | -0.010 |
| locotrack | 0.605 | 0.003 | 0.450 | 0.392 | 0.333 | 0.197 | 0.032 |

## Appearance asymmetry along the predicted flow (online tracks)

| group | region | n | median_lag | ssd_P_cost(0.5)<cost(1.5) | ssd_P_cost(0)<cost(2) | ssd_P_surface_position_lowest_of_7 | ssd_median_cost(0.5)/cost(1.5) | zssd_P_cost(0.5)<cost(1.5) | zssd_P_cost(0)<cost(2) | zssd_P_surface_position_lowest_of_7 | zssd_median_cost(0.5)/cost(1.5) |
|---|---|---|---|---|---|---|---|---|---|---|---|
| table | far_dist>=20 | 12525 | 0.794 | 0.644 | 0.646 | 0.184 | 0.815 | 0.636 | 0.639 | 0.298 | 0.915 |
| table | near_dist<10 | 6637 | 0.934 | 0.602 | 0.569 | 0.644 | 0.935 | 0.507 | 0.459 | 0.688 | 0.996 |
| objects | far_dist>=20 | 1131 | 0.819 | 0.637 | 0.607 | 0.323 | 0.840 | 0.616 | 0.590 | 0.483 | 0.929 |
| objects | near_dist<10 | 2421 | 0.898 | 0.596 | 0.601 | 0.652 | 0.956 | 0.429 | 0.397 | 0.675 | 1.028 |
| background | far_dist>=20 | 5622 | 0.949 | 0.607 | 0.557 | 0.553 | 0.913 | 0.585 | 0.538 | 0.565 | 0.940 |
| background | near_dist<10 | 3072 | 0.969 | 0.570 | 0.551 | 0.449 | 0.937 | 0.507 | 0.481 | 0.460 | 0.994 |

## Sheen / shade (online, plane points)

| kind | lo | hi | texture | n | median | ci_lo | ci_hi |
|---|---|---|---|---|---|---|---|
| sheen_index | -1 | 0.050 | low_texture | 149356 | 0.833 | 0.822 | 0.843 |
| sheen_index | -1 | 0.050 | high_texture | 52601 | 0.970 | 0.962 | 0.977 |
| sheen_index | 0.050 | 0.150 | low_texture | 55779 | 0.812 | 0.799 | 0.828 |
| sheen_index | 0.050 | 0.150 | high_texture | 46492 | 0.887 | 0.872 | 0.895 |
| sheen_index | 0.150 | 0.300 | low_texture | 3741 | 0.721 | 0.627 | 0.784 |
| sheen_index | 0.150 | 0.300 | high_texture | 57016 | 0.908 | 0.898 | 0.918 |
| sheen_index | 0.300 | 1.000 | low_texture | 187 | 1.008 | 0.808 | 1.130 |
| sheen_index | 0.300 | 1.000 | high_texture | 52953 | 0.935 | 0.928 | 0.942 |
| shade_index | 0 | 0.800 | all | 24529 | 1.043 | 1.024 | 1.065 |
| shade_index | 0.800 | 0.900 | all | 8655 | 0.965 | 0.915 | 0.998 |
| shade_index | 0.900 | 1.100 | all | 371901 | 0.872 | 0.866 | 0.878 |
| shade_index | 1.100 | 9 | all | 13040 | 0.935 | 0.927 | 0.943 |

## Query category and track age (online, plane points)

| kind | age_lo | age_hi | n | median | ci_lo | ci_hi | frac_below_0_8 |
|---|---|---|---|---|---|---|---|
| query_points_on_plane |  |  | 1685 |  |  |  |  |
| query_near_structure | 0 | 5 | 2869 | 0.858 | 0.843 | 0.874 | 0.366 |
| query_near_structure | 5 | 30 | 12163 | 0.935 | 0.928 | 0.943 | 0.248 |
| query_near_structure | 30 | 120 | 39610 | 0.921 | 0.916 | 0.925 | 0.228 |
| query_near_structure | 120 | 400 | 30612 | 0.883 | 0.859 | 0.902 | 0.392 |
| query_near_structure | 400 | 1000000 | 95610 | 0.965 | 0.959 | 0.971 | 0.223 |
| query_far_from_structure | 0 | 5 | 4177 | 0.720 | 0.698 | 0.739 | 0.596 |
| query_far_from_structure | 5 | 30 | 16340 | 0.845 | 0.835 | 0.856 | 0.434 |
| query_far_from_structure | 30 | 120 | 39838 | 0.835 | 0.823 | 0.846 | 0.444 |
| query_far_from_structure | 120 | 400 | 33870 | 0.710 | 0.675 | 0.740 | 0.591 |
| query_far_from_structure | 400 | 1000000 | 143037 | 0.836 | 0.827 | 0.845 | 0.449 |

| kind | n | share_no_structure_within_20px | share_st_below_struct_thresh | median_st_at_query |
|---|---|---|---|---|
| query_points_on_plane | 1685 | 0.606 | 0.761 | 0.000 |

## Gap and flow magnitude (online)

| kind | gap | flow_lo | flow_hi | n | median | pooled |
|---|---|---|---|---|---|---|
| gap | 1 |  |  | 146865 | 0.843 | 0.831 |
| gap | 2 |  |  | 189864 | 0.869 | 0.818 |
| gap | 5 |  |  | 210222 | 0.883 | 0.805 |
| gap | 10 |  |  | 204907 | 0.888 | 0.757 |
| gap | 30 |  |  | 179480 | 0.887 | 0.613 |
| flow_magnitude_table |  | 3 | 8 | 79455 | 0.884 |  |
| flow_magnitude_off_plane |  | 3 | 8 | 57552 | 0.942 |  |
| flow_magnitude_table |  | 8 | 15 | 110241 | 0.894 |  |
| flow_magnitude_off_plane |  | 8 | 15 | 76390 | 0.934 |  |
| flow_magnitude_table |  | 15 | 30 | 107936 | 0.889 |  |
| flow_magnitude_off_plane |  | 15 | 30 | 63838 | 0.923 |  |
| flow_magnitude_table |  | 30 | 60 | 69081 | 0.847 |  |
| flow_magnitude_off_plane |  | 30 | 60 | 34530 | 0.930 |  |
| flow_magnitude_table |  | 60 | 1000000000.000 | 51413 | 0.898 |  |
| flow_magnitude_off_plane |  | 60 | 1000000000.000 | 38203 | 0.953 |  |

## Lag vs rotation speed (online, plane points, per 5-frame step)

| spearman_lag_vs_rotation | rotation_weighted_lag | median_pair_lag |
|---|---|---|
| -0.399 | 0.663 | 0.780 |

## Q2: rotation vs translation

| experiment | s | rotation_ratio | path_ratio | failed | keyframe_yaw | keyframe_tilt | keyframe_step_inplane | keyframe_step_normal | gap5_rotation_ratio | gap5_step_ratio | gap5_centroid_term_along | gap5_rotation_lever_term_along | gap5_centroid_term_abs | gap5_rotation_lever_term_abs |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| synthetic_uniform_plane_lag | 1.000 | 1.000 | 1.000 | 0 |  |  |  |  |  |  |  |  |  |  |
| synthetic_uniform_plane_lag | 0.900 | 0.978 | 0.991 | 0 |  |  |  |  |  |  |  |  |  |  |
| synthetic_uniform_plane_lag | 0.800 | 0.956 | 0.983 | 0 |  |  |  |  |  |  |  |  |  |  |
| synthetic_uniform_plane_lag | 0.700 | 0.934 | 0.976 | 0 |  |  |  |  |  |  |  |  |  |  |
| synthetic_uniform_plane_lag | 0.500 | 0.894 | 0.966 | 0 |  |  |  |  |  |  |  |  |  |  |
| synthetic_uniform_plane_lag | 0.300 | 0.850 | 0.949 | 0 |  |  |  |  |  |  |  |  |  |  |
| synthetic_uniform_plane_lag | 0.000 | 0.785 | 0.922 | 0 |  |  |  |  |  |  |  |  |  |  |
| synthetic_translational_flow_only_scaled | 0.000 | 0.971 | 0.317 | 0 |  |  |  |  |  |  |  |  |  |  |
| synthetic_translational_flow_only_scaled | 0.500 | 0.985 | 0.640 | 0 |  |  |  |  |  |  |  |  |  |  |
| synthetic_uniform_plane_lag_plane_share_0.3 | 0.500 | 0.937 | 0.977 | 0 |  |  |  |  |  |  |  |  |  |  |
| synthetic_uniform_plane_lag_plane_share_0.8 | 0.500 | 0.843 | 0.939 | 0 |  |  |  |  |  |  |  |  |  |  |
| linearised_uniform_plane_lag | 0.900 | 0.981 | 0.977 |  |  |  |  |  |  |  |  |  |  |  |
| linearised_uniform_plane_lag | 0.800 | 0.963 | 0.958 |  |  |  |  |  |  |  |  |  |  |  |
| linearised_uniform_plane_lag | 0.700 | 0.946 | 0.943 |  |  |  |  |  |  |  |  |  |  |  |
| linearised_uniform_plane_lag | 0.500 | 0.913 | 0.923 |  |  |  |  |  |  |  |  |  |  |  |
| linearised_uniform_plane_lag | 0.000 | 0.850 | 0.948 |  |  |  |  |  |  |  |  |  |  |  |
| real_real |  | 0.833 | 1.010 | 0 | 0.831 | 1.132 | 1.035 | 1.173 | 0.867 | 1.052 | 0.053 | -0.062 | 0.253 | 0.245 |
| real_plane_homography |  | 0.955 | 1.028 | 0 | 0.951 | 1.085 | 1.057 | 1.153 | 0.964 | 1.066 | 0.062 | -0.028 | 0.187 | 0.177 |
| real_all_predicted |  | 1.000 | 1.042 | 0 |  |  |  |  |  |  |  |  |  |  |
| real_plane_scaled | 0.900 | 0.818 | 1.000 | 0 |  |  |  |  |  |  |  |  |  |  |
| real_plane_scaled | 0.800 | 0.799 | 0.979 | 0 |  |  |  |  |  |  |  |  |  |  |
| real_plane_scaled | 0.700 | 0.788 | 0.969 | 0 |  |  |  |  |  |  |  |  |  |  |
| real_plane_scaled | 0.500 | 0.751 | 0.925 | 0 |  |  |  |  |  |  |  |  |  |  |

Figures: `fig_lag_map.png`, `fig_lag_crops.png`, `fig_lag_vs_texture.png`, `fig_q2.png`.

Runtime: 337 s.
