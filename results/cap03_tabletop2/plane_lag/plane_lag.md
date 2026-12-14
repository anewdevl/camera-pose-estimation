# Plane-lag analysis: cap03_tabletop2

Written by `scripts/analyze_plane_lag.py`; interpretation in `notes/plane_lag.md`. Lag = tracked flow / predicted flow over 5 frames (plane points: plane homography from ARKit; other points: LiDAR + ARKit). Medians with 95 % cluster-bootstrap intervals (resampling tracks).

## Lag by surface group

| tracker | group | n | median | ci_lo | ci_hi | pooled_ratio | median_abs_across | median_lag_lidar_prediction | median_px_homography_vs_lidar | alpha_rot | beta_trans | alpha_rot_far | beta_trans_far |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| online | table | 191140 | 0.921 | 0.914 | 0.927 | 0.729 | 0.088 | 0.921 | 0.102 | 0.720 | 0.736 | 0.582 | 0.500 |
| online | objects | 91711 | 0.994 | 0.993 | 0.996 | 0.983 |  |  |  |  |  |  |  |
| online | background | 58407 | 0.993 | 0.991 | 0.996 | 0.970 |  |  |  |  |  |  |  |
| offline | table | 316945 | 0.339 | 0.302 | 0.377 | 0.231 | 0.129 | 0.339 | 0.124 | 0.274 | 0.204 | 0.202 | 0.117 |
| offline | objects | 93319 | 1.000 | 0.999 | 1.001 | 0.986 |  |  |  |  |  |  |  |
| offline | background | 50583 | 0.985 | 0.982 | 0.989 | 0.916 |  |  |  |  |  |  |  |
| tapir | table | 197732 | 0.835 | 0.819 | 0.851 | 0.610 | 0.110 | 0.834 | 0.099 | 0.617 | 0.604 | 0.388 | 0.238 |
| tapir | objects | 85553 | 0.998 | 0.996 | 1.000 | 0.996 |  |  |  |  |  |  |  |
| tapir | background | 54318 | 0.988 | 0.984 | 0.992 | 0.967 |  |  |  |  |  |  |  |
| locotrack | table | 252234 | 0.819 | 0.805 | 0.834 | 0.619 | 0.162 | 0.819 | 0.082 | 0.641 | 0.600 | 0.536 | 0.398 |
| locotrack | objects | 94467 | 1.004 | 1.002 | 1.005 | 1.001 |  |  |  |  |  |  |  |
| locotrack | background | 58409 | 0.987 | 0.984 | 0.990 | 0.971 |  |  |  |  |  |  |  |

## Lag vs distance to strong structure (384x512 px)

| tracker | group | dist_lo | dist_hi | n | median | ci_lo | ci_hi |
|---|---|---|---|---|---|---|---|
| online | table | 0 | 2 | 58299 | 0.970 | 0.967 | 0.973 |
| online | table | 2 | 5 | 11393 | 0.955 | 0.947 | 0.964 |
| online | table | 5 | 10 | 13796 | 0.931 | 0.921 | 0.941 |
| online | table | 10 | 20 | 29231 | 0.922 | 0.911 | 0.932 |
| online | table | 20 | 40 | 42875 | 0.874 | 0.858 | 0.888 |
| online | table | 40 | 1000000000.000 | 35546 | 0.795 | 0.774 | 0.820 |
| online | background | 0 | 2 | 13339 | 1.012 | 1.005 | 1.020 |
| online | background | 2 | 5 | 2949 | 1.010 | 1.004 | 1.018 |
| online | background | 5 | 10 | 2634 | 1.000 | 0.994 | 1.005 |
| online | background | 10 | 20 | 5712 | 0.998 | 0.993 | 1.003 |
| online | background | 20 | 40 | 11859 | 0.990 | 0.986 | 0.993 |
| online | background | 40 | 1000000000.000 | 21914 | 0.985 | 0.980 | 0.989 |
| offline | table | 0 | 2 | 73737 | 0.734 | 0.678 | 0.782 |
| offline | table | 2 | 5 | 13927 | 0.608 | 0.493 | 0.719 |
| offline | table | 5 | 10 | 20046 | 0.526 | 0.436 | 0.604 |
| offline | table | 10 | 20 | 44119 | 0.466 | 0.389 | 0.538 |
| offline | table | 20 | 40 | 80207 | 0.260 | 0.226 | 0.295 |
| offline | table | 40 | 1000000000.000 | 84909 | 0.154 | 0.142 | 0.171 |
| offline | background | 0 | 2 | 8141 | 0.990 | 0.972 | 1.002 |
| offline | background | 2 | 5 | 1824 | 0.990 | 0.973 | 1.002 |
| offline | background | 5 | 10 | 1989 | 0.992 | 0.985 | 0.999 |
| offline | background | 10 | 20 | 5515 | 0.991 | 0.985 | 0.996 |
| offline | background | 20 | 40 | 11752 | 0.987 | 0.982 | 0.990 |
| offline | background | 40 | 1000000000.000 | 21362 | 0.980 | 0.973 | 0.987 |
| tapir | table | 0 | 2 | 59624 | 0.970 | 0.962 | 0.977 |
| tapir | table | 2 | 5 | 11486 | 0.949 | 0.936 | 0.959 |
| tapir | table | 5 | 10 | 13682 | 0.900 | 0.885 | 0.915 |
| tapir | table | 10 | 20 | 28239 | 0.833 | 0.808 | 0.854 |
| tapir | table | 20 | 40 | 44574 | 0.707 | 0.679 | 0.731 |
| tapir | table | 40 | 1000000000.000 | 40127 | 0.408 | 0.350 | 0.470 |
| tapir | background | 0 | 2 | 11585 | 1.043 | 1.029 | 1.058 |
| tapir | background | 2 | 5 | 2863 | 1.013 | 1.001 | 1.026 |
| tapir | background | 5 | 10 | 2457 | 0.996 | 0.987 | 1.001 |
| tapir | background | 10 | 20 | 5104 | 0.989 | 0.984 | 0.994 |
| tapir | background | 20 | 40 | 11165 | 0.991 | 0.986 | 0.995 |
| tapir | background | 40 | 1000000000.000 | 21144 | 0.966 | 0.957 | 0.974 |
| locotrack | table | 0 | 2 | 97467 | 0.914 | 0.901 | 0.926 |
| locotrack | table | 2 | 5 | 14575 | 0.897 | 0.872 | 0.917 |
| locotrack | table | 5 | 10 | 16932 | 0.837 | 0.809 | 0.861 |
| locotrack | table | 10 | 20 | 33710 | 0.791 | 0.760 | 0.819 |
| locotrack | table | 20 | 40 | 51249 | 0.717 | 0.683 | 0.743 |
| locotrack | table | 40 | 1000000000.000 | 38301 | 0.614 | 0.577 | 0.654 |
| locotrack | background | 0 | 2 | 12404 | 1.037 | 1.025 | 1.045 |
| locotrack | background | 2 | 5 | 2927 | 1.001 | 0.990 | 1.014 |
| locotrack | background | 5 | 10 | 2708 | 0.995 | 0.988 | 1.000 |
| locotrack | background | 10 | 20 | 5822 | 0.989 | 0.983 | 0.993 |
| locotrack | background | 20 | 40 | 12056 | 0.987 | 0.983 | 0.991 |
| locotrack | background | 40 | 1000000000.000 | 22492 | 0.965 | 0.958 | 0.972 |

## Equal low texture, far from structure (table texture quintiles)

| tracker | table_texture_quintile | group | n | median | ci_lo | ci_hi |
|---|---|---|---|---|---|---|
| online | 0 | table | 28459 | 0.848 | 0.834 | 0.861 |
| online | 0 | objects | 394 | 0.957 | 0.928 | 0.978 |
| online | 0 | background | 2605 | 0.948 | 0.936 | 0.963 |
| online | 1 | table | 28084 | 0.804 | 0.786 | 0.824 |
| online | 1 | objects | 1019 | 0.944 | 0.917 | 0.959 |
| online | 1 | background | 9410 | 0.981 | 0.977 | 0.987 |
| online | 2 | table | 18892 | 0.853 | 0.828 | 0.878 |
| online | 2 | objects | 1503 | 0.962 | 0.949 | 0.974 |
| online | 2 | background | 19426 | 0.990 | 0.987 | 0.993 |
| online | 3 | table | 2986 | 0.969 | 0.957 | 0.978 |
| online | 3 | objects | 470 | 0.970 | 0.957 | 0.980 |
| online | 3 | background | 2332 | 1.000 | 0.995 | 1.005 |
| online | 4 | table | 0 |  |  |  |
| online | 4 | objects | 0 |  |  |  |
| online | 4 | background | 0 |  |  |  |
| offline | 0 | table | 52406 | 0.292 | 0.264 | 0.322 |
| offline | 0 | objects | 284 | 0.940 | 0.761 | 0.977 |
| offline | 0 | background | 2198 | 0.894 | 0.849 | 0.924 |
| offline | 1 | table | 52587 | 0.183 | 0.164 | 0.205 |
| offline | 1 | objects | 703 | 0.960 | 0.902 | 0.978 |
| offline | 1 | background | 6235 | 0.971 | 0.960 | 0.980 |
| offline | 2 | table | 45993 | 0.125 | 0.113 | 0.142 |
| offline | 2 | objects | 1042 | 0.973 | 0.954 | 0.985 |
| offline | 2 | background | 14918 | 0.986 | 0.980 | 0.990 |
| offline | 3 | table | 14127 | 0.302 | 0.205 | 0.426 |
| offline | 3 | objects | 1299 | 0.987 | 0.964 | 1.002 |
| offline | 3 | background | 9762 | 0.993 | 0.990 | 0.996 |
| offline | 4 | table | 3 |  |  |  |
| offline | 4 | objects | 0 |  |  |  |
| offline | 4 | background | 1 |  |  |  |
| tapir | 0 | table | 31356 | 0.583 | 0.540 | 0.627 |
| tapir | 0 | objects | 344 | 0.959 | 0.936 | 0.973 |
| tapir | 0 | background | 2223 | 0.916 | 0.881 | 0.940 |
| tapir | 1 | table | 30311 | 0.507 | 0.453 | 0.554 |
| tapir | 1 | objects | 1104 | 0.965 | 0.949 | 0.980 |
| tapir | 1 | background | 7779 | 0.963 | 0.954 | 0.972 |
| tapir | 2 | table | 20202 | 0.662 | 0.601 | 0.704 |
| tapir | 2 | objects | 2128 | 0.983 | 0.970 | 0.997 |
| tapir | 2 | background | 19404 | 0.983 | 0.978 | 0.987 |
| tapir | 3 | table | 2832 | 0.929 | 0.896 | 0.947 |
| tapir | 3 | objects | 815 | 0.995 | 0.978 | 1.012 |
| tapir | 3 | background | 2903 | 0.992 | 0.985 | 0.999 |
| tapir | 4 | table | 0 |  |  |  |
| tapir | 4 | objects | 0 |  |  |  |
| tapir | 4 | background | 0 |  |  |  |
| locotrack | 0 | table | 39314 | 0.689 | 0.667 | 0.712 |
| locotrack | 0 | objects | 409 | 0.978 | 0.950 | 1.000 |
| locotrack | 0 | background | 3069 | 0.938 | 0.928 | 0.952 |
| locotrack | 1 | table | 35696 | 0.594 | 0.562 | 0.623 |
| locotrack | 1 | objects | 1136 | 0.968 | 0.954 | 0.984 |
| locotrack | 1 | background | 15818 | 0.968 | 0.962 | 0.972 |
| locotrack | 2 | table | 14154 | 0.829 | 0.760 | 0.866 |
| locotrack | 2 | objects | 1432 | 1.017 | 1.004 | 1.031 |
| locotrack | 2 | background | 15395 | 0.986 | 0.981 | 0.990 |
| locotrack | 3 | table | 386 | 0.946 | 0.883 | 0.982 |
| locotrack | 3 | objects | 52 | 0.992 | 0.938 | 1.030 |
| locotrack | 3 | background | 266 | 0.996 | 0.978 | 1.013 |
| locotrack | 4 | table | 0 |  |  |  |
| locotrack | 4 | objects | 0 |  |  |  |
| locotrack | 4 | background | 0 |  |  |  |

## Spatial correlation of the texture-controlled residual lag

| tracker | rho_own_vs_8nn | rho_own_vs_random8 | corr_0_30px | corr_30_60px | corr_60_120px | corr_120_250px | corr_250_500px |
|---|---|---|---|---|---|---|---|
| online | 0.807 | 0.014 | 0.843 | 0.803 | 0.671 | 0.409 | 0.065 |
| offline | 0.744 | 0.002 | 0.623 | 0.600 | 0.505 | 0.339 | 0.128 |
| tapir | 0.784 | 0.012 | 0.773 | 0.708 | 0.559 | 0.323 | 0.055 |
| locotrack | 0.670 | 0.002 | 0.523 | 0.478 | 0.401 | 0.235 | 0.043 |

## Appearance asymmetry along the predicted flow (online tracks)

| group | region | n | median_lag | ssd_P_cost(0.5)<cost(1.5) | ssd_P_cost(0)<cost(2) | ssd_P_surface_position_lowest_of_7 | ssd_median_cost(0.5)/cost(1.5) | zssd_P_cost(0.5)<cost(1.5) | zssd_P_cost(0)<cost(2) | zssd_P_surface_position_lowest_of_7 | zssd_median_cost(0.5)/cost(1.5) |
|---|---|---|---|---|---|---|---|---|---|---|---|
| table | far_dist>=20 | 4229 | 0.855 | 0.598 | 0.571 | 0.247 | 0.870 | 0.570 | 0.547 | 0.364 | 0.951 |
| table | near_dist<10 | 5252 | 0.960 | 0.652 | 0.633 | 0.537 | 0.854 | 0.517 | 0.487 | 0.587 | 0.988 |
| objects | far_dist>=20 | 201 | 0.950 | 0.642 | 0.532 | 0.652 | 0.805 | 0.602 | 0.552 | 0.662 | 0.884 |
| objects | near_dist<10 | 5112 | 0.997 | 0.486 | 0.495 | 0.820 | 1.016 | 0.484 | 0.498 | 0.809 | 1.020 |
| background | far_dist>=20 | 1491 | 0.983 | 0.555 | 0.477 | 0.749 | 0.942 | 0.545 | 0.467 | 0.757 | 0.959 |
| background | near_dist<10 | 1139 | 1.011 | 0.461 | 0.468 | 0.400 | 1.072 | 0.454 | 0.460 | 0.380 | 1.062 |

## Sheen / shade (online, plane points)

| kind | lo | hi | texture | n | median | ci_lo | ci_hi |
|---|---|---|---|---|---|---|---|
| sheen_index | -1 | 0.050 | low_texture | 38126 | 0.908 | 0.895 | 0.919 |
| sheen_index | -1 | 0.050 | high_texture | 18877 | 0.999 | 0.995 | 1.002 |
| sheen_index | 0.050 | 0.150 | low_texture | 41006 | 0.838 | 0.824 | 0.855 |
| sheen_index | 0.050 | 0.150 | high_texture | 12143 | 0.984 | 0.979 | 0.989 |
| sheen_index | 0.150 | 0.300 | low_texture | 15282 | 0.665 | 0.613 | 0.710 |
| sheen_index | 0.150 | 0.300 | high_texture | 23128 | 0.939 | 0.929 | 0.947 |
| sheen_index | 0.300 | 1.000 | low_texture | 1151 | 0.857 | 0.797 | 0.901 |
| sheen_index | 0.300 | 1.000 | high_texture | 41421 | 0.948 | 0.943 | 0.952 |
| shade_index | 0 | 0.800 | all | 26072 | 0.986 | 0.976 | 0.994 |
| shade_index | 0.800 | 0.900 | all | 10601 | 0.969 | 0.955 | 0.978 |
| shade_index | 0.900 | 1.100 | all | 141447 | 0.897 | 0.888 | 0.905 |
| shade_index | 1.100 | 9 | all | 13020 | 0.963 | 0.958 | 0.969 |

## Query category and track age (online, plane points)

| kind | age_lo | age_hi | n | median | ci_lo | ci_hi | frac_below_0_8 |
|---|---|---|---|---|---|---|---|
| query_points_on_plane |  |  | 1927 |  |  |  |  |
| query_near_structure | 0 | 5 | 5236 | 0.943 | 0.935 | 0.949 | 0.224 |
| query_near_structure | 5 | 30 | 20607 | 0.983 | 0.979 | 0.987 | 0.137 |
| query_near_structure | 30 | 120 | 54628 | 0.914 | 0.907 | 0.920 | 0.285 |
| query_near_structure | 120 | 400 | 25059 | 0.944 | 0.929 | 0.955 | 0.302 |
| query_near_structure | 400 | 1000000 | 18199 | 0.977 | 0.966 | 0.987 | 0.207 |
| query_far_from_structure | 0 | 5 | 3988 | 0.845 | 0.827 | 0.860 | 0.424 |
| query_far_from_structure | 5 | 30 | 13930 | 0.887 | 0.873 | 0.902 | 0.380 |
| query_far_from_structure | 30 | 120 | 28494 | 0.844 | 0.829 | 0.858 | 0.432 |
| query_far_from_structure | 120 | 400 | 11320 | 0.789 | 0.631 | 0.865 | 0.508 |
| query_far_from_structure | 400 | 1000000 | 9679 | 0.892 | 0.838 | 0.915 | 0.383 |

| kind | n | share_no_structure_within_20px | share_st_below_struct_thresh | median_st_at_query |
|---|---|---|---|---|
| query_points_on_plane | 1927 | 0.425 | 0.655 | 0.000 |

## Gap and flow magnitude (online)

| kind | gap | flow_lo | flow_hi | n | median | pooled |
|---|---|---|---|---|---|---|
| gap | 1 |  |  | 81182 | 0.897 | 0.752 |
| gap | 2 |  |  | 91170 | 0.907 | 0.751 |
| gap | 5 |  |  | 96115 | 0.919 | 0.727 |
| gap | 10 |  |  | 93812 | 0.931 | 0.713 |
| gap | 30 |  |  | 75264 | 0.927 | 0.688 |
| flow_magnitude_table |  | 3 | 8 | 22439 | 0.940 |  |
| flow_magnitude_off_plane |  | 3 | 8 | 17063 | 0.977 |  |
| flow_magnitude_table |  | 8 | 15 | 26388 | 0.897 |  |
| flow_magnitude_off_plane |  | 8 | 15 | 15833 | 0.993 |  |
| flow_magnitude_table |  | 15 | 30 | 38301 | 0.936 |  |
| flow_magnitude_off_plane |  | 15 | 30 | 31471 | 0.983 |  |
| flow_magnitude_table |  | 30 | 60 | 68249 | 0.934 |  |
| flow_magnitude_off_plane |  | 30 | 60 | 53544 | 0.996 |  |
| flow_magnitude_table |  | 60 | 1000000000.000 | 35763 | 0.866 |  |
| flow_magnitude_off_plane |  | 60 | 1000000000.000 | 32207 | 0.998 |  |

## Lag vs rotation speed (online, plane points, per 5-frame step)

| spearman_lag_vs_rotation | rotation_weighted_lag | median_pair_lag |
|---|---|---|
| -0.412 | 0.709 | 0.781 |

## Q2: rotation vs translation

| experiment | s | rotation_ratio | path_ratio | failed | keyframe_yaw | keyframe_tilt | keyframe_step_inplane | keyframe_step_normal | gap5_rotation_ratio | gap5_step_ratio | gap5_centroid_term_along | gap5_rotation_lever_term_along | gap5_centroid_term_abs | gap5_rotation_lever_term_abs |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| synthetic_uniform_plane_lag | 1.000 | 0.999 | 1.001 | 0 |  |  |  |  |  |  |  |  |  |  |
| synthetic_uniform_plane_lag | 0.900 | 0.973 | 1.002 | 0 |  |  |  |  |  |  |  |  |  |  |
| synthetic_uniform_plane_lag | 0.800 | 0.948 | 1.003 | 0 |  |  |  |  |  |  |  |  |  |  |
| synthetic_uniform_plane_lag | 0.700 | 0.923 | 1.005 | 0 |  |  |  |  |  |  |  |  |  |  |
| synthetic_uniform_plane_lag | 0.500 | 0.878 | 1.011 | 0 |  |  |  |  |  |  |  |  |  |  |
| synthetic_uniform_plane_lag | 0.300 | 0.827 | 1.001 | 0 |  |  |  |  |  |  |  |  |  |  |
| synthetic_uniform_plane_lag | 0.000 | 0.763 | 0.991 | 0 |  |  |  |  |  |  |  |  |  |  |
| synthetic_translational_flow_only_scaled | 0.000 | 0.932 | 0.505 | 0 |  |  |  |  |  |  |  |  |  |  |
| synthetic_translational_flow_only_scaled | 0.500 | 0.964 | 0.747 | 0 |  |  |  |  |  |  |  |  |  |  |
| synthetic_uniform_plane_lag_plane_share_0.3 | 0.500 | 0.920 | 1.010 | 0 |  |  |  |  |  |  |  |  |  |  |
| synthetic_uniform_plane_lag_plane_share_0.8 | 0.500 | 0.777 | 0.948 | 0 |  |  |  |  |  |  |  |  |  |  |
| linearised_uniform_plane_lag | 0.900 | 0.975 | 0.989 |  |  |  |  |  |  |  |  |  |  |  |
| linearised_uniform_plane_lag | 0.800 | 0.951 | 0.979 |  |  |  |  |  |  |  |  |  |  |  |
| linearised_uniform_plane_lag | 0.700 | 0.928 | 0.971 |  |  |  |  |  |  |  |  |  |  |  |
| linearised_uniform_plane_lag | 0.500 | 0.885 | 0.961 |  |  |  |  |  |  |  |  |  |  |  |
| linearised_uniform_plane_lag | 0.000 | 0.802 | 0.973 |  |  |  |  |  |  |  |  |  |  |  |
| real_real |  | 0.870 | 0.983 | 0 | 0.862 | 1.144 | 0.991 | 1.082 | 0.887 | 1.001 | -0.018 | -0.013 | 0.124 | 0.191 |
| real_plane_homography |  | 0.981 | 1.001 | 0 | 0.977 | 1.053 | 1.006 | 1.065 | 0.985 | 1.013 | 0.020 | -0.025 | 0.095 | 0.119 |
| real_all_predicted |  | 0.999 | 1.010 | 0 |  |  |  |  |  |  |  |  |  |  |
| real_plane_scaled | 0.900 | 0.852 | 0.980 | 0 |  |  |  |  |  |  |  |  |  |  |
| real_plane_scaled | 0.800 | 0.837 | 0.981 | 0 |  |  |  |  |  |  |  |  |  |  |
| real_plane_scaled | 0.700 | 0.818 | 0.973 | 0 |  |  |  |  |  |  |  |  |  |  |
| real_plane_scaled | 0.500 | 0.778 | 0.959 | 0 |  |  |  |  |  |  |  |  |  |  |

Figures: `fig_lag_map.png`, `fig_lag_crops.png`, `fig_lag_vs_texture.png`, `fig_q2.png`.

Runtime: 219 s.
