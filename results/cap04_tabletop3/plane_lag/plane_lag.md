# Plane-lag analysis: cap04_tabletop3

Written by `scripts/analyze_plane_lag.py`; interpretation in `notes/plane_lag.md`. Lag = tracked flow / predicted flow over 5 frames (plane points: plane homography from ARKit; other points: LiDAR + ARKit). Medians with 95 % cluster-bootstrap intervals (resampling tracks).

## Lag by surface group

| tracker | group | n | median | ci_lo | ci_hi | pooled_ratio | median_abs_across | median_lag_lidar_prediction | median_px_homography_vs_lidar | alpha_rot | beta_trans | alpha_rot_far | beta_trans_far |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| online | table | 200041 | 0.944 | 0.941 | 0.946 | 0.917 | 0.093 | 0.944 | 0.064 | 0.919 | 0.914 | 0.869 | 0.844 |
| online | objects | 116114 | 0.996 | 0.994 | 0.997 | 0.987 |  |  |  |  |  |  |  |
| online | background | 101114 | 0.986 | 0.985 | 0.988 | 0.974 |  |  |  |  |  |  |  |
| offline | table | 196422 | 0.934 | 0.929 | 0.938 | 0.844 | 0.141 | 0.934 | 0.066 | 0.871 | 0.810 | 0.787 | 0.682 |
| offline | objects | 111142 | 0.997 | 0.996 | 0.999 | 0.982 |  |  |  |  |  |  |  |
| offline | background | 109724 | 0.985 | 0.983 | 0.986 | 0.964 |  |  |  |  |  |  |  |
| tapir | table | 155174 | 0.854 | 0.842 | 0.867 | 0.795 | 0.132 | 0.854 | 0.061 | 0.800 | 0.789 | 0.581 | 0.539 |
| tapir | objects | 96455 | 0.992 | 0.990 | 0.993 | 0.983 |  |  |  |  |  |  |  |
| tapir | background | 103923 | 0.983 | 0.981 | 0.984 | 0.983 |  |  |  |  |  |  |  |
| locotrack | table | 182824 | 0.881 | 0.871 | 0.890 | 0.799 | 0.171 | 0.881 | 0.058 | 0.806 | 0.789 | 0.682 | 0.637 |
| locotrack | objects | 121351 | 0.996 | 0.994 | 0.997 | 0.981 |  |  |  |  |  |  |  |
| locotrack | background | 124607 | 0.977 | 0.975 | 0.979 | 0.962 |  |  |  |  |  |  |  |

## Lag vs distance to strong structure (384x512 px)

| tracker | group | dist_lo | dist_hi | n | median | ci_lo | ci_hi |
|---|---|---|---|---|---|---|---|
| online | table | 0 | 2 | 36046 | 0.978 | 0.976 | 0.982 |
| online | table | 2 | 5 | 12231 | 0.971 | 0.966 | 0.976 |
| online | table | 5 | 10 | 18759 | 0.962 | 0.957 | 0.967 |
| online | table | 10 | 20 | 46799 | 0.946 | 0.941 | 0.950 |
| online | table | 20 | 40 | 59086 | 0.919 | 0.914 | 0.923 |
| online | table | 40 | 1000000000.000 | 27120 | 0.895 | 0.889 | 0.902 |
| online | background | 0 | 2 | 19946 | 0.997 | 0.995 | 1.000 |
| online | background | 2 | 5 | 7756 | 0.987 | 0.983 | 0.991 |
| online | background | 5 | 10 | 13195 | 0.984 | 0.980 | 0.988 |
| online | background | 10 | 20 | 24071 | 0.982 | 0.979 | 0.984 |
| online | background | 20 | 40 | 26570 | 0.984 | 0.982 | 0.987 |
| online | background | 40 | 1000000000.000 | 9576 | 0.976 | 0.970 | 0.981 |
| offline | table | 0 | 2 | 32363 | 0.970 | 0.966 | 0.975 |
| offline | table | 2 | 5 | 10974 | 0.955 | 0.946 | 0.962 |
| offline | table | 5 | 10 | 18851 | 0.953 | 0.944 | 0.960 |
| offline | table | 10 | 20 | 46106 | 0.938 | 0.932 | 0.945 |
| offline | table | 20 | 40 | 59524 | 0.916 | 0.907 | 0.923 |
| offline | table | 40 | 1000000000.000 | 28604 | 0.861 | 0.847 | 0.877 |
| offline | background | 0 | 2 | 20014 | 0.993 | 0.990 | 0.995 |
| offline | background | 2 | 5 | 8261 | 0.980 | 0.975 | 0.985 |
| offline | background | 5 | 10 | 14034 | 0.977 | 0.973 | 0.982 |
| offline | background | 10 | 20 | 26299 | 0.980 | 0.976 | 0.983 |
| offline | background | 20 | 40 | 29742 | 0.985 | 0.982 | 0.987 |
| offline | background | 40 | 1000000000.000 | 11374 | 0.989 | 0.984 | 0.993 |
| tapir | table | 0 | 2 | 32420 | 0.967 | 0.963 | 0.972 |
| tapir | table | 2 | 5 | 9255 | 0.939 | 0.927 | 0.949 |
| tapir | table | 5 | 10 | 13758 | 0.900 | 0.883 | 0.913 |
| tapir | table | 10 | 20 | 34134 | 0.851 | 0.836 | 0.865 |
| tapir | table | 20 | 40 | 44351 | 0.775 | 0.758 | 0.789 |
| tapir | table | 40 | 1000000000.000 | 21256 | 0.622 | 0.592 | 0.652 |
| tapir | background | 0 | 2 | 18555 | 0.991 | 0.987 | 0.994 |
| tapir | background | 2 | 5 | 7574 | 0.983 | 0.979 | 0.988 |
| tapir | background | 5 | 10 | 13315 | 0.978 | 0.973 | 0.983 |
| tapir | background | 10 | 20 | 24320 | 0.983 | 0.980 | 0.986 |
| tapir | background | 20 | 40 | 29026 | 0.983 | 0.981 | 0.986 |
| tapir | background | 40 | 1000000000.000 | 11133 | 0.972 | 0.967 | 0.977 |
| locotrack | table | 0 | 2 | 38431 | 0.971 | 0.966 | 0.975 |
| locotrack | table | 2 | 5 | 12786 | 0.931 | 0.921 | 0.941 |
| locotrack | table | 5 | 10 | 18701 | 0.909 | 0.896 | 0.919 |
| locotrack | table | 10 | 20 | 39550 | 0.871 | 0.857 | 0.886 |
| locotrack | table | 20 | 40 | 49686 | 0.804 | 0.790 | 0.818 |
| locotrack | table | 40 | 1000000000.000 | 23670 | 0.741 | 0.720 | 0.765 |
| locotrack | background | 0 | 2 | 26542 | 0.988 | 0.985 | 0.991 |
| locotrack | background | 2 | 5 | 11497 | 0.976 | 0.969 | 0.981 |
| locotrack | background | 5 | 10 | 16156 | 0.970 | 0.965 | 0.974 |
| locotrack | background | 10 | 20 | 27399 | 0.972 | 0.969 | 0.975 |
| locotrack | background | 20 | 40 | 31092 | 0.978 | 0.975 | 0.981 |
| locotrack | background | 40 | 1000000000.000 | 11921 | 0.965 | 0.957 | 0.971 |

## Equal low texture, far from structure (table texture quintiles)

| tracker | table_texture_quintile | group | n | median | ci_lo | ci_hi |
|---|---|---|---|---|---|---|
| online | 0 | table | 25693 | 0.898 | 0.893 | 0.904 |
| online | 0 | objects | 575 | 0.862 | 0.828 | 0.895 |
| online | 0 | background | 821 | 0.953 | 0.932 | 0.966 |
| online | 1 | table | 25730 | 0.903 | 0.896 | 0.907 |
| online | 1 | objects | 319 | 0.907 | 0.859 | 0.945 |
| online | 1 | background | 3029 | 0.962 | 0.957 | 0.969 |
| online | 2 | table | 23729 | 0.912 | 0.906 | 0.916 |
| online | 2 | objects | 375 | 0.915 | 0.880 | 0.942 |
| online | 2 | background | 11908 | 0.971 | 0.968 | 0.976 |
| online | 3 | table | 10523 | 0.954 | 0.946 | 0.961 |
| online | 3 | objects | 379 | 0.974 | 0.964 | 0.989 |
| online | 3 | background | 19848 | 0.990 | 0.988 | 0.992 |
| online | 4 | table | 531 | 0.962 | 0.938 | 0.984 |
| online | 4 | objects | 26 |  |  |  |
| online | 4 | background | 540 | 1.002 | 0.995 | 1.009 |
| offline | 0 | table | 25370 | 0.904 | 0.893 | 0.914 |
| offline | 0 | objects | 596 | 0.863 | 0.806 | 0.890 |
| offline | 0 | background | 818 | 0.944 | 0.930 | 0.958 |
| offline | 1 | table | 25708 | 0.896 | 0.886 | 0.905 |
| offline | 1 | objects | 386 | 0.876 | 0.793 | 0.926 |
| offline | 1 | background | 3141 | 0.973 | 0.968 | 0.978 |
| offline | 2 | table | 24523 | 0.889 | 0.877 | 0.899 |
| offline | 2 | objects | 383 | 0.955 | 0.924 | 0.972 |
| offline | 2 | background | 11516 | 0.980 | 0.977 | 0.983 |
| offline | 3 | table | 11834 | 0.913 | 0.900 | 0.924 |
| offline | 3 | objects | 419 | 0.974 | 0.955 | 0.983 |
| offline | 3 | background | 24633 | 0.990 | 0.987 | 0.992 |
| offline | 4 | table | 693 | 0.944 | 0.913 | 0.970 |
| offline | 4 | objects | 38 |  |  |  |
| offline | 4 | background | 1008 | 1.003 | 0.994 | 1.011 |
| tapir | 0 | table | 20714 | 0.671 | 0.643 | 0.696 |
| tapir | 0 | objects | 582 | 0.502 | 0.408 | 0.627 |
| tapir | 0 | background | 1119 | 0.943 | 0.921 | 0.956 |
| tapir | 1 | table | 21114 | 0.692 | 0.669 | 0.711 |
| tapir | 1 | objects | 458 | 0.774 | 0.608 | 0.902 |
| tapir | 1 | background | 4373 | 0.964 | 0.958 | 0.969 |
| tapir | 2 | table | 18185 | 0.772 | 0.752 | 0.787 |
| tapir | 2 | objects | 586 | 0.928 | 0.882 | 0.950 |
| tapir | 2 | background | 17490 | 0.974 | 0.969 | 0.976 |
| tapir | 3 | table | 5528 | 0.890 | 0.873 | 0.903 |
| tapir | 3 | objects | 460 | 0.992 | 0.965 | 1.004 |
| tapir | 3 | background | 17046 | 0.992 | 0.990 | 0.995 |
| tapir | 4 | table | 66 | 0.848 | 0.748 | 0.911 |
| tapir | 4 | objects | 4 |  |  |  |
| tapir | 4 | background | 131 | 1.012 | 0.998 | 1.034 |
| locotrack | 0 | table | 24653 | 0.736 | 0.717 | 0.752 |
| locotrack | 0 | objects | 637 | 0.691 | 0.632 | 0.727 |
| locotrack | 0 | background | 1258 | 0.939 | 0.922 | 0.953 |
| locotrack | 1 | table | 24197 | 0.759 | 0.742 | 0.773 |
| locotrack | 1 | objects | 557 | 0.839 | 0.787 | 0.893 |
| locotrack | 1 | background | 5326 | 0.961 | 0.956 | 0.966 |
| locotrack | 2 | table | 18834 | 0.819 | 0.802 | 0.834 |
| locotrack | 2 | objects | 750 | 0.909 | 0.883 | 0.936 |
| locotrack | 2 | background | 21780 | 0.973 | 0.970 | 0.975 |
| locotrack | 3 | table | 5567 | 0.928 | 0.908 | 0.941 |
| locotrack | 3 | objects | 324 | 0.979 | 0.947 | 1.006 |
| locotrack | 3 | background | 14497 | 0.985 | 0.982 | 0.989 |
| locotrack | 4 | table | 105 | 0.986 | 0.896 | 1.020 |
| locotrack | 4 | objects | 6 |  |  |  |
| locotrack | 4 | background | 152 | 1.001 | 0.983 | 1.020 |

## Spatial correlation of the texture-controlled residual lag

| tracker | rho_own_vs_8nn | rho_own_vs_random8 | corr_0_30px | corr_30_60px | corr_60_120px | corr_120_250px | corr_250_500px |
|---|---|---|---|---|---|---|---|
| online | 0.732 | 0.006 | 0.725 | 0.629 | 0.423 | 0.134 | -0.013 |
| offline | 0.668 | 0.011 | 0.561 | 0.495 | 0.281 | 0.109 | -0.007 |
| tapir | 0.730 | 0.005 | 0.709 | 0.623 | 0.429 | 0.142 | -0.019 |
| locotrack | 0.618 | 0.008 | 0.506 | 0.453 | 0.285 | 0.102 | -0.017 |

## Appearance asymmetry along the predicted flow (online tracks)

| group | region | n | median_lag | ssd_P_cost(0.5)<cost(1.5) | ssd_P_cost(0)<cost(2) | ssd_P_surface_position_lowest_of_7 | ssd_median_cost(0.5)/cost(1.5) | zssd_P_cost(0.5)<cost(1.5) | zssd_P_cost(0)<cost(2) | zssd_P_surface_position_lowest_of_7 | zssd_median_cost(0.5)/cost(1.5) |
|---|---|---|---|---|---|---|---|---|---|---|---|
| table | far_dist>=20 | 5184 | 0.915 | 0.608 | 0.592 | 0.184 | 0.820 | 0.592 | 0.562 | 0.353 | 0.943 |
| table | near_dist<10 | 3983 | 0.973 | 0.622 | 0.585 | 0.628 | 0.861 | 0.527 | 0.503 | 0.728 | 0.977 |
| objects | near_dist<10 | 6786 | 0.998 | 0.505 | 0.490 | 0.858 | 0.991 | 0.506 | 0.486 | 0.850 | 0.993 |
| background | far_dist>=20 | 1989 | 0.996 | 0.534 | 0.497 | 0.682 | 0.962 | 0.484 | 0.448 | 0.755 | 1.011 |
| background | near_dist<10 | 2371 | 0.995 | 0.536 | 0.528 | 0.794 | 0.960 | 0.518 | 0.513 | 0.803 | 0.982 |

## Sheen / shade (online, plane points)

| kind | lo | hi | texture | n | median | ci_lo | ci_hi |
|---|---|---|---|---|---|---|---|
| sheen_index | -1 | 0.050 | low_texture | 56008 | 0.918 | 0.912 | 0.923 |
| sheen_index | -1 | 0.050 | high_texture | 26432 | 0.981 | 0.977 | 0.985 |
| sheen_index | 0.050 | 0.150 | low_texture | 37684 | 0.910 | 0.904 | 0.917 |
| sheen_index | 0.050 | 0.150 | high_texture | 19859 | 0.960 | 0.956 | 0.965 |
| sheen_index | 0.150 | 0.300 | low_texture | 5905 | 0.921 | 0.911 | 0.929 |
| sheen_index | 0.150 | 0.300 | high_texture | 22178 | 0.952 | 0.946 | 0.956 |
| sheen_index | 0.300 | 1.000 | low_texture | 422 | 0.979 | 0.957 | 0.998 |
| sheen_index | 0.300 | 1.000 | high_texture | 31551 | 0.961 | 0.958 | 0.964 |
| shade_index | 0 | 0.800 | all | 13267 | 0.992 | 0.985 | 0.998 |
| shade_index | 0.800 | 0.900 | all | 11139 | 0.982 | 0.975 | 0.987 |
| shade_index | 0.900 | 1.100 | all | 171074 | 0.936 | 0.932 | 0.938 |
| shade_index | 1.100 | 9 | all | 4559 | 0.969 | 0.964 | 0.976 |

## Query category and track age (online, plane points)

| kind | age_lo | age_hi | n | median | ci_lo | ci_hi | frac_below_0_8 |
|---|---|---|---|---|---|---|---|
| query_points_on_plane |  |  | 1091 |  |  |  |  |
| query_near_structure | 0 | 5 | 2725 | 1.006 | 1.001 | 1.012 | 0.029 |
| query_near_structure | 5 | 30 | 9740 | 0.980 | 0.977 | 0.984 | 0.130 |
| query_near_structure | 30 | 120 | 40678 | 0.958 | 0.953 | 0.962 | 0.184 |
| query_near_structure | 120 | 400 | 39178 | 0.939 | 0.932 | 0.946 | 0.222 |
| query_near_structure | 400 | 1000000 | 23836 | 0.958 | 0.951 | 0.964 | 0.186 |
| query_far_from_structure | 0 | 5 | 2497 | 0.932 | 0.921 | 0.946 | 0.267 |
| query_far_from_structure | 5 | 30 | 8455 | 0.932 | 0.920 | 0.940 | 0.296 |
| query_far_from_structure | 30 | 120 | 31055 | 0.942 | 0.938 | 0.948 | 0.204 |
| query_far_from_structure | 120 | 400 | 24606 | 0.911 | 0.904 | 0.918 | 0.240 |
| query_far_from_structure | 400 | 1000000 | 17271 | 0.898 | 0.887 | 0.910 | 0.307 |

| kind | n | share_no_structure_within_20px | share_st_below_struct_thresh | median_st_at_query |
|---|---|---|---|---|
| query_points_on_plane | 1091 | 0.479 | 0.828 | 0.000 |

## Gap and flow magnitude (online)

| kind | gap | flow_lo | flow_hi | n | median | pooled |
|---|---|---|---|---|---|---|
| gap | 1 |  |  | 82573 | 0.914 | 0.906 |
| gap | 2 |  |  | 92649 | 0.932 | 0.918 |
| gap | 5 |  |  | 100605 | 0.942 | 0.916 |
| gap | 10 |  |  | 98161 | 0.944 | 0.910 |
| gap | 30 |  |  | 84860 | 0.937 | 0.898 |
| flow_magnitude_table |  | 3 | 8 | 30685 | 0.953 |  |
| flow_magnitude_off_plane |  | 3 | 8 | 29267 | 1.001 |  |
| flow_magnitude_table |  | 8 | 15 | 24588 | 0.938 |  |
| flow_magnitude_off_plane |  | 8 | 15 | 28016 | 0.989 |  |
| flow_magnitude_table |  | 15 | 30 | 56442 | 0.933 |  |
| flow_magnitude_off_plane |  | 15 | 30 | 46673 | 0.983 |  |
| flow_magnitude_table |  | 30 | 60 | 67711 | 0.947 |  |
| flow_magnitude_off_plane |  | 30 | 60 | 71962 | 0.991 |  |
| flow_magnitude_table |  | 60 | 1000000000.000 | 20615 | 0.951 |  |
| flow_magnitude_off_plane |  | 60 | 1000000000.000 | 41310 | 0.995 |  |

## Lag vs rotation speed (online, plane points, per 5-frame step)

| spearman_lag_vs_rotation | rotation_weighted_lag | median_pair_lag |
|---|---|---|
| -0.091 | 0.905 | 0.916 |

## Q2: rotation vs translation

| experiment | s | rotation_ratio | path_ratio | failed | keyframe_yaw | keyframe_tilt | keyframe_step_inplane | keyframe_step_normal | gap5_rotation_ratio | gap5_step_ratio | gap5_centroid_term_along | gap5_rotation_lever_term_along | gap5_centroid_term_abs | gap5_rotation_lever_term_abs |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| synthetic_uniform_plane_lag | 1.000 | 1.000 | 1.000 | 0 |  |  |  |  |  |  |  |  |  |  |
| synthetic_uniform_plane_lag | 0.900 | 0.988 | 0.993 | 0 |  |  |  |  |  |  |  |  |  |  |
| synthetic_uniform_plane_lag | 0.800 | 0.976 | 0.986 | 0 |  |  |  |  |  |  |  |  |  |  |
| synthetic_uniform_plane_lag | 0.700 | 0.965 | 0.979 | 0 |  |  |  |  |  |  |  |  |  |  |
| synthetic_uniform_plane_lag | 0.500 | 0.942 | 0.966 | 0 |  |  |  |  |  |  |  |  |  |  |
| synthetic_uniform_plane_lag | 0.300 | 0.920 | 0.954 | 0 |  |  |  |  |  |  |  |  |  |  |
| synthetic_uniform_plane_lag | 0.000 | 0.863 | 0.915 | 0 |  |  |  |  |  |  |  |  |  |  |
| synthetic_translational_flow_only_scaled | 0.000 | 0.918 | 0.464 | 0 |  |  |  |  |  |  |  |  |  |  |
| synthetic_translational_flow_only_scaled | 0.500 | 0.959 | 0.727 | 0 |  |  |  |  |  |  |  |  |  |  |
| synthetic_uniform_plane_lag_plane_share_0.3 | 0.500 | 0.965 | 0.970 | 0 |  |  |  |  |  |  |  |  |  |  |
| synthetic_uniform_plane_lag_plane_share_0.8 | 0.500 | 0.833 | 0.943 | 0 |  |  |  |  |  |  |  |  |  |  |
| linearised_uniform_plane_lag | 0.900 | 0.989 | 0.987 |  |  |  |  |  |  |  |  |  |  |  |
| linearised_uniform_plane_lag | 0.800 | 0.978 | 0.976 |  |  |  |  |  |  |  |  |  |  |  |
| linearised_uniform_plane_lag | 0.700 | 0.968 | 0.965 |  |  |  |  |  |  |  |  |  |  |  |
| linearised_uniform_plane_lag | 0.500 | 0.947 | 0.948 |  |  |  |  |  |  |  |  |  |  |  |
| linearised_uniform_plane_lag | 0.000 | 0.898 | 0.931 |  |  |  |  |  |  |  |  |  |  |  |
| real_real |  | 0.982 | 0.979 | 0 | 0.981 | 1.000 | 0.982 | 1.036 | 0.983 | 0.986 | -0.018 | -0.009 | 0.118 | 0.082 |
| real_plane_homography |  | 0.999 | 0.990 | 0 | 0.998 | 1.000 | 0.994 | 1.033 | 0.999 | 0.997 | -0.005 | -0.010 | 0.098 | 0.084 |
| real_all_predicted |  | 1.000 | 1.006 | 0 |  |  |  |  |  |  |  |  |  |  |
| real_plane_scaled | 0.900 | 0.970 | 0.973 | 0 |  |  |  |  |  |  |  |  |  |  |
| real_plane_scaled | 0.800 | 0.959 | 0.969 | 0 |  |  |  |  |  |  |  |  |  |  |
| real_plane_scaled | 0.700 | 0.948 | 0.963 | 0 |  |  |  |  |  |  |  |  |  |  |
| real_plane_scaled | 0.500 | 0.926 | 0.954 | 0 |  |  |  |  |  |  |  |  |  |  |

Figures: `fig_lag_map.png`, `fig_lag_crops.png`, `fig_lag_vs_texture.png`, `fig_q2.png`.

Runtime: 233 s.
