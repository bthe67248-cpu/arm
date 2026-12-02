SF cells: raw / far-from-clamps / smoothed (governing body at the smoothed value)

| part | a static | b dynamic | c stall (req 1.5) | d push |
|---|---|---|---|---|
| upper_arm | 2.42 / 2.42 / 9.8 (upper arm plate R) | 2.15 / 4.08 / 10.4 (elbow cradle) | 1.49 / 1.49 / 6.2 (elbow cradle) | 0.93 / 1.41 / 3.9 (elbow cradle) |
| forearm | 3.99 / 3.99 / 19.2 (forearm plate R) | 7.86 / 7.86 / 24.8 (forearm plate L) | 2.91 / 3.09 / 9.1 (forearm plate L) | 2.12 / 2.41 / 5.1 (wrist cradle) |
| wrist_bracket | 4.71 / 6.77 / 22.0 (wrist bracket) | 7.44 / 19.41 / 41.5 (wrist bracket) | 2.10 / 2.62 / 9.6 (wrist bracket) | 0.33 / 0.87 / 1.5 (wrist bracket) |
| roll_link | 4.24 / 7.51 / 15.8 (gripper frame) | 6.97 / 12.73 / 33.8 (gripper frame) | 0.39 / 0.75 / 1.7 (gripper frame) | 0.60 / 1.11 / 2.4 (gripper frame) |
| finger_L | 9.21 / 9.21 / 17.8 (finger L) | 12.27 / 12.27 / 23.7 (finger L) | 0.63 / 0.63 / 5.0 (finger L) | 1.57 / 1.57 / 3.1 (finger L) |
| finger_R | 7.50 / 7.50 / 15.8 (finger R) | 10.00 / 10.00 / 21.0 (finger R) | 1.40 / 1.40 / 4.7 (finger R) | 0.83 / 0.83 / 2.8 (finger R) |
| turntable | 1.23 / 2.31 / 3.6 (turntable) | 2.18 / 5.16 / 6.9 (turntable) | 1.07 / 1.98 / 3.2 (turntable) | 0.25 / 0.79 / 1.3 (turntable) |
| tower_upper | 2.58 / 2.58 / 7.1 (tower upper) | 5.32 / 5.32 / 14.4 (tower upper) | 2.09 / 2.09 / 5.8 (tower upper) | 4.43 / 4.99 / 12.9 (tower upper) |
| horn_coupler_p | 1000000000.00 / 1000000000.00 / 1000000000.0 (None) | 1.75 / 3.68 / 14.5 (horn coupler) | 0.93 / 1.95 / 7.7 (horn coupler) | 0.41 / 0.86 / 3.4 (horn coupler) |
| horn_coupler_n | 1000000000.00 / 1000000000.00 / 1000000000.0 (None) | 2.19 / 3.26 / 15.0 (horn coupler) | 1.16 / 1.73 / 7.9 (horn coupler) | 0.52 / 0.77 / 3.5 (horn coupler) |
| yaw_shaft_p | 1000000000.00 / 1000000000.00 / 1000000000.0 (None) | 1.42 / 1.43 / 8.1 (yaw shaft) | 0.75 / 0.76 / 4.3 (yaw shaft) | 0.33 / 0.34 / 1.9 (yaw shaft) |
| yaw_shaft_n | 1000000000.00 / 1000000000.00 / 1000000000.0 (None) | 1.21 / 1.38 / 8.1 (yaw shaft) | 0.64 / 0.73 / 4.3 (yaw shaft) | 0.28 / 0.32 / 1.9 (yaw shaft) |

| body | cat | case | vM raw | vM sm | p1 sm (in-plane) | s_n sm (across layers) | tau_n sm |
|---|---|---|---|---|---|---|---|
| upper_arm_plate_L | a | static_50g | 3.3 | 1.1 | 1.0 | 0.3 | 0.3 |
| upper_arm_plate_L | b | dynamic_peak | 4.0 | 1.8 | 1.8 | 0.6 | 0.6 |
| upper_arm_plate_L | c | elbow_stall_pair_+ | 24.7 | 8.4 | 6.7 | 1.5 | 2.5 |
| upper_arm_plate_L | d | push_10N_alone | 6.8 | 2.5 | 1.6 | 1.5 | 0.6 |
| upper_arm_plate_R | a | static_50g | 3.4 | 1.1 | 1.0 | 0.3 | 0.3 |
| upper_arm_plate_R | b | dynamic_peak | 3.3 | 0.8 | 0.5 | 0.2 | 0.3 |
| upper_arm_plate_R | c | elbow_stall_pair_+ | 25.5 | 8.2 | 6.9 | 1.5 | 2.2 |
| upper_arm_plate_R | d | push_10N_with_static | 9.8 | 3.4 | 3.3 | 1.1 | 0.7 |
| upper_arm_spacer | a | static_50g | 0.6 | 0.2 | 0.2 | 0.1 | 0.1 |
| upper_arm_spacer | b | dynamic_peak | 1.2 | 0.6 | 0.6 | 0.2 | 0.1 |
| upper_arm_spacer | c | elbow_stall_pair_+ | 3.6 | 1.5 | 1.5 | 0.5 | 0.3 |
| upper_arm_spacer | d | push_10N_with_static | 3.5 | 2.0 | 2.0 | 0.7 | 0.4 |
| elbow_cradle | a | static_50g | 3.4 | 1.3 | 1.0 | 0.3 | 0.4 |
| elbow_cradle | b | dynamic_peak | 6.6 | 1.7 | 1.9 | 0.3 | 0.5 |
| elbow_cradle | c | elbow_stall_pair_+ | 24.6 | 9.6 | 7.5 | 1.9 | 2.9 |
| elbow_cradle | d | push_10N_with_static | 16.1 | 4.9 | 5.1 | 1.5 | 1.2 |
| forearm_plate_L | a | static_50g | 1.7 | 0.5 | 0.5 | 0.2 | 0.2 |
| forearm_plate_L | b | dynamic_peak | 1.5 | 0.8 | 0.8 | 0.3 | 0.2 |
| forearm_plate_L | c | elbow_stall_blocked_at_wrist_- | 11.5 | 5.0 | 5.0 | 1.4 | 1.7 |
| forearm_plate_L | d | push_10N_with_static | 5.8 | 2.3 | 1.4 | 1.4 | 0.6 |
| forearm_plate_R | a | static_50g | 1.5 | 0.5 | 0.5 | 0.2 | 0.2 |
| forearm_plate_R | b | dynamic_peak | 1.8 | 0.5 | 0.4 | 0.2 | 0.2 |
| forearm_plate_R | c | elbow_stall_blocked_at_wrist_- | 8.6 | 4.9 | 4.9 | 1.4 | 1.7 |
| forearm_plate_R | d | push_10N_alone | 4.8 | 2.1 | 2.2 | 0.8 | 0.6 |
| forearm_spacer | a | static_50g | 0.3 | 0.1 | 0.1 | 0.0 | 0.0 |
| forearm_spacer | b | dynamic_peak | 0.5 | 0.3 | 0.3 | 0.1 | 0.1 |
| forearm_spacer | c | elbow_stall_blocked_at_wrist_- | 2.2 | 0.9 | 0.9 | 0.4 | 0.3 |
| forearm_spacer | d | push_10N_with_static | 2.3 | 1.3 | 1.3 | 0.5 | 0.3 |
| wrist_cradle | a | static_50g | 1.7 | 0.5 | 0.5 | 0.2 | 0.3 |
| wrist_cradle | b | dynamic_peak | 1.7 | 0.6 | 0.4 | 0.2 | 0.2 |
| wrist_cradle | c | wrist_stall_+ | 14.1 | 4.3 | 4.0 | 1.9 | 2.2 |
| wrist_cradle | d | push_10N_with_static | 8.0 | 3.1 | 4.0 | 0.7 | 0.8 |
| wrist_bracket | a | static_50g | 1.5 | 0.4 | 0.5 | 0.2 | 0.2 |
| wrist_bracket | b | dynamic_peak | 2.0 | 0.5 | 0.5 | 0.1 | 0.1 |
| wrist_bracket | c | wrist_stall_blocked_at_roll_axis_- | 15.0 | 4.2 | 4.6 | 2.1 | 2.2 |
| wrist_bracket | d | push_10N_alone | 40.4 | 10.4 | 13.1 | 3.5 | 2.3 |
| gripper_frame | a | static_50g | 1.5 | 0.5 | 0.6 | 0.2 | 0.1 |
| gripper_frame | b | dynamic_peak | 1.2 | 0.4 | 0.5 | 0.3 | 0.1 |
| gripper_frame | c | gripper_stall_squeeze_- | 40.6 | 10.8 | 13.5 | 11.6 | 5.0 |
| gripper_frame | d | push_10N_with_static | 13.6 | 3.4 | 4.4 | 3.5 | 1.7 |
| gripper_cover | a | static_50g | 0.6 | 0.2 | 0.2 | 0.0 | 0.1 |
| gripper_cover | b | dynamic_peak | 0.4 | 0.1 | 0.1 | 0.0 | 0.1 |
| gripper_cover | c | gripper_stall_squeeze_- | 19.7 | 6.0 | 5.5 | 1.2 | 2.7 |
| gripper_cover | d | push_10N_with_static | 5.7 | 1.6 | 1.1 | 0.3 | 0.5 |
| finger_L | a | static_50g | 1.0 | 0.5 | 0.6 | 0.1 | 0.1 |
| finger_L | b | dynamic_peak | 1.5 | 0.8 | 0.9 | 0.2 | 0.2 |
| finger_L | c | gripper_stall_squeeze_+ | 56.4 | 8.8 | 9.1 | 1.9 | 2.0 |
| finger_L | d | push_10N_-y_with_static | 12.2 | 6.6 | 6.7 | 1.3 | 1.5 |
| finger_R | a | static_50g | 2.0 | 0.6 | 0.6 | 0.1 | 0.1 |
| finger_R | b | dynamic_peak | 2.9 | 0.9 | 1.0 | 0.2 | 0.2 |
| finger_R | c | gripper_stall_squeeze_+ | 33.4 | 9.3 | 9.9 | 2.0 | 2.0 |
| finger_R | d | push_10N_+y_with_static | 25.0 | 7.0 | 7.5 | 1.5 | 1.5 |
| turntable | a | static_50g | 5.9 | 1.7 | 2.3 | 1.2 | 1.0 |
| turntable | b | dynamic_peak | 6.6 | 2.1 | 2.4 | 1.3 | 1.2 |
| turntable | c | shoulder_stall_pair_+ | 30.8 | 8.8 | 11.8 | 6.3 | 5.0 |
| turntable | d | push_10N_with_static | 36.9 | 10.6 | 9.7 | 5.6 | 4.2 |
| tower_upper | a | static_50g | 3.3 | 1.0 | 1.1 | 0.6 | 0.4 |
| tower_upper | b | dynamic_peak | 3.1 | 0.9 | 1.1 | 0.6 | 0.4 |
| tower_upper | c | shoulder_stall_arm_blocked_at_tip_+ | 18.5 | 5.4 | 6.4 | 3.5 | 1.9 |
| tower_upper | d | push_10N_with_static | 3.7 | 1.2 | 1.3 | 0.7 | 0.7 |
| horn_coupler | b | dynamic_peak | 26.7 | 1.6 | 1.4 | 0.3 | 0.7 |
| horn_coupler | c | yaw_stall_+ | 113.5 | 6.8 | 5.9 | 1.5 | 2.8 |
| horn_coupler | d | push_10N_with_static | 113.5 | 6.8 | 5.9 | 1.5 | 2.8 |
| horn_coupler | b | dynamic_peak | 20.8 | 1.6 | 1.3 | 0.3 | 0.6 |
| horn_coupler | c | yaw_stall_- | 88.4 | 7.0 | 5.7 | 1.4 | 2.7 |
| horn_coupler | d | push_10N_with_static | 88.4 | 7.0 | 5.7 | 1.4 | 2.7 |
| yaw_shaft | b | dynamic_peak | 18.8 | 6.0 | 3.9 | 0.2 | 3.5 |
| yaw_shaft | c | yaw_stall_+ | 79.8 | 25.7 | 16.6 | 1.0 | 14.8 |
| yaw_shaft | d | push_10N_with_static | 79.8 | 25.7 | 16.6 | 1.0 | 14.8 |
| yaw_shaft | b | dynamic_peak | 24.9 | 6.0 | 3.9 | 0.2 | 3.5 |
| yaw_shaft | c | yaw_stall_- | 105.7 | 25.7 | 16.6 | 1.0 | 14.8 |
| yaw_shaft | d | push_10N_with_static | 105.7 | 25.7 | 16.6 | 1.0 | 14.8 |
