SF cells: raw / far-from-clamps / smoothed (governing body at the smoothed value)

| part | a static | b dynamic | c stall (req 1.5) | d push |
|---|---|---|---|---|
| upper_arm | 2.74 / 2.74 / 10.4 (elbow cradle) | 2.25 / 4.52 / 10.6 (elbow cradle) | 1.69 / 1.69 / 6.2 (elbow cradle) | 0.94 / 1.42 / 3.9 (elbow cradle) |
| forearm | 4.01 / 4.01 / 19.2 (forearm plate R) | 8.04 / 8.04 / 26.2 (forearm plate L) | 2.60 / 3.06 / 9.2 (forearm plate R) | 2.12 / 2.41 / 5.1 (wrist cradle) |
| wrist_bracket | 4.75 / 7.15 / 22.2 (wrist bracket) | 7.16 / 20.71 / 40.8 (wrist bracket) | 2.10 / 2.74 / 9.3 (wrist bracket) | 0.33 / 0.88 / 1.5 (wrist bracket) |
| roll_link | 4.37 / 7.38 / 18.3 (gripper frame) | 9.15 / 11.77 / 35.4 (gripper frame) | 0.46 / 0.55 / 1.7 (gripper frame) | 0.65 / 0.78 / 2.5 (gripper frame) |
| finger_L | 9.09 / 9.09 / 17.5 (finger L) | 12.12 / 12.12 / 23.4 (finger L) | 0.61 / 0.61 / 5.0 (finger L) | 1.49 / 1.49 / 3.1 (finger L) |
| finger_R | 2.33 / 4.24 / 18.0 (finger R) | 3.11 / 5.65 / 24.1 (finger R) | 1.20 / 1.49 / 5.2 (finger R) | 0.70 / 0.88 / 3.0 (finger R) |
| tower_upper | 2.51 / 3.60 / 9.1 (tower upper) | 3.43 / 8.13 / 20.1 (tower upper) | 2.04 / 2.68 / 6.8 (tower upper) | 3.49 / 6.77 / 17.0 (tower upper) |
| horn_coupler_p | 1000000000.00 / 1000000000.00 / 1000000000.0 (None) | 1.80 / 3.53 / 14.7 (horn coupler) | 0.98 / 1.92 / 8.0 (horn coupler) | 0.44 / 0.85 / 3.6 (horn coupler) |
| horn_coupler_n | 1000000000.00 / 1000000000.00 / 1000000000.0 (None) | 1.92 / 3.48 / 14.9 (horn coupler) | 1.05 / 1.89 / 8.1 (horn coupler) | 0.47 / 0.84 / 3.6 (horn coupler) |
| yaw_shaft_p | 1000000000.00 / 1000000000.00 / 1000000000.0 (None) | 1.42 / 1.49 / 7.2 (yaw shaft) | 0.77 / 0.81 / 3.9 (yaw shaft) | 0.34 / 0.36 / 1.7 (yaw shaft) |
| yaw_shaft_n | 1000000000.00 / 1000000000.00 / 1000000000.0 (None) | 1.35 / 1.35 / 7.9 (yaw shaft) | 0.73 / 0.73 / 4.3 (yaw shaft) | 0.33 / 0.33 / 1.9 (yaw shaft) |
| horn_coupler_p1 | 1000000000.00 / 1000000000.00 / 1000000000.0 (None) | 0.26 / 1.03 / 4.8 (horn coupler) | 0.14 / 0.56 / 2.6 (horn coupler) | 0.06 / 0.25 / 1.1 (horn coupler) |
| horn_coupler_n1 | 1000000000.00 / 1000000000.00 / 1000000000.0 (None) | 0.24 / 1.49 / 5.0 (horn coupler) | 0.13 / 0.81 / 2.7 (horn coupler) | 0.06 / 0.36 / 1.2 (horn coupler) |
| yaw_shaft_p1 | 1000000000.00 / 1000000000.00 / 1000000000.0 (None) | 0.26 / 0.30 / 2.5 (yaw shaft) | 0.14 / 0.16 / 1.4 (yaw shaft) | 0.06 / 0.07 / 0.6 (yaw shaft) |
| yaw_shaft_n1 | 1000000000.00 / 1000000000.00 / 1000000000.0 (None) | 0.22 / 0.22 / 2.5 (yaw shaft) | 0.12 / 0.12 / 1.4 (yaw shaft) | 0.05 / 0.05 / 0.6 (yaw shaft) |

| body | cat | case | vM raw | vM sm | p1 sm (in-plane) | s_n sm (across layers) | tau_n sm |
|---|---|---|---|---|---|---|---|
| upper_arm_plate_L | a | static_50g | 2.7 | 1.0 | 0.9 | 0.2 | 0.3 |
| upper_arm_plate_L | b | dynamic_peak | 3.6 | 1.4 | 1.4 | 0.4 | 0.3 |
| upper_arm_plate_L | c | elbow_stall_pair_+ | 20.8 | 7.7 | 6.9 | 1.3 | 2.0 |
| upper_arm_plate_L | d | push_10N_alone | 5.9 | 2.3 | 1.1 | 0.9 | 0.5 |
| upper_arm_plate_R | a | static_50g | 3.3 | 1.1 | 0.8 | 0.2 | 0.3 |
| upper_arm_plate_R | b | dynamic_peak | 2.3 | 0.7 | 0.4 | 0.2 | 0.2 |
| upper_arm_plate_R | c | elbow_stall_pair_+ | 24.2 | 8.0 | 6.1 | 1.3 | 1.9 |
| upper_arm_plate_R | d | push_10N_with_static | 9.4 | 3.1 | 3.0 | 0.7 | 0.6 |
| upper_arm_spacer | a | static_50g | 0.5 | 0.2 | 0.2 | 0.1 | 0.0 |
| upper_arm_spacer | b | dynamic_peak | 1.0 | 0.5 | 0.5 | 0.2 | 0.1 |
| upper_arm_spacer | c | elbow_stall_pair_+ | 2.9 | 1.2 | 1.1 | 0.4 | 0.2 |
| upper_arm_spacer | d | push_10N_with_static | 3.1 | 1.8 | 1.8 | 0.6 | 0.4 |
| elbow_cradle | a | static_50g | 2.9 | 1.1 | 1.0 | 0.2 | 0.3 |
| elbow_cradle | b | dynamic_peak | 6.4 | 1.5 | 1.9 | 0.3 | 0.5 |
| elbow_cradle | c | elbow_stall_pair_+ | 21.4 | 8.1 | 7.3 | 1.4 | 2.5 |
| elbow_cradle | d | push_10N_with_static | 16.1 | 4.9 | 5.2 | 1.5 | 1.2 |
| forearm_plate_L | a | static_50g | 1.7 | 0.5 | 0.5 | 0.2 | 0.2 |
| forearm_plate_L | b | dynamic_peak | 1.4 | 0.8 | 0.8 | 0.2 | 0.2 |
| forearm_plate_L | c | elbow_stall_blocked_at_wrist_- | 10.5 | 4.8 | 4.8 | 1.1 | 1.5 |
| forearm_plate_L | d | push_10N_with_static | 5.8 | 2.2 | 1.5 | 1.4 | 0.5 |
| forearm_plate_R | a | static_50g | 1.5 | 0.5 | 0.5 | 0.2 | 0.2 |
| forearm_plate_R | b | dynamic_peak | 1.6 | 0.5 | 0.4 | 0.2 | 0.2 |
| forearm_plate_R | c | elbow_stall_blocked_at_wrist_- | 10.1 | 4.9 | 4.9 | 1.1 | 1.5 |
| forearm_plate_R | d | push_10N_alone | 4.4 | 2.2 | 2.2 | 0.7 | 0.6 |
| forearm_spacer | a | static_50g | 0.3 | 0.1 | 0.1 | 0.0 | 0.0 |
| forearm_spacer | b | dynamic_peak | 0.5 | 0.3 | 0.3 | 0.1 | 0.1 |
| forearm_spacer | c | elbow_stall_blocked_at_wrist_- | 2.2 | 0.9 | 0.9 | 0.4 | 0.3 |
| forearm_spacer | d | push_10N_with_static | 2.2 | 1.3 | 1.3 | 0.5 | 0.3 |
| wrist_cradle | a | static_50g | 1.7 | 0.5 | 0.5 | 0.2 | 0.3 |
| wrist_cradle | b | dynamic_peak | 1.9 | 0.6 | 0.4 | 0.2 | 0.2 |
| wrist_cradle | c | wrist_stall_+ | 14.2 | 4.3 | 4.0 | 1.9 | 2.2 |
| wrist_cradle | d | push_10N_with_static | 8.0 | 3.1 | 4.0 | 0.7 | 0.8 |
| wrist_bracket | a | static_50g | 2.1 | 0.4 | 0.5 | 0.2 | 0.2 |
| wrist_bracket | b | dynamic_peak | 2.1 | 0.5 | 0.5 | 0.1 | 0.1 |
| wrist_bracket | c | wrist_stall_blocked_at_roll_axis_- | 22.6 | 4.1 | 4.6 | 2.2 | 2.0 |
| wrist_bracket | d | push_10N_alone | 42.4 | 10.4 | 13.1 | 3.5 | 2.4 |
| gripper_frame | a | static_50g | 1.6 | 0.4 | 0.6 | 0.2 | 0.1 |
| gripper_frame | b | dynamic_peak | 1.2 | 0.3 | 0.4 | 0.3 | 0.1 |
| gripper_frame | c | gripper_stall_squeeze_+ | 42.3 | 10.8 | 13.9 | 11.6 | 4.2 |
| gripper_frame | d | push_10N_with_static | 13.1 | 3.3 | 4.3 | 3.6 | 1.4 |
| gripper_cover | a | static_50g | 0.6 | 0.2 | 0.2 | 0.1 | 0.1 |
| gripper_cover | b | dynamic_peak | 0.4 | 0.1 | 0.1 | 0.1 | 0.1 |
| gripper_cover | c | gripper_stall_squeeze_- | 17.2 | 5.3 | 4.9 | 1.6 | 2.6 |
| gripper_cover | d | push_10N_alone | 8.5 | 2.6 | 1.6 | 0.3 | 0.6 |
| finger_L | a | static_50g | 1.1 | 0.5 | 0.6 | 0.1 | 0.1 |
| finger_L | b | dynamic_peak | 1.6 | 0.8 | 0.9 | 0.2 | 0.2 |
| finger_L | c | gripper_stall_squeeze_+ | 58.3 | 8.8 | 9.0 | 1.9 | 2.0 |
| finger_L | d | push_10N_-y_with_static | 13.0 | 6.6 | 6.6 | 1.3 | 1.5 |
| finger_R | a | static_50g | 2.0 | 0.5 | 0.6 | 0.2 | 0.1 |
| finger_R | b | dynamic_peak | 3.0 | 0.8 | 0.8 | 0.3 | 0.2 |
| finger_R | c | gripper_stall_squeeze_+ | 27.1 | 8.5 | 9.1 | 1.7 | 2.0 |
| finger_R | d | push_10N_+y_with_static | 20.1 | 6.4 | 6.8 | 1.3 | 1.5 |
| tower_upper | a | static_50g | 2.7 | 0.8 | 1.0 | 0.5 | 0.3 |
| tower_upper | b | dynamic_peak | 3.6 | 0.9 | 0.9 | 0.4 | 0.5 |
| tower_upper | c | shoulder_stall_arm_blocked_at_tip_+ | 16.6 | 4.9 | 5.9 | 2.9 | 1.8 |
| tower_upper | d | push_10N_with_static | 4.2 | 1.0 | 1.1 | 0.5 | 0.6 |
| horn_coupler | b | dynamic_peak | 27.5 | 1.7 | 1.4 | 0.3 | 0.7 |
| horn_coupler | c | yaw_stall_+ | 113.7 | 6.9 | 5.8 | 1.4 | 2.8 |
| horn_coupler | d | push_10N_with_static | 113.7 | 6.9 | 5.8 | 1.4 | 2.8 |
| horn_coupler | b | dynamic_peak | 21.9 | 1.6 | 1.4 | 0.4 | 0.7 |
| horn_coupler | c | yaw_stall_- | 90.5 | 6.7 | 5.8 | 1.5 | 2.8 |
| horn_coupler | d | push_10N_with_static | 90.5 | 6.7 | 5.8 | 1.5 | 2.8 |
| yaw_shaft | b | dynamic_peak | 19.6 | 6.1 | 4.0 | 0.3 | 3.5 |
| yaw_shaft | c | yaw_stall_+ | 81.0 | 25.1 | 16.3 | 1.1 | 14.4 |
| yaw_shaft | d | push_10N_with_static | 81.0 | 25.1 | 16.3 | 1.1 | 14.4 |
| yaw_shaft | b | dynamic_peak | 20.6 | 6.1 | 4.0 | 0.2 | 3.5 |
| yaw_shaft | c | yaw_stall_- | 85.1 | 25.2 | 16.7 | 0.9 | 14.4 |
| yaw_shaft | d | push_10N_with_static | 85.1 | 25.2 | 16.7 | 0.9 | 14.4 |
| horn_coupler | b | dynamic_peak | 54.8 | 5.1 | 4.4 | 1.9 | 2.1 |
| horn_coupler | c | yaw_stall_+ | 226.3 | 21.2 | 18.2 | 7.7 | 8.5 |
| horn_coupler | d | push_10N_with_static | 226.3 | 21.2 | 18.2 | 7.7 | 8.5 |
| horn_coupler | b | dynamic_peak | 42.7 | 5.1 | 4.2 | 1.8 | 2.1 |
| horn_coupler | c | yaw_stall_- | 176.5 | 20.9 | 17.4 | 7.3 | 8.6 |
| horn_coupler | d | push_10N_with_static | 176.5 | 20.9 | 17.4 | 7.3 | 8.6 |
| yaw_shaft | b | dynamic_peak | 118.6 | 8.1 | 6.0 | 3.5 | 4.6 |
| yaw_shaft | c | yaw_stall_+ | 490.4 | 33.3 | 24.9 | 14.7 | 19.2 |
| yaw_shaft | d | push_10N_with_static | 490.4 | 33.3 | 24.9 | 14.7 | 19.2 |
| yaw_shaft | b | dynamic_peak | 85.0 | 8.0 | 5.9 | 3.6 | 4.6 |
| yaw_shaft | c | yaw_stall_- | 351.4 | 32.9 | 24.5 | 14.8 | 19.0 |
| yaw_shaft | d | push_10N_with_static | 351.4 | 32.9 | 24.5 | 14.8 | 19.0 |
