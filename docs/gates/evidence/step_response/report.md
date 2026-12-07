# PD step response through hl_gz_lowcmd_system

29/29 joints pass. Pinned at pelvis height 0.95 m, default kp/kd, rotor armature on, physics 1 kHz, controller_manager 500 Hz. Prediction: second-order model with M_jj from the URDF (hl_description.urdf_model, cross-checked against Pinocchio) and the gravity sag at the target pose.

| joint | step [rad] | M_jj [kg m²] | f_n [Hz] | ζ | final err [mrad] | rise pred/meas [ms] | overshoot pred/meas [%] | settle pred/meas [s] | peak τ / limit | result |
|---|---|---|---|---|---|---|---|---|---|---|
| left_hip_pitch_joint | +0.200 | 0.9669 | 1.62 | 0.13 | -0.7 | 111 / 110 | 66.9 / 66.8 | 2.24 / 2.13 | 18.2 / 88 | pass |
| left_hip_roll_joint | +0.200 | 0.7871 | 1.79 | 0.14 | -0.4 | 101 / 104 | 63.9 / 61.9 | 1.76 / 1.94 | 19.8 / 139 | pass |
| left_hip_yaw_joint | +0.200 | 0.1037 | 4.94 | 0.39 | +1.5 | 47 / 43 | 26.6 / 4.2 | 0.25 / 0.07 | 18.8 / 88 | pass |
| left_knee_joint | +0.200 | 0.1495 | 5.82 | 0.46 | +1.4 | 43 / 46 | 19.9 / 3.0 | 0.14 / 0.08 | 36.4 / 139 | pass |
| left_ankle_pitch_joint | +0.200 | 0.0136 | 6.10 | 0.19 | +0.0 | 31 / 30 | 54.1 / 48.5 | 0.36 / 0.36 | 4.0 / 35 | pass |
| left_ankle_roll_joint | +0.131 | 0.0076 | 8.16 | 0.13 | +0.0 | 22 / 22 | 66.6 / 65.8 | 0.44 / 0.45 | 2.6 / 35 | pass |
| right_hip_pitch_joint | +0.200 | 0.9669 | 1.62 | 0.13 | -0.5 | 111 / 111 | 66.9 / 66.6 | 2.24 / 2.14 | 18.2 / 88 | pass |
| right_hip_roll_joint | -0.200 | 0.7872 | 1.79 | 0.14 | +0.2 | 101 / 105 | 63.9 / 61.7 | 1.76 / 1.94 | 19.8 / 139 | pass |
| right_hip_yaw_joint | +0.200 | 0.1036 | 4.94 | 0.39 | +1.5 | 47 / 43 | 26.6 / 3.9 | 0.25 / 0.07 | 18.5 / 88 | pass |
| right_knee_joint | +0.200 | 0.1495 | 5.82 | 0.46 | +1.4 | 43 / 46 | 19.9 / 3.0 | 0.14 / 0.08 | 28.8 / 139 | pass |
| right_ankle_pitch_joint | +0.200 | 0.0136 | 6.10 | 0.19 | +0.0 | 31 / 31 | 54.1 / 48.6 | 0.36 / 0.36 | 4.0 / 35 | pass |
| right_ankle_roll_joint | +0.131 | 0.0076 | 8.16 | 0.13 | +0.0 | 22 / 22 | 66.6 / 65.8 | 0.44 / 0.44 | 2.6 / 35 | pass |
| waist_yaw_joint | +0.147 | 0.3205 | 4.87 | 0.25 | +0.3 | 41 / 44 | 43.7 / 12.5 | 0.35 / 0.24 | 41.6 / 88 | pass |
| waist_roll_joint | +0.058 | 0.8116 | 3.06 | 0.16 | +0.2 | 60 / 62 | 60.1 / 56.3 | 0.88 / 0.74 | 18.3 / 35 | pass |
| waist_pitch_joint | +0.058 | 0.5984 | 3.56 | 0.19 | +0.2 | 53 / 55 | 55.1 / 50.3 | 0.72 / 0.51 | 20.1 / 35 | pass |
| left_shoulder_pitch_joint | -0.139 | 0.1952 | 3.42 | 0.24 | -0.5 | 58 / 68 | 46.2 / 27.3 | 0.51 / 0.46 | 11.4 / 25 | pass |
| left_shoulder_roll_joint | +0.200 | 0.1506 | 3.18 | 0.17 | +1.0 | 59 / 59 | 58.9 / 32.5 | 0.84 / 0.81 | 12.9 / 25 | pass |
| left_shoulder_yaw_joint | +0.200 | 0.0394 | 3.58 | 0.23 | +1.9 | 55 / 62 | 48.4 / 21.9 | 0.59 / 0.82 | 4.2 / 25 | pass |
| left_elbow_joint | -0.200 | 0.0463 | 5.73 | 0.30 | -0.2 | 37 / 38 | 37.2 / 7.9 | 0.28 / 0.24 | 11.8 / 25 | pass |
| left_wrist_roll_joint | +0.200 | 0.0082 | 3.50 | 0.55 | +0.3 | 79 / 88 | 12.6 / 13.6 | 0.24 / 0.26 | 0.8 / 25 | pass |
| left_wrist_pitch_joint | +0.200 | 0.0112 | 3.01 | 0.47 | +0.3 | 84 / 91 | 18.5 / 13.8 | 0.28 / 0.52 | 1.0 / 5 | pass |
| left_wrist_yaw_joint | +0.200 | 0.0061 | 4.08 | 0.64 | +0.5 | 76 / 82 | 7.3 / 3.9 | 0.20 / 0.12 | 0.7 / 5 | pass |
| right_shoulder_pitch_joint | -0.139 | 0.1952 | 3.42 | 0.24 | -0.5 | 58 / 68 | 46.2 / 27.3 | 0.51 / 0.45 | 11.4 / 25 | pass |
| right_shoulder_roll_joint | -0.200 | 0.1506 | 3.18 | 0.17 | -1.1 | 59 / 59 | 58.9 / 32.5 | 0.84 / 0.81 | 12.9 / 25 | pass |
| right_shoulder_yaw_joint | +0.200 | 0.0394 | 3.58 | 0.23 | +1.6 | 55 / 62 | 48.4 / 22.7 | 0.59 / 0.81 | 4.1 / 25 | pass |
| right_elbow_joint | -0.200 | 0.0463 | 5.73 | 0.30 | -0.2 | 37 / 38 | 37.2 / 7.9 | 0.28 / 0.24 | 9.6 / 25 | pass |
| right_wrist_roll_joint | +0.200 | 0.0082 | 3.50 | 0.55 | +0.2 | 79 / 88 | 12.6 / 13.6 | 0.24 / 0.26 | 0.8 / 25 | pass |
| right_wrist_pitch_joint | +0.200 | 0.0112 | 3.01 | 0.47 | +0.3 | 84 / 91 | 18.5 / 13.8 | 0.28 / 0.52 | 1.0 / 5 | pass |
| right_wrist_yaw_joint | +0.200 | 0.0061 | 4.08 | 0.64 | +0.5 | 76 / 81 | 7.3 / 4.0 | 0.20 / 0.12 | 0.8 / 5 | pass |
