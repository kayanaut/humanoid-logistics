# Keep AGILE: the velocity miss comes mostly from gait sway, not from the transfer

Three Gazebo pilots without sensors finished without falls, and three LiDAR Nav2 trials completed the 20 m loop.
Their unsupported planar RMSE ranged from 0.1024–0.1066 m/s, above the 0.1 m/s Gate 3 limit.
MCAP segmentation attributes 79.2% of planar error energy to turns and steady walking, mostly lateral error.
Most of that lateral error is [side-to-side sway at the step cycle](p3_navigation.md#side-to-side-gait-sway-causes-most-of-the-lateral-error).
No training or fine-tuning is needed on this evidence.

## The contact-radius trial did not improve transfer

A matched seed 42 trial increased foot contact radius from 5 mm to 10 mm.
The route still completed without falls, but XY RMSE rose from 0.1024 m/s to 0.1109 m/s.
Contact slip rose from 1.937 m to 2.432 m, and RTF fell from 0.986 to 0.656.
Keep the 5 mm baseline while the team selects one control-response change for the next matched trial.

## MuJoCo shows the same speed response, so Gazebo does not cause it

A 115 s MuJoCo run stepped through forward speeds, with the pelvis velocity measured after each step settled.
Both simulators ignore 0.1 m/s and walk slower than commanded above it.

| Command [m/s] | Gazebo [m/s] | MuJoCo [m/s] | MuJoCo XY RMSE, unaveraged [m/s] |
|---:|---:|---:|---:|
| 0.1 | 0.010 | 0.000 | 0.100 |
| 0.2 | 0.151–0.163 | 0.176 | 0.110 |
| 0.3 | 0.261–0.266 | 0.286 | 0.112 |
| 0.4 | 0.355–0.358 | 0.371 | 0.143 |

The local run is not NVIDIA's Isaac ROS runtime. An earlier MuJoCo fall was a [fault in our script](p3_pilot.md#an-earlier-fall-came-from-our-script-not-from-the-policy).

## Position drift is the larger open risk for reaching stations

The EKF position estimate differs from ground truth by 0.61–0.82 m RMS on the 20 m course.
Yaw error stays near 0.001 rad, so the position drifts while the heading holds.
Correcting the position against the map comes before the station campaign.

## Fallbacks remain unbenchmarked

Evaluate these options only if the Gate 3 campaigns fail:

1. **Another pretrained policy.** Pin the `unitree_rl_lab` export, observation contract, joint order, actuator model, and license.
2. **OCS2 model-predictive control.** Port the `g1_control` balance and stepping controller if AGILE transfer remains the cause.
3. **External fine-tuning.** Match Gazebo contact, actuator delay, friction, and step size before freezing artifacts.

Compare stand duration, 20 m course completion, falls, x/y velocity RMSE, RTF, CPU inference time, and artifact completeness.
Keep each candidate out of Gate 3 until it passes the frozen course and acceptance criteria.
