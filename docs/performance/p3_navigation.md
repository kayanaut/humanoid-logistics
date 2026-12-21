# The 20 m route now completes, but velocity RMSE misses G3

Three independent Gazebo 8 trials completed the 20 m, four-turn course with LiDAR and EKF odometry.
All 12 waypoint goals succeeded without falls. Unsupported planar RMSE ranged from 0.1024–0.1066 m/s, above the 0.1 m/s G3 limit.

## The renderer path fix makes headless LiDAR available

The host selected a Gazebo 10 renderer for its Gazebo 8 sensor system, which caused a startup crash.
The opt-in dynamic headless launch now sets `GZ_RENDERING_PLUGIN_PATH` to the Gazebo 8 plugin bundled with ROS Jazzy.
Both `/lidar/points` and `/hl/navigation/points` then published during every route trial.

The P3 launch used CPU llvmpipe rendering, so GPU sensor performance remains unmeasured.
P1 and P2 retain their existing launch arguments and renderer selection.

## The frozen 5 mm contact setup passes route completion but misses RMSE

The three trials used `foot_contact_radius:=0.005`, `footprint_clearing_enabled: true`, EKF odometry, and headless LiDAR.
Each trial started from a fresh Gazebo process and recorded its own MCAP.

| Seed | Route | Unsupported XY RMSE [m/s] | Active sim [s] | Active wall [s] | Total wall [s] | RTF | Evidence |
|---:|---|---:|---:|---:|---:|---:|---|
| 42 | 4 / 4 goals | 0.1024 | 165.273 | 167.550 | 196.671 | 0.986 | [result](../../data/p3/navigation_ekf_footprint_clear/trial_00/result.json), [MCAP](../../data/p3/navigation_ekf_footprint_clear/trial_00/bags/20261221T191914Z_p3_nav_224/metadata.yaml) |
| 43 | 4 / 4 goals | 0.1066 | 136.193 | 166.443 | 202.685 | 0.818 | [result](../../data/p3/navigation_ekf_footprint_clear_seed43/trial_00/result.json), [MCAP](../../data/p3/navigation_ekf_footprint_clear_seed43/trial_00/bags/20261221T192355Z_p3_nav_225/metadata.yaml) |
| 44 | 4 / 4 goals | 0.1065 | 119.550 | 135.990 | 169.211 | 0.879 | [result](../../data/p3/navigation_ekf_footprint_clear_seed44/trial_00/result.json), [MCAP](../../data/p3/navigation_ekf_footprint_clear_seed44/trial_00/bags/20261221T192355Z_p3_nav_226/metadata.yaml) |

These runs provide three of the 20 required course trials, and all exceed the RMSE limit.
The no-box station campaign has not run, so G3 remains open.

## Turns and steady walking produce most planar error

MCAP analysis paired each ground-truth velocity sample with the latest preceding `/cmd_vel` sample after support release.
Turns contributed 40.5% and steady walking contributed 38.7% of planar squared error.
Starts contributed 15.9%, idle contributed 3.9%, and stops contributed 1.0%.
The classifier marks movement at 0.10 m/s, idle below 0.05 m/s, and turns at 0.10 rad/s yaw command.

Lateral error dominated both turns and steady walking: their Y RMSE values were 0.0949 m/s and 0.1063 m/s.
The reproducible segmentation report and frozen configs are in [tracking check 42–44](../../data/p3/nav_tracking_check_42_44/tracking_segments.md).

## Side-to-side gait sway causes most of the lateral error

G3 compares each instantaneous pelvis velocity with the command, so the sway of every step counts as error.
The lateral error peaks at 1.7 Hz, the step cycle of the left foot, and 87–93% of it lies above 0.5 Hz.
The table recomputes the recorded runs after averaging the error over 1 s.

| Seed | XY RMSE, unaveraged [m/s] | XY RMSE, 1 s average [m/s] |
|---:|---:|---:|
| 42 | 0.105 | 0.056 |
| 43 | 0.109 | 0.054 |
| 44 | 0.110 | 0.051 |

These figures resample `metrics.csv` at 20 Hz, so they differ slightly from the monitor's values above.
They are a diagnostic: G3 still uses the unaveraged error, and changing that needs a team decision.

## The 10 mm contact trial did not improve seed 42

One matched seed 42 rerun changed only foot contact radius, from 0.005 m to 0.010 m.
The route completed without falls, but XY RMSE rose to 0.1109 m/s and contact slip rose to 2.432 m.
RTF fell to 0.656 from 0.986, so the trial does not support promoting the larger radius.

The 20-run campaign remains held while the team chooses a control response change for lateral tracking.
The candidate result and its separate MCAP are saved under [contact radius 10 mm](../../data/p3/nav_tracking_check_42_44/contact_radius_10mm_seed42/campaign.json).
