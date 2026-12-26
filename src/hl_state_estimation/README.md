# hl_state_estimation

The owner of the robot's place in the world: the TF chain `map → odom → base_footprint → pelvis` (architecture §7.2). No other node publishes these transforms, with one exception: with `localization:=amcl`, AMCL in `hl_navigation` owns `map → odom`, and `launch/dynamic_tf.launch.py` leaves its identity transform out.

**Status:** P0: static transforms for the `pinned` mode. P2: odometry for the `planar` mode.
P3, used in Gate 3: `robot_localization` fuses IMU data with a stance-foot planar velocity estimate. Gazebo
ground truth stays separate for drift measurement. An offline replay of three recorded routes
cut the drift from 0.43–0.75 m to 0.12–0.36 m RMS; see below.

## The floating-base EKF measures drift against Gazebo ground truth

`launch/dynamic_tf.launch.py state_estimator:=ekf` starts the estimator and a separate
`/hl/p3/ground_truth/odom` publisher. `scripts/p3_leg_odometry.py` identifies the one standing
foot and estimates base velocity from its motion relative to the pelvis. That foot is the lower
ankle in the world, unless it moves vertically. It computes both ankles from `/joint_states` with the kinematics of `/robot_description`, at
125 Hz. `config/p3_ekf.yaml` fuses that velocity with IMU yaw and yaw rate.
In EKF mode, `scripts/p3_pelvis_tf.py` publishes pelvis roll and pitch from the IMU. It takes the
height from the joint angles: the depth of the lowest foot contact sphere below the pelvis. On the
recorded seeds 407 and 408, the height error against ground truth was 2 mm RMSE and 5 mm at most.
A fixed 0.789 m was off by 55 mm RMSE. The node does not read the ground-truth pose. The monitor uses ground truth for fall-height,
foot-clearance, and estimator-error measurements. Those corrections stay outside the estimator.

The stance detector uses kinematic proxies because the G1 model has no foot-force sensor. Treat
its drift and availability as experiment results. The P3 monitor reports position, yaw, and
velocity RMSE against the ground-truth stream.

## Three estimator faults caused most of the drift, and the leg kinematics set the rest

An offline replay ran the real `ekf_node` on the recorded sensor data of seeds 42–44. It
scored each variant against Gazebo ground truth. Three faults explained most of the drift:

| Fault | Effect on the recorded routes | Change |
|---|---|---|
| Ankle positions came from TF lookups that raced `robot_state_publisher` | Leg odometry at 18 Hz, with gaps of up to 2.9 s | Forward kinematics from `/joint_states` |
| `transform_timeout: 0.05` blocked each cycle on the IMU transform | EKF at 16 Hz, `/odom` stamped 129 ms late | `transform_timeout: 0.0` |
| Planar IMU acceleration leaked gravity from the swaying pelvis | Forward velocity bias of +0.025 m/s | Fuse yaw and yaw rate only |

With all three changes, the replay gave these results:

| Seed | Path [m] | Position RMS before → after [m] | Velocity RMS before → after [m/s] |
|---|---|---|---|
| 42 | 29.0 | 0.748 → 0.361 | 0.302 → 0.063 |
| 43 | 26.4 | 0.686 → 0.197 | 0.243 → 0.063 |
| 44 | 24.8 | 0.432 → 0.116 | 0.221 → 0.066 |

The remaining 0.4–1.4 % of path comes from foot slip and stance errors in the leg kinematics.
Only an absolute correction against the map can bound it. In P3, AMCL in `hl_navigation` provides
it: on the 20 m course of seed 42, the map pose stayed within 0.088 m of ground truth (RMSE
0.042 m), while the EKF alone reached an RMSE of 0.077 m.

Two online Gazebo routes on seed 42 confirmed the replay. The monitor measured a position RMSE
of 0.087 m and 0.107 m, against 0.726 m in the recorded run. Velocity RMSE fell from 0.275 m/s
to 0.063 m/s and 0.049 m/s, and the EKF published at 50 Hz with 3 ms stamp lag.

## A swinging foot cancelled half of every sideways and backward step

The first detector averaged both feet when they were within 3.5 cm in height. A low swinging foot moves forward, so it cancelled part of the standing foot's reading. Since 2026-12-25, only one foot counts, judged by its height in the world.

A replay of 18 recordings, with and without a 2 kg box, compared both rules against ground truth:

| Direction | Distance counted, both feet | Distance counted, one foot |
|---|---:|---:|
| Forward | 100% | 100% |
| Backward | 45–48% | 100% |
| Sideways | 41–62% | 100–103% |

The routes of seeds 42–44 above mostly walk forward, which hid the fault.

## In the planar mode, the virtual joints give the odometry

`launch/planar_tf.launch.py` starts `scripts/planar_odometry.py`. The node reads the virtual joints from `/base_state_broadcaster/joint_states` at 100 Hz. It publishes `/odom` (`nav_msgs/Odometry`) and the transform `odom → base_footprint`.

The joints start at the spawn pose, so `odom` equals the world frame and `map → odom` stays the identity. A localizer can take `map → odom` over later. The safety supervisor stops the robot when `/odom` falls silent. `hl_state_estimation/planar.py` holds the geometry, free of ROS, and `test/test_planar.py` covers it.

## In the pinned mode, three static transforms place the welded robot

`launch/pinned_tf.launch.py` publishes:

| Parent | Child | Transform |
|---|---|---|
| `map` | `odom` | identity |
| `odom` | `base_footprint` | `base_pose`, by default the identity |
| `base_footprint` | `pelvis` | z = `pelvis_height` [m] |

`pelvis_height` defaults to the weld height in `hl_description/config/postures.yaml` (0.7892 m). `hl_bringup` passes the height it spawned the robot at, so TF and Gazebo agree.

The publishers do not use simulated time, because static transforms carry no time. A `/clock` subscription would cost each of them about 9 % of a CPU core.

See [architecture.md §7.2](../../docs/architecture.md#72-tf-tree-and-ownership) and the [roadmap](../../docs/roadmap.md).
