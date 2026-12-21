# hl_state_estimation

The owner of the robot's place in the world: the TF chain `map → odom → base_footprint → pelvis` (architecture §7.2). No other node publishes these transforms.

**Status:** P0: static transforms for the `pinned` mode (L0). P2: odometry for the `planar` mode
(L1). P3: `robot_localization` fuses IMU data with a stance-foot planar velocity estimate. Gazebo
ground truth stays separate for drift measurement. Runtime drift evidence remains pending.

## The floating-base EKF measures drift against Gazebo ground truth

`launch/dynamic_tf.launch.py state_estimator:=ekf` starts the estimator and a separate
`/hl/p3/ground_truth/odom` publisher. `scripts/p3_leg_odometry.py` identifies the lowest ankle
with low vertical speed and estimates base velocity from its motion relative to the pelvis.
`config/p3_ekf.yaml` fuses that velocity with IMU yaw, angular rate, and planar acceleration.
In EKF mode, `scripts/p3_pelvis_tf.py` derives pelvis roll and pitch from the IMU and yaw from
`/odom`; it does not read ground-truth pose. The monitor uses ground truth for fall-height,
foot-clearance, and estimator-error measurements. Those corrections stay outside the estimator.

The stance detector uses kinematic proxies because the G1 model has no foot-force sensor. Treat
its drift and availability as experiment results. The P3 monitor reports position, yaw, and
velocity RMSE against the ground-truth stream.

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
