# hl_state_estimation

The owner of the robot's place in the world: the TF chain `map → odom → base_footprint → pelvis` (architecture §7.2). No other node publishes these transforms.

**Status:** P0: static transforms for the `pinned` mode (L0). P2: odometry for the `planar` mode (L1). **Later:** P3: an EKF over the IMU and leg kinematics for the floating base (WP3.6).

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
