# hl_state_estimation

The owner of the robot's place in the world: the TF chain `map → odom → base_footprint → pelvis` (architecture §7.2). No other node publishes these transforms.

**Status:** P0: static transforms for the `pinned` mode (L0). **Later:** P2: planar odometry (L1). P3: an EKF over the IMU and leg kinematics for the floating base (WP3.6).

## In the pinned mode, three static transforms place the welded robot

`launch/pinned_tf.launch.py` publishes:

| Parent | Child | Transform |
|---|---|---|
| `map` | `odom` | identity |
| `odom` | `base_footprint` | identity |
| `base_footprint` | `pelvis` | z = `pelvis_height` [m] |

`pelvis_height` defaults to the weld height in `hl_description/config/postures.yaml` (0.7892 m). `hl_bringup` passes the height it spawned the robot at, so TF and Gazebo agree.

The publishers do not use simulated time, because static transforms carry no time. A `/clock` subscription would cost each of them about 9 % of a CPU core.

See [architecture.md §7.2](../../docs/architecture.md#72-tf-tree-and-ownership) and the [roadmap](../../docs/roadmap.md).
