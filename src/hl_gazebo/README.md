# hl_gazebo

The Gazebo worlds and the bridge between Gazebo and ROS 2. From P1 on, every simulation runs in a seeded pick-and-place cell: one seed fixes the table and shelf heights, the box and its pose, so a trial can be repeated exactly.

**Status:** P1 (WP1.1), implemented: the seeded cell `config/p1_cell.yaml`, the box catalogue `config/boxes.yaml`, ArUco textures, ground truth and the grasp-assist bridge. The P0 cell `worlds/cell.sdf` stays for the P0 tests.

## One seed renders one cell

`hl_gazebo/scenario.py` draws a scenario from a seed with Python's `random.Random`, in a fixed order. `sim.launch.py` renders it into a temporary directory as `<scenario>_<seed>.sdf` plus `scenario.yaml`, and publishes the record, latched, on `/hl/sim/scenario`.

    ros2 launch hl_bringup sim.launch.py seed:=7
    ros2 run hl_gazebo make_scenario.py --seed 7 --output /tmp/cell   # files only

| Element | Geometry (world frame; the pelvis stands at the origin facing +x) | Random per seed |
|---|---|---|
| Table | x = 0.15–0.34 m, y = −0.23–0.23 m | top at 0.75 m |
| Truck shelf | deck from x = 0.34 to 0.95 m, y = −0.55–0.20 m; back wall and far side wall 0.50 m high; the side towards the table is open | deck top at 0.75 m |
| Shelf slot | box centre at (0.38, 0.00) m, preserving the box yaw used at pickup | fixed slot |
| Box `box` | one of `tote_300` (0.20 × 0.30 × 0.20 m), `tote_260` (0.20 × 0.26 × 0.20 m), `flat_300` (0.20 × 0.30 × 0.16 m) | type; x 0.30–0.325 m, y ±0.05 m, yaw ±12°; mass 0.5–2.0 kg; friction μ 0.4–0.6 |
| Markers | ArUco DICT_4X4_50, 0.10 m squares on the top and four side faces; marker id = 5 b + face index | — |

The robot spawns in the posture `robot_posture: home` (hl_description `config/postures.yaml`), with its hands raised beside the table. In `stand`, its hands would sit under the table top.

## The ranges come from reach and clearance checks

The adjacent table and shelf share a level 0.75 m deck. The box centre stays over the table while its footprint spans the seam. The slot sits 0.04 m inside the shelf, leaving most of each box supported. The open table-facing edge leaves room for wrist approach and retreat.

## The bridge carries clock, sensors, ground truth and the grasp assist

`config/bridge.yaml` maps the topics below. Joint states and the IMU do not pass the bridge: `ros2_control` publishes them (`hl_control`).

| Gazebo topic | ROS 2 topic | Type | Direction |
|---|---|---|---|
| `/clock` | `/clock` | `rosgraph_msgs/Clock` | to ROS |
| `/head_camera/image` | `/head_camera/color/image_raw` | `sensor_msgs/Image` | to ROS |
| `/head_camera/depth_image` | `/head_camera/depth/image_raw` | `sensor_msgs/Image` | to ROS |
| `/head_camera/camera_info` | `/head_camera/color/camera_info`, `/head_camera/depth/camera_info` | `sensor_msgs/CameraInfo` | to ROS |
| `/lidar/points` | `/lidar/points` | `sensor_msgs/PointCloud2` | to ROS |
| `/model/box/pose` | `/hl/sim/ground_truth/poses` | `tf2_msgs/TFMessage` (frame `cell`, child `box`, 50 Hz) | to ROS |
| `/hl/grasp_assist/attach`, `/hl/grasp_assist/detach` | same names | `std_msgs/Empty` | to Gazebo |
| `/hl/grasp_assist/state` | same name | `std_msgs/String` | to ROS |

The grasp assist installs one Gazebo `DetachableJoint` on the right wrist-yaw link after contact. One anchor keeps the model's kinematic topology a tree; MoveIt guides both arms along the rigid-grasp targets. Physics mode leaves the box free and relies on contact friction.

## Tests

- `test/test_world.py` checks the P0 world's physics and systems, `gz sdf -k`, and that every bridge entry is well formed and points the right way.
- `test/test_scenario.py` checks that a seed always gives the same files, that 1000 seeds stay in range, that the box, table and shelf clear the body and each other, that marker ids are unique, and that `gz sdf -k` accepts rendered worlds.

See [architecture.md §6.1](../../docs/architecture.md#61-world-hl_gazebo) and the [roadmap](../../docs/roadmap.md).
