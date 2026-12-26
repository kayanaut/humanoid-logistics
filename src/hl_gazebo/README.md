# hl_gazebo

The Gazebo worlds and the bridge between Gazebo and ROS 2. Every mission runs in a seeded world: one seed fixes the heights of the furniture, the box and its pose, so a trial can be repeated exactly.

**Status:** implemented: the P1 cell, P2 warehouse, P3 flat pilot world, box catalogue, ArUco textures, ground truth and the grasp-assist bridge. The P0 cell remains for P0 tests.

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

## The warehouse adds stations, so the robot can walk between them

`config/p2_warehouse.yaml` describes a flat hall with a pick table and the open side of a truck. Each piece of furniture is described in the frame of its station: the place where the robot stands at work, facing it. The record on `/hl/sim/scenario` carries the stations, and the mission walks to them.

| Element | Geometry | Random per seed |
|---|---|---|
| Start | world origin, facing +x | — |
| Pick station | (2.0, 0.0) m, facing 0° | — |
| Place station | (0.4, 2.4) m, facing 90° | — |
| Table | 0.15 m ahead of the station, 0.75 m high | — |
| Truck deck | 0.15 m ahead of the station | 0.75–0.85 m high |
| Dock leveler | 1.20 × 1.50 m plate with yellow sides in front of the truck, flush with the floor and without collision | — |
| Slots | 0.33 m ahead of the station | −0.20, 0.00 or 0.20 m to the side |
| Box | 0.30–0.325 m ahead of the station | y ±0.15 m, yaw ±12°; type, mass and friction as in P1 |

    ros2 launch hl_bringup p2.launch.py seed:=7

`config/p4_warehouse.yaml` gives the walking robot the same scenes with three changes. Its boxes weigh 0.5 to 1.0 kg instead of 0.5 to 2.0 kg, because one wrist holds the whole box. With the box, it keeps 0.7 m to the stations instead of 0.5 m. It looks for the box from 0.4 m and checks it in the truck from 0.25 m, because its camera walks 6 cm lower.

Three launch arguments make the hall harder. None of them changes the box, the slot or the deck height of a seed:

| Argument | Effect |
|---|---|
| `lighting:=varied` (default for P2) | the seed draws the brightness of the hall and of the sun, and the direction of the sunlight |
| `obstacles:=1` or `2` | boxes stand in the way that are not on the robot's map |
| `fault:=NAME` | one thing breaks during the delivery |

## Faults, stops and pauses repeat exactly

`hl_gazebo/faults.py` lists the faults, when they strike and how the mission must end. The seed picks the step and the moment. `scripts/fault_injector.py` watches the mission, breaks one thing and logs `FAULT_INJECTED`. After a stop it also plays the operator, who resets the E-stop and resumes the mission.

| Fault | What breaks | The mission must end |
|---|---|---|
| `detector_dropout`, `detector_lost` | the camera detector, for 35 s or for good | delivered; `NO_OBJECT` |
| `path_blocked_briefly`, `path_blocked` | a wall closes the hall, for 25 s or for good | delivered; `NAV` |
| `retreat_blocked` | a pallet stands behind the robot at the table, for good | `APPROACH`, the robot stands still |
| `box_dropped_at_table`, `box_dropped` | the box leaves the hands | delivered; `DROP` |
| `lidar_dropout` | the LiDAR cloud, for 10 s | delivered |
| `odometry_lost` | the odometry, for 10 s while the robot moves | delivered, after a reset and a resume |
| `estop` | the operator presses the E-stop for 5 s, at any step | delivered, after a reset and a resume |
| `pause` | the operator pauses for 5 s, at any step | delivered |

    ros2 launch hl_bringup p2.launch.py seed:=3 fault:=box_dropped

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

P3 spawns `models/p3_pelvis_support.sdf` after the robot. Its `DetachableJoint` holds the pelvis
while the policy ramps, then `/hl/p3/release_support` removes the support. The pilot world has no
camera or LiDAR system, so headless control trials do not need GPU rendering.

Gazebo reports each attachment change once. If no report arrives within 1 s, `grasp_assist.py` detaches and attaches again to force a new one.

## Tests

- `test/test_world.py` checks the P0 world's physics and systems, `gz sdf -k`, and that every bridge entry is well formed and points the right way.
- `test/test_attachment.py` checks that a lost attachment report is requested again.
- `test/test_warehouse.py` checks 1000 seeds against the measured reach, the free space along the walks, the obstacles, the light, and the rendered world.
- `test/test_faults.py` checks that every fault names real steps and codes, and that a seed repeats its fault.
- `test/test_scenario.py` checks that a seed always gives the same files, that 1000 seeds stay in range, that the box, table and shelf clear the body and each other, that marker ids are unique, and that `gz sdf -k` accepts rendered worlds.

See [architecture.md §6.1](../../docs/architecture.md#61-every-box-and-slot-lies-inside-the-measured-reach-of-the-robot) and the [roadmap](../../docs/roadmap.md).
