# hl_gazebo

The Gazebo world and the bridge between Gazebo and ROS 2. P0 provides a placeholder cell with a table, a box and a shelf, so the camera and the LiDAR have something to see.

**Status:** P0, implemented: `worlds/cell.sdf` and `config/bridge.yaml`. **Later:** P1: the full cell with truck-shelf mock-up and box models (WP1.1).

## The world steps DART at 1 ms in real time

| Setting | Value |
|---|---|
| Physics | DART, 1 ms step, real-time factor target 1.0 (1000 steps per second) |
| Systems | Physics, Sensors (ogre2), Imu, SceneBroadcaster, UserCommands |
| Objects | ground plane; static table at x = 0.75 m with its top at 0.70 m; a 1.5 kg box (0.30 × 0.20 × 0.20 m) on the table; a static shelf at (0.3, −1.3) m |

Shadows are off, which saves GPU time without affecting the sensors' geometry.

## The bridge carries the clock and the sensor streams, one way

`config/bridge.yaml` maps Gazebo topics to ROS 2 topics, all from Gazebo to ROS:

| Gazebo topic | ROS 2 topic | Type |
|---|---|---|
| `/clock` | `/clock` | `rosgraph_msgs/Clock` |
| `/head_camera/image` | `/head_camera/color/image_raw` | `sensor_msgs/Image` |
| `/head_camera/depth_image` | `/head_camera/depth/image_raw` | `sensor_msgs/Image` |
| `/head_camera/camera_info` | `/head_camera/color/camera_info`, `/head_camera/depth/camera_info` | `sensor_msgs/CameraInfo` |
| `/lidar/points` | `/lidar/points` | `sensor_msgs/PointCloud2` |

The joint states and the IMU do not pass the bridge: `ros2_control` publishes them (`hl_control`).

## Tests

`test/test_world.py` checks the physics settings and systems, that `gz sdf -k` accepts the world, and that every bridge entry is well formed.

See [architecture.md §6.1](../../docs/architecture.md#61-world-hl_gazebo) and the [roadmap](../../docs/roadmap.md).
