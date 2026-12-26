# Dependency register

Every dependency permits use in our Apache-2.0 project, and we redistribute only one of them: the Unitree G1 description, under its BSD-3-Clause license. One candidate, `isri-aist/g1_description`, has no license and stays excluded.

The maintainers reviewed the register on 2026-12-07 and found it complete after adding nine rows. The Gate 3 review on 2026-12-23 added the localization rows and MuJoCo (section 8). Licenses come from each project's license text, not from a hosting service's label. GitHub labels grove-g1 as "NOASSERTION", for example, while its LICENSE file is BSD-3-Clause.

## 1. We redistribute one upstream asset, with its license text

| Asset | Source and version | License | Location | How we meet the license |
|---|---|---|---|---|
| Unitree G1 29-DoF description: URDF, MJCF and the 35 meshes the URDF uses | [unitreerobotics/unitree_ros](https://github.com/unitreerobotics/unitree_ros), commit `de7f712acbe0b9dde77ca4e1c35183396c2a9b82` | BSD-3-Clause | `src/hl_description/third_party/unitree_g1/` | LICENSE copied unchanged; files unmodified and listed in `MANIFEST.sha256`; `package.xml` declares BSD-3-Clause for the directory |

Our changes to the robot model live in generated files outside `third_party/`. `scripts/fetch_g1_assets.py --verify` and `test_description.py` check the copy against the manifest.

## 2. Six reference projects are read, not copied

| Project | Version read | License, from its text | How we use it | Status |
|---|---|---|---|---|
| [nvidia-isaac/WBC-AGILE](https://github.com/nvidia-isaac/WBC-AGILE) | `862d135a` (v1.4.0); deployed model source `ad4ff6ee` | Apache-2.0; BSD-3-Clause only for `third_party/rsl_rl/patches/` | AGILE training policy, actuator gains and model source | P3 fetches the deployed ONNX model and checks SHA-256 `8995f246…268ef33b` |
| [NVIDIA-ISAAC-ROS/isaac_ros_learned_policies](https://github.com/NVIDIA-ISAAC-ROS/isaac_ros_learned_policies) | `release-5.0` | Apache-2.0 | Shipped `Velocity-G1-History-v0` LEAPP YAML | P3 checks YAML SHA-256 `b2648754…ed0c0c2` and its embedded ONNX SHA-256 |
| [unitreerobotics/unitree_rl_lab](https://github.com/unitreerobotics/unitree_rl_lab) | `4960b847` | Apache-2.0 (file `LICENCE`) | Armature constants and the arm "ready" pose, cited in our configuration | Numbers only, no code |
| [Adyansh04/grove-g1](https://github.com/Adyansh04/grove-g1) | `ce8a0fa3` | BSD-3-Clause | Design reference: an unclaimed joint is unpowered | Own code written, nothing copied |
| [NVIDIA-ISAAC-ROS/isaac_ros_deploy](https://github.com/NVIDIA-ISAAC-ROS/isaac_ros_deploy) | `7633a044` | Apache-2.0 | Pattern for the policy runtime (WP3.2) | Not used before P3 |
| [BehaviorTree/BehaviorTree.ROS2](https://github.com/BehaviorTree/BehaviorTree.ROS2) | `6c6aa078` (branch `humble`) | Apache-2.0 | Planned source dependency for P1; Jazzy has no binary release | Not used in P0 |

## 3. One reference simulator runs outside the image

| Tool | Version | License | How we use it |
|---|---|---|---|
| [MuJoCo](https://github.com/google-deepmind/mujoco) (Python package) | 3.3.5 | Apache-2.0 | `p3_mujoco_reference.py` replays the policy as a reference ([P3 pilot](performance/p3_pilot.md)). The image does not contain it; the script imports it, with the `onnxruntime` Python package, only when it runs |

## 4. One candidate is excluded because it has no license

[isri-aist/g1_description](https://github.com/isri-aist/g1_description) (commit `e4fa30ff`) has no license file, and its `package.xml` declares `TODO`. Without a license, nobody may copy or adapt it, so the project does not use it (roadmap WP0.2).

## 5. The Docker image pins every binary package

The image starts from `ros:jazzy-ros-base@sha256:c7f97b40c5f31c00622bad14535a1fda6cc4d650f3c4c1b21e898cb68e68f75c` (Ubuntu 24.04). `docker/versions.lock` records all 1,695 installed packages with their versions, 423 of them from ROS 2 Jazzy. CI compares the image with this file and reports any drift (`scripts/ci/build_and_test.sh`).

The table lists the packages our code uses directly, grouped by role. Versions are the Debian package versions of the image built on 2026-12-07; licenses are as declared in `package.xml` or in the Debian copyright file.

| Role | Package | Version | License |
|---|---|---|---|
| Simulation | Gazebo Sim (`gz_sim_vendor` 0.0.13) | 8.15.0 | Apache-2.0 |
| Simulation | DART physics (`gz_dartsim_vendor` 0.0.3) | 6.13.2 | BSD-2-Clause |
| Simulation | OGRE-Next rendering (`gz_ogre_next_vendor` 0.0.5) | vendored | MIT |
| Simulation | `sdformat_vendor` | 0.0.14 | Apache-2.0 |
| Simulation | `ros_gz` (bridge, sim) | 1.0.25 | Apache-2.0 |
| Simulation | `gz_transport_vendor`, `gz_msgs_vendor`, `gz_tools_vendor` | 0.0.9, 0.0.8, 0.0.8 | Apache-2.0 |
| Control | `ros2_control`, `controller_manager` | 4.50.0 | Apache-2.0 |
| Control | `ros2_controllers` (JTC, broadcasters, forward command) | 4.43.1 | Apache-2.0 |
| Control | `gz_ros2_control` | 1.2.20 | Apache-2.0 |
| Control | `realtime_tools` | 3.14.1 | BSD-3-Clause |
| Control | `control_msgs` | 5.11.0 | BSD-3-Clause |
| Control | `pluginlib` | 5.4.6 | BSD |
| Control | `generate_parameter_library` | 0.7.7 | BSD-3-Clause |
| ROS 2 core | `rclcpp`, `rclcpp_lifecycle` | 28.1.23 | Apache-2.0 |
| ROS 2 core | `rclpy` | 7.1.13 | Apache-2.0 |
| ROS 2 core | `launch` / `launch_ros` | 3.4.13 / 0.26.13 | Apache-2.0 |
| ROS 2 core | message packages (`common_interfaces`, `builtin_interfaces`), `rosidl_runtime_py` | 5.3.8, 2.0.4, 0.13.3 | Apache-2.0 |
| ROS 2 core | `tf2_ros` | 0.36.23 | BSD |
| ROS 2 core | `yaml_cpp_vendor` (policy YAML, scenario record) | 9.0.1 (yaml-cpp 0.8.0) | Apache-2.0 for the vendor package; MIT for yaml-cpp |
| Description | `xacro` | 2.1.1 | BSD |
| Description | `robot_state_publisher` | 3.3.4 | BSD |
| Description | `joint_state_publisher`, `joint_state_publisher_gui` | 2.4.3 | BSD |
| Description | `pinocchio` (tests only) | 4.1.0 | BSD-2-Clause |
| Description | `rviz2` | 14.1.24 | BSD |
| Observability | `foxglove_bridge` | 3.6.3 | MIT |
| Observability | `rosbag2`, `rosbag2_storage_mcap` | 0.26.11 | Apache-2.0 |
| Observability | `diagnostic_aggregator`, `diagnostic_updater` | 4.2.7 | BSD-3-Clause |
| Observability | `tf2_tools` | 0.36.23 | BSD |
| Manipulation | `moveit` | 2.12.4 | BSD-3-Clause |
| Navigation | `navigation2`: `nav2_map_server`, `nav2_planner` with `nav2_navfn_planner`, `nav2_controller` with `nav2_mppi_controller`, `nav2_costmap_2d`, `nav2_bt_navigator`, `nav2_collision_monitor`, `nav2_lifecycle_manager`, `nav2_msgs` | 1.3.14 | Apache-2.0, with BSD-3-Clause parts in `nav2_map_server`, `nav2_navfn_planner` and `nav2_costmap_2d`; MIT for `nav2_mppi_controller` |
| Localization | `nav2_amcl` (AMCL on the LiDAR scan, walking mode) | 1.3.14 | LGPL-2.1-or-later |
| Localization | `robot_localization` (EKF, walking mode) | 3.8.4 | Apache-2.0 |
| Mission | `behaviortree_cpp` | 4.11.0 | MIT |
| Perception | `cv_bridge`, `vision_msgs` | 4.1.0, 4.1.1 | Apache-2.0, with BSD parts in `cv_bridge` |
| P3 build | `onnxruntime_vendor`, CPU policy runtime | 0.1.1 (ONNX Runtime 1.24.3) | Apache-2.0 for the vendor package; ONNX Runtime itself is MIT |
| Testing | `launch_testing` / `launch_testing_ament_cmake` / `launch_testing_ros` | 3.4.13 / 3.4.13 / 0.26.13 | Apache-2.0 |
| Testing | `ament_cmake_gtest`, `ament_cmake_gmock`, `ament_cmake_pytest` | 2.5.7 | Apache-2.0 |
| Testing | `ament_lint_auto`, `ament_lint_common` | 0.17.5 | Apache-2.0 |
| Python | `python3-numpy` | 1.26.4 | BSD-3-Clause, with Apache-2.0, MIT and zlib parts |
| Python | `python3-opencv` (markers) | 4.6.0 | Apache-2.0 and BSD-3-Clause |
| Python | `python3-matplotlib` (figures of the navigation report) | 3.6.3 | Matplotlib License (PSF-based) |
| Python | `python3-pil` (images of the contact spike) | 10.2.0 | MIT (Expat) |
| Python | `python3-yaml` (PyYAML) | 6.0.1 | MIT |
| Python | `python3-psutil` | 5.9.8 | BSD-3-Clause |
| Python | `python3-websockets` | 10.4 | BSD-3-Clause |
| Python | `python3-lxml` (tests only) | 5.2.1 | BSD-3-Clause |
| Python | `python3-pytest` | 7.4.4 | MIT |
| Tools | `rsync` | 3.2.8 | GPL-3.0 |
| Tools | `git` (`record_trial.py` reads the commit) | 2.43.0 | GPL-2.0 |

## 6. Copyleft code stays outside our build

Four packages carry copyleft terms, and none links into our code. `rsync` (GPL-3.0) and `git` (GPL-2.0) run as separate programs: in `scripts/ci/run_local.sh`, and when `record_trial.py` records the commit. `nav2_amcl` (LGPL-2.1-or-later) runs unmodified as its own node from the binary package. `python3-lxml` ships one GPL-2.0-or-later test script; the library itself is BSD-3-Clause.

The image is a development tool and is not distributed. If that changes, the license texts under `/usr/share/doc` and `/opt/ros/jazzy/share` must travel with it.

## 7. Our own code is Apache-2.0

The root `LICENSE` holds the Apache-2.0 text, and every `package.xml` declares Apache-2.0. `hl_description` also declares BSD-3-Clause for its `third_party/` directory. Every source file carries the project's copyright header, and `ament_copyright` checks it in CI.

## 8. The maintainers reviewed the register on 2026-12-07 and at Gate 3

| Check | Result |
|---|---|
| Licenses read from the license texts | Done, 2026-12-07 |
| Vendored files match their manifest | Checked by `test_description.py` on every CI run |
| Excluded dependencies | `isri-aist/g1_description` |
| Image versions recorded | `docker/versions.lock`, 1,695 packages; updated 2026-12-21 for `onnxruntime_vendor`, 2026-12-25 for six Ubuntu patch versions from CI |
| Every `package.xml` dependency has a row | Done, 2026-12-07: nine rows added for ROS 2 core, `pluginlib`, `tf2_ros`, `control_msgs`, three Gazebo vendor packages and `git` |
| Listed versions match `docker/versions.lock` | Done, 2026-12-07: all rows match |
| Navigation, mission, perception, Pillow, OpenCV and Matplotlib rows | Added or extended 2026-12-16, with versions from `docker/versions.lock` |
| Localization rows and MuJoCo | Added 2026-12-23: `nav2_amcl` and `robot_localization` from `docker/versions.lock`; MuJoCo from the reference run |
| `yaml_cpp_vendor` row | Added 2026-12-23; `hl_control` and `hl_orchestration` use it |
| Automatic check | `scripts/ci/check_docs.py` fails CI when a `package.xml` dependency has no row. Build tools (`ament_*`, `rosidl_*`) and packages covered by a group row are mapped in the script |
| Maintainer review | **Done, 2026-12-07**; Gate 3 additions to be reviewed |

**Keeping the register current.** Add a row before a new dependency enters the code. After an image rebuild, copy `/opt/hl/versions.lock` to `docker/versions.lock` and note new top-level packages here.
