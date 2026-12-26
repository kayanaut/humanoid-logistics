# hl_description

The robot model of the Unitree G1 29-DoF (rev 1.0, passive rubber hands): one xacro that serves RViz, `robot_state_publisher` and Gazebo. It adds simplified collisions, rotor armature, the head sensors and the PD HAL to the unmodified Unitree URDF.

**Status:** implemented: `pinned`, `planar` and `floating` variants, used by the pinned, planar-base and walking modes.

## The model is generated from a vendored, unmodified Unitree URDF

`third_party/unitree_g1/` holds the Unitree URDF and the 35 meshes it uses, copied unchanged from `unitree_ros` with the BSD-3-Clause license and a SHA-256 manifest (`SOURCE.md`). `scripts/build_body_xacro.py` derives `urdf/g1_body.xacro` from it deterministically:

- Mesh collisions become one box each, the smaller of the PCA-oriented and the axis-aligned bounding box. DART handles boxes much faster than meshes.
- Each rubber hand gets a palm-pad box, because the source hands have no collision for the P1 squeeze grasp.
- Each joint's rotor armature (`config/joint_actuators.yaml`) is added to its child link as a rotor disk, because SDF has no armature element.

`build_body_xacro.py --check` and `test_description.py` fail when the generated file is out of date. `scripts/fetch_g1_assets.py --verify` checks the vendored files against the manifest.

## Arguments of `urdf/g1.urdf.xacro`

| Argument | Default | Meaning |
|---|---|---|
| `variant` | `pinned` | `pinned`, `planar` or `floating` |
| `world_attachment` | `false` | attach the pelvis to the Gazebo world: by a weld (`pinned`) or by virtual joints (`planar`). Only the spawned copy sets it, since `hl_state_estimation` owns the TF chain to the pelvis |
| `pelvis_height` | empty | weld height [m]; empty uses `config/postures.yaml`, which puts the feet 5 mm above the floor |
| `base_pose` | `0 0 0` | x, y [m] and yaw [rad]: where the pinned robot stands and the planar robot starts |
| `armature` | `true` | add the rotor armature to the link inertias |
| `sim` | `true` | add the Gazebo sensors, `ros2_control` and `gz_ros2_control` |
| `camera`, `lidar` | `true` | head RGB-D camera on `d435_link`, MID-360 LiDAR on `mid360_link` |
| `camera_rate`, `lidar_rate`, `imu_rate` | 15, 10, 500 Hz | sensor rates, fixed by the P0 performance baseline |
| `posture` | `stand` | spawn posture from `config/postures.yaml`; `carry` and `carry_close` hold a box |
| `payload_mass` | 0 kg | a box in both hands, half on each wrist; placed for the two carry postures |
| `payload_hands` | `both` | `right` puts the whole box on the right wrist, as the grasp assist does |
| `controllers_file`, `controllers_overrides` | empty | `controller_manager` parameter files; the second one overrides the first |

## Three virtual joints carry the planar robot

In the `planar` variant, `base_x_joint`, `base_y_joint` and `base_yaw_joint` connect the world to the pelvis at standing height. The feet hang 5 mm above the floor, so nothing walks or slips. The HAL drives these joints with the same PD law as the motors.

`config/planar_base.yaml` sets their gains, force limits and masses. A 40 N push at the hands moves the base by 0.4 mm.

## Configuration files

- `config/joint_actuators.yaml`: per joint, the default PD gains kp and kd (from the WBC-AGILE training actuator), the rotor armature and the motor class. Effort and velocity limits stay in the URDF.
- `config/postures.yaml`: named postures; `stand` uses the leg angles of the WBC-AGILE default pose, so a policy can take over without a jump.

## Sensors

| Sensor | Gazebo type | Frame | Settings |
|---|---|---|---|
| `head_camera` | `rgbd_camera` | `camera_color_optical_frame` | 640 × 480, 69° horizontal field of view, depth 0.2–10 m |
| `mid360` | `gpu_lidar` | `mid360_link` | 360 × 32 rays, −7° to 52° vertical, 0.1–40 m |
| `imu_in_pelvis` | `imu` | `imu_in_pelvis` | read by the HAL, published as `/imu/data` |

## Viewing the model

```bash
ros2 launch hl_description display.launch.py          # RViz with joint sliders
ros2 launch hl_description display.launch.py gui:=false
```

## Tests

`test/test_description.py` checks:

- the variants and their arguments;
- 29 revolute joints with limits, in the order of `joint_actuators.yaml`;
- the chain of the virtual joints, and the damping of the whole robot on them;
- a total mass of 33.3 ± 0.5 kg, valid inertias and the added armature;
- primitive-only collisions and the 5 mm foot clearance;
- a clean `gz sdf` conversion;
- the joint-space inertia and gravity torques against Pinocchio, in three configurations.

See [architecture.md §6.2](../../docs/architecture.md#62-robot-description-hl_description) and the [roadmap](../../docs/roadmap.md).
