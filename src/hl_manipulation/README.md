# hl_manipulation

Two-handed box handling for the pinned G1, implemented for the seeded P1 cell. The package provides MoveIt-backed Pick, Place and SetPosture actions, assisted and physics grasp modes, collision-scene management, and ground-truth verification of holding and placement.

The [G1 report](../../docs/gates/G1_report.md) links the matched trials and acceptance evidence.

## The palms squeeze a box from its two side faces

`kinematics.py` builds a 15-joint model from the robot URDF with pinocchio: waist yaw and the two 7-joint arms, with the legs locked in a posture. Each hand gets a palm frame on its palm-pad surface: z points into the box, x along the fingers.

| Function | What it returns |
|---|---|
| `UpperBodyKinematics.palms(q)` | both palm poses in the pelvis frame |
| `UpperBodyKinematics.ik(targets, q0, use_waist=False)` | joint positions that reach the palm targets (damped least squares, joint limits with a 0.02 rad margin; the roll about the palm normal stays free) |
| `palm_targets(box_pose, size, standoff, squeeze, lift, heading)` | palm targets on the two box faces beside the torso; `heading` is the torso yaw, so the same call serves the table and the shelf |

Physics mode places each target 60 mm above the box centre. Assisted mode targets 35 mm above centre and 25 mm forward. The inward pad angle keeps the wrist clear.

The assisted approach uses a deterministic elbow-out IK seed. MoveIt still starts from the measured joint state. During lift and carry, the solver preserves both palm orientations relative to the measured box.

Assisted motion scales velocity and acceleration to 55% of the configured limits. Both the PD controller and gravity compensation read [the same gains](../hl_description/config/p1_gains.yaml). The HAL enforces the actuator limits.

`scripts/manipulation_server.py` exposes `/hl/manipulation/pick`, `/hl/manipulation/place` and `/hl/manipulation/set_posture`. Pick checks a 20 mm lift for 2 s of simulated time. Place checks fresh poses for 250 ms after retreat. The limits are 30 mm of position error, 5° of yaw error and 10° of tilt.

Both arms follow rigid-grasp targets. Assisted mode anchors the box to the right wrist only, which keeps Gazebo's kinematic topology a tree. Physics mode uses palm and box contacts without an attachment.

## The collision checks use the URDF primitives and the rendered world

`collision.py` turns every box collision of a static model in a world SDF into an obstacle, and measures robot-to-obstacle and robot-to-robot distances with coal. The robot's collision shapes are primitives, so no meshes are needed.

## Tests

- `test/test_kinematics.py`: palm frames, IK on its own forward kinematics, squeeze geometry for both headings, and reach over every corner of the P1 box ranges and every shelf slot.
- `test/test_cell_clearance.py`: over 50 seeds, the spawn posture keeps the arms 5 cm or more from cell, box and body, and the pick and place poses keep the arms off the table and the shelf.

See [architecture.md §11](../../docs/architecture.md#11-ros-2-package-layout) and the [roadmap](../../docs/roadmap.md).
