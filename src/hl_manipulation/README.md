# hl_manipulation

Two-handed box handling for the G1, pinned or on the planar base. The package provides MoveIt-backed Pick, Place and SetPosture actions, assisted and physics grasp modes, collision-scene management, and ground-truth verification of holding and placement.

The [Gate 1 report](../../docs/gates/G1_report.md) links the matched trials and acceptance evidence.

## The palms squeeze a box from its two side faces

`kinematics.py` builds a 15-joint model from the robot URDF with pinocchio: waist yaw and the two 7-joint arms, with the legs locked in a posture. Each hand gets a palm frame on its palm-pad surface: z points into the box, x along the fingers.

| Function | What it returns |
|---|---|
| `UpperBodyKinematics.palms(q)` | both palm poses in the pelvis frame |
| `UpperBodyKinematics.ik(targets, q0, use_waist=False)` | joint positions that reach the palm targets (damped least squares, joint limits with a 0.02 rad margin; the roll about the palm normal stays free) |
| `palm_targets(box_pose, size, standoff, squeeze, lift, heading)` | palm targets on the two box faces beside the torso; `heading` is the torso yaw, so the same call serves the table and the shelf |

Physics mode places each target 60 mm above the box centre. Assisted mode targets 35 mm above centre and 25 mm forward. The inward pad angle keeps the wrist clear.

The assisted approach uses a deterministic elbow-out IK seed. MoveIt still starts from the measured joint state. During lift and carry, the solver preserves both palm orientations relative to the measured box. With `carry_x_m` above 0, an assisted pick then pulls the box back to that distance ahead of the pelvis; walking mode uses 0.24 m.

Assisted motion scales velocity and acceleration to 55% of the configured limits. Both the PD controller and gravity compensation read [the same gains](../hl_description/config/p1_gains.yaml). The HAL enforces the actuator limits.

## Each skill has its own module

`scripts/manipulation_server.py` offers `/hl/manipulation/pick`, `/hl/manipulation/place` and `/hl/manipulation/set_posture`, and holds the shared robot state. The work happens in these modules:

| Module | Content |
|---|---|
| `pick.py`, `place.py` | the stages of each skill |
| `grasp_planner.py` | IK and clearance for every stage, before the arms move |
| `motion.py` | controller swap, MoveIt moves, set-points under load |
| `moveit_executor.py` | one planned and executed move; repeats the first one while `move_group` still looks for its controller |
| `scene.py` | furniture and box in the MoveIt planning scene |
| `verification.py` | holding and placement checks against fresh poses |
| `assist.py` | attaching and releasing the box in assisted mode |
| `geometry.py`, `waiting.py`, `deadline.py` | transforms, waits and deadlines |

The skills plan in the pelvis frame. They read the pose of the pelvis from TF at the start of each goal, so the robot may stand anywhere on the map.

**Known defect with AMCL.** After the grasp, Pick takes the box pose from the simulator and the pelvis pose from TF. An error of the localization then looks like a shifted box, and the last pick move can fail ([evidence](../../docs/performance/p4_delivery.md)).

Deadlines use simulated time (`deadline.py`), with a wall-clock limit ten times as long for a simulation that stands still. The trajectory controller alone decides whether a move has settled. Pick checks a 20 mm lift for 2 s of simulated time. Place checks fresh poses for 250 ms after retreat. The limits are 30 mm of position error, 5° of yaw error and 10° of tilt.

**The IK search ends after seconds, not minutes.** The first guess gets 400 iterations, and each of up to 500 random restarts gets 60. Good solutions converge within 42 iterations, so the limits lose none of them ([study](../../docs/performance/p2_recovery.md)).

**A failed skill leaves the box in a known state.**

- A failed Pick opens the hands while the box still stands on the table. It keeps a box that it already lifted, and the next Pick continues there.
- A failed Place lifts the box off the deck again, so that the robot can step back.
- After an E-stop or a cancel, nothing moves. A cancel reaches MoveIt after 0.1 s, or after 0.5 s during an E-stop, because an earlier one can hide the end of the move ([cause](../../docs/errors_challenges_along_the_way.md#p2-an-e-stop-during-a-pick-could-leave-moveit-waiting-forever)).

Both results carry a `failure_code`. `PLAN` means that no arm moved, because no plan exists for this parking position.

Both arms follow rigid-grasp targets. Assisted mode anchors the box to the right wrist only, which keeps Gazebo's kinematic topology a tree. Physics mode uses palm and box contacts without an attachment.

## Physics mode uses the contact settings frozen by issue #9

`contact.py` holds the physics-grasp defaults that the skill server declares. The palms squeeze 0.01 m into the box with the waist fixed, and the server plans every pick stage before it moves. A free roll about the palm normal is the fallback when no fixed-roll plan keeps 5 mm self-clearance.

A parameter YAML passed through the launch argument `manipulation_params` overrides these defaults for experiments. The [contact tuning note](../../docs/performance/p1_contact_tuning.md) gives the sweep and the 50-trial rate.

## The collision checks use the URDF primitives and the rendered world

`collision.py` turns every box collision of a static model in a world SDF into an obstacle, and measures robot-to-obstacle and robot-to-robot distances with coal. The robot's collision shapes are primitives, so no meshes are needed.

## Tests

- `test/test_deadline.py`: deadlines under a slow, a stalled and a late clock.
- `test/test_moveit_executor.py`: the first move waits for the controller, and a move that started is never repeated.
- `test/test_ik_planner.py`: the limits of the IK search, and the clearance of its solutions.
- `test/test_kinematics.py`: palm frames, IK on its own forward kinematics, squeeze geometry for both headings, and reach over every corner of the P1 box ranges and every shelf slot.
- `test/test_cell_clearance.py`: over 50 seeds, the spawn posture keeps the arms 5 cm or more from cell, box and body, and the pick and place poses keep the arms off the table and the shelf.
- `test/test_contact_parameters.py`: the server takes its physics defaults from `contact.py`, the box friction stays at or below the palm friction, and the frozen squeeze plans 20 seeds with 5 mm self-clearance.
- `test/test_pilz_squeeze.py`: on a CPU-only `move_group`, Pilz LIN moves each wrist 5 cm along the palm normal and stays within 1 mm of the line.

See [architecture.md §11](../../docs/architecture.md#11-ros-2-package-layout) and the [roadmap](../../docs/roadmap.md).
