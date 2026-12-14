# hl_moveit_config

MoveIt 2 configuration: `left_arm`, `right_arm` and `both_arms` groups and named postures.

**Status:** P1 configuration implemented and tested. OMPL plans free motions and Pilz LIN plans straight motions; both execute through `upper_body_trajectory_controller`.

## The configuration covers groups, postures and a generated collision matrix

- **Groups.** `left_arm` and `right_arm` hold the seven joints of each arm; `both_arms` adds waist yaw.
- **Named states.** `home`, `pre_grasp`, `carry` and `pre_place` are defined per arm.
- **Collision matrix.** `scripts/collision_matrix.py` regenerates it with MoveIt's `collisions_updater` (10 000 trials). It adds six overlapping neighbours by hand, each with its measured overlap, and records a hash of the URDF geometry.
- **Planners.** OMPL handles free motion; Pilz LIN handles straight motion of one arm.
- **Execution.** `moveit_controllers.yaml` routes plans to the upper-body trajectory controller.

Pilz cannot plan two arm tips in one request. The P1 skill server therefore reaches the squeeze poses with IK targets along the face normals and plans them with OMPL.

## Tests

- `test/test_srdf.py`, with pinocchio, checks four things:
  - the groups;
  - that the named states lie within limits and are free of self-collision;
  - that the matrix matches the current URDF;
  - that the check detects a collision (a negative control).
- `hl_manipulation/test/test_pilz_squeeze.py` plans a 5 cm Pilz LIN per arm on the saved model. The hand stays within 0.005 mm of the line.
- `hl_bringup/test/test_moveit_execution.py` (label `simulator`) executes OMPL and Pilz plans in Gazebo with one owner per joint.

Regenerate the matrix after a URDF change:

```bash
scripts/dev.sh run "python3 src/hl_moveit_config/scripts/collision_matrix.py"
```

See [architecture.md §11](../../docs/architecture.md#11-ros-2-package-layout) and the [roadmap](../../docs/roadmap.md).
