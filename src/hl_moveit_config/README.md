# hl_moveit_config

MoveIt 2 configuration: left_arm, right_arm, both_arms groups and named postures.

**Status:** P1 MoveIt configuration implemented for `left_arm`, `right_arm` and `both_arms`.

The SRDF includes `home`, `pre_grasp`, `carry` and `pre_place` named states, a cell-specific collision matrix, and the map-to-pelvis virtual joint. OMPL handles free-space motion; Pilz provides Cartesian squeeze motions. `moveit_controllers.yaml` routes execution through the upper-body trajectory controller.


See [architecture.md §11](../../docs/architecture.md#11-ros-2-package-layout) and the [roadmap](../../docs/roadmap.md).
