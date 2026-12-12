# hl_msgs

Project interfaces (/hl/*): actions, messages and services.

**Status:** P1 mission and skill interfaces implemented.

The package defines Pick, Place and SetPosture actions; the ExecuteMission action; MissionStatus and MissionEvent messages; and the SetEStop service. These interfaces carry explicit skill outcomes (`is_holding`, `is_placed`), grasp mode, object source and failure reasons.


See [architecture.md §11](../../docs/architecture.md#11-ros-2-package-layout) and the [roadmap](../../docs/roadmap.md).
