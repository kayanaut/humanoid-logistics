# hl_msgs

Project interfaces (/hl/*): actions, messages and services.

**Status:** mission and skill interfaces for P1 and P2 implemented; P3 added none.

The package defines Pick, Place and SetPosture actions; the ExecuteMission action; MissionStatus and MissionEvent messages; and the SetEStop service. P2 adds the ApproachObject and Retreat actions. The CheckObject service exists since P1, but no node uses it yet.

These interfaces carry explicit skill outcomes (`is_holding`, `is_placed`), grasp mode, object source and failure reasons. `ExecuteMission`, `Pick` and `Place` also return a `failure_code`, so programs need not read the text.

See [architecture.md §11](../../docs/architecture.md#11-ros-2-package-layout) and the [roadmap](../../docs/roadmap.md).
