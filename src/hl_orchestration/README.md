# hl_orchestration

Behaviour-tree nodes and trees (BehaviorTree.CPP v4) and the mission manager.

**Status:** P1 stationary mission manager and tree implemented; G1 campaign in progress.

`/hl/mission/execute` runs the tree in `trees/stationary_mission.xml`: detect the box, pick it, and place it in the scenario slot. Detection, pick and place have bounded retries. The manager waits for and validates the latched scenario record before the tree starts, reports phase feedback and terminal events, honours the E-stop lock, and checks the action results' `is_holding` and `is_placed` flags. Groot2 monitoring is available on the configured port.

**Later:** P2: full tree and recovery matrix.

See [architecture.md §11](../../docs/architecture.md#11-ros-2-package-layout) and the [roadmap](../../docs/roadmap.md).
