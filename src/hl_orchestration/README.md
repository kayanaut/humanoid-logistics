# hl_orchestration

Behaviour-tree nodes and trees (BehaviorTree.CPP v4) and the mission manager.

**Status:** P1 stationary mission implemented. It passed gate G1 with 48 of 50 missions, and every failure path ends in a defined state under test.

## One action runs the stationary mission

`/hl/mission/execute` (`hl_msgs/action/ExecuteMission`) runs `trees/stationary_mission.xml`:

1. `DetectObject` reads `/hl/objects`, with up to 3 attempts of 15 s each.
2. `Pick` calls `/hl/manipulation/pick`, with up to 2 attempts.
3. `Place` calls `/hl/manipulation/place` at the scenario slot, with up to 2 attempts.

The manager waits for the latched scenario record before the tree starts. A Pick or Place counts only when its result verifies `is_holding` or `is_placed`.

Every mission ends in one of three states:

- `SUCCEEDED`;
- `FAILED`, with a reason;
- `CANCELED`.

The manager publishes `/hl/mission/status` and `/hl/events`. An E-stop halts the tree, cancels the running skill and ends the mission `FAILED`; new goals are rejected while the lock holds.

## Groot2 shows the running tree

With `groot_enabled` (launch argument `groot2:=true`), a `Groot2Publisher` serves the tree on `groot_port` (default 1667) while a mission runs. Connect Groot2 to `127.0.0.1:1667`.

## Tests

`test/test_mission_manager.py` runs the real binary against scripted mocks, without Gazebo, in 51 s. Nine cases cover these paths:

- success;
- a retried pick;
- two failed picks;
- an unverified hold;
- an unverified placement;
- an aborted server;
- cancel;
- an E-stop during the pick;
- a missing detection.

One case reads the tree over the Groot2 protocol.

**Later:** P2: full tree and recovery matrix.

See [architecture.md §9](../../docs/architecture.md#9-mission-orchestration) and the [roadmap](../../docs/roadmap.md).
