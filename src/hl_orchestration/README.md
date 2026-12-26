# hl_orchestration

Behaviour-tree nodes and trees (BehaviorTree.CPP v4) and the mission manager.

**Status:** the stationary mission (P1) and the delivery mission with recovery, safe abort and pause (P2) run. Every failure path ends in a defined state under test.

## One action runs the mission

`/hl/mission/execute` (`hl_msgs/action/ExecuteMission`) runs the tree named by the parameter `bt_xml`: the name of a file in `trees/`, or a path. The default `stationary_mission` picks and places on the spot:

1. `DetectObject` reads `/hl/objects`, with up to 3 attempts of 15 s each.
2. `Pick` calls `/hl/manipulation/pick`, with up to 2 attempts.
3. `Place` calls `/hl/manipulation/place` at the scenario slot, with up to 2 attempts.

`deliver_box` carries the box to the truck and returns. Nav2 serves the three walks. The robot looks for the box from `viewing_distance`, checks it in the truck from `checking_distance`, and turns with it at `station_distance`. The launch reads all three from the scene: 0.5 m each for the planar base; 0.4 m, 0.25 m and 0.7 m for the walking robot:

| Step | Node | Goal |
|---|---|---|
| `walk_to_table` | `NavigateToPose` | `viewing_distance` in front of the pick station |
| `detect_object` | `DetectObject` | box pose from a distance |
| `approach_box` | `ApproachObject` | pelvis 0.30 m from the measured box |
| `detect_parked` | `DetectObject` | box pose for the pick |
| `pick` | `Pick` | box in both hands |
| `leave_table` | `Retreat` | `station_distance` back, with room to turn |
| `walk_to_truck` | `NavigateToPose` | `station_distance` in front of the place station |
| `approach_slot` | `ApproachObject` | pelvis 0.33 m from the slot |
| `locate_slot` | `LocateSlot` | the slot that the next `Place` uses |
| `place` | `Place` | box in its slot |
| `leave_truck` | `Retreat` | `checking_distance` back, where the camera sees the slot |
| `lower_arms` | `SetPosture` | arms at home and waist straight, so the camera faces the box |
| `relocate_slot` | `LocateSlot` | the slot again, as the robot believes it after the walk |
| `check_delivery` | `IsPlaced` | a new detection within 5 cm of the slot |
| `clear_truck` | `Retreat` | on to `station_distance`, where Nav2 can plan again; nothing if both are equal |
| `walk_to_start` | `NavigateToPose` | back at the start |

The launch sets `slot_source: lidar` for AMCL. The approach then follows the slot that `station_fit.py` measures on the truck, and `LocateSlot` takes that pose. With `map`, the default, the slot is the one of the scenario.

A robot that already holds the box after a failed pick skips the approach and only picks again.

The stations, the slot and the box come from the scenario record. The node names are the steps in `/hl/mission/status`, and the progress counts them.

The manager waits for the latched scenario record before the tree starts. A Pick or Place counts only when its result verifies `is_holding` or `is_placed`.

## A failed step is tried again, at most twice

The control node `Recover` (`src/recover.hpp`) wraps each group of steps. After a failure it runs its second child, which prepares a new attempt, and then the first child again. The [recovery matrix](../../docs/architecture.md#94-recovery-matrix) lists every failure, its recovery and its limit.

When the attempts end, the tree `SafeAbort` runs. It brings a held box back to its place on the table and lowers the arms. The mission keeps the code and the reason of the original failure.

A mission ends `SUCCEEDED`, `CANCELED` or `FAILED`. A failure carries a `failure_code`, such as `NAV` or `DROP`, and a readable reason. `hl_msgs/action/ExecuteMission.action` lists the codes.

## An operator can pause and resume

```bash
ros2 service call /hl/mission/pause std_srvs/srv/Trigger
ros2 service call /hl/mission/resume std_srvs/srv/Trigger
```

A pause cancels the running skill, and the robot stops. The resume starts the same step again. A Pick that already holds the box continues with the lift.

An E-stop pauses the mission in the same way. The operator first clears the stop lock with `/hl/safety/reset`, which moves nothing, and then calls `/hl/mission/resume`. While the lock holds, the manager refuses a resume and new missions, but it accepts a cancel. A skill often fails on the same E-stop, so a failure counts only after 0.3 s without a stop. The E-stop therefore never uses up a retry.

A resumed step starts again, with one exception: a resumed retreat walks only the rest of its way. Otherwise the robot would stand too far away to see the box.

The manager publishes `/hl/mission/status` and `/hl/events`, and keeps the last 50 events for late subscribers. Deadlines and `duration_s` use simulation time, so a mission first waits up to 15 s for `/clock`. Ctrl-C also ends a running mission, before the ROS context closes.

A skill server has 5 s of real time to answer a goal; after that, the manager sends the goal again. It gives up after 30 s.

## Groot2 shows the running tree

With `groot_enabled` (launch argument `groot2:=true`), a `Groot2Publisher` serves the tree on `groot_port` (default 1667) while a mission runs. Connect Groot2 to `127.0.0.1:1667`.

## Tests

`test/test_recover.cpp` checks `Recover` alone. The two Python files run the real binary against the scripted skills in `test/mission_mocks.py`, without Gazebo. `test/test_mission_manager.py` covers the stationary mission in nine cases:

- success;
- a retried pick;
- two failed picks;
- an unverified hold;
- an unverified placement;
- an aborted server;
- cancel;
- an E-stop during the pick, then a cancel;
- a missing detection.

One case reads the tree over the Groot2 protocol.

`test/test_deliver_box.py` covers the delivery in 29 cases: the order and the goals of all steps, every row of the recovery matrix with its limit, the safe abort, pause and resume, and the E-stop.

See [architecture.md §9](../../docs/architecture.md#9-mission-orchestration) and the [roadmap](../../docs/roadmap.md).
