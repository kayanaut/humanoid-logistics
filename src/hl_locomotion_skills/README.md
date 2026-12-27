# hl_locomotion_skills

The skills next to the furniture: step up to a box or a slot, and step back. They publish `/hl/cmd_vel_skill` and read `/odom`, so they do not know whether virtual joints or legs carry the robot.

**Status:** P2: both skills run on the planar base. P4: walking versions of both ran in [walking deliveries](../../docs/performance/p4_delivery.md), with the true pose. Nav2 walks the long ways ([hl_navigation](../hl_navigation/README.md)).

## One server offers two actions

| Action | Type | What it does |
|---|---|---|
| `/hl/approach_object` | `hl_msgs/ApproachObject` | parks at `standoff` from a box or a slot, with a given heading |
| `/hl/retreat` | `hl_msgs/Retreat` | steps straight back by `distance` |

`scripts/locomotion_server.py` runs one skill at a time. It rejects a goal while another skill runs or while the stop lock holds. A cancel, an error or an E-stop always ends in a zero command.

**The skills watch the LiDAR themselves.** They work where Nav2 must not go: 0.30 m from the furniture. They stay slow (0.25 m/s at most); the planar approach ends after 30 s. A zone around the robot must stay free of obstacles, as the next section explains.

## A walking robot stops early instead of creeping

The walking policy ignores small commands, so `sim.launch.py` sets `walking:=true` in dynamic mode. The approach then commands 0.2 m/s or nothing, and ends each walk before the goal. A miss gets a new run-up, within 180 s.

- **A new run-up walks at least 15 cm.** A shorter back-off only leans the pelvis, and the lean swings back.
- **At the truck, a walk aims 3 cm short of the pose instead of 1 cm.** A walk past the pose brings the pelvis to the edge of a low deck.
- **A robot that walks on the spot fails.** After 3 s of walk commands without 5 cm of movement, the skill ends with `stalled`, and the mission recovers.

The retreat walks straight back and stops 2 cm early. The [approach report](../../docs/performance/p4_approach.md) gives the trial results and limits.

## An obstacle in the zone stops the robot

The zone covers the body of the robot, 0.52 m to each side and 0.40 m behind it, and it grows by the distance that the robot still has to walk (`hl_locomotion_skills/clearance.py`). The server reads the LiDAR cloud without the robot and its box (`/hl/navigation/points`). It drops every point that lies on the furniture of `/map`. Four or more points of anything else stop the robot.

**A measured slot also tells where the truck stands.** A pose error shifts the map against the furniture: in our runs, 10–12 cm made the truck look like an obstacle. With a slot from `/hl/stations` of the last 10 s, the server therefore also accepts furniture where that measurement puts it.

**A box tells how high its table is.** The same error made the table top look like an obstacle. During approach and retreat, points within 3 cm of the box underside count as furniture up to 15 cm from the table.

- **The robot waits 3 s of simulation time.** It goes on when the zone clears. After 3 s, the skill fails and the mission recovers or ends with `APPROACH`.
- **A blind robot stands still.** A cloud older than 1 s, or a missing map, counts as an obstacle.
- **The check follows the navigation launch.** `sim.launch.py` sets `clearance_check` only with `navigation:=true`, because the cloud comes from that launch.

## The approach follows the measured box

With an `object_id`, the approach updates its target with every detection on `/hl/objects` or `/hl/stations`. It fails when the object stays out of sight for 2 s. Without an `object_id`, the approach parks at the given pose.

A measured slot also turns the heading, because `station_fit.py` reports how the slot is turned in the map.

The result reports the remaining distance, side and heading errors. In the first deliveries the robot parked within 5 mm, and the pick accepts 30 mm too far or 15 mm too close ([parking tolerance](../../docs/performance/p2_parking_tolerance.md)).

## Tests

`test/test_motion_laws.py` drives the velocity laws in `hl_locomotion_skills/motion_laws.py` without ROS. `test/test_clearance.py` covers the zone, the map filter, the offset of a measured slot and the height of a table. `test/test_locomotion_server.py` runs the server against a simulated base.

Its cases are a late map transform, a lost box, an E-stop, a cancel and a refused second goal. Others add an obstacle that comes and goes, one that stays, and a slot or table beside its mapped place. The last ones cover furniture that the map lacks, a lost LiDAR and a missing map.

See [architecture.md §9](../../docs/architecture.md#9-mission-orchestration) and the [roadmap](../../docs/roadmap.md).
