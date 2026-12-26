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

The walking policy ignores small commands, so `sim.launch.py` sets `walking:=true` in dynamic mode. The approach then commands 0.2 m/s or nothing, and ends each walk before the goal. A miss gets a new run-up, within 90 s.

The retreat walks straight back and stops 2 cm early. The [approach report](../../docs/performance/p4_approach.md) gives the trial results and limits.

## An obstacle in the zone stops the robot

The zone covers the body of the robot, 0.52 m to each side and 0.40 m behind it, and it grows by the distance that the robot still has to walk (`hl_locomotion_skills/clearance.py`). The server reads the LiDAR cloud without the robot and its box (`/hl/navigation/points`). It drops every point that lies on the furniture of `/map`. Four or more points of anything else stop the robot.

- **The robot waits 3 s of simulation time.** It goes on when the zone clears. After 3 s, the skill fails and the mission recovers or ends with `APPROACH`.
- **A blind robot stands still.** A cloud older than 1 s, or a missing map, counts as an obstacle.
- **The check follows the navigation launch.** `sim.launch.py` sets `clearance_check` only with `navigation:=true`, because the cloud comes from that launch.

## The approach follows the measured box

With an `object_id`, the approach updates its target with every detection on `/hl/objects`. It fails when the box stays out of sight for 2 s. Without an `object_id`, it parks at the given pose, as it does in front of the truck.

The result reports the remaining distance, side and heading errors. In the first deliveries the robot parked within 5 mm, and the pick accepts 30 mm too far or 15 mm too close ([parking tolerance](../../docs/performance/p2_parking_tolerance.md)).

## Tests

`test/test_motion_laws.py` drives the velocity laws in `hl_locomotion_skills/motion_laws.py` without ROS. `test/test_clearance.py` covers the zone and the map filter. `test/test_locomotion_server.py` runs the server against a simulated base: a late map transform, a lost box, an E-stop, a cancel, a refused second goal, an obstacle that appears and leaves, one that stays, furniture that the map does not know, a lost LiDAR and a missing map.

See [architecture.md §9](../../docs/architecture.md#9-mission-orchestration) and the [roadmap](../../docs/roadmap.md).
