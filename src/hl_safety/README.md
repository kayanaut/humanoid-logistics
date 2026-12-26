# hl_safety

Safety supervisor (tier T2): E-stop lock, reset rules and heartbeat watchdogs. Fall detection is planned for P4 (hazard H8); the velocity gate in `hl_navigation` limits speed.

**Status:** E-stop and watchdogs implemented and verified in the simulator. An E-stop during a lift freezes the arms within 0.07 s of simulation time, and the arms then drift at most 0.003 rad over 2 s.

## The supervisor latches a stop and freezes the arms

- `/hl/safety/set_estop` (`hl_msgs/srv/SetEStop`, `engaged: true`) latches the stop lock on `/hl/safety/estop` (`std_msgs/Bool`, transient local).
- On a stop, the supervisor hands the upper body to the freeze controllers in one STRICT switch. It retries the switch on every 0.5 s tick until `list_controllers` confirms it.
- The base needs no switch: `hl_planar_base_controller` reads the same lock and brakes by itself.
- `/hl/safety/reset` (`engaged: false`) clears the lock only when joint states are fresh, the arms are frozen and the base stands still (below 0.01 m/s). The supervisor keeps checking the controllers while the stop is latched, so a pending check cannot block the reset. The reset moves nothing: a paused mission waits for `/hl/mission/resume`. Every change goes to `/hl/events`.

## Four losses stop the robot, and two are only reported

Each limit is 1.5 s of wall time.

| Lost | Reaction | Reason |
|---|---|---|
| `/joint_states` | stop | the hardware loop stalled |
| a safe controller set: an owner of the legs (frozen, or the walking policy), one owner of the arms, the base controller | stop | a joint has no owner |
| `/odom` | stop | the robot does not know where it is |
| `/hl/mission/status` during a mission | stop | nobody supervises the running skills |
| `/hl/perception/alive`, the camera detector | event `PERCEPTION_LOST` | the mission step fails by itself |
| `/hl/navigation/points`, the LiDAR cloud | event `PERCEPTION_LOST` | the collision monitor of Nav2 already holds the robot |

A heartbeat counts from its first beat. A setup without a base or a camera therefore needs no configuration.

The decisions live in `hl_safety/watchdog.py`, free of ROS; `scripts/safety_supervisor.py` wires them to the topics and services.

## Tests

- `test/test_watchdog.py` drives the watchdog decisions with a fake clock.
- `test/test_supervisor_reset.py` runs the node: it resets a stop with and without a pending controller check, and it silences the mission manager, the camera and the LiDAR.
- `hl_bringup/test/test_estop_during_pick.py` (label `simulator`) triggers an E-stop while the Pick lifts the box. It also stalls `/joint_states` to trigger the watchdog.
- `hl_bringup/test/test_planar_base.py` (label `simulator`) stops the robot while it walks, without and with the box.

**Elsewhere:** `hl_navigation` holds the `cmd_vel` gate with the speed limits while carrying. `hl_gazebo` injects the faults that test the supervisor.

See [architecture.md §8](../../docs/architecture.md#8-safety-architecture), the [hazard log](../../docs/safety/hazard_log.md) and the [roadmap](../../docs/roadmap.md).
