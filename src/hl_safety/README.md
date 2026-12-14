# hl_safety

Safety supervisor (tier T2): E-stop lock, watchdogs, fall detection, speed limits.

**Status:** P1 E-stop and watchdogs implemented and verified in the simulator. An E-stop during a lift freezes the arms within 0.07 s of simulation time, and the arms then drift at most 0.003 rad over 2 s.

## The supervisor latches a stop and freezes the arms

- `/hl/safety/set_estop` (`hl_msgs/srv/SetEStop`, `engaged: true`) latches the stop lock on `/hl/safety/estop` (`std_msgs/Bool`, transient local).
- On a stop, the supervisor hands the upper body to the freeze controllers in one STRICT switch. It retries the switch on every 0.5 s tick until `list_controllers` confirms it.
- Two watchdogs engage the same stop: `/joint_states` older than 1.5 s, and an unsafe controller set (legs not frozen, or no upper-body owner).
- `/hl/safety/reset` (`engaged: false`) clears the lock only when joint states are fresh and the arms are frozen. Every change goes to `/hl/events`.

The decisions live in `hl_safety/watchdog.py`, free of ROS; `scripts/safety_supervisor.py` wires them to the topics and services.

## Tests

- `test/test_watchdog.py` drives the watchdog decisions with a fake clock.
- `hl_bringup/test/test_estop_during_pick.py` (label `simulator`) triggers an E-stop while the Pick lifts the box. It also stalls `/joint_states` to trigger the watchdog.

**Later:** P2 (WP2.6) adds heartbeats, odometry checks, speed limits and the `cmd_vel` gate.

See [architecture.md §8](../../docs/architecture.md#8-safety-architecture), the [hazard log](../../docs/safety/hazard_log.md) and the [roadmap](../../docs/roadmap.md).
