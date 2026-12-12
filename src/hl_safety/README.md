# hl_safety

Safety supervisor (tier T2): E-stop lock, watchdogs, fall detection, speed limits.

**Status:** P1 E-stop and controller/joint-state watchdog implemented.

`/hl/safety/set_estop` latches the stop lock and switches the upper body to freeze controllers. `/hl/safety/reset` clears the lock only after joint states are fresh. A watchdog checks joint-state freshness and confirms the leg freeze and an upper-body controller remain active; faults publish `/hl/safety/estop` and an `/hl/events` record.

**Later:** P2: complete T2.

See [architecture.md §11](../../docs/architecture.md#11-ros-2-package-layout) and the [roadmap](../../docs/roadmap.md).
