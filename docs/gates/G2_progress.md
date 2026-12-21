# P2 meets its targets on known seeds, and gate G2 is still open

The robot delivered 20 of 20 boxes around unknown obstacles, after a median of 67.5 s. Both numbers are better than gate G2 asks: 80% success and 75 s. The gate is not passed, because it needs 50 trials on unused seeds and a packaged demo.

This page gives the current state of P2 and links every detail report. The [roadmap](../roadmap.md#p2-mvp-b-end-to-end-mission-on-a-kinematic-base-l-914-pw) defines the gate.

## Two of five criteria look safe, and three need work

| G2 criterion | Today | Still needed |
|---|---|---|
| ≥ 80% success in 50 trials | 20 of 20 on seeds 0–19 in the latest run; 76 of 80 over all four runs | 50 trials on seeds 100–149 |
| Box delivered and checked after a median of ≤ 75 s | 67.5 s of simulation time; the slowest took 75.8 s | the same measurement in the 50 trials |
| ≥ 90% of injected faults end as expected | 60 of 60 on the final code, on seeds 0–9 | the same faults on seeds 100–149 |
| Stakeholder demo from one command | not started | Foxglove layout and recorded playback |
| Architecture, decisions and runbooks are current | updated with the full mission | a last review at the gate |

## Every check on the final code has passed so far

| Check on the final code | Result |
|---|---|
| Simulator tests | 15 of 15 |
| P1 regression missions | 8 of 8 |
| Deliveries around two unknown obstacles | 20 of 20 |
| Missions with an injected fault | 60 of 60 as expected |
| Full CI | 867 tests, 0 failures |

State: 2026-12-21. The fault campaign ran again on the final code, because the E-stop and the retry changed after the [earlier campaigns](../performance/p2_recovery.md). The simulator tests and the P1 regression ran on the tree of 2026-12-16; since then only a behaviour-tree file changed.

## Five reports show how P2 got here

| Step | Result | Report |
|---|---|---|
| 1. Make P1 repeatable | 50 of 50 stationary missions; results no longer depend on the laptop's load | [Baseline](../performance/p2_baseline.md) |
| 2. Measure the parking margin | the pick accepts 3 cm too far and 1.5 cm too close | [Parking tolerance](../performance/p2_parking_tolerance.md) |
| 3. Deliver one box | 20 of 20 in an empty hall, on fixed waypoints | [First delivery](../performance/p2_first_delivery.md) |
| 4. Find the way | 20 of 20 around obstacles, with the walk back | [Navigation](../performance/p2_navigation.md) |
| 5. Survive faults | 60 of 60 injected faults ended as expected | [Recovery](../performance/p2_recovery.md) |

## Four gaps remain before the gate

1. **The last 0.5 m have no obstacle check.** The approach and the retreat see the box, but nothing that enters their way ([hazard H22](../safety/hazard_log.md#3-five-hazards-stay-open-and-have-an-owner)).
2. **The simulation runs slower than planned.** The latest deliveries reached a median of 0.69 times real time, below our target of 0.8 ([measurement](../performance/p2_navigation.md#the-simulation-slowed-down-from-run-to-run)).
3. **Nobody has clicked the Foxglove buttons yet.** Pause, resume, E-stop and reset work through a real bridge, but the app itself is untested.
4. **The demo is missing.** The Stakeholder layout and the recorded playback belong to [issue #20](https://github.com/kayanaut/humanoid-logistics/issues/20).

## What these results do not show

The robot glides on a virtual base and does not walk; walking follows in P3. It knows its position exactly, and a simulated attachment holds the box. Seeds 0–19 guided our tuning, so the success rate on new seeds may be lower.
