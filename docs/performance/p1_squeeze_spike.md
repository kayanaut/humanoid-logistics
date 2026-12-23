# The initial P1 contact study measured no physics-only successes

This study used an earlier elbow attachment. The [Gate 1 campaign](../gates/G1_report.md) subsequently validated a right-wrist attachment and different palm targets.

**Status:** measured 2026-12-11 against base revision `c08a571`, with the P1 worktree changes in this checkout. This is a repeatable baseline, not a passing grasp design.

## Result

Twenty seeded physics-only attempts produced **0/20 successes**. Twenty assisted attempts produced **1/20 successes**. The success test requires at least 8 cm of lift, less than 2 cm of slip relative to the palms during the 3 s hold, and no more than 15° of tilt.

| Mode | Successes | Main failures |
|---|---:|---|
| Physics | 0/20 (0%) | 9 no-lifts; 9 tilted lifts; 2 partial lifts with tilt |
| Assisted | 1/20 (5%) | 12 tilted; 4 dropped with tilt; 2 slipped with tilt; 1 partial lift with tilt |

The one assisted success (seed 1) lifted 8.79 cm, slipped 2.6 mm and tilted 14.4°. Most assisted runs lifted the box but exceeded the tilt limit. The current one-link elbow attachment therefore does not reliably carry the box through the lift.

Raw per-attempt measurements, including seed, box mass, friction, contact settings, effort, lift, slip and tilt, are in [p1_squeeze_spike.csv](p1_squeeze_spike.csv). Physics-only trials used `squeeze=0.00 m`, `force=40 N` per palm and `contact_offset=-0.06 m`. Assisted trials used the same settings, with the box attached to `right_elbow_link` at contact. Both modes sampled seeds 0–19. The assist is detached after put-down.

The recorded assisted lift from seed 1 is shown below. This is one passing attempt, not a representative success-rate demo.

![Seed 1 assisted lift, with the box held between both palms](p1_assisted_seed1.gif)

## Decision: the assisted grasp carries G1, and physics-only is reported as a limit

Physics-only lifts succeeded in 0 of 20 attempts, far below the 50% threshold of the issue's decision rule. The project therefore built G1 on the assisted grasp and reports the physics-only rate as a limit.

The spike's elbow attachment also failed, with 1 success in 20 attempts, so the skill server changed the assist design.

- It anchors the box to `right_wrist_yaw_link` once the palms touch it.
- It plans the lift with the box as an attached object.
- It sends gravity and load set-points to stiff P1 arm gains.

With that design, 48 of 50 assisted Gate 1 missions succeeded ([Gate 1 report](../gates/G1_report.md)). The spike's wrist pilot, which tilted 109.9°, ran without these changes.

Contact tuning (issue #9) later re-measured physics-only grasps with the G1 skill server. With a 0.01 m squeeze, 46 of 50 boxes held for 2 s, but half tilted more than 10° ([contact tuning](p1_contact_tuning.md)).

The rubber-hand link name disappears when the URDF is converted to SDF, because the fixed joint is merged. So the detachable joint attaches to the wrist link, not to the hand.

## Reproduce

Run the campaigns in the project container:

```bash
scripts/dev.sh run "ros2 run hl_experiments squeeze_spike.py campaign --mode physics --seeds 0-19 --csv build/squeeze_physics.csv --log-dir build/squeeze_physics_logs"
scripts/dev.sh run "ros2 run hl_experiments squeeze_spike.py campaign --mode assisted --seeds 0-19 --csv build/squeeze_assisted.csv --log-dir build/squeeze_assisted_logs"
```

The checked-in CSV uses the elbow attachment consistently. A failed exploratory wrist-link batch is excluded. Simulation logs and GIFs stay under `build/` and are not part of this raw-data file.
