# P1 passes Gate 1 with 48 successful missions across 50 seeds

Advance to P2 with assisted grasp, fiducial perception and both sensors enabled. The pinned robot completed 48 of 50 seeded missions, or 96%. Two failed in controller execution above the shelf.

The campaign took 861.0 s of run time, including three shutdown retries. Four workers cut elapsed time by 58.1% on the matched four-seed comparison. The estimated saving across 50 seeds is 54.2%, using the four-seed serial rate.

## All five gate criteria have recorded evidence

| Criterion | Measured result | Evidence |
|---|---|---|
| At least 45 successful missions in 50 seeds | 48 successes and 2 failures. The 95% Wilson interval spans 86.5% to 98.9%. | [Per-seed results](evidence/p1/verified.csv) |
| Report the physics-only grasp rate | The earlier contact study measured 0 successes in 20 attempts. After the gate, contact tuning held 46 of 50 boxes for 2 s (92%), above the nonblocking 70% target; 25 stayed within 10° of tilt. | [Physics-only measurements](../performance/p1_squeeze_spike.csv), [contact tuning](../performance/p1_contact_tuning.md) |
| Median errors at most 20 mm and 5° | The median of each seed's fiducial medians was 4.56 mm and 0.120°. | [KPI summary](evidence/p1/verified.json) |
| Defined outcomes and zero unhandled exceptions | The two mission failures ended in `FAILED`. The accepted runs had no uncaught exceptions, process deaths or safety stops. | [Original attempts](evidence/p1/acceptance.csv) and [shutdown retries](evidence/p1/retry.csv) |
| Automatic KPI report | The campaign collected one audited outcome per seed, with separate records for the three repeated attempts. | [Summary and recording hashes](evidence/p1/verified.csv) |

The independent audit read mission events, terminal states, grasp transitions, safety states, perception errors and box poses from MCAP. It verified all 50 outcomes. The largest final position error among successful missions was 6.38 mm, with yaw below 0.80° and tilt below 0.001°.

## Three shutdown failures required separate repeats

The first 50 attempts produced 45 clean successes, 2 controller timeouts and 3 successful missions followed by forced Gazebo shutdowns. Each affected recorder had already closed. Seeds 8, 14 and 18 repeated under the same snapshot with unchanged mission and safety outcomes.

The first run took 797.501 s and the repeat batch took 63.488 s. Together they yielded 209.1 verified trials per hour. This measure excludes offline analysis and time between batches.

The recorder reported 131 transport losses across seeds 5, 21, 22 and 31. The largest gap between ground-truth samples during a mission was 185 ms. The audit restarted the hold timer after gaps exceeding 100 ms and verified the required 2 s for every successful lift.

## Both controller timeouts followed feasible plans

MoveIt planned both attempts on seeds 38 and 43. The trajectory controller could not settle within the execution deadline on the short move above the slot. Neither failure triggered a safety stop.

In each attempt's final 100 ms, at least one tracked joint still exceeded the 0.05 rad/s settling tolerance at every recorded sample. A heavier 1.949 kg box on seed 48 passed. Mass alone does not explain the failures.

CPU-only replays of each saved request returned three valid plans with at least 32.4 mm clearance. The [seed 38 request](evidence/p1/cases/execution_timeout.json) and [seed 43 request](evidence/p1/cases/execution_timeout_43.json) include the start state, box transform, scene and allowed collisions.

Both seeds passed separate two-worker diagnostics at 25% and 55% scaling for this move. The diagnostic did not isolate a speed benefit. Keep 55% for the accepted configuration and investigate tracking under load.

**Update, 2026-12-16:** MoveIt canceled both moves, not the trajectory controller. Its limit sat inside the normal settling time of the loaded wrist, so chance decided the outcome. P2 turned this limit off. The gate result above stays as measured, and the fixed tree completed [50 of 50 missions](../performance/p2_baseline.md). [Cause and fix](../errors_challenges_along_the_way.md#p2-moveit-canceled-shelf-moves-that-the-controller-would-have-accepted)

## The report covers stationary assisted handling

The robot used a right-wrist attachment and coordinated both hands. The headless simulation rendered the RGB-D camera and GPU LiDAR. Each trial checked nonempty RGB, depth and point-cloud messages.

The lean recordings retain perception outputs and ground truth. They omit raw sensor streams. A separate ground-truth physics diagnostic on seed 0 stopped at 3 mm squeeze clearance against a 5 mm requirement. Contact tuning later removed this stop with a 0.01 m squeeze.

A separate native Gazebo stop experiment did not resolve shutdown hangs. Two of four trials still required forced stops, and one other trial timed out during attachment. The runner retains its original signal handling for Gazebo.

Use the [frozen settings](evidence/p1/snapshot.json) and [campaign procedure](../performance/p1_campaign_speedup.md) to reproduce the measurements. The original source archive, logs and action outputs remain under `build/p1_work/g1a/` on the measurement host. The CSV paths are relative to the repository root.

The CSV and JSON files are in git, and they carry a SHA-256 hash of every recording. The 53 MCAP recordings of the campaign and its repeats are public in the [tuning recordings dataset](https://huggingface.co/datasets/kayanaut/humanoid-logistics-tuning-recordings). Rerunning the procedure regenerates them with the same seeds, but not with the same bytes.

The [verified KPI report](evidence/p1/verified.json) includes the retry history and the independent recording audit. Check each downloaded recording against its SHA-256 digest in the [verified CSV](evidence/p1/verified.csv). Slurm allocation, rendering and queue-inclusive throughput remain unverified.
