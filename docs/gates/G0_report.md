# Gate 0 report: the G1 is controllable in Gazebo

**Gate 0 passed on 2026-12-07.** Every criterion is met with evidence that a reader can re-run; GitHub CI confirmed criterion 4a on the P0 commit. The visual check in the Foxglove app passed on 2026-12-07, after a layout fix for turned meshes.

| #  | Gate 0 criterion (roadmap §P0)                                                                                                       | Result                                                   | Evidence                                                                                                                                              |
| -- | --------------------------------------------------------------------------------------------------------------------------------- | -------------------------------------------------------- | ----------------------------------------------------------------------------------------------------------------------------------------------------- |
| 1  | The 29-DoF G1 stands pinned in Gazebo, and all 29 joints follow step commands through the PD plugin with the expected PD response | **Met**                                            | [Step-response report](evidence/step_response/report.md): 29 of 29 joints pass                                                                         |
| 2a | `controller_manager` runs at ≥ 500 Hz                                                                                          | **Met**                                            | HAL `read()` rate 500 Hz in every 500 Hz run, 1000 Hz in the 1 kHz runs ([baseline](../performance/p0_baseline.md))                                  |
| 2b | Real-time factor ≥ 0.8 with the camera and LiDAR on                                                                              | **Met**                                            | 0.99 headless; 0.97 with Foxglove and recording; 0.96 with the Gazebo GUI ([baseline](../performance/p0_baseline.md))                                  |
| 3a | Foxglove shows the robot model, TF, camera and point cloud                                                                        | **Met**                                            | [Bridge check](evidence/foxglove/check.json) and [app view](evidence/foxglove/app_view.png): the layout shows model, TF, both images and point cloud |
| 3b | An MCAP recording is made and replayed                                                                                            | **Met**                                            | [Round trip](evidence/mcap_roundtrip/summary.json): 6,607 messages recorded and all read back; all 12 continuous and latched topics received on replay |
| 4a | CI is green                                                                                                                       | **Met** on GitHub and locally | [CI summary](evidence/ci/summary.md): 275 tests, 0 failures; [GitHub run 47931032593](https://github.com/kayanaut/humanoid-logistics/actions/runs/47931032593) passed on 2026-12-07 |
| 4b | The dependency register is reviewed                                                                                               | **Met**                                            | [Dependency register](../dependency_register.md): reviewed 2026-12-07, licenses verified from their texts                                              |

**Question.** P0 had to retire the largest integration risk: does the G1 run in Gazebo under a motor-like PD loop, with its sensors? **Answer.** Yes: the robot holds its pose, and every joint responds as the physics predicts. The full sensor load runs in real time on the reference laptop.

## 1. Criterion 1: every joint responds as a second-order system predicts

The step test switches all 29 joints to a test controller in one STRICT switch and steps each joint in turn. It predicts each response from the URDF: the joint-space inertia M_jj, the default gains and the gravity sag at the hold pose. A joint passes when its final value, rise time, overshoot, settling time and peak torque match the prediction.

- **Final error** stayed below 2 mrad on every joint.
- **Rise time** matched the prediction within 20 % on every joint.
- **Overshoot** never exceeded the prediction by more than 1 percentage point. Joints in coupled chains, such as hip yaw, knee and elbow, overshot much less, because the neighbouring PD-held joints add damping.
- **Peak torque** stayed below the limit; the largest share was 20.1 of 35 N·m (57 %) at the waist pitch.

The test ran with the pelvis welded at 0.95 m, so that stepped ankles cannot touch the floor. The robot otherwise stands at 0.7892 m with its feet 5 mm above the floor. Per-joint traces are in [evidence/step_response/](evidence/step_response/).

## 2. Criterion 2: the control loops keep their rates at full sensor load

`/hl/hal/stats` counts the HAL calls per simulated second: `write()` ran at 1000 Hz and `read()` at the `controller_manager` rate in every configuration. With the camera at 15 Hz and the LiDAR at 10 Hz, the real-time factor was 0.99, and its slowest second 0.97.

Only the Gazebo GUI caused stalls, with a slowest second of 0.49. Experiments therefore run headless and are watched in Foxglove ([baseline §3.4](../performance/p0_baseline.md)).

## 3. Criterion 3: Foxglove receives everything it needs, and trials record and replay

`check_foxglove_bridge.py` connected to the bridge of a running simulation like the Foxglove app does. It found all 8 required channels with the right schemas: robot description, TF, static TF, joint states, both images, point cloud and diagnostics. Each delivered messages, and the pelvis mesh downloaded through `package://` (1,060,884 bytes).

**The visual check passed on 2026-12-07, after a layout fix.** Foxglove 3.7.0 with `hl_monitoring/layouts/engineering_v0.json` shows the upright robot with its moving arms, TF, the point cloud, both images, the plots and the diagnostics ([app view](evidence/foxglove/app_view.png)). The robot matches RViz and the TF frames.

The first check had drawn every mesh 90° off its link, with the legs sticking out from the hips. Foxglove loads STL meshes Y-up unless the scene sets `meshUpAxis` to `z_up`, the ROS convention. The layout now sets it, and a unit test guards it ([errors and challenges](../errors_challenges_along_the_way.md)).

The [runbook](../runbooks/dev_environment.md#4-foxglove-shows-the-live-simulation) installs the `.deb` package, because the deprecated snap gets no WebGL on the reference laptop.

`test_mcap_roundtrip.py` recorded 10.6 s of simulation with camera and LiDAR into one MCAP file of 187 MiB. Reading it back returned every one of the 6,607 messages. Replaying it into a separate ROS domain delivered all 12 topics that publish continuously or are latched.

At least 95 % of each topic's messages arrived on replay, since the replay probe subscribes best effort. The probe skips the two event-driven topics, `/rosout` and `/controller_manager/activity`; the bag holds both, and both read back. The bag metadata records the commit (`uncommitted`, because the run predates the first commit), the locomotion mode, the seed and the label.

## 4. Criterion 4: CI and dependency review

`scripts/ci/run_local.sh` ran the CI job on a clean copy of the working tree, with the same image and script as the GitHub workflow. It passed on 2026-12-07: all 16 packages built, and 275 tests ran with 0 errors and 0 failures. The 10 skipped tests are `cppcheck` checks, which `ament_cppcheck` skips for cppcheck 2.13 because of its known performance issues.

The first run that day failed on lint findings in four files and on an invalid world file. The world's shelf reused names between its collision and visual elements. After the fixes, the second run passed, and a third run repeated the result on the final tree.

The GitHub workflow ran the identical script on the P0 commit and passed on 2026-12-07 ([run 47931032593](https://github.com/kayanaut/humanoid-logistics/actions/runs/47931032593)).

The dependency register lists every upstream source and binary package with its version and license. Licenses were read from the license texts: GitHub's label for grove-g1, for example, says "NOASSERTION", while its file is BSD-3-Clause. One candidate, `isri-aist/g1_description`, has no license and is excluded.

The maintainers reviewed the register on 2026-12-07. The review added nine missing rows, among them `git` (GPL-2.0), which runs only as a separate program; every listed version matches `docker/versions.lock`.

## 5. What P0 delivered

| Work package | Output                                                                                                                                     | Location                                                                                      |
| ------------ | ------------------------------------------------------------------------------------------------------------------------------------------ | --------------------------------------------------------------------------------------------- |
| WP0.1        | Pinned Docker image (base, dev, CI), devcontainer, 16-package workspace, CI workflow and local CI script                                   | `docker/`, `.devcontainer/`, `.github/workflows/ci.yml`, `scripts/`                   |
| WP0.2        | Dependency register and package version lock                                                                                               | `docs/dependency_register.md`, `docker/versions.lock`                                     |
| WP0.3        | G1 description: vendored assets, generated body with box collisions, palm pads and armature, sensors, `pinned` and `floating` variants | `src/hl_description/`                                                                       |
| WP0.4        | PD HAL `hl_gz_lowcmd_system` with claim rules, DC-motor envelope, delay, friction and statistics                                         | `src/hl_gz_plugins/`                                                                        |
| WP0.5        | Freeze controller, controller sets with one owner per joint, arm trajectory controller                                                     | `src/hl_control/`                                                                           |
| WP0.6        | Cell world, bridge, static TF, bring-up launch, Foxglove bridge and layout, MCAP recording                                                 | `src/hl_gazebo/`, `src/hl_state_estimation/`, `src/hl_bringup/`, `src/hl_monitoring/` |
| WP0.7        | Performance baseline; sensor rates fixed at 15 Hz (camera) and 10 Hz (LiDAR)                                                               | `docs/performance/p0_baseline.md`, `src/hl_experiments/`                                  |
| WP0.8        | Policy contract for the WBC-AGILE G1 velocity policy                                                                                       | `docs/policy_contract_wbc_agile_g1.md`                                                      |
| Safety       | Hazard log v0: six hazards controlled, six open with owners                                                                                | `docs/safety/hazard_log.md`                                                                 |

## 6. Findings that shape later phases

| Finding                                                                                                                                | Consequence                                                                    | Where it goes                   |
| -------------------------------------------------------------------------------------------------------------------------------------- | ------------------------------------------------------------------------------ | ------------------------------- |
| The WBC-AGILE bundle is the privileged teacher policy; it needs the true pelvis velocity                                               | Gazebo ground truth feeds it in P3; a real robot would need the student policy | P3, WP3.2 and WP3.6; roadmap Q3 |
| The policy was trained with other effort limits (ankles 50 vs 35 N·m), a uniform armature of 0.02 kg·m² and a random 0–20 ms delay | Alignment test matrix                                                          | P3, WP3.3                       |
| Each foot touches the floor through four 5 mm spheres                                                                                  | Unrealistic contact for walking                                                | P3, WP3.3 (hazard H12)          |
| Wrists sag 0.07 rad under gravity at kp = 4 N·m/rad                                                                                   | Review arm gains with a payload                                                | P1, WP1.2 (hazard H11)          |
| Unitree's motor table names other motors for some joints than the armature source does                                                 | Reconcile before tuning the actuator model                                     | P3, WP3.3                       |
| One MCAP trial with camera and LiDAR takes about 20 MB per simulated second                                                            | Define a lighter recording profile for KPI campaigns                           | P1, WP1.5                       |
| `gz-transport` discovery fails behind a VPN                                                                                          | `GZ_IP=127.0.0.1` is set in the image                                        | Runbook                         |
| `ros_gz_sim`'s launch wrapper orphans the Gazebo server on Ctrl-C                                                                    | The bring-up starts `gz sim` directly                                        | Done in P0                      |

`robot_state_publisher` warns that KDL ignores the inertia of the root link `pelvis`. The warning is cosmetic: Gazebo uses the full model, and TF needs no inertia.

## 7. Reproduce the evidence

```bash
scripts/dev.sh image && scripts/dev.sh build
scripts/dev.sh test                       # unit and lint tests, as in CI
scripts/dev.sh sim-test hl_bringup        # criteria 1 and 3b; writes build/hl_bringup/evidence/
scripts/dev.sh ci                         # criterion 4a on a clean copy
scripts/dev.sh run "ros2 run hl_experiments perf_baseline.py --json build/perf/p0_baseline.json"
```

The bridge check of criterion 3a needs a running simulation: start `scripts/dev.sh sim`, then run `scripts/dev.sh run "ros2 run hl_monitoring check_foxglove_bridge.py"` in a second terminal. The evidence in [evidence/](evidence/) was produced on 2026-12-07 from the working tree, before the first commit. These files are in git. The one MCAP recording of criterion 3b is not published; the simulator test records a new one.
