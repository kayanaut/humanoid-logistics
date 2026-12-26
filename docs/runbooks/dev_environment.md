# Runbook: development environment

Everything runs in one pinned container; the host needs only Docker, the NVIDIA container toolkit and an X11 session. `scripts/dev.sh` wraps every step, from building the image to the simulator tests.

The host needs:

- Linux with an X11 session, Docker, and an NVIDIA GPU with the NVIDIA container toolkit. The simulator needs the GPU; a Foxglove replay does not.
- 16 GB of RAM, as on the reference laptop.
- About 10 GB of free disk for the image and the build, plus 0.1–0.5 GB per recording.
- Internet access during the build, which downloads the walking policy and checks its SHA-256.

The container shares the host's network and display, but keeps ROS 2 and Gazebo traffic on the loopback interface. The host's own ROS installations therefore cannot interfere, and nothing reaches the network.

## 1. Four commands take a fresh checkout to a running simulation

```bash
scripts/dev.sh image        # build the dev image (about 6 GB)
scripts/dev.sh build        # colcon build inside the container
scripts/dev.sh sim          # headless simulation with the Foxglove bridge
scripts/dev.sh shell        # a second terminal in the same container
```

`scripts/dev.sh sim` runs `ros2 launch hl_bringup sim.launch.py headless:=true`, and extra arguments pass through, for example `scripts/dev.sh sim camera:=false`. For the Gazebo window, run `scripts/dev.sh sim headless:=false`; the last value of an argument wins. VS Code users can also reopen the folder in the dev container (`.devcontainer/`).

The pinned robot holds its pose and does not move by itself. To watch it move, run `scripts/dev.sh run "ros2 run hl_experiments arm_demo.py --cycles 0"` in a second terminal, before or after the simulation: the arms reach, spread and wave until Ctrl-C. Closing the Gazebo window stops the simulation and the demo; a segmentation fault that Gazebo's GUI may print on exit does no harm.

Each phase has its own launch file. Start it, then send the mission from a second terminal:

```bash
scripts/dev.sh run "ros2 launch hl_bringup p1.launch.py seed:=49 headless:=true"    # P1: pick and place
scripts/dev.sh run "ros2 launch hl_bringup p2.launch.py"                            # P2: delivery on the moving base
scripts/dev.sh run "ros2 launch hl_bringup p3.launch.py navigation:=true lidar:=true localization:=amcl station_mission:=true"  # P3: walk
scripts/dev.sh run "ros2 action send_goal /hl/mission/execute hl_msgs/action/ExecuteMission '{mission_id: demo}'"
```

For a walking delivery (P4), use `scripts/demo.sh p4` ([demo runbook](demo.md)).

## 2. Two test commands split fast checks from simulator runs

| Command                                | What runs                                                                     | Time                      |
| -------------------------------------- | ----------------------------------------------------------------------------- | ------------------------- |
| `scripts/dev.sh test`                | unit tests and linters of all packages, as in CI                              | under 1 min after a build |
| `scripts/dev.sh sim-test hl_bringup` | the six simulator tests: PD step response, joint ownership, MCAP round trip, E-stop during a pick, MoveIt execution, and limits and stops of the moving base | about 20 min              |
| `scripts/dev.sh ci`                  | the CI job on a clean copy of the working tree, in the `ci` image           | about 8 min               |

Simulator tests write their evidence to `build/hl_bringup/evidence/`. Each test runs in its own ROS domain (61–66) and Gazebo partition, so a simulation left open in another terminal does not disturb it.

## 3. A trial is recorded with one argument and replayed in Foxglove

```bash
scripts/dev.sh sim record:=true record_label:=my_trial
```

The recording lands in `data/bags/<UTC time>_<label>/` as one MCAP file, at about 20 MB per simulated second with camera and LiDAR on. Open the file directly in the Foxglove app to replay it with the full layout. `data/` is excluded from git.

To watch a delivery, start the warehouse in one terminal and send the mission from a second one:

```bash
scripts/dev.sh run "ros2 launch hl_bringup p2.launch.py seed:=3 object_source:=fiducial record:=true"
scripts/dev.sh run "ros2 action send_goal /hl/mission/execute hl_msgs/action/ExecuteMission '{mission_id: demo, object_source: fiducial}'"
```

## 4. Foxglove shows the live simulation

1. Install the app once from the `.deb` package; the snap is deprecated, and it gets no WebGL on the reference laptop (i7-13700H, RTX 4050, 16 GB). Download [the package](https://get.foxglove.dev/desktop/latest/foxglove-studio-latest-linux-amd64.deb), then run `sudo apt install ./foxglove-studio-latest-linux-amd64.deb`. The app asks you to sign in with a free Foxglove account.
2. Start the simulation: `scripts/dev.sh sim`. For moving arms, also run the arm demo (§1).
3. Start the app with `foxglove-studio`, choose **Open connection**, then **Foxglove WebSocket**, and enter `ws://127.0.0.1:8765`.
4. In the layout menu at the top right, choose **Import from file** and select `src/hl_monitoring/layouts/engineering_v0.json`.
5. Check that the 3D panel shows the robot and the point cloud, and that both image panels show the table and the box.

If the robot's legs stick out from the hips, the app is loading meshes Y-up. Import the layout again, or set **Scene → Mesh up axis** in the 3D panel settings to **Z-up**.

`ros2 run hl_monitoring check_foxglove_bridge.py` checks the same data without the app, from a second terminal.

## 5. Isolation settings keep the container off the network

| Setting                           | Value         | Where                                       | Why                                                        |
| --------------------------------- | ------------- | ------------------------------------------- | ---------------------------------------------------------- |
| `ROS_DOMAIN_ID`                 | 42            | `docker/compose.yaml`, image              | The host runs native ROS 2 Jazzy and Kilted installations. |
| `ROS_AUTOMATIC_DISCOVERY_RANGE` | `LOCALHOST` | image                                       | DDS discovery stays on this machine.                       |
| `GZ_IP`                         | `127.0.0.1` | image                                       | gz-transport discovery uses loopback; see section 6.       |
| Foxglove bridge address           | `127.0.0.1` | `hl_monitoring/launch/foxglove.launch.py` | The bridge accepts local clients only.                     |

## 6. Known problems have known fixes

| Symptom                                                  | Cause                                                                                                     | Fix                                                                                          |
| -------------------------------------------------------- | --------------------------------------------------------------------------------------------------------- | -------------------------------------------------------------------------------------------- |
| The spawn waits forever; `gz service -l` lists nothing | gz-transport multicasts on the default route's interface, which is a VPN here                             | `GZ_IP=127.0.0.1`, already set in the image; set it in any other shell that runs `gz`    |
| A Gazebo server keeps running after Ctrl-C               | Older launch files start Gazebo through `ros_gz_sim`'s shell wrapper, which does not forward the signal | `hl_bringup` starts `gz sim` directly. To clean up: `pkill -f '[g]z sim'`              |
| The build runs out of memory                             | Compiling against Gazebo and `ros2_control` takes about 1 GB per job                                    | `colcon_defaults.yaml` builds 2 packages in parallel with `MAKEFLAGS=-j4`. Each container stops at 5 GB (`HL_MEMORY_LIMIT`) |
| Foxglove shows no robot meshes                           | The bridge's default asset allowlist rejects the upper-case `.STL` extension                            | `foxglove.launch.py` extends the allowlist                                                 |
| `ros2 topic hz` reports about 8 Hz for the camera      | The Python subscriber cannot keep up with 640 × 480 images                                               | Count with `perf_baseline.py`, or check the rate in the MCAP file, which shows 15 Hz       |
| The Gazebo window does not open                          | The container cannot reach the X server                                                                   | Run `xhost +si:localuser:$USER` on the host; check that `XAUTHORITY` is set              |
| Launch error "malformed launch argument"                 | A launch argument was given as `name=value`                                                             | Use `name:=value`                                                                          |

## 7. The reference laptop runs one walking simulation at a time near real time

The reference laptop has an i7-13700H, an RTX 4050 and 16 GB of RAM. The Gate 3 walking trials ran at a median real-time factor of 0.984, with a minimum of 0.920, on CPU rendering ([Gate 3 report](../gates/G3_report.md)). A walking trial took about 2 min of wall time.

Run one simulator job at a time, and never a build next to it: each container stops at 5 GB of RAM, and two heavy jobs can freeze the host. The P0 baseline, with camera and LiDAR on the pinned robot, used about 2.4 CPU cores and 1.2 GB of RAM ([performance baseline](../performance/p0_baseline.md)).
