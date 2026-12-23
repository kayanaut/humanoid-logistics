# One command replays a recorded delivery in Foxglove

`scripts/demo.sh` records one delivery on the simulated moving base and opens it in Foxglove with the Stakeholder layout. The replay needs no GPU, because Foxglove plays an MCAP file. We chose this format on 2026-12-14 (question Q7).

## 1. Run the demo

```bash
scripts/demo.sh            # records seed 3 (about 3 minutes), then opens Foxglove
scripts/demo.sh 7          # records seed 7 instead
scripts/demo.sh data/demo/seed_3/.../recording.mcap    # replays an existing recording
```

The recording lands in `data/demo/seed_<N>/`, which git ignores. A delivery of 90 s of simulated time takes about 100 MB. Install Foxglove first ([development environment, §4](dev_environment.md)).

Foxglove opens the recording. Import the layout once: **Layouts**, then **Import from file**, then `src/hl_monitoring/layouts/stakeholder_v1.json`. Press play, and set the speed to 4× for a short demo.

## 2. The Stakeholder layout answers four questions

| Panel | Question it answers | Source |
|---|---|---|
| 3D view | Where is the robot, and what does it avoid? | robot model, `/map`, `/plan`, LiDAR cloud without the robot |
| Camera image | What does the robot see? | `/head_camera/color/image_raw` |
| Mission progress and steps | Which step runs, and how far is the mission? | `/hl/mission/status` |
| Mission KPIs and events | How many boxes arrived, how fast, and what failed? | `/diagnostics` (status "Mission KPIs"), `/hl/events` |

The KPI table shows the locomotion mode (planar base L1), the grasp mode, the number of delivered boxes, the median and the 90th percentile of the mission time, the last mission and the failure codes. `kpi_logger.py` publishes it once per second, so a recording holds the table at every moment.

## 3. The layout has no buttons on purpose

The Engineering layouts hold E-stop, reset, pause and resume buttons. They call services of a live simulation, so a replay cannot use them. The Stakeholder layout therefore shows results only. To operate a live simulation, use the Mission layout `mission_v1.json`.

## 4. Check the layout after a change

`test_monitoring.py` checks that every topic of the layout lies in `config/record_demo.yaml`, and that the KPI table lists the missions as expected. Foxglove itself runs only on a desktop, so open the recording once after each layout change.
