# Most faults came from lost messages and unclean stops, not from the robot's skills

We met 56 problems on the way to the first deliveries and the gates. Seventeen of them concern messages that came late and programs that did not stop cleanly. Wrong models caused nineteen more, wrong planning limits ten, and our own tools ten.

| Cause | Problems | What we do now |
|---|---:|---|
| [A message came late or never](#ten-faults-a-message-came-late-or-never) | 10 | wait for the data, ask again, or need no answer |
| [The robot or a program did not stop cleanly](#seven-faults-the-robot-or-a-program-did-not-stop-cleanly) | 7 | finish open work, remember the progress, end after a fixed time |
| [A model did not match the robot or the physics](#nineteen-faults-a-model-did-not-match-the-robot-or-the-physics) | 19 | compare the model with its counterpart in a test |
| [A planner worked with the wrong limits](#ten-faults-a-planner-worked-with-the-wrong-limits) | 10 | take each limit from a measurement |
| [The tools misled us](#ten-surprises-came-from-the-tools-not-from-the-robot) | 10 | check the tool before the robot |

Each entry gives the symptom, the cause and the fix. Within a group, the entries follow the order in which we found them.

**Seven problems are still open.** Gazebo sometimes ignores the stop signal, and Fast DDS sometimes blocks while a node deletes itself. Both happen after the mission has ended, and launch or a timer then ends the program by force.

The other five change what the robot does. Three are the [costmap that keeps an obstacle](#p2-a-pallet-that-had-left-stayed-in-the-costmap-behind-the-robot), the [approach that loops](#p4-the-walking-approach-backed-off-by-leaning-41-times) and the [box that catches on the deck](#p4-the-carried-box-caught-on-the-truck-deck). Two are the [torso in the planned truck](#p4-the-planning-scene-put-the-torso-inside-the-truck) and the [box that slips out](#p4-the-box-slipped-out-of-the-hands-while-the-robot-walked).

## Ten faults: a message came late or never

ROS 2 does not promise that a message or an answer arrives during a busy start. Each program below trusted one that did not. The fixes wait for the data, ask again, or need no answer at all.

### P1: fiducial missions lost the scenario or estimated a quarter-turn yaw

- **Symptom.** Some missions reported an unavailable slot pose; an early fiducial estimate was about 90° off in yaw, and other images were dropped because their timestamps were slightly ahead of bridged TF.
- **Cause.** The mission manager accepted any parsed YAML node as a ready scenario. The KPI logger used volatile QoS for a transient-local scenario record. Gazebo's top-face marker texture is quarter-turned relative to OpenCV's marker frame. The camera images and bridged TF also have small timestamp skew in this stationary cell.
- **Fix.** The manager validates the map and four-element slot pose when it receives the record; scenario consumers request transient-local QoS. The top marker transform includes the measured −90° texture correction, and the stationary P1 source uses the latest camera transform. A complete assisted fiducial smoke measured 4.5 mm median position error and 0.15° median yaw error.

### P1 closeout: an empty Pick goal sometimes found no ground-truth box pose

- **Symptom.** In parallel physics runs, one pick in eight ended with "ground truth unavailable for an empty Pick goal".
- **Cause.** The skill server waited for the scenario and the joint states, but not for the first box pose from Gazebo. Under load, the goal arrived first.
- **Fix.** `manipulation_server.py` now also waits for the box pose before it plans. The later sweeps showed no repeat.

### P2: move_group timed its first move with a clock that read zero

- **Symptom.** Gate 1 seed 4 lost its first move after 1.7 s of simulation time, although MoveIt's limit was 3.5 s. The automatic retry succeeded.
- **Cause.** A node's ROS clock reads zero until its first `/clock` message, which can arrive seconds late under load. MoveIt noted zero as the start time, so the first real clock value made the move look about 11 s old. Holding `/clock` back from `move_group` for 1 s into the move reproduced the timeout.
- **Fix.** Turning MoveIt's limit off, as above, also removes this fault. A longer limit did not: with a 5 s margin, the same test still timed out. The mission manager had the same zero clock for 2.4 s in one mission, so it now waits for `/clock` before it starts.

### P2: the box was attached, but the skill never learned it

- **Symptom.** Two trials ended with "timed out waiting for assisted wrist attachment": seed 18 in a P1 shutdown experiment and seed 4 on 2026-12-16.
- **Cause.** Gazebo's DetachableJoint reports each change once, and it sent this report before the subscriber was connected. The recording shows the box rising from 0.850 m to 0.947 m with the arm. The retry therefore moved a box that the skill believed was free.
- **Fix.** `grasp_assist.py` waits 1 s for the report, then requests a detach and a new attach, which forces two new reports. If the skill still gets no confirmation, it frees the box before it fails. `test_attachment.py` covers the lost report.

### P2: recordings sometimes missed messages that are sent only once

- **Symptom.** One recording of a successful mission, seed 11, held no `MISSION_STARTED` event, so the audit verified 49 of 50. Later, one `test_mcap_roundtrip.py` run recorded no `/robot_description`.
- **Cause.** The recorder may subscribe before it has found the publisher. It then asks for new messages only, and anything sent before the connection is lost. `/hl/events` did not keep earlier messages at all.
- **Fix.** `record_qos.yaml` makes the recorder request earlier messages on every topic that sends once, in both profiles. Both publishers of `/hl/events` keep their last 50 messages. `test_monitoring.py` checks that each profile covers these topics.

### P2: one delivery started to walk before the robot knew where it stood

- **Symptom.** Seed 3 of the first 20 deliveries ended before its first step with "the robot is not localised". The other 19 succeeded.
- **Cause.** The mission began before the locomotion server had received the static transform `map → odom`. The skill read the missing transform as a lost robot.
- **Fix.** Every walking skill now waits up to 10 s for the transform and then fails with the same reason. `test_locomotion_server.py` sends the transform late and covers both outcomes.

### P2: Nav2 sometimes never started, and crashed when it stopped

- **Symptom.** In one of about eleven starts, Nav2 waited for its first server forever. At shutdown it hung or ended with a segmentation fault.
- **Cause.** As separate processes, the lifecycle manager sometimes missed the first answer of a server. At shutdown there were three causes: heartbeats between servers that were already gone, a controller that stopped after the collision monitor it publishes to, and plugin libraries that unloaded before their objects.
- **Fix.** All servers share one process without heartbeats, the collision monitor loads first, and three libraries stay loaded. `behavior_server` is gone, because it crashed too and the robot should not turn or reverse blindly. Twelve of twelve stops were clean.

### P2: the campaign called correct missions wrong, because the failure code came last

- **Symptom.** The robot ended all five missions without a detector correctly, with the code `NO_OBJECT`. The fault campaign counted none of them as expected.
- **Cause.** The mission manager publishes the final status first and the failure code just after it. The KPI logger had already written the row, so the code stayed empty.
- **Fix.** The logger now adds a late code to the finished row. `test_monitoring.py` sends the two messages in both orders, and all five repeated missions counted as expected.

### P2: one lost answer kept a mission from ever starting

- **Symptom.** In the first run of 20 deliveries with Nav2, seed 0 stood still for 300 s. The log said "Failed to send goal response (timeout)". This was the only such case in 333 launches.
- **Cause.** ROS 2 could not deliver the answer to the mission goal, so it dropped the goal. The mission manager had already marked a mission as running, and would have refused every later goal too.
- **Fix.** The mission manager now marks a mission as running only when it starts. The skill clients send a goal again after 5 s without an answer, and the campaign runner after 20 s. `test_deliver_box.py` and `test_p1_report.py` keep a server silent on purpose. We also forced the lost answer on the real mission manager, and it accepted the next goal.

### P2: Nav2 never started, because Launch waited for a lost answer

- **Symptom.** In a run of 20 deliveries, seed 1 never started a mission. The log said that the process of Nav2 "failed to send response" to a request to load a server.
- **Cause.** Launch asked a standard container to load each Nav2 server, one after the other. During the busy start, ROS 2 dropped one answer, and Launch then waited forever. The single process from the [earlier fix](#p2-nav2-sometimes-never-started-and-crashed-when-it-stopped) did not help here.
- **Fix.** `nav2_servers` is our own container and loads its servers itself, so no answer can get lost. Nav2 was ready within 3 s in six of six starts without the simulator, and all six stops were clean.

## Seven faults: the robot or a program did not stop cleanly

A stop can arrive at any moment, also between a request and its answer. The fixes let each owner finish its open work first, remember the progress, and end by force after a fixed time.

### P1: campaign shutdown interrupted every ROS node twice

- **Symptom.** Missions completed, but shutdown left Python executor traces and the recorder exited with an error.
- **Cause.** The campaign runner signalled the launch process group. `ros2 launch` then forwarded another SIGINT to each managed process while its cleanup handler was running.
- **Fix.** Campaign runners now signal only the `ros2 launch` parent and let it stop its children. The perception node also suppresses the known executor wake-up race after ROS shutdown; other runtime errors remain visible.

### P2: an E-stop pressed at the wrong moment could never be reset

- **Symptom.** On 2026-12-16 `test_estop_during_pick.py` stopped the arms as expected, but the supervisor refused the reset with "controller_manager watchdog has not recovered".
- **Cause.** The supervisor asks `controller_manager` for its state on one tick and reads the answer on the next. A latched stop ended this cycle, so a request in flight stayed pending forever. About half of all stops fell into this window; the three P1 evidence runs missed it. Version 1.0.0 has this fault: it stops safely, but needs a restart to continue.
- **Fix.** `safety_supervisor.py` now finishes the pending request while the stop is latched. `test_supervisor_reset.py` presses the stop with and without a pending request; it failed before the fix.

### P2: the E-stop reason was lost when a skill stopped first

- **Symptom.** After an E-stop during a walk with the box, the mission ended with "Goal handle is not known to this client" instead of "E-stop engaged".
- **Cause.** The walking skill reads the same stop lock and had already ended its goal. The mission manager then canceled a goal that no longer existed, and the library answered with an exception.
- **Fix.** The mission manager cancels running goals only and accepts that a goal may end in the same moment. `test_deliver_box.py` lets the skill end before the mission, with four different delays.

### P2: Ctrl-C during a mission crashed the mission manager

- **Symptom.** Stopping the simulation in the middle of a mission ended the mission manager with exit code -6 or -11. No campaign showed it, because each one waits for the mission to end.
- **Cause.** Ctrl-C closed the ROS context first. The running mission then canceled goals and destroyed clients that no longer existed.
- **Fix.** The mission manager now ends the mission before the context closes: it cancels the running skill and sends the result. `test_deliver_box.py` stops it during a walk and checks the exit code.

### P2: an E-stop during a pick could leave MoveIt waiting forever

- **Symptom.** In the first campaign with a pausing E-stop, seed 2 stopped during the pick. After the reset, no arm moved again, and `move_group` crashed at the next goal.
- **Cause.** The stop switches the arm controller off, and the controller reports its aborted move up to 50 ms later. It reports nothing if a cancel arrives in between, and our cancel came after 12 ms. MoveIt then waited for a report that never came.
- **Fix.** `moveit_executor.py` now sends a cancel after 0.1 s, or after 0.5 s while the E-stop holds. `test_moveit_executor.py` checks both delays.

### P2: a resumed retreat walked its full distance again

- **Symptom.** In the same campaign, seed 7 stopped while the robot stepped back from the truck. After the resume, the mission failed with `MISPLACED`, although the box stood in its place.
- **Cause.** The resumed step walked the full 0.5 m a second time. The robot then stood too far away for the camera to see the box. A pause by the operator had the same effect.
- **Fix.** The mission manager remembers how far the robot still has to go and asks only for the rest. `test_20b` in `test_deliver_box.py` pauses a retreat and checks the three distances.

### P2: a Python node ignored the stop signals

- **Symptom.** In three campaigns, one Python node kept running after Ctrl-C and SIGTERM, until Launch killed it. Twice it was the LiDAR filter and once the manipulation server. The missions had already ended, but both deliveries counted as failed.
- **Cause.** In the last case, the log showed where the node hung: Fast DDS, the middleware below ROS 2, never returned from deleting a service. The blocked call also holds the interpreter lock, so Python could no longer react to a signal.
- **Fix.** All ten long-running nodes now start and stop through `hl_common`. A timer of the C library ends the process 3 s after the stop signal, even if Python is blocked. `test_node_main.py` blocks a node on purpose. Why Fast DDS blocks is still open.

## Nineteen faults: a model did not match the robot or the physics

Geometry, joints and gains looked right on their own, but not together. Most of these entries now have a test that compares the two before a simulator starts.

### P1: the stand posture put the hands into the new table

- **Symptom.** A coal distance check of the seeded cell found the hands 6 cm inside the table top for a 0.75 m table.
- **Cause.** In `stand`, the hands rest in front of the hips at 0.70 m, and the P1 table starts 0.15 m in front of the pelvis.
- **Fix.** The P1 cell spawns the robot in a new posture `home`, with the hands raised beside the table (`robot_posture` in `config/p1_cell.yaml`). `test_cell_clearance.py` keeps the arms 5 cm or more from cell, box and body over 50 seeds.

### P1: the checked shelf envelope clears the arms during pick and place

- **Symptom.** The first shelf blocked a wrist approach and pushed an elbow into the deck.
- **Cause.** Its side wall crossed the wrist path, while the initial deck height reduced place reach.
- **Fix.** The table and shelf now meet at x = 0.34 m and share a 0.75 m deck. The shelf stays open at the table-facing edge. Boxes sample x = 0.30–0.325 m, y = ±0.05 m, and yaw = ±12°.

The palms contact 0.06 m above each box centre. The slot centre sits 0.04 m inside the shelf, and the box keeps its pickup yaw. The 20-seed assisted IK and cell-clearance checks pass.

### P1: the arm demo's forward reach swept through the box

- **Symptom.** The P0 demo's reach pose and its return to `stand` crossed the box and the table in the P1 cell.
- **Cause.** The demo assumed the open P0 cell, with the table 0.75 m away.
- **Fix.** The demo now starts and ends at the current pose and drops the forward reach. `test_arm_demo.py` checks every pose and the joint paths between them.

### P1 closeout: a 4 cm physics squeeze pushed the elbows into the torso

- **Symptom.** Seven of eight physics-only picks on seeds 0–3 found no squeeze plan. Self-clearance reached at most 3 mm against the required 5 mm.
- **Cause.** The default squeeze of 0.04 m drove both palms 4 cm into the box. With the waist fixed, the elbows then reached the torso.
- **Fix.** `hl_manipulation/contact.py` freezes a 0.01 m squeeze and a free palm roll as the fallback plan. `test_contact_parameters.py` replays the planner on 20 seeds with 5 mm clearance.

### P1 closeout: palm friction tags never reached the lumped palm pads

- **Symptom.** A `<gazebo reference="*_rubber_hand">` block with `mu1` and `mu2` left the generated SDF unchanged.
- **Cause.** The URDF-to-SDF step merges each rubber hand into its wrist link, together with the palm pad collision. The tags still name the removed link, so the converter drops them.
- **Fix.** None is needed for Gate 1. DART combines friction with the minimum, and the pads keep the default μ = 1.0, above the box range of 0.4–0.6. The box μ therefore sets the grip, as `p1_contact_tuning.md` records.

### P2: only the top marker of the box was readable

- **Symptom.** The first deliveries with the camera found no box from the waypoint, and two others lost it after the retreat. With ground-truth poses the same seeds succeeded.
- **Cause.** The four side markers of the box stood edge-on since P1: `scenario.py` used a rotation matrix by rows where the pose needed its columns. The pinned robot looks at the box from above, so P1 never needed the sides.
- **Fix.** `scenario.py` builds each panel from its axes, and `test_markers_lie_flat_on_their_faces` checks all five faces. The eight regression seeds of P1 ran again on the corrected boxes.

### P2: the base turned correctly but reported its speed 24% too low

- **Symptom.** At a commanded 0.6 rad/s, `/odom` reported 0.46 rad/s, while the yaw angle grew by exactly 0.6 rad/s. The waist and hip joints reported speeds although they stood still.
- **Cause.** The virtual yaw drive was too stiff for the 1 ms step. Within one step the waist and the hips give way, so the drive pushes against the pelvis alone (0.11 kg·m²), not against the whole robot (0.85 kg·m²). The yaw rate then alternated between steps, and the reader always saw the same half.
- **Fix.** The drive has a rotor inertia of 1 kg·m² now. `test_planar_base_gains_are_stable_and_damped` checks every damped mode of the whole robot; the first version of this test took the robot as one rigid body.

### P2: the robot model had 29 joints, so the base controller could not start

- **Symptom.** `planar_base_controller` failed to activate, because its three virtual joints did not exist.
- **Cause.** `controller_manager` reads its joints from the `/robot_description` topic, not from the spawned model. `robot_state_publisher` published the model without virtual joints there.
- **Fix.** In planar mode `robot_state_publisher` receives the spawned model. MoveIt keeps the model with 29 joints.

### P2: the base pushed a table with up to 3000 N

- **Symptom.** In a test that drove the robot against the table, the base kept pushing and later shot back.
- **Cause.** The reference position moved on while the robot stood still, and the stiff position loop turned the distance into force.
- **Fix.** The reference now waits at most 20 mm ahead of the measured base, and the drive is limited to 300 N and 100 N·m. `test_planar_base.cpp` covers the waiting reference.

### P3: the robot fell in MuJoCo, and we blamed the simulator

- **Symptom.** The pre-trained policy walked in Gazebo, but in MuJoCo the robot fell 0.34 s after the gantry let go. NVIDIA had validated the policy in MuJoCo.
- **Cause.** Our script computed joint torques only every 20 ms, with the policy. Gazebo's HAL computes them every 1 ms.
- **Fix.** The script computes torques at every physics step. The robot stays up for 60 s. The adapter replay could not catch this, because it checks targets, not physics.

### P2: the final approach stopped at the wheels of the truck

- **Symptom.** With the new obstacle check, the approach to the truck stopped at points 0.52–0.64 m beside the robot, although no obstacle stood there.
- **Cause.** The wheels of the truck are visual cylinders of 0.5 m radius. They reach about 0.2 m beyond the deck, and the LiDAR sees them. The map of the hall did not contain them, so the check took them for an obstacle.
- **Fix.** `furniture()` now lists both wheels, and the check ignores every point that lies on a mapped cell. Two deliveries with two obstacles each passed without a false stop, and a pallet 0.58 m behind the robot still stopped a retreat. `test_navigation.py` skips the outside checks for the wheels, because they overlap the truck.

### P4: one walk held both ankles at full torque

- **Symptom.** In a payload sweep, one of 15 runs drifted sideways, and both ankle roll motors stayed at 35 Nm. Its velocity error was 0.268 m/s, while the other 14 runs stayed at or below 0.062 m/s.
- **Cause.** At start-up, the walking controller records a posture to hold. It read that posture with an index from a longer list, so 13 of 14 joints took another value. Both ankle rolls read past the end of the list, where this run found -3.7×10¹⁹ rad.
- **Fix.** The controller now looks up each joint by name, and `test_policy_controller.cpp` checks every held value. An E-stop while walking would have held the same wrong posture.

### P4: the odometry counted half of every sidestep

- **Symptom.** A walking run reported arrival 0.28 m from its goal. During its sidestep, the robot moved 0.37 m and the odometry counted 0.15 m.
- **Cause.** The leg odometry averaged both feet when they were within 3.5 cm in height. A low swinging foot moves forward, so it cancelled the standing foot. Backward distances shrank the same way.
- **Fix.** Only one foot counts, the lower one in the world. A replay of 18 recordings then gave 100–103% of the true distance in every direction.

### P4: the walking robot could not see the box that it had delivered

- **Symptom.** With the camera, 1 of the first 11 deliveries that started counted as a success. Eight boxes stood within 17 mm of their slots, but the final check did not see them.
- **Cause.** The waypoints came from the planar robot. The walking robot stands 6 cm lower, so its camera loses a box on the highest truck deck beyond 0.67 m instead of 0.82 m. A first change to 0.7 m, made for more room to turn, moved the robot even farther away.
- **Fix.** The mission has separate distances to look, to check and to turn. `test_navigation.py` computes the camera's view and compares it with these distances.

### P4: a solid table on the map pulled the robot's pose towards it

- **Symptom.** With AMCL, none of the first six deliveries succeeded. The odometry stayed within 6 cm of the truth, but the localized pose was off by 8 to 12 cm at the pick and by up to 24 cm later.
- **Cause.** AMCL scores a scan point by its distance to the nearest occupied cell. The map showed the table and the truck as solid blocks, so a point deep inside them scored as well as one on the edge.
- **Fix.** AMCL gets a map with furniture outlines around unknown cells. An offline check of an ideal scan found the equally good poses within 4 cm, instead of up to 16 cm. In Gazebo, this was not enough: the pose was still off by 5 to 14 cm at the pick. The delivery no longer relies on that accuracy: it [measures the slot](#p4-the-truck-and-the-table-looked-like-obstacles) and allows for the shift.

### P4: the pick mixed the true box pose with the estimated robot pose

- **Symptom.** With AMCL, the robot grasped and lifted the box in five of six runs, but could not draw it towards the torso. It then backed away from the box in its own hands, twice for 9 to 10 m.
- **Cause.** After the grasp, the pick takes the box pose from the simulator and the robot pose from AMCL, so AMCL's error looks like a shifted box. The mission then repeats the approach without asking whether the robot already holds the box.
- **Fix.** The skill now places the true box into the robot's own map, as an ideal sensor on the robot would see it. A held box is only picked again, without a new approach. An offline replay had confirmed the cause: all five moves succeed with the true relative pose.

### P4: the camera looked past the box that the robot had placed

- **Symptom.** A box stood 9 mm from its slot, yet the final check failed: "the box is out of sight after the retreat".
- **Cause.** The pick had turned the waist by 37° to reach the box, and nothing turned it back. The head camera then showed the box cut off at the image edge.
- **Fix.** The mission now lowers the arms, which also straightens the waist, before the final check.

### P4: the planning scene put the torso inside the truck

- **Symptom.** In seed 821 of Gate 4, MoveIt refused to place the box twice: the start state was in collision.
- **Cause.** The planning scene places the surveyed furniture around the pose that AMCL believes. With that pose 3 cm and 1.9° off, torso and deck overlapped by 3 mm, although they were 25 mm apart.
- **Fix.** None yet. The robot set the box back on the table, as the mission's safe end asks.

### P4: the box slipped out of the hands while the robot walked

- **Symptom.** Without the grasp assist, the box fell back on the table or to the floor in 28 of 44 lifts. The robot walked on with empty hands, and no mission reported a drop.
- **Cause.** The grip was tuned on a standing robot, and why it fails in a step back is not yet known. The holding check reads a flag that the pick sets, so nothing measures the box afterwards.
- **Fix.** None yet. Work package WP4.5 covers the grip and the check.

## Ten faults: a planner worked with the wrong limits

The planners did what their settings allowed. The limits now come from measurements: the width of the robot, the settling time of the wrist and the effort of a successful search.

### P2: MoveIt canceled shelf moves that the controller would have accepted

- **Symptom.** Gate 1 seeds 38 and 43 failed above the shelf with MoveIt error code -6. Both passed when repeated.
- **Cause.** MoveIt ends a move about 0.5 s after its planned end, but the loaded right wrist needs up to about 0.6 s to settle. Seed 43 finished this move in 1.28–1.31 s against a limit of 1.26 s, so chance decided the outcome. One worker at full simulation speed showed the same 1.3 s.
- **Fix.** `moveit_controllers.yaml` turns MoveIt's execution limit off. The trajectory controller now decides, with its own limit of 1.0 s and its unchanged 0.05 rad/s tolerance. `moveit_executor.py` cancels a move that has no result after 120 s of simulation time.

### P2: the robot drove into an obstacle and then could not plan a way out

- **Symptom.** In the first drives with obstacles, the robot touched one on seed 0 and stayed stuck. Three other seeds passed with only 6 to 10 cm of clearance.
- **Cause.** The planner moves a point, and it took a gap that the 0.92 m wide robot does not fit through. Beside the obstacle, two things then hid it: the LiDAR filter removed a volume wider than the body, and the costmap cleared every cell below the footprint.
- **Fix.** The planner now plans for a circle of 0.52 m radius. The filter removes only the volume that the arms fill in their reported state, and the costmaps no longer clear the footprint. `test_navigation.py` compares both footprints with the robot model and every box.

### P2: the robot could not plan its way home from the truck

- **Symptom.** After the first delivery with Nav2, every plan back to the start failed.
- **Cause.** The robot stepped back 0.35 m, which left it 0.50 m from the truck. The planner needs 0.52 m around its starting point.
- **Fix.** The robot now steps back 0.5 m, as it does at the table.

### P2: one arm plan could compute for more than three minutes

- **Symptom.** In 395 recorded missions, the search for an arm posture took up to 219.7 s. A search that failed took up to 169 s, so no recovery could start in time.
- **Cause.** The search restarts from up to 1000 random postures and gave each one 400 iterations. A posture that works converges within 42 iterations; all the others only burned time.
- **Fix.** A restart now gets 60 iterations, and the search ends after 500 restarts. The 73 recorded cases end as before, and the longest takes 4.2 s offline. `test_ik_planner.py` guards the limits.

### P2: the robot still saw a wall that had already gone

- **Symptom.** A wall blocked the hall for 25 s and then left. The robot tried three times, found no path and brought the box back.
- **Cause.** Two things kept the wall on the map. The LiDAR filter dropped returns beyond 5 m, and those rays would have shown the free space. The held box also hid the lower part of the wall, so the costmap kept it on purpose.
- **Fix.** Far returns now stay in the cloud. Before each new attempt, the robot waits 5 s, then turns by 100° on the spot and looks past the box. `test_navigation.py` and `test_deliver_box.py` cover both changes, and the fault `path_blocked_briefly` repeats the case.
- **Order mattered.** The first version turned first and waited afterwards. In seeds 0 and 1, the wall left during the wait, so the robot never saw the free path, and its last attempts failed with "no free path". Only 2 of 5 missions passed. With the wait first, 5 of 5 passed.

### P2: a pallet that had left stayed in the costmap behind the robot

- **Symptom.** In the fault `retreat_blocked_briefly`, a pallet stood behind the robot for a short time and then left. In seeds 2 to 4, the robot then planned no way home and ended with "no free path (208)". In seed 1, the mission ran until its limit of 244 s without a result from the action.
- **Cause.** The LiDAR looks forward, so no ray shows that the space behind the robot is free again. The costmap keeps the pallet. We have not found why the mission in seed 1 produced no result.
- **Fix.** None yet. We dropped the variant and kept `retreat_blocked`, where the pallet stays and the robot ends standing still. The limit stands in the [recovery report](performance/p2_recovery.md#limits).

### P4: the loaded robot stood beside its goal and waited

- **Symptom.** With a 2 kg box, the robot stood beside a waypoint for 45–51 s in two of three course runs. One run gave up.
- **Cause.** Nav2 asked for 0.02–0.08 m/s sideways. The walking policy does not step from a standstill at 0.15 m/s or less, and Nav2's own limit is 0.15 m/s.
- **Fix.** `cmd_vel_shaper.py` raises a lone sideways command to 0.2 m/s, as it already did for forward and turn commands.

### P4: the truck and the table looked like obstacles

- **Symptom.** With AMCL, the approach stopped 0.3 m before the truck or the table: "blocked by an obstacle". Three of eight runs failed this way, two at the truck and one at the table.
- **Cause.** The clearance check accepts points within 5 cm of mapped furniture, but the pose was off by 10 to 12 cm. Replays showed that all 628 points we traced lay on the furniture itself.
- **Fix.** At the truck, the check also accepts furniture where the LiDAR measured the slot. At the table, it accepts points at the box's table height, up to 15 cm out.

### P4: the walking approach backed off by leaning, 41 times

- **Symptom.** In seed 826 of Gate 4, the robot stood still in front of the table until the 90 s limit ended the approach.
- **Cause.** The robot stood 0.497 m short of its goal and 13 cm to the side, so the law backed off to 0.50 m. The leaning pelvis alone covered those 3 mm, and the lean then swung back.
- **Fix.** None yet. The back-off has to force a step, as the [earlier fault with short commands](#p4-the-walking-approach-repeated-steps-that-never-happened) already showed.

### P4: the carried box caught on the truck deck

- **Symptom.** In seed 821 of Gate 4, the robot walked in place for 82 s with a forward command.
- **Cause.** The box hangs about 2 cm above the highest deck. Its lower front corner caught on the deck edge, and the approach cannot tell that the robot stands still.
- **Fix.** None yet. The mission recovered by stepping back and approaching again.

## Ten surprises came from the tools, not from the robot

The viewer, a test and the laptop gave a wrong picture of a working robot. Check the tool first when only one view shows the fault.

### Foxglove drew the legs sticking out, because it loads STL meshes Y-up

- **Symptom.** On 2026-12-07 the 3D panel showed the thighs and shins sticking out from the hips. The TF frames hung straight down, and RViz drew the same robot correctly.
- **Cause.** Foxglove 3.7 turns every STL mesh 90° about its X axis unless the scene sets `meshUpAxis` to `z_up`. ROS meshes are Z-up, so each mesh sat 90° off its link; the long, straight legs showed it most. Only COLLADA meshes keep their own up axis.
- **Fix.** `src/hl_monitoring/layouts/engineering_v0.json` sets `"meshUpAxis": "z_up"` in the 3D panel, and `test_3d_panels_load_meshes_z_up` guards it. A layout imported before the fix keeps the old setting, so import it again or set **Scene → Mesh up axis** to **Z-up**.

### The Foxglove snap got no WebGL, so the app now runs from the .deb package

- **Symptom.** The 3D panel reported "Error creating WebGL context", and the app warned that hardware acceleration was off.
- **Cause.** The snap is deprecated, and its sandbox found no usable GPU visual on the reference laptop ("Invalid visual ID requested").
- **Fix.** The [runbook](runbooks/dev_environment.md#4-foxglove-shows-the-live-simulation) installs the `.deb` package from get.foxglove.dev, which renders on the GPU.

### Empty panels meant that no simulation was running

- **Symptom.** Every panel stayed empty, and the app reported that its connection to `ws://127.0.0.1:8765` failed.
- **Cause.** The Foxglove bridge starts only with the simulation, and none was running.
- **Fix.** Start `scripts/dev.sh sim` before connecting. `check_foxglove_bridge.py` tests the bridge without the app.

### The robot stood still, because P0 controllers only hold a pose

- **Symptom.** The pinned robot never moved in the Gazebo window or in Foxglove.
- **Cause.** P0 activates only freeze controllers, which hold the stand posture; nothing commanded motion.
- **Fix.** `hl_experiments/scripts/arm_demo.py` swaps the arms to the trajectory controller and plays a spread and wave motion. It waits for the simulation and ends cleanly when the simulation stops.

### P1 closeout: the missing-detection test passed on a cached detection

- **Symptom.** The first run of `test_mission_manager.py` case 9 reached SUCCEEDED, although the mock had stopped publishing objects.
- **Cause.** The mission manager keeps a detection for 1 s, and the mock's last message was still fresh.
- **Fix.** The mock stops detections, and the test waits 0.5 s before it sends the goal. The case now ends FAILED with "no fresh object detection".

### P2: a build next to two simulators froze the laptop

- **Symptom.** The laptop stopped responding and had to be switched off. A campaign was lost, but no source file.
- **Cause.** A C++ build started up to 20 compilers while two simulators ran. The system log shows memory pressure just before the freeze.
- **Fix.** Builds in the container use four jobs, and each container gets at most 5 GB of memory. Builds and campaigns now run one after the other. One simulator needs 1.6 GB, and two of them left 3.8 GB free.

### P2: the demo script failed at the audit of its own recording

- **Symptom.** `scripts/demo.sh` ended with "invalid MCAP: recording identity mismatch", although the mission had succeeded and the recording was complete.
- **Cause.** The campaign runner audits each recording against the profile of the mission, and the demo records more topics under its own profile.
- **Fix.** The script ignores the audit result and prints the mission state from the report. The campaigns keep their strict audit.

### P4: the walking approach repeated steps that never happened

- **Symptom.** The approach stood 2 cm past its goal, or 6° off its heading, and timed out after 90 s.
- **Cause.** A backward or turn command under 1 s often only moved the pelvis, which then sprang back. The planar skills rely on such small corrections.
- **Fix.** The law corrects a miss only with a new run-up of at least 0.3 m.

### P4: the box footprint trapped the walking robot

- **Symptom.** With a box, the first walking delivery never left the table, and the second stalled at the truck. Nav2 reported that the controller's patience was exceeded.
- **Cause.** The holding footprint reached 54 cm ahead, for a box that the planar robot holds far out. The walking robot tucks the box in and needs the room.
- **Fix.** A walking robot's holding footprint reaches 45 cm ahead.

### P4: two simulators starved on 8 CPUs

- **Symptom.** Two walking deliveries side by side ran at about 0.1 times real time, so one delivery took 16 to 19 minutes.
- **Cause.** The simulation container had a quota of 8 of the laptop's 20 CPUs. It was throttled in 88% of the scheduling periods, while its memory stayed below 3.5 of 5 GiB.
- **Fix.** The campaign runs with `P1_CPU_QUOTA=16`, which brought the same two runs to about 0.7 times real time.
