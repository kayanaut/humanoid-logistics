# The G1 can deliver boxes by walking in simulation, but not yet on real hardware

The simulated Unitree G1 delivered 48 of 50 boxes while walking. That result needs a grasp assist that no real robot has: by friction alone, it delivered 0 of 50. Solve the grip first, then bring the robot up on a gantry, and only then let it stand free.

## The simulation passes every gate

| Gate | Task | Passed | 95% interval |
|---|---|---:|---:|
| [G0](gates/G0_report.md) | Control the G1 and record its sensors | 4 of 4 criteria | – |
| [G1](gates/G1_report.md) | Pick and place while standing | 48 of 50 | 86.5–98.9% |
| [G2](gates/G2_report.md) | Deliver on a moving base | 50 of 50 | 92.9–100% |
| [G2](gates/G2_report.md) | Handle injected faults | 65 of 65 | 94.4–100% |
| [G3](gates/G3_report.md) | Walk a 20 m course without a fall | 20 of 20 | 83.9–100% |
| [G3](gates/G3_report.md) | Walk between stations | 19 of 20 | 76.4–99.1% |
| [G4](gates/G4_report.md) | Deliver while walking, assisted grasp | 48 of 50 | 86.5–98.9% |
| [G4](gates/G4_report.md) | The same, box held by friction only | 0 of 50 | 0–7.1% |

A walking delivery took a median of 129.8 s of simulation time, against 88.8 s on the moving base. The robot did not fall in 751.5 m at Gate 4. The box ended a median of 3.6 mm from its target.

## Four limits separate the simulation from a real robot

| Limit | Evidence | What it means for a real robot |
|---|---|---|
| The palms cannot hold the box by friction | 28 of 44 lifts lost the box | A delivery needs hands, hooks under the box or a gripper |
| The walking robot cannot park precisely | It walked up to 12 cm past the parking pose at the truck | The approach needs contact sensing, or the task needs more clearance |
| The walking robot carries at most 1 kg | A 1.9 kg box once kept the policy stepping | Heavier goods need a policy trained with the load |
| The simulation flatters the sensors | No noise model, and the map comes from the world file | Localisation and perception errors will grow |

## Parking at the truck is the weakest step

Seeds 1000–1049 delivered 43 of 50 boxes, after Gate 4 had delivered 48 of 50. Four of the seven failures were robots stuck at a low truck deck. A [2 cm shorter aim](performance/p4_approach.md#with-a-2-cm-shorter-aim-20-of-20-deliveries-over-low-decks-succeeded) then delivered 20 of 20 boxes over such decks.

**That fix gives no new success rate, and one limit stays.** We picked those 20 seeds for their low decks. The other three failures came from position errors in localisation or the truck fit, and no fix addresses them.

## A remote operator needs a good link, and the robot needs its own stop

The [network study](performance/p5_network.md) impaired the link between an operator and the robot's software. Commands kept flowing with 200 ms of delay. With packet loss, one E-stop request over DDS took 4.7 s.

| Network requirement, one way | Value |
|---|---|
| Delay | At most 100 ms |
| Jitter | At most 30 ms |
| Packet loss | At most 1% |
| Safety stop | On the robot, independent of the network |

## The readiness checklist has no item closed on hardware

No step below has run on a real G1. "Sim" means that the simulation already uses the same interface or method.

### The hardware interface is the only layer to replace

Everything above the hardware layer should stay as it is, because controllers already send joint targets and gains. The [architecture](architecture.md#12-evolution-path) names the swap. Unitree's [low-level example](https://github.com/unitreerobotics/unitree_sdk2/blob/main/example/g1/low_level/g1_ankle_swing_example.cpp) sets the requirements below.

| Item | State |
|---|---|
| A `ros2_control` hardware interface writes `rt/lowcmd` and reads `rt/lowstate` | Not written |
| It releases Unitree's motion service (`MotionSwitcherClient`) before the first command | Not written |
| It fills `mode_pr`, `mode_machine`, the motor enable flag and the CRC of each command | Not written |
| It sends commands at 500 Hz | Sim: the controllers run at 500 Hz |
| Position, velocity, torque, `kp` and `kd` map to each motor command | Sim: the same five command interfaces |
| The robot's messages work on Jazzy | Open: [unitree_ros2](https://github.com/unitreerobotics/unitree_ros2) lists Foxy and Humble, not Jazzy, and uses CycloneDDS 0.10.2 |

### Sensor drivers exist for Jazzy, but three inputs come from the simulator

| Item | State |
|---|---|
| LiDAR: [livox_ros_driver2](https://github.com/Livox-SDK/livox_ros_driver2) lists Jazzy and the Mid360 | Not tried |
| Head camera: [realsense-ros](https://github.com/IntelRealSense/realsense-ros) lists Jazzy | Not tried |
| Odometry from the IMU and the joint angles | Sim: the same estimator, without sensor noise |
| A map of the hall | Open: it comes from the world file, so mapping is needed |
| The box pose inside pick and place | Open: the manipulation skill reads the simulator's pose |
| The delivery job: box size and target slot | Open: it comes from the scenario, so a warehouse system must send it |

### The gantry test plan moves one risk at a time

The robot hangs from a gantry until step 5. A person holds a stop that works without our computer. Each step starts only after the one before has passed.

| Step | Test | Pass before the next step |
|---:|---|---|
| 1 | Read the robot's state and command nothing | All 29 joints, the IMU and both sensors arrive at their rates for 10 min |
| 2 | Move one joint at a time through a small range, with low gains and torque limits | Every joint moves the right way and stops at its limit |
| 3 | Hold a posture with the freeze controller and press the stop | The stop acts in every one of 20 presses |
| 4 | Run the walking policy with the feet free, then touching the floor | No invalid input, no joint at its torque limit for 5 min of commands |
| 5 | Walk with a slack tether, without a box, then with 1 kg | 20 m without a fall and without the tether going tight, 10 times |

### The safety case has its stops, but no fall protection

We will map our three safety tiers to [ISO 25785-1](literature_review.md#2-industrial-context) once it is published. The [hazard log](safety/hazard_log.md) lists 27 hazards: 19 controlled in simulation and 8 open.

| Claim | Evidence in simulation | Gap on hardware |
|---|---|---|
| An operator can stop the robot | A latched E-stop, tested during picks and drives | No stop outside our software; a remote stop took up to 4.7 s with packet loss |
| The robot stops when a part fails | Watchdogs for joint states, controllers, odometry and the mission | Not timed on the robot's computer |
| The robot does not hit what it did not expect | LiDAR checks near the furniture and on the path | No contact or force limit |
| A fall does not hurt anyone | None: fall detection lives in a test harness | Detection, a damping reaction and a fenced cell |
| The robot knows that it still holds the box | The palm gap, in physics grasps | No sensor in the hands |
| Nobody else can command the robot | ROS and Foxglove listen on localhost only | Remote operation needs authentication and encryption |

## What would change this verdict

A grip that keeps the box in at least 45 of 50 physics deliveries removes the largest gap. A gantry week would show whether the policy and the interface work on the real joints. Without a robot, more simulation cannot close either item.
