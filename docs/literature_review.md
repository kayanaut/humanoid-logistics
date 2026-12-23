# Literature and Technology Review

**Project:** Connected Humanoid Logistics Simulation (Unitree G1, ROS 2, Gazebo, Foxglove)
**Status:** v0.1, 2026-12-07. The review describes the field as of that date and is not kept current; one note from Gate 3 follows §4.
**Companion documents:** [architecture.md](architecture.md) · [roadmap.md](roadmap.md) · [original brief](archive/project_context.md)

This review collects the state of the art that matters for a Gazebo-based G1 demonstrator that detects a box, picks it up, carries it and places it in a truck. Sources were checked in December 2026. Repository status and licenses come from the GitHub API on 2026-12-07. Claims taken from vendor press material are marked as such.

---

## 1. Scope and method

This review answers five questions:

1. Is humanoid logistics credible in industry, and which tasks are actually deployed?
2. How do current humanoids walk, and how are learned controllers moved between simulators?
3. What is the state of the art in humanoid box carrying (loco-manipulation), especially on the G1?
4. What follows from making Gazebo the only runtime simulator?
5. Which ROS 2 components and existing G1 software stacks can we reuse, and under which license?

**Method.** I searched arXiv, conference proceedings, vendor documentation and GitHub. Every repository cited here was checked for existence, license and last activity.

---

## 2. Industrial context

| Evidence | What it shows | Caveat |
|---|---|---|
| **Agility Digit at GXO** ([Agility, Nov 2025](https://www.agilityrobotics.com/content/digit-moves-over-100k-totes); [The Robot Report, Oct 2026](https://www.therobotreport.com/agility-gxo-logistics-plan-expanded-deployment-digit-humanoid/)) | Digit moved more than 100,000 totes from AMRs onto conveyors under a Robots-as-a-Service contract. GXO is expanding to further sites and plans to move to Digit 5. | The figures come from the vendor. No independent throughput, uptime or cost-per-tote data is public. |
| **ISO 25785-1** ([ISO project page](https://www.iso.org/standard/91469.html); [explainer](https://www.i-scoop.eu/iso-25785-1-explained-and-what-it-means-for-humanoid-robot-safety/)) | This is the first safety standard written for industrial mobile robots with *actively controlled stability*, which covers bipeds, quadrupeds and wheeled balancers. It is at committee-draft stage. Part 2, on application integration, will follow. | It is not published. Until it is, no harmonised safety standard covers bipedal industrial robots. |

**Takeaways**
- The first commercially relevant humanoid logistics work is narrow and repetitive: moving totes or boxes in a structured cell with modest payloads. Our mission (detect, pick, carry, place in a truck) has the right shape for a demonstrator.
- Pilots report success rate, cycle time and the number of human interventions. Our KPIs should match these so stakeholders can compare like with like (see [roadmap.md §5](roadmap.md#5-kpi-definitions)).
- Our safety design should follow established principles: safe stop, speed and separation limits, and fall handling. It should be documented so it can be mapped onto ISO 25785-1 once that is published.

---

## 3. Platform: Unitree G1

| Property | Value | Source |
|---|---|---|
| Variants | 23-DoF base model: 5-DoF arms, fixed waist. 29-DoF EDU: 7-DoF arms and a 3-DoF waist. Hand options push the count to 43. | [Unitree G1](https://www.unitree.com/g1/), retailer spec sheets |
| Hands | **Dex3-1**: 3 fingers, 7 DoF, optional tactile arrays. **Inspire RH56** (DFQ/FTP): 6 actuated DoF. | Unitree, URDF variants in [unitree_ros](https://github.com/unitreerobotics/unitree_ros) |
| Sensors | Head depth camera, identified by integrators as an Intel RealSense D435i. 3D LiDAR, identified as a Livox MID-360. | Unitree brochure, integrator pages |
| Arm payload | About 2 kg per arm on the base model, about 3 kg on higher tiers. Sources disagree, so confirm against the official spec. | Retailer and review pages |
| Low-level interface | `unitree_sdk2` over CycloneDDS. Motor commands go to `rt/lowcmd` (q, dq, kp, kd, τ per motor) and state comes back on `rt/lowstate`. | [unitree_ros2](https://github.com/unitreerobotics/unitree_ros2) |
| Robot models | The official URDF and MJCF live in `unitree_ros/robots/g1_description` (BSD-3). They include 29-DoF variants with Dex3-1 or Inspire hands and a `g1_dual_arm` model. | GitHub, checked 2026-12-07 |

**Implications**
- A cardboard box is larger than these hands are designed for, so it needs a **two-handed squeeze grasp**. That requires the **29-DoF** variant, because 7-DoF arms and a waist give enough workspace and redundancy for a two-handed grip.
- The box should weigh **≤ 2 kg** in the MVP. Heavier boxes are a later stress test.
- The motor-level PD interface (q, dq, kp, kd, τ) is the contract that the Gazebo plugin must emulate. If it does, controllers can later move to the real robot unchanged.

---

## 4. Humanoid locomotion and sim-to-sim transfer

**The dominant approach.** Locomotion is trained with reinforcement learning in massively parallel GPU simulators such as Isaac Gym, Isaac Lab or MuJoCo/MJX. The result is a small network running at about 50 Hz. It outputs joint position targets, and the motor PD loops track them at a much higher rate. Unitree publishes three pipelines of this kind:
- [unitree_rl_gym](https://github.com/unitreerobotics/unitree_rl_gym) (BSD-3): Isaac Gym, then MuJoCo sim2sim, then the real robot.
- [unitree_rl_lab](https://github.com/unitreerobotics/unitree_rl_lab) (Apache-2.0): built on Isaac Lab.
- [unitree_rl_mjlab](https://github.com/unitreerobotics/unitree_rl_mjlab) (Apache-2.0).

**Sim2sim validation is standard practice.** [Humanoid-Gym](https://arxiv.org/abs/2404.05695) (Gu et al., 2024) trains in Isaac Gym and checks each policy in MuJoCo before hardware. It reports that performance in MuJoCo and on the real robot aligns closely once the models are carefully calibrated. The lesson for us: a policy only transfers if the actuator model, the PD gains, the joint order, the observation latency and the contact parameters all match what it was trained on.

**Known pitfalls.** [rl_sar](https://github.com/fan-ziqi/rl_sar) (Apache-2.0) warns that the joint order in sim2sim differs from the real robot's, and that a mismatch is a safety hazard. grove-g1 makes the same point: its policy's two joint orders differ from each other and from the SDK's motor order, so it binds every interface by joint name.

**An off-the-shelf G1 policy for ROS 2.** NVIDIA's [WBC-AGILE](https://github.com/nvidia-isaac/WBC-AGILE) G1 velocity policy is Apache-2.0, except for an RSL-RL patch under BSD-3. It is an ONNX model that runs at 50 Hz and tracks `/cmd_vel`.
- [grove-g1](https://github.com/Adyansh04/grove-g1) runs it as a `ros2_control` controller, chained to a safety controller and freeze controllers.
- That pattern is adapted from NVIDIA's [isaac_ros_deploy](https://github.com/NVIDIA-ISAAC-ROS/isaac_ros_deploy) (Apache-2.0).
- On CPU, inference takes about 0.3 ms worst case.

**A model-based alternative.** [cyugai/g1_control](https://github.com/cyugai/g1_control) (MIT) runs OCS2 nonlinear MPC plus whole-body control on the G1's 12 leg joints, on ROS 2 Humble with MuJoCo. It needs no training, but it is heavy, and the authors call it "not perfect".

**Walking in Gazebo specifically.** I found **no published G1 stack, and no comparable humanoid stack, that walks dynamically in Gazebo Harmonic**.
- [ros2_heinz](https://github.com/K-d4wg/ros2_heinz) (Apache-2.0) simulates the H1 on Jazzy + Harmonic but documents no walking controller.
- The PAL TALOS simulation targets Humble.
- rl_sar's Gazebo path covers quadrupeds; its G1 path uses MuJoCo.
- The Open Robotics forum threads on humanoids in Gazebo ([1](https://discourse.openrobotics.org/t/humanoid-simulation-using-ros2-jazzy-and-gazebo-harmonic/51156), [2](https://discourse.openrobotics.org/t/is-there-a-ros-2-gazebo-project-for-humanoids-robots/41094)) report no stable biped walking.

> **Consequence:** dynamic G1 walking in Gazebo is unproven. It has to be an advanced milestone behind a go/no-go gate, which matches the project's own constraint, and the MVP must not depend on it.

> **Note of 2026-12-23.** This project's Gate 3 is the first G1 walk in Gazebo Harmonic that this review found: 20 of 20 course trials without a fall, with the unchanged AGILE policy ([Gate 3 report](gates/G3_report.md)). The review has not searched again since 2026-12-07.

---

## 5. Humanoid loco-manipulation and box carrying

| Work | Robot | Approach | Task / payload | Relevance to us |
|---|---|---|---|---|
| [Dao et al., ICRA 2024](https://arxiv.org/abs/2310.03191) | Digit | Sim-to-real RL for box loco-manipulation | Pick up, carry and put down a box | Early reference that most later work cites |
| [AMO, RSS 2025](https://arxiv.org/abs/2505.03738) | G1 29-DoF | RL combined with trajectory optimisation for whole-body control | Wider workspace (bending, reaching) | Picking from low surfaces, a stretch goal |
| [FALCON, 2025](https://arxiv.org/abs/2505.06776) ([code](https://github.com/LeCAR-Lab/FALCON), MIT) | G1, Booster T1 | Two RL agents (lower body and upper body) trained with a 3D force curriculum | 0–100 N at the hand (about 30% of body weight). Payload transport, cart pulling, door opening. | Shows payload-aware training is needed to carry reliably |
| [ResMimic, 2025](https://arxiv.org/abs/2510.05070) | G1 | Residual learning on top of general motion tracking | Whole-body-contact carrying of 4.5 kg | Monolithic whole-body policy |
| [Kinematics-aware multi-policy RL, 2025](https://arxiv.org/abs/2511.21169) | G1 | Three coordinated policies | Walks holding 4 kg; pushes or pulls a 112.8 kg cart | Modular policies |
| [arXiv 2603.14308, 2026](https://arxiv.org/abs/2603.14308) | Industrial humanoid | Load-aware **RL for the lower body only**, kinematic controller for the upper body | Box handling | **The closest match to our "RL legs + MoveIt arms" design** |
| [Pro-HOI, 2026](https://arxiv.org/abs/2603.01126) | G1 | Box-carrying policy on onboard compute | Re-grasps when the box slips | Template for recovery skills |
| [HLO-AMP, Nov 2026](https://arxiv.org/abs/2611.05113) | G1 | Hierarchical policy using object-aware motion priors | Two-handed box transport; recovers from pushes mid-carry | Newest work; preprint |
| [GR00T N1, 2025](https://arxiv.org/abs/2503.14734) (and N1.5 / [N1.6](https://research.nvidia.com/labs/gear/gr00t-n1_6/index.html)) | Several, including G1 | Vision-language-action foundation model | N1.5 was post-trained on G1 teleoperation data. N1.6 reports whole-body loco-manipulation on the G1. | A future extension, not the MVP. grove-g1 reports that the pretrained policy does not grasp without demonstrations recorded on that robot. |

**Synthesis**

1. **Box carrying on the G1 is demonstrated, but by learned whole-body policies.** Payloads of 4–4.5 kg have been carried by policies trained in GPU simulators. No published work does it with classical planners in Gazebo.
2. **Two architectural families exist:**
   - (a) one whole-body policy for everything (ResMimic, HLO-AMP);
   - (b) a decoupled design: an RL lower body under a model-based or kinematic upper body (2603.14308, grove-g1; FALCON's two agents sit between the two families).

   **Family (b) fits a modular ROS 2 and MoveIt architecture and the project's "modular development" constraint, so we adopt it.**
3. **Payload awareness matters.** A walking policy trained without loads in the hands treats a box as an unmodelled disturbance. FALCON-style force curricula or payload randomisation address this, which makes it a dependency of phase P4.
4. **Two-handed grasps and re-grasping after a slip are standard skills.** They belong in our recovery matrix.

---

## 6. Simulators, and what "Gazebo only" implies

| Criterion | Gazebo Harmonic | MuJoCo | Isaac Sim / Lab |
|---|---|---|---|
| ROS 2 integration | Native: `ros_gz`, `gz_ros2_control` | Through bridges or SDK DDS (`unitree_mujoco`) | Through bridges; the Unitree sim speaks SDK DDS |
| Contact fidelity for legged robots | Less established for bipeds. DART is the default engine; Bullet-featherstone is an option. | Strong; widely used as the sim2sim reference | Good (PhysX); Newton is emerging |
| Sensors (RGB-D, LiDAR) | Yes (`rgbd_camera`, `gpu_lidar`) | Limited rendering, no native LiDAR ([survey](https://arxiv.org/abs/2507.00917)) | Ray-traced, parallel |
| Parallel RL training | Not practical at modern scale | Yes (MJX) | Yes |
| G1 ecosystem | No official package | `unitree_mujoco` (BSD-3) | `unitree_sim_isaaclab` (Apache-2.0) |
| Grasping aids | No equivalent of Classic's grasp plugin ([forum](https://discourse.openrobotics.org/t/how-to-let-robot-arm-grasp-object-in-gazebo-harmonic/48965)); the [DetachableJoint](https://gazebosim.org/api/sim/8/detachablejoints.html) system can be used | n/a | n/a |

**What the Gazebo-only decision implies.** The decision is consistent with the project context.

1. **Gazebo is the only runtime simulator.** Locomotion policies are imported as ONNX files. Prefer pre-trained, permissively licensed policies such as WBC-AGILE or `unitree_rl_lab` exports. If a policy has to be retrained, for example to handle payloads in P4, that happens in an external GPU trainer. That trainer is a tool dependency, not a second runtime simulator. See the open questions in [roadmap.md](roadmap.md#8-open-questions).
2. **Gazebo has to emulate the G1's motor-level PD interface faithfully.** This needs a custom `gz_ros2_control` system plugin, because the stock position interface is not motor-like PD control. Without it, an imported policy is driving a different actuator from the one it was trained on.
3. **Grasping.** Use physical contact where it is stable. Otherwise attach the box with a DetachableJoint "grasp assist", and always report that separately in the KPIs.
4. **Budget for contact tuning.** Plan time for foot and palm collision geometry, friction and soft-contact parameters, and allow for comparing DART against Bullet-featherstone.

**Version pairing.**
- **ROS 2 Jazzy + Gazebo Harmonic** is the supported binary pair, installed with `apt install ros-jazzy-gz-ros2-control` ([docs](https://control.ros.org/jazzy/doc/gz_ros2_control/doc/index.html)). Jazzy is supported until May 2029 and Harmonic until September 2028. grove-g1, MoveIt 2 and Nav2 are all proven on Jazzy.
- The newer LTS pair is **Lyrical Luth (May 2026) + Gazebo Jetty** (LTS until May 2031), according to the [ros_gz](https://github.com/gazebosim/ros_gz) compatibility table. Consider migrating after the MVP, once every dependency is confirmed on Lyrical.

---

## 7. ROS 2 building blocks

| Function | Component | Notes for a humanoid |
|---|---|---|
| Simulation bridge | `ros_gz_sim`, `ros_gz_bridge`, [ros_gz_project_template](https://github.com/gazebosim/ros_gz_project_template) (Apache-2.0) | The template gives the package layout for worlds, models and plugins |
| Control | `ros2_control` + `gz_ros2_control`; `JointTrajectoryController`; custom chainable controllers | The inference, safety and freeze controller chain comes from isaac_ros_deploy and grove-g1 |
| Navigation | [Nav2](https://github.com/ros-navigation/navigation2): MPPI controller, collision monitor | MPPI supports an omnidirectional motion model and runs at over 50 Hz ([docs](https://index.ros.org/p/nav2_mppi_controller/)). Its motion models are designed for wheeled bases, so a humanoid connects through `/cmd_vel` → velocity-tracking walking policy. grove-g1 does this, and [arXiv 2510.23902](https://arxiv.org/abs/2510.23902) publishes the same pattern on a legged robot. Use conservative limits. |
| Manipulation | [MoveIt 2](https://github.com/moveit/moveit2) | A two-arm planning group, attached collision objects and an octomap |
| Orchestration | [BehaviorTree.CPP v4](https://github.com/BehaviorTree/BehaviorTree.CPP), [BehaviorTree.ROS2](https://github.com/BehaviorTree/BehaviorTree.ROS2), Groot2 | Action-node wrappers, with live tree monitoring in Groot2 |
| Perception | OpenCV (ArUco markers), `vision_msgs/Detection3DArray`, learned detectors | Gazebo provides ground truth, so pose error can be measured exactly |
| Observability | [foxglove_bridge](https://docs.foxglove.dev/docs/getting-started/frameworks/ros2) (built on the [Foxglove SDK](https://github.com/foxglove/foxglove-sdk)), [rosbag2 MCAP storage](https://docs.ros.org/en/jazzy/p/rosbag2_storage_mcap/), `diagnostic_aggregator` | MCAP keeps message definitions, which custom message types need for playback |
| Middleware (P5) | `rmw_zenoh_cpp` | Suited to remote or WAN monitoring. grove-g1 uses it across its whole image. |

---

## 8. Reference repositories (checked 2026-12-07)

| Repository | What it is | ROS / simulator | License | Use in this project |
|---|---|---|---|---|
| [unitreerobotics/unitree_ros](https://github.com/unitreerobotics/unitree_ros) | Official G1 URDF, MJCF and meshes (29-DoF, with hands, dual-arm) | ROS 1 / Gazebo Classic tooling | BSD-3 | **Source of the robot model.** We wrap it in xacro for ROS 2. |
| [isri-aist/g1_description](https://github.com/isri-aist/g1_description) | 23- and 29-DoF URDF and MJCF, with a ROS 1 Gazebo launch file | ROS 1 | `package.xml` says "TODO" | Reference only. Its license is unclear, so we do not redistribute it. |
| [unitreerobotics/unitree_ros2](https://github.com/unitreerobotics/unitree_ros2) | ROS 2 messages and DDS bridge for the real robot | ROS 2 | BSD-3 | Path to the real robot (P5) |
| [unitreerobotics/unitree_mujoco](https://github.com/unitreerobotics/unitree_mujoco), [unitree_sim_isaaclab](https://github.com/unitreerobotics/unitree_sim_isaaclab) | Vendor simulators that speak SDK DDS | — | BSD-3 / Apache-2.0 | Not used at runtime. Reference for the DDS contract and task definitions. |
| [unitree_rl_gym](https://github.com/unitreerobotics/unitree_rl_gym), [unitree_rl_lab](https://github.com/unitreerobotics/unitree_rl_lab) | Policy training and deployment | Isaac Gym / Isaac Lab | BSD-3 / Apache-2.0 | Sources of policies; deployment conventions |
| [Adyansh04/grove-g1](https://github.com/Adyansh04/grove-g1) | G1 autonomy stack: RL walking as a `ros2_control` controller, Nav2, MoveIt 2, BT.CPP. Demonstrated on a real G1. | Jazzy / unitree_mujoco | BSD-3 | **Main design reference:** joint ownership, the safety controller, `/objects`, skills as actions, the approach skill |
| [maxwellrobotics/g1-ros2](https://github.com/maxwellrobotics/g1-ros2) | Same author and code lineage as grove-g1; older README | Jazzy / unitree_mujoco | BSD-3 | Not a separate reference. Merge it with grove-g1 in the diagram. |
| `Robert2Robotics/warehouse-pick-place` | Proposed as a reference early in the project | — | — | **Returns 404.** Remove it and use our own world, built on ros_gz_project_template. |
| [K-d4wg/ros2_heinz](https://github.com/K-d4wg/ros2_heinz) | Unitree H1 in Jazzy + Harmonic | Jazzy / Harmonic | Apache-2.0 | Template for a humanoid in Gazebo Harmonic (launch, bridge) |
| [nvidia-isaac/WBC-AGILE](https://github.com/nvidia-isaac/WBC-AGILE) | Humanoid loco-manipulation workflow and G1 velocity policy | Isaac Lab | Apache-2.0 (+ a BSD-3 patch) | Candidate walking policy for P3 |
| [NVIDIA-ISAAC-ROS/isaac_ros_deploy](https://github.com/NVIDIA-ISAAC-ROS/isaac_ros_deploy) | Policy inference, safety and freeze `ros2_control` controllers | ROS 2 | Apache-2.0 | Controller pattern |
| [cyugai/g1_control](https://github.com/cyugai/g1_control) | OCS2 MPC for G1 legs | Humble / MuJoCo | MIT | Model-based fallback if policies fail in Gazebo |
| [fan-ziqi/rl_sar](https://github.com/fan-ziqi/rl_sar) | Framework for deploying RL policies | ROS 1/2, Gazebo (quadrupeds), MuJoCo (G1) | Apache-2.0 | Reference for deployment |
| [hucebot/g1pilot](https://github.com/hucebot/g1pilot), [YoheiHayamizu/unitree_g1_codebase](https://github.com/YoheiHayamizu/unitree_g1_codebase) | ROS 2 stacks for the real G1 | ROS 2 | BSD-3 | Reference for P5 |

---

## 9. Implications for this project

| # | Finding | Decision / where handled |
|---|---|---|
| I-1 | No G1 integration for Jazzy + Harmonic exists | Treat it as our own work package: `hl_description` and `hl_gz_plugins` (architecture §6, roadmap P0) |
| I-2 | Learned policies expect motor-level PD | Custom Gazebo PD system plugin that emulates `rt/lowcmd` (ADR-4) |
| I-3 | Dynamic walking in Gazebo is unproven | Locomotion modes (pinned, planar base, walking, walking with payload) behind a single `/cmd_vel` interface. The MVP runs on the planar base; walking is gated (ADR-5, Gate 3). |
| I-4 | Decoupled "RL legs + planned arms" is an established pattern | MoveIt 2 for the arms, a policy for the legs, and joint ownership enforced by `ros2_control` (ADR-3) |
| I-5 | G1 hands and payload limits | 29-DoF G1, two-handed squeeze grasp, box ≤ 2 kg in the MVP (ADR-3) |
| I-6 | Grasp physics in Harmonic | Physics-only and assisted grasp modes, both reported in the KPIs (ADR-8) |
| I-7 | Nav2 parks within about 0.5 m, but the arm's reach window is about 0.2 m (grove-g1) | `ApproachObject` skill closes the final distance against the measured object |
| I-8 | Payload-aware walking needs training | P4 depends on an external trainer or on finding a suitable pre-trained policy (open question Q3) |
| I-9 | No published safety standard for bipeds | Three-tier safety design, documented so it can be mapped to ISO 25785-1 (architecture §8) |
| I-10 | Industrial pilots report success, cycle time and interventions | KPI set aligned with that (roadmap §5) |

---

## Sources

**Industry and standards**
- Agility Robotics, "Digit Moves Over 100,000 Totes in Commercial Deployment": https://www.agilityrobotics.com/content/digit-moves-over-100k-totes
- The Robot Report, Agility and GXO expansion: https://www.therobotreport.com/agility-gxo-logistics-plan-expanded-deployment-digit-humanoid/
- ISO 25785-1 project page: https://www.iso.org/standard/91469.html
- i-SCOOP, ISO 25785-1 explained: https://www.i-scoop.eu/iso-25785-1-explained-and-what-it-means-for-humanoid-robot-safety/
- Unitree G1 product page: https://www.unitree.com/g1/

**Research papers**
- Dao et al., Sim-to-Real Learning for Humanoid Box Loco-Manipulation: https://arxiv.org/abs/2310.03191
- Gu et al., Humanoid-Gym: https://arxiv.org/abs/2404.05695
- NVIDIA, GR00T N1: https://arxiv.org/abs/2503.14734; N1.6: https://research.nvidia.com/labs/gear/gr00t-n1_6/index.html
- Li et al., AMO (RSS 2025): https://arxiv.org/abs/2505.03738
- Zhang et al., FALCON: https://arxiv.org/abs/2505.06776
- ResMimic: https://arxiv.org/abs/2510.05070
- Kinematics-Aware Multi-Policy RL for Force-Capable Humanoid Loco-Manipulation: https://arxiv.org/abs/2511.21169
- Pro-HOI: https://arxiv.org/abs/2603.01126
- Load-aware RL lower body with kinematic upper body for box handling: https://arxiv.org/abs/2603.14308
- HLO-AMP: https://arxiv.org/abs/2611.05113
- Nav2 with a learned locomotion policy, on a wheeled quadruped: https://arxiv.org/abs/2510.23902
- Survey, Learning Embodied Intelligence from Physical Simulators and World Models: https://arxiv.org/abs/2507.00917
- Macenski et al., survey of ROS 2 mobile robotics algorithms: https://arxiv.org/abs/2307.15236

**Software documentation**
- gz_ros2_control (Jazzy): https://control.ros.org/jazzy/doc/gz_ros2_control/doc/index.html
- Gazebo DetachableJoint system: https://gazebosim.org/api/sim/8/detachablejoints.html
- Open Robotics forum, grasping in Gazebo Harmonic: https://discourse.openrobotics.org/t/how-to-let-robot-arm-grasp-object-in-gazebo-harmonic/48965
- Open Robotics forum, humanoids in Jazzy and Harmonic: https://discourse.openrobotics.org/t/humanoid-simulation-using-ros2-jazzy-and-gazebo-harmonic/51156
- Open Robotics forum, ROS 2 Gazebo humanoid projects: https://discourse.openrobotics.org/t/is-there-a-ros-2-gazebo-project-for-humanoids-robots/41094
- Nav2 MPPI controller: https://index.ros.org/p/nav2_mppi_controller/
- Foxglove ROS 2 guide: https://docs.foxglove.dev/docs/getting-started/frameworks/ros2
- rosbag2 MCAP storage (Jazzy): https://docs.ros.org/en/jazzy/p/rosbag2_storage_mcap/
- ros_gz compatibility table: https://github.com/gazebosim/ros_gz

Repository links are given in §8.
