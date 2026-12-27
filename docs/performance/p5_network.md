# A lossy link can delay a remote E-stop by seconds, so the stop must stay on the robot

Driving commands kept flowing with up to 200 ms of one-way delay. Packet loss did more harm: one E-stop request over DDS took 4.7 s, while the robot could walk 0.94 m. A network may carry a convenience stop, but never the only one.

## For remote driving, require at most 100 ms delay, 30 ms jitter and 1% loss

These values are our proposal, based on the points that we tested. Each value holds for one direction of the link.

| Requirement | Why |
|---|---|
| Delay of at most 100 ms | A remote stop then adds at most 2 cm of walking at 0.2 m/s |
| Jitter of at most 30 ms | The longest command gap stayed at 0.2 s, under the velocity gate's 0.3 s limit |
| Loss of at most 1% | The velocity gate did not stop the robot; at 5% the WebSocket path did |
| A hardware stop at the robot | No tested link bounds the time of a remote stop |

## Delay alone stopped nothing, but loss made the WebSocket path stutter

Each condition ran 60 s of driving at 20 commands per second. A gate stop means that no command arrived for 0.3 s, so the velocity gate stopped the robot.

| Impairment of each direction | DDS delivered | DDS gate stops | DDS longest gap | WebSocket delivered | WebSocket gate stops | WebSocket longest gap |
|---|---:|---:|---:|---:|---:|---:|
| None | 100% | 0 | 53 ms | 100% | 0 | 53 ms |
| 25 ms delay | 100% | 0 | 54 ms | 100% | 0 | 53 ms |
| 50 ms delay | 100% | 0 | 52 ms | 100% | 0 | 52 ms |
| 100 ms delay | 100% | 0 | 54 ms | 100% | 0 | 52 ms |
| 200 ms delay | 100% | 0 | 53 ms | 100% | 0 | 52 ms |
| 50 ms delay, 30 ms jitter | 88% | 0 | 161 ms | 88% | 0 | 196 ms |
| 25 ms delay, 1% loss | 99% | 0 | 102 ms | 99% | 0 | 152 ms |
| 25 ms delay, 5% loss | 95% | 0 | 152 ms | 88% | 4 | 1082 ms |
| 25 ms delay, 10% loss | 91% | 0 | 150 ms | 74% | 17 | 779 ms |

A missing command is not a fault by itself, because a newer one replaces it. The WebSocket runs over TCP, which holds back later data until a lost packet arrives again. That probably explains its longer gaps.

## A remote E-stop over DDS can take seconds when a packet is lost

The operator sent one request at a time for 40 s per condition. All 609 requests reached the safety supervisor. The table gives the time until the supervisor latched the stop.

| Impairment of each direction | DDS median | DDS longest | WebSocket median | WebSocket longest |
|---|---:|---:|---:|---:|
| None | 2 ms | 4 ms | 2 ms | 3 ms |
| 25 ms delay | 28 ms | 30 ms | 27 ms | 28 ms |
| 50 ms delay | 52 ms | 54 ms | 53 ms | 54 ms |
| 100 ms delay | 102 ms | 104 ms | 103 ms | 104 ms |
| 200 ms delay | 202 ms | 204 ms | 203 ms | 203 ms |
| 50 ms delay, 30 ms jitter | 50 ms | 108 ms | 73 ms | 159 ms |
| 25 ms delay, 1% loss | 28 ms | 1588 ms | 28 ms | 78 ms |
| 25 ms delay, 5% loss | 28 ms | 289 ms | 28 ms | 128 ms |
| 25 ms delay, 10% loss | 27 ms | 4689 ms | 28 ms | 597 ms |

**The medians hide rare long waits.** Each longest value is the worst of 25 to 38 requests, so the true worst case is probably longer. We suspect that DDS resends a lost request only after its next reliability heartbeat; we did not verify that.

## The mission heartbeat raised no false stop

The safety supervisor latches the stop when the mission manager is silent for 1.5 s. Over DDS with packet loss, the longest gap between two heartbeats was 0.6 s. No condition caused a false E-stop.

## After an E-stop reset, the operator must release the stick

The velocity gate ignores a source that kept sending during the stop until it pauses for 0.3 s. A reset therefore never restarts an old motion. A remote operator who holds the stick sees a robot that does not move.

## The rig tests the software path, not a real radio link

Two containers on one computer ran the real velocity gate, safety supervisor and Foxglove bridge, with a stub for the controllers. `tc netem` impaired both directions. DDS means the operator's ROS node with default Fast DDS settings; WebSocket means a client of the Foxglove bridge.

- **Not tested:** bandwidth, camera and LiDAR streams, encryption and authentication.
- **Not tested:** jitter and loss together, or loss in bursts as radio links have it.
- **Not tested:** CycloneDDS, which the real G1 uses.

[p5_network.json](p5_network.json) holds the figures of every condition. To repeat the study, build a tree and run the script:

```bash
tree="$(scripts/campaign_tree.sh netstudy)"
python3 src/hl_experiments/scripts/p5_network_study.py run --output build/netstudy --tree "$tree"
```
