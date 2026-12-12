#!/usr/bin/env python3
# Copyright 2026 The humanoid-logistics authors
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""
Spike (issue #1): test whether the pinned G1 can squeeze and lift a box in Gazebo.

    ros2 run hl_experiments squeeze_spike.py attempt --mode physics|assisted [--squeeze 0.04]
        [--csv attempts.csv] [--gif lift.gif]
    ros2 run hl_experiments squeeze_spike.py campaign --mode physics --seeds 0-19
        [--squeeze 0.04] [--csv attempts.csv] [--domain 90]

`attempt` works on a running simulation. Set `grasp_assist:=true` for assisted mode.
`campaign` starts one headless simulation per seed, runs one attempt, and stops it again.

One attempt scripts the arm motion without MoveIt or perception. It reads the box pose from
simulator ground truth and its size from `/hl/sim/scenario`. It solves palm poses, checks the
joint path against the cell, and plays it on `upper_body_trajectory_controller`.

The arm gains are low: shoulders and elbows use 20–90 N m/rad, and wrists use 4 N m/rad.
The script shifts each reference by load divided by stiffness for gravity, squeeze force, and box
weight. The palms shift by `--contact-offset` m towards the robot from each face centre.

In assisted mode, one Gazebo DetachableJoint anchors the box to the right wrist at contact.
The script releases the box after put-down.

The attempt succeeds when the box stays at least 0.08 m above its start through the hold.
It also must slip less than 0.02 m relative to the palms and stay within 15° of upright.
Each attempt appends one CSV row.
"""

import argparse
import csv
import datetime
import math
import os
import pathlib
import signal
import subprocess
import sys
import time

from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from controller_manager_msgs.srv import ListControllers, SwitchController
from hl_gazebo import scenario as scenario_lib
from hl_manipulation import robot_model
from hl_manipulation.kinematics import palm_targets, SIDES, UPPER_BODY_JOINTS
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import Image, JointState
from std_msgs.msg import Empty, String
from tf2_msgs.msg import TFMessage
from trajectory_msgs.msg import JointTrajectoryPoint
import yaml

FREEZE = ['arms_freeze_controller', 'waist_yaw_freeze_controller']
TRAJECTORY = 'upper_body_trajectory_controller'
LIFT = 0.10              # m, commanded lift
LIFT_SUCCESS = 0.08      # m, box rise that counts as lifted
SLIP_LIMIT = 0.02        # m, box motion relative to the palms during the hold
TILT_LIMIT = 15.0        # deg, box tilt from upright during the hold
ASSIST_LINKS = ('right_wrist_yaw_link',)
HOLD = 3.0               # s
SETTLE_TIME = 6.0        # s of simulation time: the grasp assist is released by 5 s
PATH_CLEARANCE = 0.0     # m, the joint path must not penetrate table or shelf
CSV_FIELDS = [
    'utc', 'seed', 'mode', 'box_kind', 'mass_kg', 'mu', 'table_top_m', 'squeeze_m', 'force_n',
    'contact_offset_m',
    'outcome', 'failure_mode', 'lift_m', 'slip_m', 'tilt_deg', 'max_arm_effort_nm',
    'max_wrist_effort_nm', 'path_clearance_m', 'duration_s', 'note',
]


def duration(seconds):
    return Duration(sec=int(seconds), nanosec=int((seconds % 1.0) * 1e9))


def append_csv(path, row):
    """Append one trial row, creating the parent directory and header when needed."""
    path = pathlib.Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    new = not path.exists() or path.stat().st_size == 0
    with path.open('a', newline='') as stream:
        writer = csv.DictWriter(stream, CSV_FIELDS)
        if new:
            writer.writeheader()
        writer.writerow({key: row.get(key, '') for key in CSV_FIELDS})


def yaw_tilt(quaternion):
    """Return (yaw, tilt from upright) [rad] of a geometry_msgs quaternion."""
    x, y, z, w = quaternion.x, quaternion.y, quaternion.z, quaternion.w
    yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    up_z = 1.0 - 2.0 * (x * x + y * y)  # z component of the box's z axis
    return yaw, math.acos(max(-1.0, min(1.0, up_z)))


class Attempt:
    """One scripted squeeze-and-lift on a running simulation."""

    def __init__(self, node, args):
        self.node, self.args = node, args
        self.kin = robot_model.upper_body_kinematics()
        self.kp = robot_model.default_kp(UPPER_BODY_JOINTS)
        self.joint_state = None
        self.box = None          # (position [3], yaw, tilt), world frame
        self.record = None       # hl_gazebo Scenario
        self.frames = []
        self.capture = False
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        node.create_subscription(JointState, '/joint_states', self.on_joint_state, 10)
        node.create_subscription(TFMessage, '/hl/sim/ground_truth/poses', self.on_poses, 10)
        node.create_subscription(String, '/hl/sim/scenario', self.on_scenario, latched)
        if args.gif:
            node.create_subscription(Image, '/hl/media_camera/image_raw', self.on_image, 5)
        self.attach = node.create_publisher(Empty, '/hl/grasp_assist/attach', 10)
        self.detach = node.create_publisher(Empty, '/hl/grasp_assist/detach', 10)
        self.list_client = node.create_client(
            ListControllers, '/controller_manager/list_controllers')
        self.switch_client = node.create_client(
            SwitchController, '/controller_manager/switch_controller')
        self.action = ActionClient(
            node, FollowJointTrajectory, f'/{TRAJECTORY}/follow_joint_trajectory')
        self.samples = []        # (sim time, box z, palm mid z, tilt, efforts)
        self.stage = 'start'
        self.trace = None
        if args.trace:
            self.trace = csv.writer(open(args.trace, 'w', newline=''))
            self.trace.writerow(['t', 'stage', 'box_z', 'palm_mid_z', 'palm_gap',
                                 'box_tilt_deg', *UPPER_BODY_JOINTS[1:]])

    # -- inputs --------------------------------------------------------------------------
    def on_joint_state(self, msg):
        self.joint_state = msg

    def on_poses(self, msg):
        for transform in msg.transforms:
            if self.record and transform.child_frame_id == self.record.box.name:
                t = transform.transform
                yaw, tilt = yaw_tilt(t.rotation)
                self.box = (np.array([t.translation.x, t.translation.y, t.translation.z]),
                            yaw, tilt)

    def on_scenario(self, msg):
        data = yaml.safe_load(msg.data)
        data['box'] = scenario_lib.Box(**data['box'])
        self.record = scenario_lib.Scenario(**data)

    def on_image(self, msg):
        if self.capture and msg.encoding in ('rgb8', 'bgr8'):
            frame = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
            frame = frame[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
            self.frames.append(frame[:, :, ::-1] if msg.encoding == 'bgr8' else frame.copy())

    def now(self):
        return self.node.get_clock().now().nanoseconds * 1e-9

    def spin_for(self, seconds, sample=True):
        end = self.now() + seconds
        while rclpy.ok() and self.now() < end:
            rclpy.spin_once(self.node, timeout_sec=0.02)
            if sample:
                self.sample()

    def wait_for(self, predicate, what, timeout=120.0):
        deadline = time.monotonic() + timeout
        while rclpy.ok() and not predicate():
            rclpy.spin_once(self.node, timeout_sec=0.1)
            if time.monotonic() > deadline:
                raise RuntimeError(f'no {what} after {timeout:.0f} s')

    def positions(self):
        named = dict(zip(self.joint_state.name, self.joint_state.position))
        return np.array([named[j] for j in UPPER_BODY_JOINTS])

    def efforts(self):
        named = dict(zip(self.joint_state.name, self.joint_state.effort))
        return {j: named.get(j, 0.0) for j in UPPER_BODY_JOINTS[1:]}

    def palm_mid_z(self):
        palms = self.kin.palms(self.positions())
        mid = (palms['left'].translation + palms['right'].translation) / 2.0
        return mid[2] + robot_model.pelvis_height()

    def sample(self):
        if self.box is not None and self.joint_state is not None:
            self.samples.append((self.now(), self.box[0][2], self.palm_mid_z(), self.box[2],
                                 self.efforts()))
            if self.trace is not None:
                palms = self.kin.palms(self.positions())
                gap = np.linalg.norm(palms['left'].translation - palms['right'].translation)
                efforts = self.efforts()
                self.trace.writerow([f'{self.now():.3f}', self.stage, f'{self.box[0][2]:.4f}',
                                     f'{self.samples[-1][2]:.4f}', f'{gap:.4f}',
                                     f'{math.degrees(self.box[2]):.1f}',
                                     *(f'{efforts[j]:.2f}' for j in UPPER_BODY_JOINTS[1:])])

    # -- controllers ---------------------------------------------------------------------
    def call(self, client, request):
        if not client.wait_for_service(timeout_sec=30.0):
            raise RuntimeError(f'{client.srv_name} is not available')
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=10.0)
        if not future.done():
            raise RuntimeError(f'{client.srv_name} did not answer')
        return future.result()

    def controller_states(self):
        response = self.call(self.list_client, ListControllers.Request())
        return {c.name: c.state for c in response.controller}

    def controllers_ready(self):
        states = self.controller_states()
        return (all(states.get(c) == 'active' for c in FREEZE)
                and states.get(TRAJECTORY) == 'inactive')

    def switch(self, activate, deactivate):
        request = SwitchController.Request(
            activate_controllers=list(activate), deactivate_controllers=list(deactivate),
            strictness=SwitchController.Request.STRICT, timeout=duration(5.0))
        if not self.call(self.switch_client, request).ok:
            raise RuntimeError(f'switch {deactivate} -> {activate} refused')

    def move(self, q, seconds, sample=True, stage=None):
        self.stage = stage or self.stage
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(UPPER_BODY_JOINTS)
        point = JointTrajectoryPoint(positions=[float(v) for v in q],
                                     velocities=[0.0] * len(q),
                                     time_from_start=duration(seconds))
        goal.trajectory.points.append(point)
        sent = self.action.send_goal_async(goal)
        rclpy.spin_until_future_complete(self.node, sent, timeout_sec=10.0)
        if not sent.done() or not sent.result().accepted:
            raise RuntimeError('the trajectory controller rejected a goal')
        result = sent.result().get_result_async()
        while rclpy.ok() and not result.done():
            rclpy.spin_once(self.node, timeout_sec=0.02)
            if sample:
                self.sample()
        # PATH_TOLERANCE errors are expected while the palms press on the box: the result only
        # ends the segment, the measurement decides the outcome.

    # -- plan ----------------------------------------------------------------------------
    def plan(self, q_start):
        """Return [(name, q)] for the stages, or raise RuntimeError('ik_failed: <stage>')."""
        position, yaw, _ = self.box
        size = np.array(self.record.box.size)
        pose = robot_model.to_pelvis([*position, yaw])
        squeeze = self.args.squeeze
        offset = {'contact_offset': self.args.contact_offset}
        stages = [
            ('above', {'standoff': 0.08, 'lift': 0.12}),
            ('pre_grasp', {'standoff': 0.05}),
            ('contact', {}),
            ('squeeze', {'squeeze': squeeze}),
            ('lift', {'squeeze': squeeze, 'lift': LIFT}),
            ('put_down', {'squeeze': squeeze, 'lift': 0.005}),
            ('release', {'standoff': 0.05}),
            ('retreat', {'standoff': 0.08, 'lift': 0.12}),
        ]
        plan, q = [], q_start
        for name, offsets in stages:
            result = self.kin.ik(
                palm_targets(pose, size, **offsets, **offset), q,
                free_normal_roll=False)
            if not result.success and name != 'squeeze':
                raise RuntimeError(f'ik_failed: {name}')
            # Squeeze targets lie inside the box; the best effort towards them is the command.
            q = result.q
            plan.append((name, q))
        return plan

    def path_clearance(self, waypoints):
        """Return the smallest arm distance to table and shelf along straight joint paths."""
        static, _ = robot_model.scenario_obstacles(self.record)
        robot = robot_model.robot_collision()
        posture = robot_model.posture('stand')
        worst = (math.inf, '', '')
        for (_, a), (name, b) in zip(waypoints, waypoints[1:]):
            for s in np.linspace(0.0, 1.0, 6)[1:]:
                positions = dict(posture)
                positions.update(zip(UPPER_BODY_JOINTS, a + s * (b - a)))
                worst = min(worst, robot.distances(positions, static, robot_model.ARM_LINKS)[0])
        return worst

    def settle(self, q_target, reference, rounds=4, gain=0.8):
        """Shift the reference until the measured joints reach q_target; return it."""
        for _ in range(rounds):
            self.spin_for(0.3)
            error = q_target - self.positions()
            error[0] = 0.0  # the waist holds well (kp 300)
            if np.max(np.abs(error)) < 0.005:
                break
            reference = reference + gain * error
            self.move(reference, 0.3)
        return reference

    def settle_height(self, q_target, reference, rounds=5, gain=0.8):
        """
        Shift the reference until both palms reach their height at q_target; return it.

        Only the palm heights are corrected (through the z rows of the palm Jacobians), so the
        correction does not fight the squeeze, which acts sideways.
        """
        wanted = self.kin.palms(q_target)
        for _ in range(rounds):
            self.spin_for(0.3)
            q = self.positions()
            palms = self.kin.palms(q)
            error = np.array([wanted[s].translation[2] - palms[s].translation[2] for s in SIDES])
            if np.max(np.abs(error)) < 0.003:
                break
            jacobian = np.vstack([self.kin.palm_jacobian(q, s)[2] for s in SIDES])
            jacobian[:, 0] = 0.0  # keep the waist
            reference = reference + gain * np.linalg.pinv(jacobian) @ error
            self.move(reference, 0.3)
        return reference

    def carried(self, q, mass, local_points):
        """Return the gravity-compensated reference for the assisted primary wrist."""
        weight = np.array([0.0, 0.0, -9.81 * mass / len(ASSIST_LINKS)])
        point_forces = []
        for link in ASSIST_LINKS:
            frame = self.kin.frame(q, link)
            centre = frame.translation + frame.rotation @ local_points[link]
            point_forces.append((link, centre, weight))
        return self.kin.pd_setpoint(q, self.kp, point_forces=point_forces)

    def command(self, q, squeeze_force=0.0, load=None):
        """
        Return the references that hold the palms at q under gravity, squeeze and load.

        squeeze_force [N]: the box pushes each palm outward (along -z of the palm frame).
        load: {side: (kg of box weight that the palm carries, lever)}; lever is the vector from
        the palm to where that weight acts, in the palm frame.
        """
        palms = self.kin.palms(q)
        wrenches = {}
        for side in SIDES:
            rotation = palms[side].rotation
            force = -squeeze_force * rotation[:, 2]
            moment = np.zeros(3)
            if load and side in load:
                mass, lever = load[side]
                weight = np.array([0.0, 0.0, -9.81 * mass])
                force = force + weight
                moment = np.cross(rotation @ lever, weight)
            wrenches[side] = np.concatenate([force, moment])
        return self.kin.pd_setpoint(q, self.kp, wrenches)

    def lever(self, q_contact, side, centre):
        """Return the vector from a palm to a point, in the palm frame at q_contact."""
        palm = self.kin.palms(q_contact)[side]
        return palm.rotation.T @ (centre - palm.translation)

    # -- run -----------------------------------------------------------------------------
    def run(self):
        started = time.monotonic()
        row = {'utc': datetime.datetime.now(datetime.timezone.utc).isoformat(timespec='seconds'),
               'mode': self.args.mode, 'squeeze_m': self.args.squeeze,
               'force_n': self.args.force, 'contact_offset_m': self.args.contact_offset}
        self.wait_for(lambda: self.record is not None, '/hl/sim/scenario')
        box = self.record.box
        row.update(seed=self.record.seed, box_kind=box.kind, mass_kg=box.mass, mu=box.mu,
                   table_top_m=self.record.table_top)
        self.wait_for(lambda: self.joint_state is not None and self.box is not None,
                      'joint states and ground truth')
        self.wait_for(lambda: self.now() > SETTLE_TIME, f'{SETTLE_TIME} s of simulation time')
        self.wait_for(lambda: self.controllers_ready(), 'active freeze controllers and a loaded '
                      'trajectory controller')
        q_start = self.positions()
        z0 = self.box[0][2]
        try:
            plan = self.plan(q_start)
        except RuntimeError as error:
            return self.finish(row, started, 'failure', str(error).split(':')[0], note=str(error))
        clearance = self.path_clearance([('start', q_start), *plan, ('home', q_start)])
        row['path_clearance_m'] = round(clearance[0], 4)
        if clearance[0] < PATH_CLEARANCE:
            return self.finish(row, started, 'failure', 'path_collision',
                               note=f'{clearance[1]} / {clearance[2]}')
        q = dict(plan)
        force, mass = self.args.force, self.record.box.mass
        stages = {name: self.command(value) for name, value in plan}
        stages['squeeze'] = self.command(q['squeeze'], force)
        centre = robot_model.to_pelvis([*self.box[0], self.box[1]]).translation
        if self.args.mode == 'physics':
            # Friction carries the box: both palms squeeze and each carries half the weight.
            # The weight acts in the face plane, level with the box centre.
            load = {}
            for side in SIDES:
                lever = self.lever(q['contact'], side, centre)
                load[side] = (mass / 2.0, np.array([lever[0], lever[1], 0.0]))
            for name in ('lift', 'put_down'):
                stages[name] = self.command(q[name], force, load)
        else:
            # One fixed joint at each wrist keeps the box constrained by both palms and splits
            # the payload. Joined bodies no longer touch in DART, so a squeeze would push the
            # palms into the box: hold the contact pose instead.
            local_points = {}
            for link in ASSIST_LINKS:
                frame = self.kin.frame(q['contact'], link)
                local_points[link] = frame.rotation.T @ (centre - frame.translation)
            stages['attached'] = self.carried(q['contact'], mass, local_points)
            for name in ('lift', 'put_down'):
                stages[name] = self.carried(q[name], mass, local_points)
        home = self.command(q_start)
        self.switch(activate=[TRAJECTORY], deactivate=FREEZE)
        self.capture = bool(self.args.gif)
        try:
            self.move(stages['above'], 2.5, stage='above')
            self.settle(q['above'], stages['above'])
            self.move(stages['pre_grasp'], 1.0, stage='pre_grasp')
            # The low arm gains leave errors of a few centimetres that the models of gravity
            # do not explain. Correct them in free space, next to the box, and carry the
            # correction into the contact stages, where a correction would fight the squeeze.
            bias = self.settle(q['pre_grasp'], stages['pre_grasp']) - stages['pre_grasp']
            for name in ('contact', 'squeeze', 'lift', 'put_down'):
                stages[name] = stages[name] + bias
            self.move(stages['contact'], 1.0, stage='contact')
            if self.args.mode == 'physics':
                self.move(stages['squeeze'], 1.0, stage='squeeze')
                self.spin_for(0.3)
            else:
                # The assist replaces the squeeze: fix the box where the palms touch it.
                self.spin_for(0.3)
                self.attach.publish(Empty())
                self.spin_for(0.3)
                self.move(stages['attached'] + bias, 0.5, stage='attached')
            self.move(stages['lift'], 1.5, stage='lift')
            self.settle_height(q['lift'], stages['lift'])
            self.samples = []
            self.stage = 'hold'
            self.spin_for(HOLD)
            hold = list(self.samples)
            self.move(stages['put_down'], 1.5, stage='put_down')
            if self.args.mode == 'assisted':
                self.detach.publish(Empty())
                self.spin_for(0.3)
            self.move(stages['release'], 1.0, stage='release')
            self.move(stages['retreat'], 1.0, stage='retreat')
            self.move(home, 2.0, stage='home')
        finally:
            self.capture = False
            self.switch(activate=FREEZE, deactivate=[TRAJECTORY])
        return self.evaluate(row, started, z0, hold)

    def evaluate(self, row, started, z0, hold):
        if not hold:
            return self.finish(row, started, 'failure', 'no_samples')
        box_z = np.array([s[1] for s in hold])
        palm_z = np.array([s[2] for s in hold])
        relative = box_z - palm_z
        lift = float(box_z[-1] - z0)
        slip = float(np.max(np.abs(relative - relative[0])))
        tilt = math.degrees(max(s[3] for s in hold))
        arm = [j for j in UPPER_BODY_JOINTS[1:] if 'wrist' not in j]
        wrist = [j for j in UPPER_BODY_JOINTS[1:] if 'wrist' in j]
        row.update(lift_m=round(lift, 4), slip_m=round(slip, 4), tilt_deg=round(tilt, 1),
                   max_arm_effort_nm=round(max(abs(s[4][j]) for s in hold for j in arm), 2),
                   max_wrist_effort_nm=round(max(abs(s[4][j]) for s in hold for j in wrist), 2))
        if lift >= LIFT_SUCCESS and slip < SLIP_LIMIT and tilt <= TILT_LIMIT:
            return self.finish(row, started, 'success', '')
        if box_z.max() - z0 < 0.02:
            mode = 'no_lift'          # the palms slid up the faces
        elif lift < box_z.max() - z0 - 0.05:
            mode = 'dropped'          # rose, then fell during the hold
        elif lift < LIFT_SUCCESS:
            mode = 'partial_lift'
        else:
            mode = 'slipped'
        if tilt > TILT_LIMIT:
            mode = 'tilted' if mode == 'slipped' and slip < SLIP_LIMIT else mode + '+tilted'
        return self.finish(row, started, 'failure', mode)

    def finish(self, row, started, outcome, failure_mode, note=''):
        row.update(outcome=outcome, failure_mode=failure_mode, note=note,
                   duration_s=round(time.monotonic() - started, 1))
        if self.args.csv:
            append_csv(self.args.csv, row)
        if self.args.gif and self.frames:
            write_gif(self.frames, self.args.gif)
        print(yaml.safe_dump(row, sort_keys=False), flush=True)
        return row


def write_gif(frames, path, every=1, scale=0.75):
    from PIL import Image as PilImage
    images = []
    for frame in frames[::every]:
        image = PilImage.fromarray(frame)
        if scale != 1.0:
            image = image.resize((int(image.width * scale), int(image.height * scale)))
        images.append(image.convert('P', palette=PilImage.Palette.ADAPTIVE, colors=128))
    images[0].save(path, save_all=True, append_images=images[1:], duration=100, loop=0,
                   optimize=True)
    print(f'wrote {path} ({len(images)} frames)', flush=True)


def attempt_main(args):
    rclpy.init()
    node = rclpy.create_node('hl_squeeze_spike',
                             parameter_overrides=[Parameter('use_sim_time', value=True)])
    try:
        row = Attempt(node, args).run()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0 if row.get('outcome') in ('success', 'failure') else 1


def seeds(text):
    result = []
    for part in text.split(','):
        low, _, high = part.partition('-')
        result.extend(range(int(low), int(high or low) + 1))
    return result


def stop(process):
    if process.poll() is None:
        # Let ros2 launch forward one interrupt to its children. A process-group signal causes
        # recorder and ROS nodes to receive duplicate interrupts during their cleanup handlers.
        process.send_signal(signal.SIGINT)
        try:
            process.wait(timeout=20)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()


def campaign_main(args):
    log_dir = pathlib.Path(args.log_dir)
    log_dir.mkdir(parents=True, exist_ok=True)
    for index, seed in enumerate(seeds(args.seeds)):
        domain = args.domain + index % 10
        env = dict(os.environ, ROS_DOMAIN_ID=str(domain),
                   GZ_PARTITION=f'hl_spike_{args.mode}_{seed}')
        assisted = 'true' if args.mode == 'assisted' else 'false'
        sim_cmd = ['ros2', 'launch', 'hl_bringup', 'sim.launch.py', 'headless:=true',
                   'foxglove:=false', 'record:=false', f'camera:={args.camera}', 'lidar:=false',
                   f'seed:={seed}', f'grasp_assist:={assisted}']
        attempt_cmd = [sys.executable, os.path.abspath(__file__), 'attempt', '--mode', args.mode,
                       '--squeeze', str(args.squeeze), '--force', str(args.force),
                       '--contact-offset', str(args.contact_offset),
                       '--csv', str(args.csv)]
        print(f'[{index + 1}] seed {seed}, mode {args.mode}', flush=True)
        with open(log_dir / f'sim_{args.mode}_{seed}.log', 'w') as sim_log, \
                open(log_dir / f'attempt_{args.mode}_{seed}.log', 'w') as attempt_log:
            sim = subprocess.Popen(sim_cmd, env=env, stdout=sim_log, stderr=subprocess.STDOUT,
                                   start_new_session=True)
            try:
                result = subprocess.run(attempt_cmd, env=env, stdout=attempt_log,
                                        stderr=subprocess.STDOUT, timeout=args.timeout)
                if result.returncode != 0:
                    print(f'  attempt exited with {result.returncode}', flush=True)
            except subprocess.TimeoutExpired:
                print('  attempt timed out', flush=True)
                append_csv(args.csv, {'seed': seed, 'mode': args.mode, 'outcome': 'failure',
                                      'failure_mode': 'timeout', 'squeeze_m': args.squeeze,
                                      'force_n': args.force,
                                      'contact_offset_m': args.contact_offset})
            finally:
                stop(sim)
        time.sleep(3.0)
    return 0


def main():
    parser = argparse.ArgumentParser(description=__doc__.strip().splitlines()[0])
    sub = parser.add_subparsers(dest='command', required=True)
    for name in ('attempt', 'campaign'):
        p = sub.add_parser(name)
        p.add_argument('--mode', choices=['physics', 'assisted'], required=True)
        p.add_argument('--squeeze', type=float, default=0.0,
                       help='palm targets this far inside each face [m]')
        p.add_argument('--force', type=float, default=40.0,
                       help='squeeze force per palm [N], set through the PD references')
        p.add_argument('--contact-offset', type=float, default=0.02,
                       help='contact point along the face, away from the robot [m]')
        p.add_argument('--csv', default='squeeze_spike.csv')
    sub.choices['attempt'].add_argument('--gif', help='write a GIF of the media camera here')
    sub.choices['attempt'].add_argument('--trace', help='write every sample to this CSV')
    campaign = sub.choices['campaign']
    campaign.add_argument('--seeds', default='0-19', help='for example 0-19 or 0,3,5-7')
    campaign.add_argument('--domain', type=int, default=90)
    campaign.add_argument('--timeout', type=float, default=240.0, help='per attempt [s]')
    campaign.add_argument('--camera', default='false', choices=['true', 'false'])
    campaign.add_argument('--log-dir', default='squeeze_spike_logs')
    args = parser.parse_args(remove_ros_args(args=sys.argv)[1:])
    return attempt_main(args) if args.command == 'attempt' else campaign_main(args)


if __name__ == '__main__':
    sys.exit(main())
