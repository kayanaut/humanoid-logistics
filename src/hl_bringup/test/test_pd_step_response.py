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
PD step response of all 29 joints through the HAL (gate G0, WP0.4).

The robot is pinned with its feet well above the floor (stepped ankles must not touch it). All
29 joints are handed from the freeze controllers to a position ForwardCommandController in one
STRICT switch. Each joint in turn steps by delta and back while the others hold the 'stand'
posture. The measured response is compared with the second-order model of the motor PD loop on
the same URDF: the composite inertia M_jj about the joint axis (rotor armature included), the
joint's default kp/kd, and the gravity sag tau_g/kp at the target pose.

Pass, per joint:
  final value within max(10 mrad, 20 % of delta) of the prediction, and back within the same
  tolerance of the starting position after the return step;
  10-90 % rise time within 0.5x..2x of the prediction;
  overshoot at most 10 points above the prediction;
  settled into the 5 % band within 2x the predicted time + 0.1 s;
  peak |tau| below the effort limit (the HAL did not saturate).
Evidence: $HL_EVIDENCE_DIR/step_response/{report.md, results.json, <joint>.csv}.
"""

import json
import math
import os
import sys
import unittest

from launch import LaunchDescription
import launch_testing.actions
import numpy as np
import pytest
import rclpy
from std_msgs.msg import Float64MultiArray
import xacro

sys.path.insert(0, os.path.dirname(__file__))
from sim_test_utils import (  # noqa: E402, I100
    activation_sets, actuators, evidence_dir, include_sim, share, SimClient, spawn_controller,
    stand_posture)

from hl_description.urdf_model import UrdfModel  # noqa: E402, I100

PELVIS_HEIGHT = 0.95  # m: feet ~16 cm above the floor
MAX_STEP = 0.2  # rad
BAND = 0.05  # settling band, fraction of the step
PRE_WINDOW = 0.3  # s of simulation before each step


@pytest.mark.launch_test
def generate_test_description():
    return LaunchDescription([
        include_sim(camera=False, lidar=False, pelvis_height=PELVIS_HEIGHT,
                    world=share('hl_gazebo') / 'worlds' / 'cell.sdf'),
        launch_testing.actions.ReadyToTest(),
    ])


# --- model ---------------------------------------------------------------------------------

def load_model():
    urdf = share('hl_description') / 'urdf' / 'g1.urdf.xacro'
    return UrdfModel(xacro.process_file(str(urdf), mappings={'sim': 'false'}).toxml())


def second_order(m, kp, kd, t):
    """Return the unit step response of m x'' + kd x' + kp x = kp u, from rest at 0."""
    wn = math.sqrt(kp / m)
    zeta = kd / (2.0 * math.sqrt(kp * m))
    if zeta < 1.0:
        wd = wn * math.sqrt(1.0 - zeta * zeta)
        return 1.0 - np.exp(-zeta * wn * t) * (
            np.cos(wd * t) + zeta / math.sqrt(1.0 - zeta * zeta) * np.sin(wd * t))
    # Over-damped or critical: integrate numerically.
    x = v = 0.0
    out = np.empty_like(t)
    dt = t[1] - t[0]
    for i in range(len(t)):
        out[i] = x
        a = (kp * (1.0 - x) - kd * v) / m
        v += a * dt
        x += v * dt
    return out


def metrics(t, r):
    """Rise time (10-90 %), overshoot [%] and 5 % settling time of a normalised response r(t)."""
    def crossing(level):
        idx = np.nonzero(r >= level)[0]
        if len(idx) == 0:
            return math.nan
        i = idx[0]
        if i == 0:
            return float(t[0])
        return float(t[i - 1] + (level - r[i - 1]) * (t[i] - t[i - 1]) / (r[i] - r[i - 1]))
    outside = np.nonzero(np.abs(r - 1.0) > BAND)[0]
    settle = float(t[outside[-1] + 1]) if len(outside) and outside[-1] + 1 < len(t) else (
        math.nan if len(outside) else 0.0)
    return {'rise': crossing(0.9) - crossing(0.1),
            'overshoot': max(0.0, float(np.max(r)) - 1.0) * 100.0,
            'settle': settle}


def predict(model, joint, kp, kd, q, step, target):
    """Predicted final position and response metrics of a step of `joint` to `target`."""
    poses, frames = model.forward_kinematics(q)
    m = model.axis_inertia(joint, link_poses=poses, joint_frames=frames)
    final = target
    for _ in range(3):  # gravity sag at the final pose
        q = dict(q, **{joint: final})
        poses, frames = model.forward_kinematics(q)
        final = target - model.gravity_torque(joint, link_poses=poses, joint_frames=frames) / kp
    t = np.linspace(0.0, 10.0, 20001)
    result = metrics(t, second_order(m, kp, kd, t))
    result.update({'final': final, 'm': m, 'fn': math.sqrt(kp / m) / (2 * math.pi),
                   'zeta': kd / (2.0 * math.sqrt(kp * m))})
    return result


def choose_step(joint, stand, kp):
    upper, lower = joint.upper - stand, stand - joint.lower
    sign = 1.0 if upper >= lower else -1.0
    return sign * min(MAX_STEP, 0.5 * joint.effort / kp, 0.5 * max(upper, lower))


# --- test ----------------------------------------------------------------------------------

class TestPdStepResponse(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.client = SimClient('pd_step_test')

    @classmethod
    def tearDownClass(cls):
        cls.client.destroy()
        rclpy.shutdown()

    def sim_time(self):
        msg = self.client.latest
        return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9 if msg else 0.0

    def spin_sim(self, seconds):
        start = self.sim_time()
        if not self.client.spin_until(lambda: self.sim_time() - start >= seconds,
                                      10 * seconds + 30, 0.002):
            raise TimeoutError('simulation time does not advance')

    def window(self, start, end):
        samples = [m for m in self.client.joint_states
                   if start <= m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 <= end]
        t = np.array([m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 for m in samples])
        return t, samples

    def test_step_response(self):
        client = self.client
        sets = activation_sets()
        initial = sets['sets'][sets['initial']]
        client.wait_for_states({**{n: 'active' for n in initial + sets['broadcasters']},
                                **{n: 'inactive' for n in sets['inactive']}})
        result = spawn_controller(
            'step_test_controller', '--inactive', '--param-file',
            str(share('hl_control') / 'config' / 'step_test_controller.yaml'))
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)

        publisher = client.node.create_publisher(
            Float64MultiArray, '/step_test_controller/commands', 10)
        stand = stand_posture()
        names = list(stand)
        baseline = [stand[n] for n in names]
        self.assertTrue(client.spin_until(lambda: client.latest is not None, 60))
        # The freeze controllers hand all 29 joints over in one STRICT switch.
        self.assertTrue(client.switch(activate=['step_test_controller'], deactivate=initial))
        self.assertTrue(client.spin_until(lambda: publisher.get_subscription_count() > 0, 30))

        def command(values):
            publisher.publish(Float64MultiArray(data=[float(v) for v in values]))

        command(baseline)
        self.spin_sim(2.0)

        model = load_model()
        config = actuators()
        out = evidence_dir('step_response')
        results = []
        for index, name in enumerate(names):
            kp, kd = config[name]['kp'], config[name]['kd']
            joint = model.joints[name]
            delta = choose_step(joint, stand[name], kp)
            client.joint_states = []
            client.record = True
            self.spin_sim(PRE_WINDOW)
            pre_t, pre = self.window(0.0, math.inf)
            q_pre = {n: float(np.mean([m.position[i] for m in pre])) for i, n in enumerate(names)}
            target = list(baseline)
            target[index] += delta
            prediction = predict(model, name, kp, kd, dict(q_pre), delta, target[index])
            hold = min(6.0, max(1.5, 1.5 * prediction['settle'] + 0.3))
            t_step = self.sim_time()
            command(target)
            self.spin_sim(hold)
            t_back = self.sim_time()
            command(baseline)
            self.spin_sim(hold)
            client.record = False
            results.append(self.evaluate(
                name, index, delta, hold, prediction, q_pre[name], t_step, t_back,
                joint.effort, out))
            print(f"{name}: {'PASS' if results[-1]['passed'] else 'FAIL'} "
                  f"{results[-1]['problems']}", flush=True)

        self.assertTrue(client.switch(activate=initial, deactivate=['step_test_controller']))
        write_report(out, results)
        failed = {r['joint']: r['problems'] for r in results if not r['passed']}
        self.assertFalse(failed, json.dumps(failed, indent=1))

    def evaluate(self, name, index, delta, hold, prediction, q_pre, t_step, t_back, limit, out):
        t_up, up = self.window(t_step, t_back)
        t_down, down = self.window(t_back, t_back + hold)
        q_up = np.array([m.position[index] for m in up])
        tau = np.array([m.effort[index] for m in up + down])
        tail = max(3, len(q_up) // 10)
        final = float(np.mean(q_up[-tail:]))
        back = float(np.mean([m.position[index] for m in down][-tail:]))
        measured = metrics(t_up - t_step, (q_up - q_pre) / (final - q_pre))
        tolerance = max(0.01, 0.2 * abs(delta))
        result = {
            'joint': name, 'delta': delta, 'hold': hold, 'm': prediction['m'],
            'fn': prediction['fn'], 'zeta': prediction['zeta'],
            'final_pred': prediction['final'], 'final': final, 'q_pre': q_pre, 'back': back,
            'rise_pred': prediction['rise'], 'rise': measured['rise'],
            'overshoot_pred': prediction['overshoot'], 'overshoot': measured['overshoot'],
            'settle_pred': prediction['settle'], 'settle': measured['settle'],
            'tau_peak': float(np.max(np.abs(tau))), 'tau_limit': limit,
        }
        problems = []
        if abs(final - prediction['final']) > tolerance:
            problems.append(f"final {final:.4f} vs {prediction['final']:.4f}")
        if abs(back - q_pre) > tolerance:
            problems.append(f'return {back:.4f} vs {q_pre:.4f}')
        ratio = measured['rise'] / prediction['rise']
        if not 0.5 <= ratio <= 2.0:
            problems.append(f'rise ratio {ratio:.2f}')
        if measured['overshoot'] > prediction['overshoot'] + 10.0:
            problems.append(f"overshoot {measured['overshoot']:.1f} %")
        if not measured['settle'] <= 2.0 * prediction['settle'] + 0.1:
            problems.append(f"settle {measured['settle']:.3f} s")
        if result['tau_peak'] >= 0.999 * limit:
            problems.append(f"torque {result['tau_peak']:.1f} N m at the limit")
        result['problems'] = problems
        result['passed'] = not problems
        with open(out / f'{name}.csv', 'w') as f:
            f.write('t,q,dq,tau\n')
            for m in up + down:
                stamp = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 - t_step
                f.write(f'{stamp:.4f},{m.position[index]:.6f},{m.velocity[index]:.6f},'
                        f'{m.effort[index]:.4f}\n')
        return result


def write_report(out, results):
    (out / 'results.json').write_text(json.dumps(results, indent=1))
    passed = sum(r['passed'] for r in results)
    lines = [
        '# PD step response through hl_gz_lowcmd_system',
        '',
        f'{passed}/{len(results)} joints pass. Pinned at pelvis height {PELVIS_HEIGHT} m, '
        'default kp/kd, rotor armature on, physics 1 kHz, controller_manager 500 Hz. '
        'Prediction: second-order model with M_jj from the URDF (hl_description.urdf_model, '
        'cross-checked against Pinocchio) and the gravity sag at the target pose.',
        '',
        '| joint | step [rad] | M_jj [kg m²] | f_n [Hz] | ζ | final err [mrad] '
        '| rise pred/meas [ms] | overshoot pred/meas [%] | settle pred/meas [s] '
        '| peak τ / limit | result |',
        '|---|---|---|---|---|---|---|---|---|---|---|',
    ]
    for r in results:
        lines.append(
            f"| {r['joint']} | {r['delta']:+.3f} | {r['m']:.4f} | {r['fn']:.2f} "
            f"| {r['zeta']:.2f} | {1000 * (r['final'] - r['final_pred']):+.1f} "
            f"| {1000 * r['rise_pred']:.0f} / {1000 * r['rise']:.0f} "
            f"| {r['overshoot_pred']:.1f} / {r['overshoot']:.1f} "
            f"| {r['settle_pred']:.2f} / {r['settle']:.2f} "
            f"| {r['tau_peak']:.1f} / {r['tau_limit']:.0f} "
            f"| {'pass' if r['passed'] else 'FAIL: ' + '; '.join(r['problems'])} |")
    (out / 'report.md').write_text('\n'.join(lines) + '\n')
