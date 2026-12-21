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
Static checks of joint ownership (architecture §6.3: every joint has exactly one owner).

For every locomotion mode in config/activation_sets.yaml, each set of co-active controllers
must claim each of the 29 actuated joints exactly once, and the controllers that leave and
enter in one switch_controller call must claim identical joints.
"""

import pathlib

from ament_index_python.packages import get_package_share_directory
import pytest
import yaml

CONFIG = pathlib.Path(__file__).resolve().parent.parent / 'config'
PLUGINS = pathlib.Path(__file__).resolve().parent.parent / 'hl_control_plugins.xml'
BROADCASTER_TYPES = {
    'joint_state_broadcaster/JointStateBroadcaster',
    'imu_sensor_broadcaster/IMUSensorBroadcaster',
}
JOINT_CONTROLLER_TYPES = {
    'hl_control/FreezeController',
    'hl_control/PolicyController',
    'hl_control/PlanarBaseController',
    'joint_trajectory_controller/JointTrajectoryController',
    'forward_command_controller/ForwardCommandController',
}


def load(path):
    return yaml.safe_load(pathlib.Path(path).read_text())


@pytest.fixture(scope='module')
def actuated_joints():
    share = pathlib.Path(get_package_share_directory('hl_description'))
    joints = list(load(share / 'config' / 'joint_actuators.yaml')['joints'])
    assert len(joints) == 29
    return joints


ACTIVATION = load(CONFIG / 'activation_sets.yaml')


class Mode:

    def __init__(self, name):
        self.name = name
        self.spec = ACTIVATION[name]
        self.params = load(CONFIG / self.spec['controllers_file'])
        cm = self.params['controller_manager']['ros__parameters']
        if 'extra_controllers_file' in self.spec:
            extra = load(CONFIG / self.spec['extra_controllers_file'])
            cm.update(extra.pop('controller_manager')['ros__parameters'])
            assert not set(extra) & set(self.params), 'a controller is configured twice'
            self.params.update(extra)
        self.update_rate = cm['update_rate']
        self.types = {
            key: value['type'] for key, value in cm.items() if isinstance(value, dict)}

    def controller_params(self, controller):
        return self.params.get(controller, {}).get('ros__parameters', {})

    def joints(self, controller):
        if self.types[controller] in BROADCASTER_TYPES:
            return []
        if self.types[controller] == 'hl_control/PolicyController':
            share = pathlib.Path(get_package_share_directory('hl_control'))
            bundle = load(share / 'policies' / 'Velocity-G1-History-v0' /
                          'agile_velocity.yaml')
            model = bundle['models']['Velocity-G1-History-v0']
            target = next(item for item in model['outputs'] if item['name'] == 'action_joint_pos')
            return target['element_names'][0]
        return list(self.controller_params(controller)['joints'])


@pytest.fixture(params=sorted(ACTIVATION), scope='module')
def mode(request):
    return Mode(request.param)


def test_controller_types_are_known(mode):
    known = BROADCASTER_TYPES | JOINT_CONTROLLER_TYPES
    assert set(mode.types.values()) <= known
    # The project's own controller types must be exported by this package.
    plugins = PLUGINS.read_text()
    for controller_type in mode.types.values():
        if controller_type.startswith('hl_control/'):
            assert f'name="{controller_type}"' in plugins


def test_every_controller_is_used(mode):
    used = set(mode.spec['broadcasters']) | set(mode.spec['inactive'])
    for members in mode.spec['sets'].values():
        used |= set(members)
    assert used == set(mode.types), 'declared and used controllers differ'
    assert mode.spec['initial'] in mode.spec['sets']


def test_broadcasters_claim_no_joints(mode):
    for controller in mode.spec['broadcasters']:
        assert mode.types[controller] in BROADCASTER_TYPES
        for member in mode.spec['sets'].values():
            assert controller not in member


def test_each_set_owns_every_joint_exactly_once(mode, actuated_joints):
    actuated_joints = actuated_joints + mode.spec.get('extra_joints', [])
    for set_name, members in mode.spec['sets'].items():
        owners = {}
        for controller in members:
            joints = mode.joints(controller)
            assert len(joints) == len(set(joints)), f'{controller} lists a joint twice'
            for joint in joints:
                assert joint in actuated_joints, f'{controller}: unknown joint {joint}'
                owners.setdefault(joint, []).append(controller)
        double = {j: c for j, c in owners.items() if len(c) > 1}
        unowned = [j for j in actuated_joints if j not in owners]
        assert not double, f'{mode.name}/{set_name}: joints with several owners: {double}'
        assert not unowned, f'{mode.name}/{set_name}: unowned (unpowered) joints: {unowned}'


def test_swaps_claim_identical_joints(mode):
    for leave, enter in mode.spec['swaps']:
        left_joints = sorted(j for c in leave for j in mode.joints(c))
        entered_joints = sorted(j for c in enter for j in mode.joints(c))
        assert left_joints == entered_joints, (leave, enter)
        # The swap must turn one valid set into another.
        sets = [set(members) for members in mode.spec['sets'].values()]
        assert any(set(leave) <= s and (s - set(leave)) | set(enter) in sets for s in sets), (
            leave, enter)


def test_rates(mode):
    assert mode.update_rate >= 500
    for controller in mode.types:
        rate = mode.controller_params(controller).get('update_rate', mode.update_rate)
        assert mode.update_rate % rate == 0, f'{controller}: {rate} Hz does not divide the CM rate'


def test_trajectory_controllers_send_position_and_velocity(mode):
    for controller, controller_type in mode.types.items():
        if controller_type == 'joint_trajectory_controller/JointTrajectoryController':
            params = mode.controller_params(controller)
            assert params['command_interfaces'] == ['position', 'velocity']
            assert params['state_interfaces'] == ['position', 'velocity']


def test_joint_states_follow_the_description_order(mode, actuated_joints):
    params = mode.controller_params('joint_state_broadcaster')
    assert params['joints'] == actuated_joints
    assert params['interfaces'] == ['position', 'velocity', 'effort']


def test_virtual_joints_stay_off_the_joint_states_topic(mode):
    """The robot model of MoveIt and robot_state_publisher has only the 29 real joints."""
    for controller, controller_type in mode.types.items():
        if (controller_type == 'joint_state_broadcaster/JointStateBroadcaster' and
                controller != 'joint_state_broadcaster'):
            params = mode.controller_params(controller)
            assert params['joints'] == mode.spec['extra_joints']
            assert params['use_local_topics'] is True


def test_step_test_controller_owns_all_joints(actuated_joints):
    params = load(CONFIG / 'step_test_controller.yaml')['step_test_controller']['ros__parameters']
    assert params['type'] == 'forward_command_controller/ForwardCommandController'
    assert params['interface_name'] == 'position'
    assert params['joints'] == actuated_joints
