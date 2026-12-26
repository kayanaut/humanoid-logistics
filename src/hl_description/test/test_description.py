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
Tests of the G1 description (WP0.3).

Variants and arguments expand, the 29 actuated joints and their limits, physically valid inertias
(with and without rotor armature), primitive-only collisions, Gazebo's URDF->SDF conversion, the
generated body in sync with its generator, the pinned pelvis height, the ros2_control block, and
the kinematics helpers against Pinocchio.
"""

import math
import pathlib
import shutil
import subprocess
import sys
import xml.etree.ElementTree as ET

from hl_description.urdf_model import inertia_problems, UrdfModel
import numpy as np
import pytest
import xacro
import yaml

PACKAGE = pathlib.Path(__file__).resolve().parent.parent
XACRO_FILE = PACKAGE / 'urdf' / 'g1.urdf.xacro'
ACTUATORS = yaml.safe_load((PACKAGE / 'config' / 'joint_actuators.yaml').read_text())['joints']
POSTURES = yaml.safe_load((PACKAGE / 'config' / 'postures.yaml').read_text())
STAND = POSTURES['postures']['stand']
PLANAR = yaml.safe_load((PACKAGE / 'config' / 'planar_base.yaml').read_text())['joints']
PHYSICS_DT = 0.001  # s, the Gazebo step (hl_gazebo/worlds)


def expand(**args):
    mappings = {k: (str(v).lower() if isinstance(v, bool) else str(v)) for k, v in args.items()}
    return xacro.process_file(str(XACRO_FILE), mappings=mappings).toxml()


@pytest.fixture(scope='module')
def model():
    return UrdfModel(expand(sim=False))


@pytest.fixture(scope='module')
def model_no_armature():
    return UrdfModel(expand(sim=False, armature=False))


@pytest.fixture(scope='module')
def sim_urdf():
    return expand(sim=True, controllers_file='/nonexistent/controllers.yaml')


def stand_q():
    return {name: STAND.get(name, 0.0) for name in ACTUATORS}


# --- variants ----------------------------------------------------------------------------------

@pytest.mark.parametrize('sim', [False, True])
@pytest.mark.parametrize('variant,world_attachment', [
    ('pinned', False), ('pinned', True), ('planar', False), ('floating', False),
    ('floating', True)])
def test_variants_expand(variant, world_attachment, sim):
    root = ET.fromstring(expand(variant=variant, world_attachment=world_attachment, sim=sim))
    weld = root.find("joint[@name='world_to_pelvis']")
    if variant == 'pinned' and world_attachment:
        assert root.find("link[@name='world']") is not None
        assert weld.get('type') == 'fixed'
        assert weld.find('child').get('link') == 'pelvis'
        z = float(weld.find('origin').get('xyz').split()[2])
        assert z == pytest.approx(POSTURES['pinned']['pelvis_height'])
    else:
        # The TF chain odom -> base_footprint -> pelvis belongs to hl_state_estimation.
        assert root.find("link[@name='world']") is None
        assert weld is None
    assert (root.find('ros2_control') is not None) == sim


def test_pelvis_height_override():
    root = ET.fromstring(expand(world_attachment=True, sim=False, pelvis_height=0.95))
    z = float(root.find("joint[@name='world_to_pelvis']/origin").get('xyz').split()[2])
    assert z == pytest.approx(0.95)


def test_planar_base_carries_the_pelvis():
    """Virtual x, y and yaw joints attach the pelvis to the world at standing height."""
    root = ET.fromstring(expand(variant='planar', world_attachment=True, sim=True,
                                base_pose='1.0 2.0 0.5'))
    chain = [(j.get('name'), j.get('type'), j.find('parent').get('link'),
              j.find('child').get('link'), j.find('axis').get('xyz'))
             for j in root.findall('joint') if j.get('name') in PLANAR]
    assert chain == [
        ('base_x_joint', 'prismatic', 'world', 'base_x_link', '1 0 0'),
        ('base_y_joint', 'prismatic', 'base_x_link', 'base_y_link', '0 1 0'),
        ('base_yaw_joint', 'continuous', 'base_y_link', 'pelvis', '0 0 1')]
    height = root.find("joint[@name='base_yaw_joint']/origin").get('xyz').split()[2]
    assert float(height) == pytest.approx(POSTURES['pinned']['pelvis_height'])

    driven = {j.get('name'): j for j in root.findall('ros2_control/joint')}
    assert set(driven) == {*ACTUATORS, *PLANAR}
    for name, start in zip(PLANAR, (1.0, 2.0, 0.5)):
        initial = driven[name].find("state_interface[@name='position']/param")
        assert float(initial.text) == start
        assert {c.get('name') for c in driven[name].findall('command_interface')} == {
            'position', 'velocity'}


def test_virtual_joints_exist_only_in_the_simulated_planar_robot():
    """The robot model of MoveIt and robot_state_publisher is the same in every variant."""
    planar = expand(variant='planar', world_attachment=False, sim=True)
    assert planar == expand(variant='pinned', world_attachment=False, sim=True)


@pytest.mark.parametrize('posture', ['stand', 'home'])
def test_planar_base_gains_are_stable_and_damped(posture):
    """
    The explicit 1 ms step must damp every mode of the robot on its virtual joints.

    The limit of stability is kd dt / I = 2; above 1 the velocity alternates between the steps.
    Until 2026-12-16 the test took the robot as one rigid body and missed a mode at 1.8: the waist
    and the hips give way within a step, so the yaw drive pushes against the pelvis alone.
    """
    pin = pytest.importorskip('pinocchio')
    model = pin.buildModelFromXML(expand(variant='planar', world_attachment=True, sim=True))
    q, damping = pin.neutral(model), np.zeros(model.nv)
    for index, name in enumerate(model.names):
        if name in ACTUATORS:
            q[model.joints[index].idx_q] = POSTURES['postures'][posture].get(name, 0.0)
        if name in ACTUATORS or name in PLANAR:
            damping[model.joints[index].idx_v] = {**ACTUATORS, **PLANAR}[name]['kd']
    inertia = np.triu(pin.crba(model, model.createData(), q))
    inertia += np.triu(inertia, 1).T
    modes = np.linalg.eigvals(np.linalg.solve(inertia, np.diag(damping))).real * PHYSICS_DT
    assert max(modes) < 0.5

    # Below the natural frequency of the drive the other joints hold: the robot moves as one body.
    for name, gains in PLANAR.items():
        index = model.joints[model.getJointId(name)].idx_v
        ratio = gains['kd'] / (2.0 * math.sqrt(gains['kp'] * inertia[index, index]))
        assert 0.9 < ratio < 1.4, name


def test_unsupported_variant_fails():
    with pytest.raises(Exception, match='hovering'):
        expand(variant='hovering')


# --- joints, mass, inertia ---------------------------------------------------------------------

def test_29_actuated_joints_with_limits(model):
    joints = model.actuated_joints
    assert len(joints) == 29
    assert [j.name for j in joints] == list(ACTUATORS)  # same order as joint_actuators.yaml
    for joint in joints:
        assert joint.kind == 'revolute', joint.name
        assert joint.lower < joint.upper, joint.name
        assert joint.effort > 0.0 and joint.velocity > 0.0, joint.name
        assert joint.lower <= STAND.get(joint.name, 0.0) <= joint.upper, joint.name


def test_total_mass(model, model_no_armature):
    assert model.total_mass == pytest.approx(33.34, abs=0.5)
    assert model.total_mass == pytest.approx(model_no_armature.total_mass)


@pytest.mark.parametrize('armature', [True, False])
def test_inertias_are_physical(armature):
    model = UrdfModel(expand(sim=False, armature=armature))
    for link in model.links.values():
        if link.mass > 0.0:
            assert not inertia_problems(link.inertia), (link.name, inertia_problems(link.inertia))


def test_armature_adds_rotor_inertia_about_each_axis(model, model_no_armature):
    for joint in model.actuated_joints:
        child = model.links[joint.child]
        base = model_no_armature.links[joint.child]
        axis = child.com[:3, :3].T @ (joint.axis / np.linalg.norm(joint.axis))
        added = axis @ (child.inertia - base.inertia) @ axis
        assert added == pytest.approx(ACTUATORS[joint.name]['armature'], rel=1e-3), joint.name


def test_explicit_pd_is_well_damped_with_armature(model, model_no_armature):
    """
    The HAL applies the PD torque explicitly once per physics step.

    The step is well inside the stability limit of explicit damping only with rotor armature:
    kd*dt/M_jj is at most ~0.05 with it, but up to ~0.55 (wrist roll) without it.
    """
    q = stand_q()
    poses, frames = model.forward_kinematics(q)
    poses0, frames0 = model_no_armature.forward_kinematics(q)
    worst = max(
        ACTUATORS[j]['kd'] * PHYSICS_DT /
        model.axis_inertia(j, link_poses=poses, joint_frames=frames) for j in ACTUATORS)
    worst0 = max(
        ACTUATORS[j]['kd'] * PHYSICS_DT /
        model_no_armature.axis_inertia(j, link_poses=poses0, joint_frames=frames0)
        for j in ACTUATORS)
    assert worst < 0.1
    assert worst0 > 0.3  # documents why armature is on by default


# --- collisions --------------------------------------------------------------------------------

def test_collisions_are_primitives(model):
    for link in model.links.values():
        for geometry in link.collisions:
            assert geometry.kind in ('box', 'sphere', 'cylinder'), link.name
    assert not model.links['logo_link'].collisions


def test_palm_pads(sim_urdf):
    root = ET.fromstring(sim_urdf)
    for side in ('left', 'right'):
        link = root.find(f"link[@name='{side}_rubber_hand']")
        names = [c.get('name') for c in link.findall('collision')]
        assert f'{side}_palm_pad' in names
        box = link.find(f"collision[@name='{side}_palm_pad']/geometry/box")
        size = [float(v) for v in box.get('size').split()]
        assert all(0.02 < s < 0.25 for s in size), size


def lowest_point(model, q, root_z):
    poses, _ = model.forward_kinematics(q)
    lowest = math.inf
    for name, link in model.links.items():
        for geometry in link.collisions:
            pose = poses[name] @ geometry.origin
            center, rot = pose[:3, 3], pose[:3, :3]
            if geometry.kind == 'sphere':
                z = center[2] - float(geometry.params['radius'])
            elif geometry.kind == 'box':
                half = np.array([float(v) for v in geometry.params['size'].split()]) / 2
                z = center[2] - float(np.abs(rot[2, :]) @ half)
            else:  # cylinder along its local z
                radius, length = float(geometry.params['radius']), float(geometry.params['length'])
                az = abs(rot[2, 2])
                z = center[2] - az * length / 2 - radius * math.sqrt(max(0.0, 1 - az * az))
            lowest = min(lowest, z)
    return root_z + lowest


def test_pinned_pelvis_height(model):
    """With the pelvis at pelvis_height, the feet clear the floor by foot_clearance."""
    clearance = lowest_point(model, stand_q(), POSTURES['pinned']['pelvis_height'])
    assert clearance == pytest.approx(POSTURES['pinned']['foot_clearance'], abs=5e-4)


@pytest.mark.parametrize('name', ['carry', 'carry_close'])
def test_the_carried_box_sits_level_between_the_palms(model, name):
    """carried_box in postures.yaml places the box for both carry postures."""
    loaded = UrdfModel(expand(sim=False, payload_mass=2.0))
    posture = POSTURES['postures'][name]
    poses, _ = loaded.forward_kinematics({name: posture.get(name, 0.0) for name in ACTUATORS})
    pads = []
    for side in ('left', 'right'):
        hand = f'{side}_rubber_hand'
        pad = next(item for item in loaded.links[hand].collisions if item.kind == 'box')
        pads.append((poses[hand] @ pad.origin)[:3, 3])
    for side in ('left', 'right'):
        pose = poses[f'carried_box_{side}']
        assert np.linalg.norm(pose[:3, 3] - (pads[0] + pads[1]) / 2) < 0.015, side
        assert np.abs(pose[:3, :3] - np.eye(3)).max() < 0.02, side
        assert loaded.links[f'carried_box_{side}'].mass == pytest.approx(1.0)
    assert loaded.total_mass == pytest.approx(model.total_mass + 2.0)


def test_the_close_posture_brings_the_box_back():
    loaded = UrdfModel(expand(sim=False, payload_mass=2.0))

    def box_x(name):
        posture = POSTURES['postures'][name]
        poses, _ = loaded.forward_kinematics({j: posture.get(j, 0.0) for j in ACTUATORS})
        return (poses['carried_box_left'][0, 3] + poses['carried_box_right'][0, 3]) / 2

    assert box_x('carry') - box_x('carry_close') == pytest.approx(0.10, abs=0.01)


def test_the_right_wrist_can_carry_the_whole_box(model):
    loaded = UrdfModel(expand(sim=False, payload_mass=2.0, payload_hands='right'))
    assert 'carried_box_left' not in loaded.links
    assert loaded.links['carried_box_right'].mass == pytest.approx(2.0)
    assert loaded.total_mass == pytest.approx(model.total_mass + 2.0)


def test_no_box_without_a_payload_mass(model):
    assert not [name for name in model.links if name.startswith('carried_box')]


# --- Gazebo ------------------------------------------------------------------------------------

@pytest.mark.skipif(shutil.which('gz') is None, reason='gz CLI not available')
def test_gz_sdf_conversion(tmp_path, sim_urdf):
    urdf = tmp_path / 'g1.urdf'
    urdf.write_text(expand(sim=True, world_attachment=True,
                           controllers_file='/nonexistent/controllers.yaml'))
    result = subprocess.run(['gz', 'sdf', '-p', str(urdf)], capture_output=True, text=True,
                            timeout=120)
    assert result.returncode == 0, result.stderr
    sdf = ET.fromstring(result.stdout)
    model = sdf.find('model')
    assert model.get('name') == 'g1_29dof'
    revolute = [j for j in model.findall('joint') if j.get('type') == 'revolute']
    assert len(revolute) == 29
    assert not model.findall('.//collision/geometry/mesh')
    sensors = {s.get('name'): s.get('type') for s in model.findall('.//sensor')}
    assert sensors == {'head_camera': 'rgbd_camera', 'mid360': 'gpu_lidar',
                       'imu_in_pelvis': 'imu'}
    plugins = [p.get('name') for p in model.findall('plugin')]
    assert 'gz_ros2_control::GazeboSimROS2ControlPlugin' in plugins
    # Lumped fixed links survive as frames, so sensor frames remain addressable.
    frames = {f.get('name') for f in model.findall('frame')}
    assert {'d435_link', 'mid360_link', 'imu_in_pelvis', 'camera_color_optical_frame'} <= frames
    # The palm pads are lumped into the wrist links and keep the SDF default friction (mu = 1).
    # hl_manipulation.contact.PALM_PAD_MU and the P1 contact tuning rely on this.
    pads = {c.get('name'): c for c in model.iter('collision') if 'palm_pad' in c.get('name')}
    assert sorted(pads) == [f'{side}_wrist_yaw_link_fixed_joint_lump__{side}_palm_pad_collision_1'
                            for side in ('left', 'right')]
    assert all(pad.find('surface') is None for pad in pads.values())


def test_sensor_switches():
    root = ET.fromstring(expand(sim=True, camera=False, lidar=False))
    names = {s.get('name') for s in root.findall('.//sensor')}
    assert 'head_camera' not in names and 'mid360' not in names
    assert 'imu_in_pelvis' in names


def test_camera_optical_frame(model):
    poses, _ = model.forward_kinematics()
    camera, optical = poses['d435_link'][:3, :3], poses['camera_color_optical_frame'][:3, :3]
    # REP 103 optical frame: z forward (camera x), x right (camera -y), y down (camera -z).
    assert np.allclose(optical[:, 2], camera[:, 0])
    assert np.allclose(optical[:, 0], -camera[:, 1])
    assert np.allclose(optical[:, 1], -camera[:, 2])


# --- ros2_control ------------------------------------------------------------------------------

def test_ros2_control_block(sim_urdf):
    root = ET.fromstring(sim_urdf)
    block = root.find('ros2_control')
    assert block.find('hardware/plugin').text.strip() == 'hl_gz_plugins/LowCmdSystem'
    joints = block.findall('joint')
    assert [j.get('name') for j in joints] == list(ACTUATORS)
    for joint in joints:
        name = joint.get('name')
        commands = [c.get('name') for c in joint.findall('command_interface')]
        states = [s.get('name') for s in joint.findall('state_interface')]
        assert commands == ['position', 'velocity', 'effort', 'kp', 'kd'], name
        assert states == ['position', 'velocity', 'effort'], name
        params = {p.get('name'): float(p.text) for p in joint.findall('param')}
        assert params['kp'] == pytest.approx(ACTUATORS[name]['kp'])
        assert params['kd'] == pytest.approx(ACTUATORS[name]['kd'])
        initial = joint.find("state_interface[@name='position']/param[@name='initial_value']")
        assert float(initial.text) == pytest.approx(STAND.get(name, 0.0))
    imu = block.find("sensor[@name='imu_in_pelvis']")
    assert len(imu.findall('state_interface')) == 10
    plugin = root.find("gazebo/plugin[@name='gz_ros2_control::GazeboSimROS2ControlPlugin']")
    assert [p.text for p in plugin.findall('parameters')] == ['/nonexistent/controllers.yaml']


def test_controllers_overrides_file():
    root = ET.fromstring(
        expand(sim=True, controllers_file='/a.yaml', controllers_overrides='/b.yaml'))
    plugin = root.find("gazebo/plugin[@name='gz_ros2_control::GazeboSimROS2ControlPlugin']")
    # gz_ros2_control passes each file as --params-file, in order: the overrides win.
    assert [p.text for p in plugin.findall('parameters')] == ['/a.yaml', '/b.yaml']


# --- generated files and vendored assets -------------------------------------------------------

def test_generated_body_is_in_sync():
    result = subprocess.run(
        [sys.executable, str(PACKAGE / 'scripts' / 'build_body_xacro.py'), '--check'],
        capture_output=True, text=True, timeout=120)
    assert result.returncode == 0, result.stdout + result.stderr


def test_vendored_assets_match_manifest():
    result = subprocess.run(
        [sys.executable, str(PACKAGE / 'scripts' / 'fetch_g1_assets.py'), '--verify'],
        capture_output=True, text=True, timeout=120)
    assert result.returncode == 0, result.stdout + result.stderr


# --- kinematics helpers against Pinocchio ------------------------------------------------------

def test_urdf_model_matches_pinocchio(model):
    pin = pytest.importorskip('pinocchio')
    pmodel = pin.buildModelFromXML(expand(sim=False))  # fixed base
    data = pmodel.createData()
    rng = np.random.default_rng(0)
    for trial in range(3):
        q = stand_q() if trial == 0 else {
            j.name: rng.uniform(0.7 * j.lower, 0.7 * j.upper) for j in model.actuated_joints}
        qv = pin.neutral(pmodel)
        for name, value in q.items():
            qv[pmodel.joints[pmodel.getJointId(name)].idx_q] = value
        mass_matrix = pin.crba(pmodel, data, qv)
        gravity = pin.computeGeneralizedGravity(pmodel, data, qv)
        poses, frames = model.forward_kinematics(q)
        for name in ACTUATORS:
            v = pmodel.joints[pmodel.getJointId(name)].idx_v
            mjj = model.axis_inertia(name, link_poses=poses, joint_frames=frames)
            tau = model.gravity_torque(name, link_poses=poses, joint_frames=frames)
            assert mjj == pytest.approx(mass_matrix[v, v], rel=1e-6, abs=1e-9), name
            assert tau == pytest.approx(gravity[v], rel=1e-6, abs=1e-6), name
