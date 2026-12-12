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
Upper-body kinematics of the pinned G1 for two-handed box grasps.

The model is the robot URDF with the pelvis as fixed root. Legs, waist roll and waist pitch are
locked at a posture, so 15 joints stay free: waist yaw and the two 7-joint arms. Each hand gets
a *palm frame*, derived from its palm-pad collision box: the origin lies on the pad surface that
faces the box, z points into the box, and x points along the fingers.

All poses are expressed in the pelvis frame unless a name says otherwise.
"""

from dataclasses import dataclass
import math
import xml.etree.ElementTree as ET

import numpy as np
import pinocchio as pin

WAIST_YAW = 'waist_yaw_joint'
ARM_JOINTS = {
    side: [f'{side}_{name}_joint' for name in (
        'shoulder_pitch', 'shoulder_roll', 'shoulder_yaw', 'elbow',
        'wrist_roll', 'wrist_pitch', 'wrist_yaw')]
    for side in ('left', 'right')
}
UPPER_BODY_JOINTS = [WAIST_YAW, *ARM_JOINTS['left'], *ARM_JOINTS['right']]
SIDES = ('left', 'right')
HAND_LINK = {side: f'{side}_rubber_hand' for side in SIDES}


def _origin(element):
    origin = element.find('origin')
    xyz = [float(v) for v in origin.get('xyz', '0 0 0').split()]
    rpy = [float(v) for v in origin.get('rpy', '0 0 0').split()]
    return pin.SE3(pin.rpy.rpyToMatrix(*rpy), np.array(xyz))


def palm_frames_from_urdf(urdf_xml):
    """
    Return {side: (parent link, SE3 of the palm frame in that link)} from the palm pads.

    The pad box is attached to the link that carries the rubber hand. Its thinnest axis is the
    palm normal; the sign is chosen so that the normal points towards the robot's midline in the
    hand's own frame (-y for the left hand, +y for the right). The longest axis gives the finger
    direction, signed to point away from the wrist (+x of the hand frame).
    """
    root = ET.fromstring(urdf_xml)
    frames = {}
    for side in SIDES:
        for link in root.findall('link'):
            pad = link.find(f"collision[@name='{side}_palm_pad']")
            if pad is None:
                continue
            size = np.array([float(v) for v in pad.find('geometry/box').get('size').split()])
            pad_pose = _origin(pad)
            axes = pad_pose.rotation
            thin = int(np.argmin(size))
            long_ = int(np.argmax(size))
            normal = axes[:, thin].copy()
            inward_y = -1.0 if side == 'left' else 1.0
            if normal[1] * inward_y < 0:
                normal = -normal
            fingers = axes[:, long_].copy()
            if fingers[0] < 0:
                fingers = -fingers
            fingers -= normal * float(fingers @ normal)
            fingers /= np.linalg.norm(fingers)
            rotation = np.column_stack([fingers, np.cross(normal, fingers), normal])
            origin = pad_pose.translation + normal * (size[thin] / 2.0)
            frames[side] = (link.get('name'), pin.SE3(rotation, origin))
            break
        else:
            raise ValueError(f'no {side}_palm_pad collision in the URDF')
    return frames


@dataclass
class IkResult:
    """Joint positions of UPPER_BODY_JOINTS and how well they reach the targets."""

    q: np.ndarray
    success: bool
    position_error: float      # m, worst hand
    orientation_error: float   # rad, worst hand
    iterations: int


class UpperBodyKinematics:
    """Forward and inverse kinematics of the palms over waist yaw and both arms."""

    def __init__(self, urdf_xml, locked_positions=None):
        full = pin.buildModelFromXML(urdf_xml)
        locked_positions = locked_positions or {}
        q_full = pin.neutral(full)
        for name, value in locked_positions.items():
            if full.existJointName(name):
                q_full[full.joints[full.getJointId(name)].idx_q] = value
        lock = [full.getJointId(n) for n in full.names[1:] if n not in UPPER_BODY_JOINTS]
        self.model = pin.buildReducedModel(full, lock, q_full)
        missing = [n for n in UPPER_BODY_JOINTS if not self.model.existJointName(n)]
        if missing:
            raise ValueError(f'joints missing from the URDF: {missing}')
        # Index of every upper-body joint in the reduced configuration vector.
        self._idx = np.array([self.model.joints[self.model.getJointId(n)].idx_q
                              for n in UPPER_BODY_JOINTS])
        self._vidx = np.array([self.model.joints[self.model.getJointId(n)].idx_v
                               for n in UPPER_BODY_JOINTS])
        self.lower = self.model.lowerPositionLimit[self._idx].copy()
        self.upper = self.model.upperPositionLimit[self._idx].copy()
        self.palm_frame_ids = {}
        for side, (link, placement) in palm_frames_from_urdf(urdf_xml).items():
            frame_id = self.model.getFrameId(link)
            parent = self.model.frames[frame_id]
            frame = pin.Frame(f'{side}_palm', parent.parentJoint, frame_id,
                              parent.placement * placement, pin.FrameType.OP_FRAME)
            self.palm_frame_ids[side] = self.model.addFrame(frame)
        self.data = self.model.createData()

    # -- configuration helpers -------------------------------------------------------------
    def _full_q(self, q):
        q_red = pin.neutral(self.model)
        q_red[self._idx] = q
        return q_red

    def vector(self, positions, default=None):
        """UPPER_BODY_JOINTS vector from a {name: value} mapping."""
        base = np.zeros(len(UPPER_BODY_JOINTS)) if default is None else np.array(default, float)
        return np.array([positions.get(n, base[i]) for i, n in enumerate(UPPER_BODY_JOINTS)])

    def within_limits(self, q, margin=0.0):
        return bool(np.all(q >= self.lower + margin) and np.all(q <= self.upper - margin))

    # -- forward kinematics ----------------------------------------------------------------
    def palms(self, q):
        """SE3 of both palm frames in the pelvis frame."""
        pin.framesForwardKinematics(self.model, self.data, self._full_q(q))
        return {side: self.data.oMf[fid].copy() for side, fid in self.palm_frame_ids.items()}

    def frame(self, q, name):
        pin.framesForwardKinematics(self.model, self.data, self._full_q(q))
        return self.data.oMf[self.model.getFrameId(name)].copy()

    # -- statics ---------------------------------------------------------------------------
    def gravity(self, q):
        """Joint torques [N m] that hold the upper body still against gravity at q."""
        torques = pin.computeGeneralizedGravity(self.model, self.data, self._full_q(q))
        return torques[self._vidx]

    def palm_jacobian(self, q, side):
        """6 x 15 Jacobian of a palm frame, linear part first, in pelvis-aligned axes."""
        q_full = self._full_q(q)
        pin.computeJointJacobians(self.model, self.data, q_full)
        pin.updateFramePlacements(self.model, self.data)
        jacobian = pin.getFrameJacobian(self.model, self.data, self.palm_frame_ids[side],
                                        pin.ReferenceFrame.LOCAL_WORLD_ALIGNED)
        return jacobian[:, self._vidx]

    def point_jacobian(self, q, frame, point):
        """3 x 15 Jacobian of a point fixed to a frame (point given in the pelvis frame at q)."""
        q_full = self._full_q(q)
        frame_id = self.model.getFrameId(frame)
        pin.computeJointJacobians(self.model, self.data, q_full)
        pin.updateFramePlacements(self.model, self.data)
        jacobian = pin.getFrameJacobian(self.model, self.data, frame_id,
                                        pin.ReferenceFrame.LOCAL_WORLD_ALIGNED)[:, self._vidx]
        offset = np.asarray(point, float) - self.data.oMf[frame_id].translation
        return jacobian[:3] - pin.skew(offset) @ jacobian[3:]

    def pd_setpoint(self, q, kp, palm_forces=None, point_forces=()):
        """
        Return the references that make a PD loop with gains kp settle at q.

        A PD loop without feed-forward settles where kp (reference - q) balances the load. The
        load is gravity plus what the environment applies to the palms (palm_forces: {side:
        force [N] as a 3-vector, or force and moment [N, N m] as a 6-vector, about the palm
        origin in pelvis axes}). The box pushes a squeezing palm outward and, once lifted,
        down by its share of the weight. point_forces adds forces at points fixed to other
        frames: [(frame, point in the pelvis frame at q, force [N])]. Shifting the reference by
        load / kp removes the sag of the low arm gains and turns a force into a squeeze.
        """
        torques = self.gravity(q)
        for frame, point, force in point_forces:
            torques = torques - self.point_jacobian(q, frame, point).T @ np.asarray(force, float)
        for side, wrench in (palm_forces or {}).items():
            wrench = np.asarray(wrench, float)
            jacobian = self.palm_jacobian(q, side)[:wrench.size]
            torques = torques - jacobian.T @ wrench
        return np.asarray(q, float) + torques / np.asarray(kp, float)

    # -- inverse kinematics ----------------------------------------------------------------
    def ik(self, targets, q0, use_waist=False, nominal=None, tol_position=0.003,
           tol_orientation=math.radians(2.0), max_iterations=400, damping=1e-4,
           orientation_weight=0.5, posture_weight=0.05, margin=0.02,
           free_normal_roll=True):
        """
        Damped least squares on the palm poses in `targets` ({side: SE3}).

        Sides that are missing from `targets` keep their joints at q0. The waist moves only when
        `use_waist` is true. A small pull towards `nominal` (default q0) resolves redundancy.
        With `free_normal_roll`, only the palm normal (z) must match: the rotation about the
        normal does not change the contact, so the arm may choose it (5-D task per palm).
        """
        q = np.clip(np.array(q0, float), self.lower + margin, self.upper - margin)
        nominal = q.copy() if nominal is None else np.array(nominal, float)
        active = np.zeros(len(UPPER_BODY_JOINTS), bool)
        active[0] = use_waist
        for side in targets:
            offset = 1 if side == 'left' else 8
            active[offset:offset + 7] = True
        cols = np.flatnonzero(active)
        frame = pin.ReferenceFrame.LOCAL_WORLD_ALIGNED
        pos_err = ori_err = float('inf')
        for iteration in range(1, max_iterations + 1):
            q_red = self._full_q(q)
            pin.computeJointJacobians(self.model, self.data, q_red)
            pin.framesForwardKinematics(self.model, self.data, q_red)
            rows, errors = [], []
            pos_err = ori_err = 0.0
            for side, target in targets.items():
                fid = self.palm_frame_ids[side]
                current = self.data.oMf[fid]
                jac = pin.getFrameJacobian(self.model, self.data, fid, frame)
                jac = jac[:, self._vidx][:, cols]
                e_pos = target.translation - current.translation
                side_free_normal_roll = (free_normal_roll.get(side, True)
                                         if isinstance(free_normal_roll, dict)
                                         else free_normal_roll)
                if side_free_normal_roll:
                    z_cur, z_tgt = current.rotation[:, 2], target.rotation[:, 2]
                    axis = np.cross(z_cur, z_tgt)
                    angle = math.atan2(float(np.linalg.norm(axis)), float(z_cur @ z_tgt))
                    norm = np.linalg.norm(axis)
                    e_rot = axis / norm * angle if norm > 1e-12 else np.zeros(3)
                    j_rot = (np.eye(3) - np.outer(z_cur, z_cur)) @ jac[3:]
                else:
                    e_rot = pin.log3(target.rotation @ current.rotation.T)
                    angle = float(np.linalg.norm(e_rot))
                    j_rot = jac[3:]
                pos_err = max(pos_err, float(np.linalg.norm(e_pos)))
                ori_err = max(ori_err, angle)
                rows += [jac[:3], orientation_weight * j_rot]
                errors += [e_pos, orientation_weight * e_rot]
            if pos_err < tol_position and ori_err < tol_orientation:
                return IkResult(q, self.within_limits(q), pos_err, ori_err, iteration)
            jac = np.vstack(rows)
            err = np.concatenate(errors)
            n = len(cols)
            # Damped pseudo-inverse for the palms; the pull towards the nominal posture acts
            # only in the null space, so it never fights the task.
            pinv = jac.T @ np.linalg.inv(jac @ jac.T + damping * np.eye(jac.shape[0]))
            null = np.eye(n) - pinv @ jac
            dq = pinv @ err + null @ (posture_weight * (nominal[cols] - q[cols]))
            step = min(1.0, 0.2 / max(1e-9, float(np.max(np.abs(dq)))))
            q[cols] = np.clip(q[cols] + step * dq, self.lower[cols] + margin,
                              self.upper[cols] - margin)
        return IkResult(q, False, pos_err, ori_err, max_iterations)


# -- grasp geometry ----------------------------------------------------------------------------
def yaw_of(rotation):
    return math.atan2(rotation[1, 0], rotation[0, 0])


@dataclass
class SqueezeGeometry:
    """Faces of a box that the palms press, chosen from its pose relative to the robot."""

    axis: int                 # box axis (0 = x, 1 = y) along which the palms squeeze
    half_width: float         # m, half the box size along that axis
    left_normal: np.ndarray   # outward normal of the face the left palm presses
    forward: np.ndarray       # horizontal direction along that face, pointing away from robot


def squeeze_geometry(box_pose, size, heading=0.0):
    """
    Pick the horizontal box axis that is most aligned with the torso's y axis.

    heading: yaw of the torso [rad] (0 = facing +x; the waist turns it). The left normal points
    to the torso's left, and `forward` points away from the torso.
    """
    left = np.array([-math.sin(heading), math.cos(heading), 0.0])
    ahead = np.array([math.cos(heading), math.sin(heading), 0.0])
    rotation = box_pose.rotation
    best = max((0, 1), key=lambda a: abs(float(left @ rotation[:, a])))
    normal = rotation[:, best].copy()
    normal[2] = 0.0
    normal /= np.linalg.norm(normal)
    if normal @ left < 0:
        normal = -normal
    forward = np.array([normal[1], -normal[0], 0.0])
    if forward @ ahead < 0:
        forward = -forward
    return SqueezeGeometry(best, size[best] / 2.0, normal, forward)


# Contact height above the box centre [m]: keeps the hands clear of the support and gives enough
# reach margin to place the 0.16 m flat box on the shelf.
GRASP_HEIGHT_OFFSET = 0.06


def assisted_approach_seed():
    """Start IK on the elbow-out branch. MoveIt still starts at the measured joints."""
    left = np.array([0.15, 0.45, -0.60, -0.20, -0.40, -0.15, 1.0])
    right = left * [1, -1, -1, 1, -1, 1, -1]
    return np.r_[0., left, right]


def assisted_palm_targets(box_pose, size, *, standoff=0., lift=0., contact_offset=0.):
    """Bring the distal pads to the faces while keeping the wider wrists outside."""
    inward, down = 0.27, 0.42  # rad
    half_pad = 0.140968 / 2.0  # m, long axis of the G1 palm pad
    targets = palm_targets(
        box_pose, size, standoff=standoff + half_pad * math.sin(inward),
        lift=lift, height_offset=0.035, contact_offset=contact_offset + 0.025)
    for side, sign in (('left', -1.), ('right', 1.)):
        palm = targets[side]
        palm.rotation = (pin.rpy.rpyToMatrix(0., 0., sign * inward) @ palm.rotation
                         @ pin.rpy.rpyToMatrix(0., 0., sign * down))
    return targets


def palm_targets(box_pose, size, standoff=0.0, squeeze=0.0, lift=0.0,
                 height_offset=GRASP_HEIGHT_OFFSET, heading=0.0, contact_offset=0.0):
    """
    Palm poses for a two-handed squeeze of a box ({side: SE3} in the box pose's frame).

    standoff: distance of each palm outside its face (pre-grasp > 0, contact = 0).
    squeeze: how far each palm target lies inside the face (commanded interpenetration that the
    PD loop turns into a squeeze force).
    lift: vertical offset of both targets (carry the box upward).
    height_offset: contact height relative to the box centre.
    heading: yaw of the torso [rad]; see squeeze_geometry.
    contact_offset: shift of the contact along the face, away from the torso (negative: towards
    it). The pad sits about 18 deg off the forearm axis, so a pad pressed flat on a face brings
    the wrist into the face unless the wrist lies beyond the face's near edge.
    """
    geometry = squeeze_geometry(box_pose, size, heading)
    centre = (box_pose.translation + np.array([0.0, 0.0, lift + height_offset])
              + contact_offset * geometry.forward)
    targets = {}
    for side, sign in (('left', 1.0), ('right', -1.0)):
        outward = sign * geometry.left_normal
        position = centre + outward * (geometry.half_width + standoff - squeeze)
        z_axis = -outward
        x_axis = geometry.forward
        y_axis = np.cross(z_axis, x_axis)
        targets[side] = pin.SE3(np.column_stack([x_axis, y_axis, z_axis]), position)
    return targets
