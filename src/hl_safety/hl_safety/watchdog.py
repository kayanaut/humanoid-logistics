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
Watchdog decisions of the safety supervisor, free of ROS so that tests can drive them.

Every function takes the current time from its caller. The supervisor passes a monotonic
clock; the tests pass a fake one.
"""

TRAJECTORY = 'upper_body_trajectory_controller'
FREEZE = ('arms_freeze_controller', 'waist_yaw_freeze_controller')
LEGS = 'legs_freeze_controller'
POLICY = 'policy_controller'
BASE = 'planar_base_controller'
BASE_STANDING = 0.01  # m/s or rad/s: a faster base still moves

# Heartbeats whose loss latches the stop, because nobody else would react to it.
ODOMETRY, MISSION = 'odometry', 'mission manager'
STOP_REASONS = {
    ODOMETRY: 'odometry stale: the robot does not know where it is',
    MISSION: 'mission manager silent during a mission: nobody supervises the skills'}
# Heartbeats whose loss is only reported. Without the camera, the mission step fails by itself;
# without the LiDAR, the collision monitor of Nav2 stops the robot.
CAMERA, LIDAR = 'camera', 'LiDAR'
REPORTED = (CAMERA, LIDAR)


def controller_fault(states, planar=False, walking=False):
    """
    Return why the controller set is unsafe, or None.

    `states` maps controller names to their lifecycle state. The legs need an owner: the freeze
    controller, or the walking policy on a walking robot. At least one upper-body owner
    (trajectory or freeze controllers) must be active. On the planar base, the base controller
    must be active: it holds the robot in place.
    """
    if states is None:
        return 'controller_manager list_controllers returned no response'
    legs = (POLICY, LEGS) if walking else (LEGS,)
    if not any(states.get(name) == 'active' for name in legs):
        return f'{legs[0]} is not active'
    if planar and states.get(BASE) != 'active':
        return f'{BASE} is not active'
    if not any(states.get(name) == 'active' for name in (TRAJECTORY, *FREEZE)):
        return 'no active upper-body controller'
    return None


def freeze_switch(states):
    """Return (activate, deactivate) that hand the upper body to the freeze controllers."""
    activate = [name for name in FREEZE if states.get(name) != 'active']
    deactivate = [TRAJECTORY] if states.get(TRAJECTORY) == 'active' else []
    return activate, deactivate


def is_frozen(states):
    """Return True when the freeze controllers own the upper body."""
    return (all(states.get(name) == 'active' for name in FREEZE)
            and states.get(TRAJECTORY) != 'active')


class Watchdog:
    """
    Watchdog for joint states, controller_manager and heartbeats, with a startup grace period.

    `poll(now)` says what the supervisor should do on each timer tick: nothing, engage the
    stop with a reason, or send a new list_controllers request. A heartbeat counts from its first
    beat, so a setup without a base or a camera needs no configuration.
    """

    def __init__(self, started, joint_timeout=1.5, startup_grace=10.0):
        self.started = started
        self.joint_timeout = joint_timeout
        self.startup_grace = startup_grace
        self.last_joint_state = None
        self.request_sent = None
        self.beats = {}       # name -> time of the last beat
        self.lost = set()     # reported heartbeats that are silent now

    def joint_state(self, now):
        self.last_joint_state = now

    def beat(self, name, now):
        self.beats[name] = now

    def forget(self, name):
        """Stop watching a heartbeat until its next beat."""
        self.beats.pop(name, None)

    def silent(self, name, now):
        return name in self.beats and now - self.beats[name] > self.joint_timeout

    def changes(self, now):
        """Return [(name, lost)] for the reported heartbeats that stopped or came back."""
        if self.in_grace(now):
            return []
        lost = {name for name in REPORTED if self.silent(name, now)}
        result = [(name, name in lost) for name in REPORTED if (name in lost) !=
                  (name in self.lost)]
        self.lost = lost
        return result

    def in_grace(self, now):
        return now - self.started < self.startup_grace

    def joint_states_fresh(self, now):
        return (self.last_joint_state is not None
                and now - self.last_joint_state <= self.joint_timeout)

    def poll(self, now, request_done, service_ready):
        """
        Decide the next step: ('idle', None), ('engage', reason) or ('request', None).

        `request_done` is None when no list_controllers request is pending, else whether the
        pending one has finished. The caller evaluates a finished response with
        `controller_fault` and then calls `request_finished`.
        """
        if self.in_grace(now):
            return 'idle', None
        if self.last_joint_state is not None and not self.joint_states_fresh(now):
            return 'engage', 'joint_states stale: controller_manager or hardware loop stalled'
        for name, reason in STOP_REASONS.items():
            if self.silent(name, now):
                return 'engage', reason
        if request_done is None:
            if service_ready:
                self.request_sent = now
                return 'request', None
            return 'engage', 'controller_manager list_controllers service is unavailable'
        if not request_done and now - self.request_sent > self.joint_timeout:
            self.request_sent = None
            return 'engage', 'controller_manager watchdog request timed out'
        return 'idle', None

    def poll_latched(self, now, request_done):
        """
        Decide what to do with a pending request while the stop is latched.

        Returns 'clear' once the answer has arrived, 'request' to ask again after a timeout, and
        'idle' otherwise. A controller_manager that never answers therefore still blocks a reset.
        """
        if request_done is None:
            return 'idle'
        if request_done:
            return 'clear'
        if self.request_sent is None or now - self.request_sent > self.joint_timeout:
            self.request_sent = now
            return 'request'
        return 'idle'

    def request_finished(self):
        self.request_sent = None

    def reset_blocker(self, now, request_pending, base_speed=0.0):
        """Return why a reset must be refused, or None."""
        if base_speed > BASE_STANDING:
            return 'the base still moves'
        if request_pending:
            return 'controller_manager watchdog has not recovered'
        if not self.joint_states_fresh(now):
            return 'joint_states are not fresh'
        if self.silent(ODOMETRY, now):
            return 'odometry is not fresh'
        return None
