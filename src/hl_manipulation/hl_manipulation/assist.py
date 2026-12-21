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
"""The simulated wrist attachment: close it, open it, and read its state."""

from std_msgs.msg import Empty

from .geometry import pose_se3
from .grasp_planner import ASSIST_LINKS
from .waiting import wait_in_simulation


def in_state(node, state):
    """Return whether every assisted wrist reports this state."""
    return all(node.assist_state.get(link) == state for link in ASSIST_LINKS)


def attach(node):
    """Fix the box to the wrist that touches it."""
    node.attach_pub.publish(Empty())
    try:
        wait_in_simulation(node.get_clock(), lambda: in_state(node, 'attached'),
                           'assisted wrist attachment', timeout=15.0)
    except TimeoutError:
        # The box still stands on the table: free it, so that a retry cannot drag a box that
        # is attached without our knowing.
        node.detach_pub.publish(Empty())
        raise


def release(node, name, size, base):
    """Free the box where it stands, in the simulation and in MoveIt's scene."""
    node.detach_pub.publish(Empty())
    wait_in_simulation(node.get_clock(), lambda: in_state(node, 'detached'),
                       'assisted wrist release', timeout=3.0)
    node.scene.release_box(name, size, base.inverse() * pose_se3(node.box_pose))
    node.attached_box = None
