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
Grasp assist of the simulation: fix the box to one primary wrist, and free it again.

    /hl/grasp_assist/attach  (std_msgs/Empty)   fix the box to the forearm where it is now
    /hl/grasp_assist/detach  (std_msgs/Empty)   free it
    /hl/grasp_assist/state   (std_msgs/String, transient local)   'attached' or 'detached'

Gazebo's DetachableJoint system does the fixing. It attaches as soon as it loads, and DART
keeps ignoring contacts between the robot and a box that was once joined to it. Loaded with the
robot, the system would therefore leave the palms unable to touch the box for the whole run.
This node loads the system only on the first attach request, through the world's
entity/system/add service, and forwards later requests to the system's Gazebo topics. In
assisted mode the palms touch the box until the attach, and the joint carries it afterwards.

Gazebo reports each change once. If no report follows a request within a second, the node forces
a new one, so the skills always learn whether the box is attached.

Parameters: world (name), robot (model name, default g1), box (model name, default box),
parent_links (default right wrist-yaw link, which survives URDF-to-SDF fixed-joint merging).
"""

import threading
import time

from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.empty_pb2 import Empty as GzEmpty
from gz.msgs10.entity_plugin_v_pb2 import EntityPlugin_V
from gz.msgs10.scene_pb2 import Scene
from gz.msgs10.stringmsg_pb2 import StringMsg
from gz.transport13 import Node as GzNode
from hl_common.node_main import run
from hl_gazebo.attachment import AttachmentRequest
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Empty, String

GZ_PREFIX = '/hl/grasp_assist/gz'


class GraspAssist(Node):

    def __init__(self):
        super().__init__('grasp_assist')
        self.world = self.declare_parameter('world', 'cell').value
        self.robot = self.declare_parameter('robot', 'g1').value
        self.box = self.declare_parameter('box', 'box').value
        self.parent_links = self.declare_parameter(
            'parent_links', ['right_wrist_yaw_link']).value
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.state_pub = self.create_publisher(String, '/hl/grasp_assist/state', latched)
        self.state_pub.publish(String(data='detached'))
        self.create_subscription(Empty, '/hl/grasp_assist/attach', self.on_attach, 10)
        self.create_subscription(Empty, '/hl/grasp_assist/detach', self.on_detach, 10)
        self.gz = GzNode()
        self.gz_attach = self.gz.advertise(f'{GZ_PREFIX}/attach', GzEmpty)
        self.gz_detach = self.gz.advertise(f'{GZ_PREFIX}/detach', GzEmpty)
        for link in self.parent_links:
            self.gz.subscribe(StringMsg, f'{GZ_PREFIX}/{link}/state',
                              lambda msg, parent_link=link: self.on_gz_state(msg, parent_link))
        self.loaded = False
        # One request per joint: the single primary wrist (see manipulation_server ASSIST_LINKS).
        self.request = AttachmentRequest()
        self.lock = threading.Lock()  # Gazebo reports arrive on a transport thread
        self.create_timer(0.25, self.check_report)

    def send(self, command):
        if command:
            (self.gz_attach if command == 'attach' else self.gz_detach).publish(GzEmpty())

    def check_report(self):
        with self.lock:
            wanted = self.request.wanted
            command = self.request.overdue(time.monotonic()) if self.loaded else None
        if command:
            self.get_logger().warning(f"no '{wanted}' report from Gazebo: asking again")
            self.send(command)

    def on_gz_state(self, msg, parent_link):
        self.state_pub.publish(String(data=f'{parent_link}:{msg.data}'))
        self.get_logger().info(f'grasp assist {parent_link}: {msg.data}')
        with self.lock:
            command = self.request.on_report(msg.data, time.monotonic())
        self.send(command)

    def model_id(self, name):
        ok, scene = self.gz.request(f'/world/{self.world}/scene/info', GzEmpty(), GzEmpty,
                                    Scene, 5000)
        if not ok:
            raise RuntimeError(f'/world/{self.world}/scene/info did not answer')
        for model in scene.model:
            if model.name == name:
                return model.id
        raise RuntimeError(f"no model '{name}' in world '{self.world}'")

    def load(self):
        request = EntityPlugin_V()
        request.entity.id = self.model_id(self.robot)
        for link in self.parent_links:
            plugin = request.plugins.add()
            plugin.name = 'gz::sim::systems::DetachableJoint'
            plugin.filename = 'gz-sim-detachable-joint-system'
            plugin.innerxml = (
                f'<parent_link>{link}</parent_link>'
                f'<child_model>{self.box}</child_model><child_link>link</child_link>'
                f'<attach_topic>{GZ_PREFIX}/attach</attach_topic>'
                f'<detach_topic>{GZ_PREFIX}/detach</detach_topic>'
                f'<output_topic>{GZ_PREFIX}/{link}/state</output_topic>')
        ok, reply = self.gz.request(f'/world/{self.world}/entity/system/add', request,
                                    EntityPlugin_V, Boolean, 5000)
        if not ok or not reply.data:
            raise RuntimeError('entity/system/add refused the DetachableJoint system')
        self.loaded = True

    def on_attach(self, _msg):
        with self.lock:
            self.request.request('attached', time.monotonic())
        try:
            if self.loaded:
                self.send('attach')
            else:
                self.load()  # the system attaches when it loads
                with self.lock:
                    if self.request.wanted:  # loading took time: count from here
                        self.request.request('attached', time.monotonic())
        except RuntimeError as error:
            self.get_logger().error(f'attach failed: {error}')

    def on_detach(self, _msg):
        if self.loaded:
            with self.lock:
                self.request.request('detached', time.monotonic())
            self.send('detach')

    def destroy_node(self):
        self.gz = None      # end the Gazebo Transport callbacks before ROS tears the node down
        super().destroy_node()


if __name__ == '__main__':
    run(GraspAssist)
