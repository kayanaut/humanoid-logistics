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
Break one thing during a delivery (hl_gazebo.faults lists the faults).

The node watches the mission, waits for the step and the delay of its fault, breaks one thing and
repairs it again if the fault has a duration. After a pause or an E-stop it also plays the
operator, who resets the E-stop and resumes the mission. It logs FAULT_INJECTED, so that a trial
in which nothing broke does not count as a fault that the robot survived.

The stamps of the mission status give the simulation time. Following /clock at 1 kHz would cost
0.6 of a CPU core, and a slower simulation would be a second fault.
"""

from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.entity_factory_pb2 import EntityFactory
from gz.msgs10.entity_pb2 import Entity
from gz.transport13 import Node as GzNode
from hl_common.node_main import run
from hl_gazebo import faults, scenario
from hl_msgs.msg import MissionStatus
from hl_msgs.srv import SetEStop
from rcl_interfaces.srv import SetParameters
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import Empty, String
from std_srvs.srv import Trigger

ACTIVE = (MissionStatus.RUNNING, MissionStatus.RECOVERING)
# Nodes that stop publishing while their parameter 'enabled' is false.
SILENCED = {'detector_off': 'hl_object_pose_source', 'lidar_off': 'hl_lidar_filter',
            'odometry_off': 'hl_planar_odometry'}


class FaultInjector(Node):

    def __init__(self):
        super().__init__('hl_fault_injector')
        self.name = self.declare_parameter('fault', 'box_dropped').value
        self.world = self.declare_parameter('world', 'warehouse').value
        self.fault = faults.FAULTS[self.name]
        self.step, self.delay = faults.plan(
            self.name, self.declare_parameter('seed', 0).value)
        self.gz = GzNode()
        self.drop_pub = self.create_publisher(Empty, '/hl/grasp_assist/detach', 10)
        self.clients_by_action = {
            **{action: self.create_client(SetParameters, f'/{node}/set_parameters')
               for action, node in SILENCED.items()},
            'estop': self.create_client(SetEStop, '/hl/safety/set_estop'),
            'reset': self.create_client(SetEStop, '/hl/safety/reset'),
            'pause': self.create_client(Trigger, '/hl/mission/pause'),
            'resume': self.create_client(Trigger, '/hl/mission/resume')}
        self.holding = False
        self.due = None              # s of simulation time, when the next action is due
        self.next_action = self.inject
        self.operator = []           # calls that the operator still has to make
        self.answer = None           # to the last one of them
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(String, '/hl/manipulation/arms', self.on_arms, latched)
        self.create_subscription(MissionStatus, '/hl/mission/status', self.on_status, 10)
        self.get_logger().info(f'{self.name}: waiting for {self.step}')

    def on_arms(self, msg):
        self.holding = msg.data == 'holding'

    def on_status(self, msg):
        now = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9
        self.operate()
        if self.due is None:
            if (self.next_action is None or msg.state not in ACTIVE or
                    msg.current_step != self.step or (self.fault.holding and not self.holding)):
                return
            self.due = now + self.delay
        if now >= self.due:
            action, self.next_action, self.due = self.next_action, None, None
            action()
            if action == self.inject and self.fault.duration:
                self.next_action, self.due = self.repair, now + self.fault.duration

    def inject(self):
        self.get_logger().info(
            f'FAULT_INJECTED {self.name} {self.delay:.2f} s into {self.step}')
        self.switch(broken=True)

    def repair(self):
        self.get_logger().info(f'FAULT_REPAIRED {self.name}')
        self.switch(broken=False)
        if self.fault.stops:
            self.operator = ['reset', 'resume']
        elif self.fault.action == 'pause':
            self.operator = ['resume']

    def operate(self):
        """Make the next call of the operator; a refused one is repeated."""
        if self.answer is not None:
            if not self.answer.done():
                return
            answer, self.answer = self.answer.result(), None
            if answer.accepted if self.operator[0] == 'reset' else answer.success:
                self.get_logger().info(f'OPERATOR {self.operator.pop(0)}')
            else:
                self.get_logger().info(
                    f'{self.operator[0]} refused: {answer.message}', throttle_duration_sec=1.0)
        if self.operator:
            request = (SetEStop.Request(engaged=False) if self.operator[0] == 'reset' else
                       Trigger.Request())
            self.answer = self.call(self.operator[0], request)

    def switch(self, broken):
        action = self.fault.action
        if action == 'drop':
            self.drop_pub.publish(Empty())
        elif action == 'wall':
            self.obstacle(faults.WALL, broken)
        elif action == 'pallet':
            self.obstacle(faults.PALLET, broken)
        elif action in SILENCED:
            self.call(action, SetParameters.Request(
                parameters=[Parameter('enabled', value=not broken).to_parameter_msg()]))
        elif action == 'estop' and broken:
            self.call(action, SetEStop.Request(engaged=True, reason='fault injection'))
        elif action == 'pause' and broken:
            self.call(action, Trigger.Request())

    def call(self, name, request):
        client = self.clients_by_action[name]
        if not client.service_is_ready():
            self.get_logger().error(f'{client.srv_name} is unavailable')
        return client.call_async(request)

    def obstacle(self, obstacle, broken):
        """Put a box into the hall, or take it out again."""
        if broken:
            request = EntityFactory()
            request.sdf = f'<sdf version="1.10">{scenario.obstacle_model(obstacle)}</sdf>'
            answer = self.gz.request(f'/world/{self.world}/create', request, EntityFactory,
                                     Boolean, 5000)
        else:
            request = Entity()
            request.name, request.type = obstacle['name'], Entity.MODEL
            answer = self.gz.request(f'/world/{self.world}/remove', request, Entity, Boolean,
                                     5000)
        if not answer[0] or not answer[1].data:
            self.get_logger().error(f'Gazebo did not move {obstacle["name"]}')


if __name__ == '__main__':
    run(FaultInjector)
