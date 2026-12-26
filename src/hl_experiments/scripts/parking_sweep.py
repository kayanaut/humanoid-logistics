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
Measure how much parking error the pick and the place accept, without a simulator.

The robot stands off its nominal parking pose by (x, y, yaw), and the skill server's own planner
(hl_manipulation.grasp_planner) solves every stage of the pick, or of the place after a nominal
pick. A sample passes when all stages have an IK solution, keep 5 mm clearance to the body and
the held box, and keep the arms and the body clear of the furniture. Motion between the stages
is not checked; the Gazebo trials do that.

    ros2 run hl_experiments parking_sweep.py --skill pick --output build/parking
"""

import argparse
import csv
import itertools
import json
import math
import multiprocessing
import os
import pathlib
import time
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from hl_gazebo import scenario
from hl_manipulation import robot_model
from hl_manipulation.collision import Obstacle
from hl_manipulation.grasp_planner import (approach_stages, ASSIST_TOUCH_LINKS,
                                           ASSISTED_WRIST_JOINT_MARGINS, GraspPlanError,
                                           GraspPlanner, preferred_approach_clearance)
from hl_manipulation.ik_planner import IKPlanningError
from hl_manipulation.kinematics import assisted_approach_seed, UPPER_BODY_JOINTS
from hl_manipulation.pick import MAX_RESEEDS
from hl_manipulation.place import PLACE_STAGES
import numpy as np
import pinocchio as pin
import yaml

CELL_CLEARANCE = 0.005   # m between the robot and the furniture
DECK_FRONT = 0.15        # m from the pelvis to the near edge at the nominal parking pose
DECK_THICKNESS = 0.03    # m
MASS = 2.0               # kg, the heaviest box
FIELDS = ['skill', 'box', 'box_yaw_deg', 'x_m', 'y_m', 'yaw_deg', 'surface_m', 'passed',
          'failed_stage', 'reason', 'body_clearance_m', 'seconds']

_context = {}


def _setup():
    """Build the planner once per worker process."""
    srdf = ET.parse(get_package_share_directory('hl_moveit_config') + '/config/g1.srdf')
    disabled = {frozenset((item.get('link1'), item.get('link2')))
                for item in srdf.getroot().findall('disable_collisions')}
    kp = robot_model.default_kp(UPPER_BODY_JOINTS)
    gains = yaml.safe_load((robot_model.description_dir() / 'config' /
                            'p1_gains.yaml').read_text())['joints']
    for index, name in enumerate(UPPER_BODY_JOINTS):
        kp[index] = float(gains.get(name, {}).get('kp', kp[index]))
    kin = robot_model.upper_body_kinematics()
    _context.update(
        planner=GraspPlanner(kin, robot_model.robot_collision(), disabled, kp),
        home=kin.vector(robot_model.posture('home')), config=scenario.load_config())


class StageFailure(Exception):

    def __init__(self, stage, reason):
        super().__init__(reason)
        self.stage = stage


class Trial:
    """One parking error in front of a table or a shelf deck, [depth, width] m."""

    def __init__(self, size, base, surface, options):
        deck = options['deck']
        self.planner = _context['planner']
        self.size = np.array(size)
        self.lift = options['lift']
        self.carry_x = options['carry_x']
        pose = pin.SE3(np.eye(3), np.array([
            DECK_FRONT + deck[0] / 2.0, 0.0, surface - DECK_THICKNESS / 2.0]))
        self.furniture = [Obstacle('deck', np.array([*deck, DECK_THICKNESS]),
                                   robot_model.pelvis_to_floor(base.inverse() * pose))]

    def to_furniture(self, q):
        positions = {**robot_model.posture('stand'), **self.planner.positions(q)}
        return self.planner.collision.distances(positions, self.furniture)[0]

    def check(self, stage, q, **load):
        """Raise StageFailure unless the references and the furniture clearance are valid."""
        try:
            references = self.planner.references(q, mode='assisted', mass=load.pop('mass', 0.0),
                                                 **load)
        except GraspPlanError as error:
            raise StageFailure(stage, str(error)) from error
        for positions in (q, references):
            distance, link, other = self.to_furniture(positions)
            if distance < CELL_CLEARANCE:
                raise StageFailure(stage, f'{link} is {distance:.3f} m from {other}')

    def solve(self, stage, targets, q, **options):
        kin = self.planner.kin
        try:
            return self.planner.solve(
                targets, q, use_waist=True, free_normal_roll=False, stage=stage,
                nominal=kin.vector(robot_model.posture('home'), q), **options)
        except IKPlanningError as error:
            raise StageFailure(stage, str(error)) from error

    def pick(self, box_local):
        """Solve the assisted pick; return the lifted joint positions and the grasp."""
        q = assisted_approach_seed()
        for name, offsets, _ in approach_stages():
            q = self.solve(name, self.planner.approach_targets(box_local, self.size, offsets), q,
                           max_reseeds=MAX_RESEEDS,
                           preferred_clearance=preferred_approach_clearance(name))
            self.check(name, q)
        palms = self.planner.box_in_palms(q, box_local)
        attached = self.planner.attached_box('box', self.size, box_local, q)
        lifted = box_local.copy()
        lifted.translation[2] += self.lift
        q = self.move_box('lift', lifted, q, palms, attached, max_reseeds=MAX_RESEEDS)
        if self.carry_x:
            tucked = lifted.copy()
            tucked.translation[0] = min(tucked.translation[0], self.carry_x)
            q = self.move_box('tuck', tucked, q, palms, attached, max_reseeds=MAX_RESEEDS)
        return q, palms, attached

    def move_box(self, stage, box_local, q, palms, attached, center=None, **options):
        q = self.solve(
            stage, self.planner.grasp_targets(palms, box_local), q,
            collision_obstacles=(self.planner.box_obstacle('box', self.size, box_local),),
            allowed_obstacle_links=ASSIST_TOUCH_LINKS,
            minimum_joint_margins=ASSISTED_WRIST_JOINT_MARGINS, **options)
        self.check(stage, q, mass=MASS,
                   center=box_local.translation if center is None else center,
                   attached_object=attached, allowed_obstacle_links=ASSIST_TOUCH_LINKS)
        return q

    def place(self, slot_local, q, palms, attached):
        for name, lift, _ in PLACE_STAGES:
            box_local = slot_local.copy()
            box_local.translation[2] += lift
            q = self.move_box(name, box_local, q, palms, attached, center=slot_local.translation)
        q = self.solve('retreat', self.planner.retreat_targets(q, assisted=True), q)
        self.check('retreat', q)


def standing_at(x, y, yaw, pelvis_height):
    """Return the pelvis pose at (x, y, yaw); a walking robot stands lower than a welded one."""
    base = robot_model.base_at(x, y, yaw)
    if pelvis_height is not None:
        base.translation[2] = pelvis_height
    return base


def run_sample(sample):
    started = time.monotonic()
    skill, kind, box_yaw, x, y, yaw, surface, options = sample
    size = [float(v) for v in _context['config'][1]['types'][kind]['size']]
    row = dict(zip(FIELDS, (skill, kind, box_yaw, x, y, yaw, surface)))
    base = standing_at(x, y, math.radians(yaw), options['pelvis_height'])
    nominal = standing_at(0.0, 0.0, 0.0, options['pelvis_height'])
    table_top = surface if skill == 'pick' else 0.75
    height = table_top + size[2] / 2.0
    box = pin.SE3(pin.rpy.rpyToMatrix(0.0, 0.0, math.radians(box_yaw)),
                  np.array([options['box_x'], 0.0, height]))
    try:
        if skill == 'pick':
            trial = Trial(size, base, table_top, options)
            row['body_clearance_m'] = round(trial.to_furniture(_context['home'])[0], 4)
            trial.pick(base.inverse() * box)
        else:
            q, palms, attached = Trial(size, nominal, table_top, options).pick(
                nominal.inverse() * box)
            trial = Trial(size, base, surface, options)
            row['body_clearance_m'] = round(trial.to_furniture(_context['home'])[0], 4)
            slot = pin.SE3(box.rotation,
                           np.array([options['slot_x'], 0.0, surface + size[2] / 2.0]))
            trial.place(base.inverse() * slot, q, palms, attached)
        row.update(passed=True, failed_stage='', reason='')
    except StageFailure as failure:
        row.update(passed=False, failed_stage=failure.stage, reason=str(failure))
    row['seconds'] = round(time.monotonic() - started, 2)
    return row


def grid(args):
    cell, _ = scenario.load_config()
    axes = [cell['box']['types'] if not args.boxes else args.boxes,
            args.box_yaw, args.x, args.y, args.yaw, args.surface]
    options = {'box_x': args.box_x, 'slot_x': args.slot_x, 'deck': args.deck,
               'lift': args.lift, 'pelvis_height': args.pelvis_height,
               'carry_x': args.carry_x}
    return [(args.skill, kind, box_yaw, x, y, yaw, surface, options)
            for kind, box_yaw, x, y, yaw, surface in itertools.product(*axes)]


def values(text):
    """Parse 'a,b,c' or 'start:stop:count'."""
    if ':' in text:
        start, stop, count = text.split(':')
        return [round(float(v), 5) for v in np.linspace(float(start), float(stop), int(count))]
    return [float(v) for v in text.split(',')]


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    parser.add_argument('--skill', choices=['pick', 'place'], default='pick')
    parser.add_argument('--x', type=values, default=values('-0.08:0.04:7'), help='m, forward')
    parser.add_argument('--y', type=values, default=values('-0.08:0.08:5'), help='m, left')
    parser.add_argument('--yaw', type=values, default=values('-12:12:5'), help='degrees')
    parser.add_argument('--box-yaw', type=values, default=values('-12,0,12'), help='degrees')
    parser.add_argument('--surface', type=values, default=[0.75], help='m, height')
    parser.add_argument('--box-x', type=float, default=0.30,
                        help='box centre at the nominal parking pose [m]')
    parser.add_argument('--slot-x', type=float, default=0.33,
                        help='slot centre at the nominal parking pose [m]')
    parser.add_argument('--lift', type=float, default=0.10,
                        help='lift_m of manipulation_server.py [m]')
    parser.add_argument('--deck', type=values, default=[0.6, 1.0],
                        help='depth,width of the table or shelf [m]')
    parser.add_argument('--pelvis-height', type=float,
                        help='m; default: the pinned robot. Walking robot at rest: 0.73')
    parser.add_argument('--carry-x', type=float, default=0.0,
                        help='m; also pull the lifted box back to this distance ahead')
    parser.add_argument('--boxes', nargs='*')
    parser.add_argument('--workers', type=int, default=os.cpu_count())
    parser.add_argument('--output', type=pathlib.Path, default=pathlib.Path('build/parking'))
    args = parser.parse_args()
    samples = grid(args)
    args.output.mkdir(parents=True, exist_ok=True)
    started = time.monotonic()
    os.environ['OMP_NUM_THREADS'] = '1'  # one thread per worker; spawned workers read it
    context = multiprocessing.get_context('spawn')
    path = args.output / f'{args.skill}.csv'
    passed = 0
    with context.Pool(args.workers, initializer=_setup) as pool, \
            path.open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=FIELDS)
        writer.writeheader()
        for row in pool.imap(run_sample, samples):
            writer.writerow(row)
            stream.flush()  # a long sweep can be read while it runs
            passed += row['passed']
    print(json.dumps({'samples': len(samples), 'passed': passed, 'csv': str(path),
                      'seconds': round(time.monotonic() - started, 1)}))


if __name__ == '__main__':
    main()
