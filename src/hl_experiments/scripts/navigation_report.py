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

"""Measure every walk of a delivery campaign in its recordings: time, path, speed and clearance."""

import argparse
import csv
import json
import math
from pathlib import Path
import statistics

from hl_gazebo import scenario
from hl_msgs.msg import MissionStatus
from hl_navigation import robot_body
from nav_msgs.msg import Odometry
import numpy as np
from rclpy.serialization import deserialize_message
import rosbag2_py
from std_msgs.msg import String
import yaml

TYPES = {'/odom': Odometry, '/hl/mission/status': MissionStatus, '/hl/sim/scenario': String,
         '/hl/manipulation/arms': String}
LEGS = {'walk_to_table': 'to the table', 'walk_to_truck': 'to the truck, with the box',
        'walk_to_start': 'back to the start'}
EDGE_POINTS = 24       # per side of the footprint: at most 4 cm apart
COLOURS = dict(zip(LEGS, ('#257de0', '#f47230', '#00b894')))
INK, MUTED, OBSTACLE = '#191919', '#666666', '#8c8c8c'
FURNITURE, MARK = '#d9d9d9', '#f0f0f0'


def outline(corners):
    """Return points along the edges of a polygon."""
    corners = np.asarray(corners)
    share = np.linspace(0.0, 1.0, EDGE_POINTS, endpoint=False)[:, None]
    return np.vstack([a + share * (b - a)
                      for a, b in zip(corners, np.roll(corners, -1, axis=0))])


OUTLINE = {arms: outline(corners) for arms, corners in robot_body.FOOTPRINT.items()}


def to_world(points, x, y, yaw):
    cos, sin = math.cos(yaw), math.sin(yaw)
    return points @ np.array([[cos, sin], [-sin, cos]]) + (x, y)


def distance(points, centre, size):
    """Return the smallest distance of the points to a turned rectangle; 0 is a contact."""
    x, y, yaw = centre
    local = to_world(points - (x, y), 0.0, 0.0, -yaw)
    gap = np.maximum(np.abs(local) - np.asarray(size) / 2.0, 0.0)
    return float(np.hypot(gap[:, 0], gap[:, 1]).min())


def measure(track, things):
    """
    Measure one walk.

    track: (time [s], x, y, yaw, forward, sideways and turning speed, arms) per odometry message
    things: (name, [x, y, yaw], [length, width]) of everything that stands in the hall
    """
    nearest, where = math.inf, ''
    for _, x, y, yaw, *_, arms in track:
        body = to_world(OUTLINE.get(arms, OUTLINE[robot_body.HOME]), x, y, yaw)
        for name, centre, size in things:
            gap = distance(body, centre, size)
            if gap < nearest:
                nearest, where = gap, name
    places = np.array([sample[1:3] for sample in track])
    return {
        'time_s': track[-1][0] - track[0][0],
        'path_m': float(np.hypot(*np.diff(places, axis=0).T).sum()),
        'direct_m': math.dist(places[0], places[-1]),
        'clearance_m': nearest, 'nearest': where,
        'top_speed_m_s': max(math.hypot(s[4], s[5]) for s in track),
        'top_turn_rad_s': max(abs(s[6]) for s in track),
    }


def read(bag):
    """Return the scene of a recording and the track of every walk."""
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id='mcap'),
                rosbag2_py.ConverterOptions('', ''))
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(TYPES)))
    record, step, arms, tracks = None, '', robot_body.HOME, {}
    while reader.has_next():
        topic, data, _ = reader.read_next()
        msg = deserialize_message(data, TYPES[topic])
        if topic == '/hl/sim/scenario':
            record = scenario.from_dict(yaml.safe_load(msg.data))
        elif topic == '/hl/mission/status':
            step = msg.current_step if msg.state in (msg.RUNNING, msg.RECOVERING) else ''
        elif topic == '/hl/manipulation/arms':
            arms = msg.data
        elif step in LEGS:
            pose, twist, stamp = msg.pose.pose, msg.twist.twist, msg.header.stamp
            yaw = 2.0 * math.atan2(pose.orientation.z, pose.orientation.w)
            tracks.setdefault(step, []).append(
                (stamp.sec + stamp.nanosec * 1e-9, pose.position.x, pose.position.y, yaw,
                 twist.linear.x, twist.linear.y, twist.angular.z, arms))
    if record is None:
        raise ValueError(f'{bag}: no scenario')
    return record, tracks


def standing(record):
    config = scenario.load_config(record.name)
    return scenario.furniture(config, record), [
        (o['name'], o['pose'], o['size'][:2]) for o in record.obstacles]


def summarize(rows):
    """Return one line per leg: how many walks, the median and the worst values."""
    result = {}
    for leg in LEGS:
        walks = [row for row in rows if row['leg'] == leg]
        if walks:
            result[leg] = {
                'walks': len(walks),
                'median_time_s': statistics.median(w['time_s'] for w in walks),
                'longest_time_s': max(w['time_s'] for w in walks),
                'median_detour': statistics.median(w['path_m'] / w['direct_m'] for w in walks),
                'median_clearance_m': statistics.median(w['clearance_m'] for w in walks),
                'smallest_clearance_m': min(w['clearance_m'] for w in walks),
                'top_speed_m_s': max(w['top_speed_m_s'] for w in walks),
            }
    return result


def draw(path, scenes):
    """Draw the tracks of some recordings from above, one panel per seed."""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, axes = plt.subplots(1, len(scenes), figsize=(3.6 * len(scenes), 4.6), squeeze=False,
                             sharey=True, facecolor='white')
    for ax, (record, tracks) in zip(axes[0], scenes):
        furniture, obstacles = standing(record)
        marks = scenario.floor_marks(scenario.load_config(record.name), record)
        for things, colour in ((marks, MARK), (furniture, FURNITURE), (obstacles, OBSTACLE)):
            for name, (x, y, yaw), (length, width) in things:
                corners = np.array([[1, 1], [1, -1], [-1, -1], [-1, 1]]) * (length / 2, width / 2)
                ax.fill(*to_world(corners, x, y, yaw).T, color=colour, linewidth=0,
                        label='obstacle, not on the map' if name == 'obstacle_0' else None)
                if things is furniture:
                    ax.text(x, y, name, ha='center', va='center', color=INK, fontsize=9)
        for leg, track in tracks.items():
            ax.plot([s[1] for s in track], [s[2] for s in track], color=COLOURS[leg],
                    linewidth=2, solid_capstyle='round', label=LEGS[leg])
        ax.plot(*record.start_pose[:2], 'o', color=INK, markersize=8, markeredgecolor='white',
                markeredgewidth=2)
        ax.annotate('start', record.start_pose[:2], (0, 9), textcoords='offset points',
                    ha='center', color=INK, fontsize=9)
        ax.set_title(f'seed {record.seed}', color=INK, fontsize=10)
        ax.set_aspect('equal')
        ax.set(xlim=(-1.5, 3.0), ylim=(-1.0, 3.6), xlabel='x [m]', xticks=range(-1, 4))
        ax.tick_params(colors=MUTED, length=0, labelsize=8)
        ax.xaxis.label.set(color=MUTED, size=9)
        ax.grid(color='#ececec', linewidth=1)
        ax.set_axisbelow(True)
        for spine in ax.spines.values():
            spine.set_visible(False)
    axes[0][0].set_ylabel('y [m]', color=MUTED, size=9)
    handles, labels = axes[0][0].get_legend_handles_labels()
    fig.legend(handles, labels, loc='lower center', ncol=len(labels), frameon=False,
               labelcolor=INK, fontsize=9)
    fig.tight_layout(rect=(0, 0.07, 1, 1))
    fig.savefig(path, dpi=160, bbox_inches='tight')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('campaign', type=Path, help='local_array.json of a delivery campaign')
    parser.add_argument('--csv', type=Path, help='one row per walk')
    parser.add_argument('--summary', type=Path, help='JSON with one entry per leg')
    parser.add_argument('--figure', type=Path, help='the tracks of --figure-seeds from above')
    parser.add_argument('--figure-seeds', default='0,1,2')
    args = parser.parse_args()
    drawn = [int(seed) for seed in args.figure_seeds.split(',')]
    rows, scenes = [], {}
    for trial in json.loads(args.campaign.read_text())['trials']:
        record, tracks = read(trial['bag'])
        things = [thing for group in standing(record) for thing in group]
        for leg, track in tracks.items():
            rows.append({'seed': trial['seed'], 'leg': leg, **measure(track, things)})
        if trial['seed'] in drawn:
            scenes[trial['seed']] = (record, tracks)
    summary = summarize(rows)
    print(json.dumps(summary, indent=2))
    if args.summary:
        args.summary.write_text(json.dumps(summary, indent=2) + '\n')
    if args.csv and rows:
        with args.csv.open('w', newline='') as stream:
            writer = csv.DictWriter(stream, rows[0], lineterminator='\n')
            writer.writeheader()
            writer.writerows({key: round(value, 4) if isinstance(value, float) else value
                              for key, value in row.items()} for row in rows)
    if args.figure:
        draw(args.figure, [scenes[seed] for seed in drawn if seed in scenes])


if __name__ == '__main__':
    main()
