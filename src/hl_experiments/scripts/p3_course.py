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

"""Pure helpers for the repeatable P3 Nav2 course."""

import argparse
import math


DEFAULT_COURSE = ((5.0, 0.0, math.pi / 2.0), (5.0, 5.0, math.pi),
                  (0.0, 5.0, -math.pi / 2.0), (0.0, 0.0, 0.0))

# A goal counts as reached only if ground truth agrees, not only Nav2 and its localization.
# 0.25 m and 0.20 rad (11.5 deg) stay inside what the G1 pick accepted (box yaw +-12 deg).
ARRIVAL_TOLERANCE_M = 0.25
ARRIVAL_YAW_TOLERANCE_RAD = 0.20

# Fresh trials saw the first LiDAR message 14.6-21.3 s after start-up on the reference laptop,
# and seed 317 hit the old 20 s wait. 60 s leaves margin inside the 120 s start-up limit.
LIDAR_TIMEOUT_S = 60.0

# The order of p3_stations.xml in hl_orchestration, and the distance each goal keeps from its
# station (MissionManager::waypoint): the station fronts keep station_distance, start keeps 0 m.
STATION_ROUTE = (('pick_station', True), ('place_station', True), ('start_pose', False))


def parse_waypoint(value):
    parts = tuple(float(part) for part in value.split(','))
    if len(parts) != 3 or not all(math.isfinite(part) for part in parts):
        raise argparse.ArgumentTypeError('waypoints use finite x,y,yaw values in metres and rad')
    return parts


def course_summary(course, start=(0.0, 0.0), start_yaw=0.0):
    """Return route length [m] and commanded heading changes [count]."""
    route_distance = 0.0
    turns = 0
    previous = start
    yaw = start_yaw
    for x, y, target_yaw in course:
        route_distance += math.hypot(x - previous[0], y - previous[1])
        delta = math.atan2(math.sin(target_yaw - yaw), math.cos(target_yaw - yaw))
        if abs(delta) >= 0.35:
            turns += 1
        previous = (x, y)
        yaw = target_yaw
    return route_distance, turns


def station_goals(record, distance=0.5):
    """Return the map-frame goals (x, y, yaw) of the station route, as the mission sends them."""
    goals = []
    for name, keeps_distance in STATION_ROUTE:
        x, y, yaw = (float(value) for value in record[name][:3])
        back = distance if keeps_distance else 0.0
        goals.append((x - back * math.cos(yaw), y - back * math.sin(yaw), yaw))
    return tuple(goals)


def first_message_time(recorded_s, elapsed_s):
    """Keep the time of the first message [s]; later messages leave it unchanged."""
    return elapsed_s if recorded_s is None else recorded_s


def spread(values):
    """Return the minimum, median and maximum of the known values, or None for each."""
    known = sorted(float(value) for value in values if value is not None)
    if not known:
        return {'min': None, 'median': None, 'max': None}
    middle = len(known) // 2
    median = known[middle] if len(known) % 2 else (known[middle - 1] + known[middle]) / 2.0
    return {'min': known[0], 'median': median, 'max': known[-1]}


def arrival(goal, pose, tolerance_m=ARRIVAL_TOLERANCE_M,
            yaw_tolerance_rad=ARRIVAL_YAW_TOLERANCE_RAD):
    """Compare a ground-truth pose (x, y, yaw) with its goal; errors in metres and rad."""
    position_error = math.hypot(pose[0] - goal[0], pose[1] - goal[1])
    yaw_error = abs(math.atan2(math.sin(pose[2] - goal[2]), math.cos(pose[2] - goal[2])))
    return {
        'arrival_position_error_m': position_error,
        'arrival_yaw_error_rad': yaw_error,
        'arrived': position_error <= tolerance_m and yaw_error <= yaw_tolerance_rad,
    }
