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
