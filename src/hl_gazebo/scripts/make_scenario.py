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
Write the world file and scenario.yaml of one seeded P1 scenario.

Usage: make_scenario.py --seed N --output DIR [--name p1_cell]
"""

import argparse
import pathlib

from hl_gazebo import scenario


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--seed', type=int, required=True)
    parser.add_argument('--output', type=pathlib.Path, required=True)
    parser.add_argument('--name', default='p1_cell')
    args = parser.parse_args()
    world, record = scenario.write(args.seed, args.output, args.name)
    box = record.box
    print(f'{world}: table {record.table_top} m, shelf {record.shelf_top} m, slot {record.slot}, '
          f'{box.kind} {box.mass} kg at {box.pose}')


if __name__ == '__main__':
    main()
