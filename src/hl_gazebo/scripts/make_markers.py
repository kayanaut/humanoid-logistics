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
Generate the ArUco textures of the box faces (models/markers/*.png).

Each texture is the marker on a white quiet zone of one cell, so the black square covers
`marker_size` of the face and the texture `marker_size * (cells + 2) / cells`. The dictionary,
the number of ids and the resolution come from config/boxes.yaml. The PNGs are committed;
test_scenario.py regenerates them and checks that they are unchanged.

Usage: make_markers.py [--output DIR]
"""

import argparse
import pathlib

import cv2
import numpy as np
import yaml

PACKAGE = pathlib.Path(__file__).resolve().parent.parent


def marker_image(dictionary_name, marker_id, cells, pixels_per_cell):
    dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dictionary_name))
    side = cells * pixels_per_cell
    if hasattr(cv2.aruco, 'generateImageMarker'):  # OpenCV >= 4.7
        marker = cv2.aruco.generateImageMarker(dictionary, marker_id, side)
    else:
        marker = cv2.aruco.drawMarker(dictionary, marker_id, side)
    border = pixels_per_cell
    image = np.full((side + 2 * border, side + 2 * border), 255, np.uint8)
    image[border:border + side, border:border + side] = marker
    return image


def generate(output):
    config = yaml.safe_load((PACKAGE / 'config' / 'boxes.yaml').read_text())['markers']
    output.mkdir(parents=True, exist_ok=True)
    paths = []
    for marker_id in range(config['count']):
        image = marker_image(config['dictionary'], marker_id, config['cells'],
                             config['pixels_per_cell'])
        path = output / f"{config['dictionary'].lower()}_{marker_id:03d}.png"
        cv2.imwrite(str(path), image)
        paths.append(path)
    return paths


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--output', type=pathlib.Path, default=PACKAGE / 'models' / 'markers')
    args = parser.parse_args()
    paths = generate(args.output)
    print(f'{len(paths)} markers in {args.output}')


if __name__ == '__main__':
    main()
