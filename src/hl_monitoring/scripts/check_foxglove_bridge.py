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
Check a running foxglove_bridge the way the Foxglove app uses it (gate G0 evidence).

    ros2 run hl_monitoring check_foxglove_bridge.py [--url ws://127.0.0.1:8765]
        [--timeout 60] [--json report.json]

Speaks the Foxglove WebSocket protocol: checks that the channels a viewer needs (robot model,
TF, joint states, camera, depth, point cloud, diagnostics) are advertised, receives at least one
message on each, and fetches one robot mesh through the bridge's asset service (package://
URIs), as the 3D panel does to draw the model. Exit code 0 when everything passed.
"""

import argparse
import asyncio
import json
import struct
import sys
import time

REQUIRED_CHANNELS = {
    '/robot_description': 'std_msgs/msg/String',
    '/tf': 'tf2_msgs/msg/TFMessage',
    '/tf_static': 'tf2_msgs/msg/TFMessage',
    '/joint_states': 'sensor_msgs/msg/JointState',
    '/head_camera/color/image_raw': 'sensor_msgs/msg/Image',
    '/head_camera/depth/image_raw': 'sensor_msgs/msg/Image',
    '/lidar/points': 'sensor_msgs/msg/PointCloud2',
    '/diagnostics': 'diagnostic_msgs/msg/DiagnosticArray',
}
MESH_URI = 'package://hl_description/third_party/unitree_g1/meshes/pelvis.STL'
SUBPROTOCOLS = ['foxglove.sdk.v1', 'foxglove.websocket.v1']
OP_MESSAGE_DATA = 0x01
OP_FETCH_ASSET_RESPONSE = 0x04


def parse_message_data(frame):
    """Return (subscription id, receive timestamp [ns], payload) of a MessageData frame."""
    subscription_id, timestamp = struct.unpack_from('<IQ', frame, 1)
    return subscription_id, timestamp, frame[13:]


def parse_fetch_asset_response(frame):
    """Return (request id, ok, error message, data) of a FetchAssetResponse frame."""
    request_id, status, error_length = struct.unpack_from('<IBI', frame, 1)
    error = frame[10:10 + error_length].decode('utf-8', 'replace')
    return request_id, status == 0, error, frame[10 + error_length:]


def is_binary_stl(data):
    return len(data) >= 84 and 84 + 50 * struct.unpack_from('<I', data, 80)[0] == len(data)


async def check(url, required, timeout):
    import websockets

    report = {'url': url, 'channels': {}, 'messages': {}, 'asset': None, 'server': None}
    subscriptions = {}
    deadline = time.monotonic() + timeout
    async with websockets.connect(url, subprotocols=SUBPROTOCOLS, max_size=None,
                                  open_timeout=min(timeout, 20)) as ws:
        report['subprotocol'] = ws.subprotocol
        while time.monotonic() < deadline:
            done = (report['asset'] is not None and
                    all(report['messages'].get(t, 0) > 0 for t in required))
            if done:
                break
            try:
                frame = await asyncio.wait_for(ws.recv(), timeout=deadline - time.monotonic())
            except asyncio.TimeoutError:
                break
            if isinstance(frame, str):
                message = json.loads(frame)
                op = message.get('op')
                if op == 'serverInfo':
                    report['server'] = {k: message.get(k) for k in ('name', 'capabilities')}
                    if 'assets' in (message.get('capabilities') or []):
                        await ws.send(json.dumps(
                            {'op': 'fetchAsset', 'uri': MESH_URI, 'requestId': 1}))
                    else:
                        report['asset'] = {'ok': False, 'error': 'no assets capability'}
                elif op == 'advertise':
                    new = []
                    for channel in message['channels']:
                        topic = channel['topic']
                        report['channels'][topic] = channel.get('schemaName')
                        if topic in required and topic not in subscriptions.values():
                            subscription_id = len(subscriptions) + 1
                            subscriptions[subscription_id] = topic
                            new.append({'id': subscription_id, 'channelId': channel['id']})
                    if new:
                        await ws.send(json.dumps({'op': 'subscribe', 'subscriptions': new}))
            elif frame and frame[0] == OP_MESSAGE_DATA:
                subscription_id, _, _ = parse_message_data(frame)
                topic = subscriptions.get(subscription_id)
                if topic:
                    report['messages'][topic] = report['messages'].get(topic, 0) + 1
            elif frame and frame[0] == OP_FETCH_ASSET_RESPONSE:
                _, ok, error, data = parse_fetch_asset_response(frame)
                report['asset'] = {'uri': MESH_URI, 'ok': ok and is_binary_stl(data),
                                   'bytes': len(data), 'error': error}
    return report


def evaluate(report, required):
    problems = []
    for topic, schema in required.items():
        if topic not in report['channels']:
            problems.append(f'{topic}: not advertised')
        elif report['channels'][topic] != schema:
            problems.append(f'{topic}: schema {report["channels"][topic]}, expected {schema}')
        elif report['messages'].get(topic, 0) == 0:
            problems.append(f'{topic}: no message received')
    if not report['asset'] or not report['asset']['ok']:
        problems.append(f'mesh asset {MESH_URI}: {report["asset"]}')
    return problems


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.strip().splitlines()[0])
    parser.add_argument('--url', default='ws://127.0.0.1:8765')
    parser.add_argument('--timeout', type=float, default=60.0)
    parser.add_argument('--json', help='write the report to this file')
    parser.add_argument('--skip', nargs='*', default=[], help='channels not to require')
    args = parser.parse_args(argv)
    required = {k: v for k, v in REQUIRED_CHANNELS.items() if k not in args.skip}
    try:
        report = asyncio.run(check(args.url, required, args.timeout))
    except OSError as error:
        print(f'cannot connect to {args.url}: {error}', file=sys.stderr)
        return 2
    problems = evaluate(report, required)
    report['problems'] = problems
    report['passed'] = not problems
    text = json.dumps(report, indent=2, sort_keys=True)
    if args.json:
        with open(args.json, 'w') as f:
            f.write(text + '\n')
    print(text)
    return 0 if not problems else 1


if __name__ == '__main__':
    sys.exit(main())
