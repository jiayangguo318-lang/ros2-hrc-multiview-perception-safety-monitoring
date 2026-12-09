#!/usr/bin/env python3
import csv
import math
import time
from pathlib import Path
from datetime import datetime
from collections import deque
from statistics import mean

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from geometry_msgs.msg import PointStamped
from gazebo_msgs.msg import LinkStates

JOINTS = ['Hips', 'Spine', 'Spine1', 'Neck', 'Neck1', 'Head']

def main():
    rclpy.init()
    node = Node('wrist_skeleton_reference_collector')
    node.set_parameters([
        Parameter('use_sim_time', Parameter.Type.BOOL, True)
    ])

    history = deque(maxlen=1000)
    pending = deque()
    pairs = []
    target = 20
    tolerance = 0.15
    last_vision = -1.0

    def link_callback(msg):
        t = node.get_clock().now().nanoseconds / 1e9
        positions = {}

        for name, pose in zip(msg.name, msg.pose):
            for joint in JOINTS:
                if name.endswith('::' + joint):
                    p = pose.position
                    positions[joint] = (p.x, p.y, p.z)

        if positions and t > 0:
            history.append((t, positions))
            match_pending()

    def vision_callback(msg):
        nonlocal last_vision

        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if t <= last_vision:
            return

        last_vision = t
        pending.append((t, (
            msg.point.x, msg.point.y, msg.point.z
        )))
        match_pending()

    def match_pending():
        while pending and len(pairs) < target and history:
            t, vision = pending[0]

            nearest = min(history, key=lambda s: abs(s[0] - t))
            dt = abs(nearest[0] - t)

            if dt > tolerance:
                if history[-1][0] > t + tolerance:
                    pending.popleft()
                    print(f'Discarded unmatched vision: {dt*1000:.1f} ms')
                return

            pending.popleft()
            gt_time, positions = nearest

            available = {
                joint: positions[joint]
                for joint in JOINTS if joint in positions
            }

            if not available:
                continue

            results = {}
            print(f'\n========== PAIR {len(pairs)+1}/{target} ==========')
            print(f'Vision time: {t:.3f} | GT time: {gt_time:.3f}')
            print(f'Time offset: {dt*1000:.1f} ms')
            print(f'Vision XYZ: {vision}')

            for joint, gt in available.items():
                diff = tuple(vision[i] - gt[i] for i in range(3))
                distance = math.sqrt(sum(v*v for v in diff))
                results[joint] = (gt, diff, distance)
                print(
                    f'{joint:8s} | GT={gt} | '
                    f'Diff={diff} | Distance={distance:.3f} m'
                )

            pairs.append({
                'time': t,
                'offset': dt * 1000,
                'vision': vision,
                'results': results
            })

    node.create_subscription(
        LinkStates, '/gazebo/link_states', link_callback, 100
    )
    node.create_subscription(
        PointStamped,
        '/human/wrist/visible_body_median_world',
        vision_callback, 20
    )

    print('Collecting 3 synchronized vision/skeleton pairs...')
    start = time.monotonic()

    try:
        while rclpy.ok() and len(pairs) < target:
            rclpy.spin_once(node, timeout_sec=0.1)

            if time.monotonic() - start > 180:
                print('Collection timeout.')
                break

    except KeyboardInterrupt:
        print('Collection interrupted.')

    finally:
        print(f'\nCollected: {len(pairs)}/{target}')

        if pairs:
            output = (
                Path.home() / 'Desktop' / 'arm_ws' /
                f'wrist_skeleton_pairs_{datetime.now():%Y%m%d_%H%M%S}.csv'
            )

            with open(output, 'w', newline='') as f:
                writer = csv.writer(f)
                writer.writerow([
                    'Vision_Time', 'Time_Offset_ms', 'Joint',
                    'Vision_X', 'Vision_Y', 'Vision_Z',
                    'Joint_X', 'Joint_Y', 'Joint_Z',
                    'Diff_X', 'Diff_Y', 'Diff_Z', 'Distance_m'
                ])

                for pair in pairs:
                    for joint, (gt, diff, distance) in pair['results'].items():
                        writer.writerow([
                            pair['time'], pair['offset'], joint,
                            *pair['vision'], *gt, *diff, distance
                        ])

            print('\n========== MEAN DISTANCE BY JOINT ==========')
            for joint in JOINTS:
                values = [
                    p['results'][joint][2]
                    for p in pairs if joint in p['results']
                ]
                if values:
                    print(
                        f'{joint:8s}: {mean(values):.4f} m '
                        f'({len(values)} pairs)'
                    )

            print(f'\nCSV saved: {output}')

        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
