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
from gazebo_msgs.msg import ModelStates


class BufferedCollector(Node):
    def __init__(self):
        super().__init__('wrist_gt_buffered_collector')

        self.set_parameters([
            Parameter('use_sim_time', Parameter.Type.BOOL, True)
        ])

        self.history = deque(maxlen=3000)
        self.pending = deque(maxlen=100)
        self.pairs = []
        self.last_vision_time = -1.0
        self.tolerance = 0.15
        self.target = 3

        self.create_subscription(
            ModelStates,
            '/gazebo/model_states',
            self.gt_callback,
            100
        )

        self.create_subscription(
            PointStamped,
            '/human/wrist/visible_body_median_world',
            self.vision_callback,
            20
        )

    def gt_callback(self, msg):
        if 'human_test_actor' not in msg.name:
            return

        i = msg.name.index('human_test_actor')
        p = msg.pose[i].position
        t = self.get_clock().now().nanoseconds / 1e9

        if t <= 0:
            return

        sample = (t, (p.x, p.y, p.z))

        if self.history and t < self.history[-1][0]:
            self.history.clear()

        if self.history and abs(t - self.history[-1][0]) < 1e-9:
            self.history[-1] = sample
        else:
            self.history.append(sample)

        self.match_pending()

    def vision_callback(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

        if t <= self.last_vision_time:
            return

        self.last_vision_time = t

        v = (msg.point.x, msg.point.y, msg.point.z)
        self.pending.append((t, v))
        self.match_pending()

    def find_ground_truth(self, t):
        if not self.history:
            return None

        samples = list(self.history)

        before = None
        after = None

        for sample in samples:
            if sample[0] <= t:
                before = sample
            if sample[0] >= t:
                after = sample
                break

        if before and after:
            left_dt = t - before[0]
            right_dt = after[0] - t

            if max(left_dt, right_dt) <= self.tolerance:
                if abs(after[0] - before[0]) < 1e-9:
                    return before[1], max(left_dt, right_dt) * 1000, 'exact'

                ratio = left_dt / (after[0] - before[0])
                pos = tuple(
                    before[1][i] + ratio * (after[1][i] - before[1][i])
                    for i in range(3)
                )
                return pos, max(left_dt, right_dt) * 1000, 'interpolated'

        nearest = min(samples, key=lambda s: abs(s[0] - t))
        dt = abs(nearest[0] - t)

        if dt <= self.tolerance:
            return nearest[1], dt * 1000, 'nearest'

        return None

    def match_pending(self):
        if not self.history or len(self.pairs) >= self.target:
            return

        remaining = deque()

        while self.pending and len(self.pairs) < self.target:
            t, vision = self.pending.popleft()
            result = self.find_ground_truth(t)

            if result is None:
                oldest = self.history[0][0]
                latest = self.history[-1][0]

                if t < oldest - self.tolerance or t < latest - self.tolerance:
                    print(f'Discarded unmatched vision timestamp: {t:.3f}')
                else:
                    remaining.append((t, vision))
                continue

            gt, dt_ms, method = result
            error = tuple(vision[i] - gt[i] for i in range(3))

            self.pairs.append({
                'vision_time': t,
                'dt_ms': dt_ms,
                'method': method,
                'vision': vision,
                'gt': gt,
                'error': error
            })

            n = len(self.pairs)
            print(f'\n========== PAIR {n}/{self.target} ==========')
            print(f'Vision time: {t:.3f}')
            print(f'GT matching method: {method}')
            print(f'Temporal offset: {dt_ms:.1f} ms')
            print(f'Vision XYZ: {vision}')
            print(f'GT XYZ: {gt}')
            print(f'Difference XYZ: {error}', flush=True)

        self.pending = remaining


def save_results(pairs):
    if not pairs:
        print('No valid pairs collected.')
        return

    output = (
        Path.home() / 'Desktop' / 'arm_ws' /
        f'wrist_gt_buffered_{datetime.now():%Y%m%d_%H%M%S}.csv'
    )

    with open(output, 'w', newline='') as f:
        writer = csv.writer(f)
        writer.writerow([
            'Pair', 'Vision_Time', 'Temporal_Offset_ms', 'GT_Method',
            'Vision_X', 'Vision_Y', 'Vision_Z',
            'GT_X', 'GT_Y', 'GT_Z',
            'Difference_X', 'Difference_Y', 'Difference_Z'
        ])

        for i, p in enumerate(pairs, 1):
            writer.writerow([
                i, p['vision_time'], p['dt_ms'], p['method'],
                *p['vision'], *p['gt'], *p['error']
            ])

    errors = [p['error'] for p in pairs]

    print('\n========== SUMMARY ==========')

    for i, axis in enumerate(['X', 'Y', 'Z']):
        values = [e[i] for e in errors]
        mae = mean(abs(v) for v in values)
        rmse = math.sqrt(mean(v*v for v in values))
        bias = mean(values)

        print(
            f'{axis}: Bias={bias:.4f} m | '
            f'MAE={mae:.4f} m | RMSE={rmse:.4f} m'
        )

    distances = [
        math.sqrt(sum(v*v for v in e))
        for e in errors
    ]

    print(f'Mean Euclidean discrepancy: {mean(distances):.4f} m')
    print(f'CSV saved: {output}')
    print(
        'NOTE: Vision visible-body median and Gazebo actor pose '
        'are different physical reference points. '
        'These statistics are actor-origin discrepancies, '
        'not calibrated localization accuracy.'
    )


def main():
    rclpy.init()
    node = BufferedCollector()

    print('Using buffered Gazebo ModelStates.')
    print('Waiting for simulation clock and human states...')

    start = time.monotonic()
    last_status = start

    try:
        while rclpy.ok() and len(node.pairs) < node.target:
            rclpy.spin_once(node, timeout_sec=0.1)

            now = time.monotonic()

            if now - start > 180:
                print('Collection timeout.')
                break

            if now - last_status >= 10:
                sim_time = node.get_clock().now().nanoseconds / 1e9
                print(
                    f'Progress: {len(node.pairs)}/{node.target} '
                    f'| GT history: {len(node.history)} '
                    f'| Sim time: {sim_time:.3f}',
                    flush=True
                )
                last_status = now

    except KeyboardInterrupt:
        print('\nCollection interrupted.')

    finally:
        print(f'\nCollected: {len(node.pairs)}/{node.target}')
        save_results(node.pairs)
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
