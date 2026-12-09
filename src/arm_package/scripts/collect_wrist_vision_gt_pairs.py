#!/usr/bin/env python3

import time
import csv
import math
from pathlib import Path
from datetime import datetime
from statistics import mean, median

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import PointStamped
from gazebo_msgs.srv import GetEntityState


class PairCollector(Node):

    def __init__(self):
        super().__init__('wrist_vision_ground_truth_pair_collector')

        self.client = self.create_client(
            GetEntityState,
            '/gazebo/get_entity_state'
        )

        self.subscription = self.create_subscription(
            PointStamped,
            '/human/wrist/visible_body_median_world',
            self.vision_callback,
            10
        )

        self.pairs = []
        self.pending = False
        self.pending_vision = None

        self.max_time_difference = 0.15

    def vision_callback(self, msg):

        if self.pending:
            return

        if not self.client.service_is_ready():
            return

        request = GetEntityState.Request()
        request.name = 'human_test_actor'
        request.reference_frame = 'world'

        self.pending = True
        self.pending_vision = msg

        future = self.client.call_async(request)
        future.add_done_callback(self.ground_truth_callback)

    def ground_truth_callback(self, future):

        vision = self.pending_vision

        self.pending = False
        self.pending_vision = None

        try:
            response = future.result()

            if not response.success:
                print('Ground truth request failed.')
                return

            gt = response.state.pose.position

            vt = (
                vision.header.stamp.sec
                + vision.header.stamp.nanosec * 1e-9
            )

            gt_stamp = response.header.stamp

            gt_time = (
                gt_stamp.sec
                + gt_stamp.nanosec * 1e-9
            )

            dt = abs(vt - gt_time)

            if dt > self.max_time_difference:
                print(
                    f'Discarded pair: timestamp difference '
                    f'{dt * 1000:.1f} ms'
                )
                return

            v = (
                vision.point.x,
                vision.point.y,
                vision.point.z
            )

            g = (gt.x, gt.y, gt.z)

            error = tuple(
                v[i] - g[i] for i in range(3)
            )

            pair = {
                'vision_time': vt,
                'gt_time': gt_time,
                'dt_ms': dt * 1000,
                'vision': v,
                'ground_truth': g,
                'error': error
            }

            self.pairs.append(pair)

            n = len(self.pairs)

            print(f'\n========== PAIR {n} ==========')
            print(f'Vision timestamp: {vt:.3f}')
            print(f'Ground Truth timestamp: {gt_time:.3f}')
            print(f'Timestamp difference: {dt * 1000:.1f} ms')

            print(
                'Vision XYZ: '
                f'[{v[0]:.3f}, {v[1]:.3f}, {v[2]:.3f}]'
            )

            print(
                'Ground Truth XYZ: '
                f'[{g[0]:.3f}, {g[1]:.3f}, {g[2]:.3f}]'
            )

            print(
                'Difference XYZ: '
                f'[{error[0]:.3f}, '
                f'{error[1]:.3f}, '
                f'{error[2]:.3f}]'
            )

            print(f'Collected pairs: {n}/3')

        except Exception as exc:
            print(f'Collection error: {exc}')


def save_results(pairs):

    if not pairs:
        print('No valid pairs collected.')
        return

    output = (
        Path.home() / 'Desktop' / 'arm_ws'
        / f'wrist_vision_gt_pairs_{datetime.now():%Y%m%d_%H%M%S}.csv'
    )

    with open(output, 'w', newline='') as f:

        writer = csv.writer(f)

        writer.writerow([
            'Pair',
            'Vision_Time',
            'GT_Time',
            'Timestamp_Difference_ms',
            'Vision_X', 'Vision_Y', 'Vision_Z',
            'GT_X', 'GT_Y', 'GT_Z',
            'Error_X', 'Error_Y', 'Error_Z'
        ])

        for i, p in enumerate(pairs, 1):

            writer.writerow([
                i,
                p['vision_time'],
                p['gt_time'],
                p['dt_ms'],
                *p['vision'],
                *p['ground_truth'],
                *p['error']
            ])

    errors = [p['error'] for p in pairs]

    print('\n========== SUMMARY ==========')

    for i, axis in enumerate(['X', 'Y', 'Z']):

        values = [e[i] for e in errors]

        print(
            f'{axis}: Mean = {mean(values):.4f} m, '
            f'Median = {median(values):.4f} m'
        )

    distances = [
        math.sqrt(sum(x*x for x in e))
        for e in errors
    ]

    print(
        f'Mean Euclidean coordinate difference: '
        f'{mean(distances):.4f} m'
    )

    print(f'\nCSV saved to: {output}')

    print(
        '\nNOTE: Vision estimates the visible-body median, '
        'while Gazebo reports the actor origin. '
        'Their difference is not yet a calibrated localization error.'
    )


def main():

    rclpy.init()

    node = PairCollector()

    print('Waiting for Gazebo service...')

    deadline = time.monotonic() + 20

    while not node.client.wait_for_service(timeout_sec=1.0):

        if time.monotonic() > deadline:
            print('Gazebo service unavailable.')
            node.destroy_node()
            rclpy.shutdown()
            return

    print('Waiting for 3 synchronized vision/ground-truth pairs...')
    print('Maximum timestamp difference: 150 ms')
    print('Maximum collection time: 300 seconds')

    target_pairs = 3
    max_collection_seconds = 600
    status_interval_seconds = 20

    start = time.monotonic()
    last_status = start
    exit_reason = 'unknown'

    try:

        while rclpy.ok() and len(node.pairs) < target_pairs:

            now = time.monotonic()
            elapsed = now - start

            if elapsed >= max_collection_seconds:
                exit_reason = 'timeout'
                break

            rclpy.spin_once(node, timeout_sec=0.2)

            now = time.monotonic()

            if now - last_status >= status_interval_seconds:
                print(
                    f'Progress: {len(node.pairs)}/{target_pairs} '
                    f'| Elapsed: {now - start:.0f}s',
                    flush=True
                )
                last_status = now

        if len(node.pairs) >= target_pairs:
            exit_reason = 'target reached'
        elif exit_reason == 'unknown':
            exit_reason = 'ROS context stopped'

    except KeyboardInterrupt:
        exit_reason = 'user interrupted'
        print('\nCollection interrupted.')

    finally:

        elapsed = time.monotonic() - start

        print(f'\nExit reason: {exit_reason}')
        print(f'Elapsed time: {elapsed:.1f} seconds')
        print(
            f'Collected pairs: {len(node.pairs)}/{target_pairs}'
        )

        save_results(node.pairs)

        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
