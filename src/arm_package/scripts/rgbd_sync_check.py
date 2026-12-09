#!/usr/bin/env python3

import time
import numpy as np
import rclpy
import message_filters

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


class RGBDSyncCheck(Node):

    def __init__(self):
        super().__init__('rgbd_sync_check')

        self.results = []

        self.mask_sub = message_filters.Subscriber(
            self, Image,
            '/yolo/person_mask',
            qos_profile=qos_profile_sensor_data
        )

        self.depth_sub = message_filters.Subscriber(
            self, Image,
            '/fixed_cam/camera/depth/image_raw',
            qos_profile=qos_profile_sensor_data
        )

        self.sync = message_filters.ApproximateTimeSynchronizer(
            [self.mask_sub, self.depth_sub],
            queue_size=30,
            slop=0.1
        )

        self.sync.registerCallback(self.callback)

        self.get_logger().info(
            'Waiting for synchronized Mask + Depth...'
        )

    def callback(self, mask_msg, depth_msg):

        mask = np.frombuffer(
            mask_msg.data, dtype=np.uint8
        ).reshape(mask_msg.height, mask_msg.width)

        depth = np.frombuffer(
            depth_msg.data, dtype=np.float32
        ).reshape(depth_msg.height, depth_msg.width)

        if mask.shape != depth.shape:
            print('ERROR: Image dimensions mismatch')
            return

        mask_pixels = mask > 0

        valid_depth = (
            np.isfinite(depth) &
            (depth > 0.1) &
            (depth < 3.0)
        )

        valid_person = mask_pixels & valid_depth

        count = int(np.count_nonzero(valid_person))

        median = (
            float(np.median(depth[valid_person]))
            if count > 0 else None
        )

        t1 = mask_msg.header.stamp.sec + \
             mask_msg.header.stamp.nanosec * 1e-9

        t2 = depth_msg.header.stamp.sec + \
             depth_msg.header.stamp.nanosec * 1e-9

        dt = abs(t1 - t2)

        self.results.append(count)

        print(
            f'Frame {len(self.results)} | '
            f'Mask pixels: {np.count_nonzero(mask_pixels)} | '
            f'Valid depth pixels: {count} | '
            f'Median depth: {median} m | '
            f'Time diff: {dt:.4f} s'
        )


rclpy.init()
node = RGBDSyncCheck()

start = time.monotonic()

try:
    while len(node.results) < 10:
        if time.monotonic() - start > 40:
            print('TIMEOUT: 40 seconds reached')
            break
        rclpy.spin_once(node, timeout_sec=1.0)

    print('\n========== SUMMARY ==========')
    print('Synchronized frames:', len(node.results))
    print('Frames with valid person depth:',
          sum(x > 0 for x in node.results))
    print('Maximum valid pixels:',
          max(node.results) if node.results else 0)

finally:
    node.destroy_node()
    rclpy.shutdown()
