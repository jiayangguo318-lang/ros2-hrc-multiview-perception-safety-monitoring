#!/usr/bin/env python3

import os
os.environ['OMP_NUM_THREADS'] = '1'
os.environ['MKL_NUM_THREADS'] = '1'
os.environ['OPENBLAS_NUM_THREADS'] = '1'
import time
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import torch
torch.set_num_threads(1)
try:
    torch.set_num_interop_threads(1)
except RuntimeError:
    pass
from ultralytics import YOLO


class YoloPersonSegNode(Node):

    def __init__(self):
        super().__init__('yolo_wrist_person_seg_node')

        self.bridge = CvBridge()

        self.model = YOLO(
            '/mnt/hgfs/yolo_share/yolo11n-seg.pt'
        )

        self.publisher = self.create_publisher(
            Image,
            '/yolo_wrist/person_segmentation',
            10
        )

        self.mask_publisher = self.create_publisher(
            Image,
            '/yolo_wrist/person_mask',
            10
        )

        self.subscription = self.create_subscription(
            Image,
            '/wrist_cam/camera/image_raw',
            self.image_callback,
            qos_profile_sensor_data
        )

        self.frame_count = 0

        self.get_logger().info(
            'YOLO11n-Seg initialized. Waiting for camera images.'
        )

    def image_callback(self, msg):

        try:
            image = self.bridge.imgmsg_to_cv2(
                msg,
                desired_encoding='bgr8'
            )

            start_time = time.perf_counter()

            results = self.model.predict(
                source=image,
                imgsz=320,
                conf=0.05,
                classes=[0],
                device='cpu',
                verbose=False
            )

            result = results[0]

            # Generate binary person mask
            combined_mask = np.zeros(
                (image.shape[0], image.shape[1]),
                dtype=np.uint8
            )

            if result.masks is not None:
                for segment in result.masks.data:
                    segment = segment.cpu().numpy()

                    resized = cv2.resize(
                        segment,
                        (image.shape[1], image.shape[0]),
                        interpolation=cv2.INTER_NEAREST
                    )

                    combined_mask[resized > 0.5] = 255

            mask_msg = self.bridge.cv2_to_imgmsg(
                combined_mask,
                encoding='mono8'
            )
            mask_msg.header = msg.header
            self.mask_publisher.publish(mask_msg)

            annotated_image = result.plot()

            output_msg = self.bridge.cv2_to_imgmsg(
                annotated_image,
                encoding='bgr8'
            )

            output_msg.header = msg.header

            self.publisher.publish(output_msg)

            self.frame_count += 1

            if self.frame_count % 10 == 0:
                person_count = (
                    len(result.boxes)
                    if result.boxes is not None
                    else 0
                )

                elapsed = (
                    time.perf_counter() - start_time
                ) * 1000

                self.get_logger().info(
                    f'Frames: {self.frame_count} | '
                    f'Persons: {person_count} | '
                    f'Inference: {elapsed:.1f} ms'
                )

        except Exception as e:
            self.get_logger().error(str(e))


def main():
    rclpy.init()

    node = YoloPersonSegNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
