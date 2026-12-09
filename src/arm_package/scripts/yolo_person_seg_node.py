#!/usr/bin/env python3

import os
os.environ['OMP_NUM_THREADS'] = '1'
os.environ['MKL_NUM_THREADS'] = '1'
os.environ['OPENBLAS_NUM_THREADS'] = '1'
import time
import cv2
cv2.setNumThreads(1)
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from sensor_msgs.msg import Image
from vision_msgs.msg import (
    Detection2DArray,
    Detection2D,
    ObjectHypothesisWithPose
)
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
        super().__init__('yolo_person_seg_node')

        self.bridge = CvBridge()

        model_path = os.environ.get("YOLO_MODEL_PATH", "").strip()

        if not model_path:
            raise RuntimeError(
                "YOLO_MODEL_PATH is not set. "
                "Please specify the YOLO11n-Seg weights file."
            )

        model_path = os.path.abspath(
            os.path.expanduser(model_path)
        )

        if not os.path.isfile(model_path):
            raise FileNotFoundError(
                f"YOLO model weights not found: {model_path}"
            )

        self.get_logger().info(
            f"Loading YOLO model: {model_path}"
        )

        self.model = YOLO(model_path)

        self.get_logger().info(
            'RUNTIME THREAD CONFIG | '
            f'torch_intra={torch.get_num_threads()} | '
            f'torch_inter={torch.get_num_interop_threads()} | '
            f'opencv={cv2.getNumThreads()} | '
            f'OMP={os.environ.get("OMP_NUM_THREADS")} | '
            f'MKL={os.environ.get("MKL_NUM_THREADS")} | '
            f'OPENBLAS={os.environ.get("OPENBLAS_NUM_THREADS")}'
        )

        self.mask_publisher = self.create_publisher(
            Image,
            '/yolo/person_mask',
            10
        )

        self.rgb_publisher = self.create_publisher(
            Image,
            '/yolo/person_rgb',
            10
        )

        self.detection_publisher = self.create_publisher(
            Detection2DArray,
            '/yolo/person_detections',
            10
        )

        self.subscription = self.create_subscription(
            Image,
            '/fixed_cam/camera/image_raw',
            self.image_callback,
            QoSProfile(
                history=HistoryPolicy.KEEP_LAST,
                depth=1,
                reliability=ReliabilityPolicy.BEST_EFFORT
            )
        )

        self.frame_count = 0
        self.max_inference_hz = 6.0
        self.last_inference_time = 0.0

        self.get_logger().info(
            'YOLO11n-Seg initialized. Waiting for camera images.'
        )

    def image_callback(self, msg):

        now = time.monotonic()
        if now - self.last_inference_time < 1.0 / self.max_inference_hz:
            return
        self.last_inference_time = now

        try:
            image = self.bridge.imgmsg_to_cv2(
                msg,
                desired_encoding='bgr8'
            )

            start_time = time.perf_counter()

            results = self.model.predict(
                source=image,
                imgsz=416,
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

            detection_array = Detection2DArray()
            detection_array.header = msg.header

            if result.boxes is not None:
                boxes_xyxy = result.boxes.xyxy.detach().cpu().numpy()
                confidences = result.boxes.conf.detach().cpu().numpy()
                class_ids = result.boxes.cls.detach().cpu().numpy()
                names = self.model.names

                for box, confidence, class_id in zip(
                    boxes_xyxy, confidences, class_ids
                ):
                    x1, y1, x2, y2 = map(float, box)

                    detection = Detection2D()
                    detection.header = msg.header

                    detection.bbox.center.position.x = (x1 + x2) / 2.0
                    detection.bbox.center.position.y = (y1 + y2) / 2.0
                    detection.bbox.center.theta = 0.0
                    detection.bbox.size_x = max(0.0, x2 - x1)
                    detection.bbox.size_y = max(0.0, y2 - y1)

                    class_index = int(class_id)

                    if isinstance(names, dict):
                        class_name = names.get(
                            class_index, str(class_index)
                        )
                    else:
                        class_name = (
                            names[class_index]
                            if 0 <= class_index < len(names)
                            else str(class_index)
                        )

                    hypothesis = ObjectHypothesisWithPose()
                    hypothesis.hypothesis.class_id = str(class_name)
                    hypothesis.hypothesis.score = float(confidence)

                    detection.results.append(hypothesis)
                    detection_array.detections.append(detection)

            self.rgb_publisher.publish(msg)
            self.mask_publisher.publish(mask_msg)
            self.detection_publisher.publish(detection_array)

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
