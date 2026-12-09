#!/usr/bin/env python3

import os
os.environ['OMP_NUM_THREADS'] = '2'
os.environ['MKL_NUM_THREADS'] = '2'
os.environ['OPENBLAS_NUM_THREADS'] = '1'

import time
import threading
import cv2
cv2.setNumThreads(1)

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.callback_groups import (
    ReentrantCallbackGroup,
    MutuallyExclusiveCallbackGroup
)
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from sensor_msgs.msg import Image
from vision_msgs.msg import (
    Detection2DArray,
    Detection2D,
    ObjectHypothesisWithPose
)
from cv_bridge import CvBridge

import torch
torch.set_num_threads(2)

try:
    torch.set_num_interop_threads(1)
except RuntimeError:
    pass

from ultralytics import YOLO


class DualCameraYoloSegNode(Node):

    def __init__(self):
        super().__init__('yolo_dual_camera_seg_node')

        self.bridge = CvBridge()

        self.data_lock = threading.Lock()
        self.image_group = ReentrantCallbackGroup()
        self.processing_group = MutuallyExclusiveCallbackGroup()

        # Load exactly one shared model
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

        self.latest = {
            'fixed': None,
            'wrist': None
        }

        # Maximum inference rate: 2 Hz per camera.
        self.min_inference_interval = 0.24
        self.last_inference_time = {
            'fixed': 0.0,
            'wrist': 0.0
        }

        self.pending_since = None
        self.batch_wait_sec = 0.06

        self.received = {
            'fixed': 0,
            'wrist': 0
        }

        self.overwritten = {
            'fixed': 0,
            'wrist': 0
        }

        self.processed = {
            'fixed': 0,
            'wrist': 0
        }

        self.person_counts = {
            'fixed': 0,
            'wrist': 0
        }

        self.mask_pixels = {
            'fixed': 0,
            'wrist': 0
        }

        self.batch_count = 0
        self.batch_sizes = {1: 0, 2: 0}

        self.single_batch_camera = {
            'fixed': 0,
            'wrist': 0
        }

        self.batch_stamp_skews_ms = []
        self.timestamp_pair_rejections = 0
        self.max_rejected_pair_skew_ms = 0.0

        self.mask_publishers = {
            'fixed': self.create_publisher(
                Image,
                '/yolo/person_mask',
                10
            ),
            'wrist': self.create_publisher(
                Image,
                '/yolo_wrist/person_mask',
                10
            )
        }

        # Publish the exact RGB frames used by YOLO.
        self.rgb_publishers = {
            'fixed': self.create_publisher(
                Image,
                '/yolo/person_rgb',
                10
            ),
            'wrist': self.create_publisher(
                Image,
                '/yolo_wrist/person_rgb',
                10
            )
        }

        self.detection_publishers = {
            'fixed': self.create_publisher(
                Detection2DArray,
                '/yolo/person_detections',
                10
            ),
            'wrist': self.create_publisher(
                Detection2DArray,
                '/yolo_wrist/person_detections',
                10
            )
        }

        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE
        )

        # Fixed camera input
        self.fixed_sub = self.create_subscription(
            Image,
            '/fixed_cam/camera/image_raw',
            lambda msg: self.image_callback('fixed', msg),
            qos,
            callback_group=self.image_group
        )

        # Wrist camera input
        self.wrist_sub = self.create_subscription(
            Image,
            '/wrist_cam/camera/image_raw',
            lambda msg: self.image_callback('wrist', msg),
            qos,
            callback_group=self.image_group
        )

        # Collect latest images and process available images in batches.
        self.timer = self.create_timer(
            0.02,
            self.process_pending_batch,
            callback_group=self.processing_group
        )

        self.last_stats_time = time.monotonic()
        self.last_stats_processed = {
            'fixed': 0,
            'wrist': 0
        }

        self.get_logger().info(
            'SHARED YOLO INITIALIZED | '
            'One model | Two RGB cameras | Batch inference'
        )

    def image_callback(self, camera, msg):

        now = time.monotonic()

        with self.data_lock:
            if self.latest[camera] is not None:
                self.overwritten[camera] += 1

            self.latest[camera] = msg
            self.received[camera] += 1

            if self.pending_since is None:
                self.pending_since = now

    def process_pending_batch(self):

        now = time.monotonic()

        # Wait briefly for the other camera to contribute.
        with self.data_lock:

            available = [
                camera for camera in ('fixed', 'wrist')
                if self.latest[camera] is not None
            ]

            eligible = [
                camera for camera in available
                if now - self.last_inference_time[camera]
                >= self.min_inference_interval
            ]

            if not eligible:
                return

            # Inference scheduling is independent for each camera.
            # Preserve original timestamps. Cross-camera temporal
            # matching is handled downstream by Candidate C.

            if (
                len(eligible) < 2
                and (
                    self.pending_since is None
                    or now - self.pending_since < self.batch_wait_sec
                )
            ):
                return

            pending = []

            for camera in eligible:
                msg = self.latest[camera]

                if msg is not None:
                    pending.append((camera, msg))
                    self.latest[camera] = None

            self.pending_since = None

        # Image conversion happens outside the lock.
        batch = []

        for camera, msg in pending:

            try:
                image = self.bridge.imgmsg_to_cv2(
                    msg,
                    desired_encoding='bgr8'
                )

                batch.append((camera, msg, image))

            except Exception as e:
                self.get_logger().error(
                    f'{camera} image conversion failed: {e}'
                )

        if not batch:
            return

        # Measure inference interval start-to-start.
        inference_started = time.monotonic()
        for camera, _, _ in batch:
            self.last_inference_time[camera] = inference_started

        start_time = time.perf_counter()

        try:

            # One inference call for all currently available cameras.
            results = self.model.predict(
                source=[item[2] for item in batch],
                imgsz=416,
                conf=0.05,
                iou=0.45,
                classes=[0],
                device='cpu',
                batch=len(batch),
                verbose=False,
                retina_masks=False
            )

        except Exception as e:

            self.get_logger().error(
                f'Batch inference failed: {e}'
            )
            return

        inference_ms = (
            time.perf_counter() - start_time
        ) * 1000.0

        if len(results) != len(batch):

            self.get_logger().error(
                'Batch output count does not match input count.'
            )
            return

        for (camera, source_msg, image), result in zip(
            batch, results
        ):

            try:

                # Generate binary person mask.
                combined_mask = np.zeros(
                    (image.shape[0], image.shape[1]),
                    dtype=np.uint8
                )

                if result.masks is not None:

                    for segment in result.masks.data:

                        segment = (
                            segment.detach().cpu().numpy()
                        )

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

                # Preserve original camera timestamp and frame ID.
                mask_msg.header = source_msg.header

                # Publish the exact RGB frame used by this YOLO inference.
                self.rgb_publishers[camera].publish(source_msg)

                self.mask_publishers[camera].publish(
                    mask_msg
                )

                # Publish per-instance detection confidence.
                detection_array = Detection2DArray()
                detection_array.header = source_msg.header

                if result.boxes is not None:
                    boxes_xyxy = (
                        result.boxes.xyxy.detach().cpu().numpy()
                    )
                    confidences = (
                        result.boxes.conf.detach().cpu().numpy()
                    )
                    class_ids = (
                        result.boxes.cls.detach().cpu().numpy()
                    )

                    names = self.model.names

                    for box, confidence, class_id in zip(
                        boxes_xyxy,
                        confidences,
                        class_ids
                    ):
                        x1, y1, x2, y2 = map(float, box)

                        detection = Detection2D()
                        detection.header = source_msg.header

                        detection.bbox.center.position.x = (
                            x1 + x2
                        ) / 2.0

                        detection.bbox.center.position.y = (
                            y1 + y2
                        ) / 2.0

                        detection.bbox.center.theta = 0.0

                        detection.bbox.size_x = max(
                            0.0, x2 - x1
                        )

                        detection.bbox.size_y = max(
                            0.0, y2 - y1
                        )

                        class_index = int(class_id)

                        if isinstance(names, dict):
                            class_name = names.get(
                                class_index,
                                str(class_index)
                            )
                        else:
                            class_name = (
                                names[class_index]
                                if 0 <= class_index < len(names)
                                else str(class_index)
                            )

                        hypothesis = ObjectHypothesisWithPose()
                        hypothesis.hypothesis.class_id = str(
                            class_name
                        )
                        hypothesis.hypothesis.score = float(
                            confidence
                        )

                        detection.results.append(hypothesis)
                        detection_array.detections.append(detection)

                self.detection_publishers[camera].publish(
                    detection_array
                )

                self.processed[camera] += 1

                self.person_counts[camera] = (
                    len(result.boxes)
                    if result.boxes is not None
                    else 0
                )

                self.mask_pixels[camera] = int(
                    np.count_nonzero(combined_mask)
                )

            except Exception as e:

                self.get_logger().error(
                    f'{camera} mask generation failed: {e}'
                )

        self.batch_count += 1
        self.batch_sizes[len(batch)] += 1

        if len(batch) == 1:
            self.single_batch_camera[batch[0][0]] += 1

        # Diagnostic only: measure source timestamp difference.
        pair_skew_ms = None

        if len(batch) == 2:
            stamps_ns = [
                source_msg.header.stamp.sec * 1000000000
                + source_msg.header.stamp.nanosec
                for _, source_msg, _ in batch
            ]

            pair_skew_ms = abs(
                stamps_ns[0] - stamps_ns[1]
            ) / 1e6

            self.batch_stamp_skews_ms.append(pair_skew_ms)

        # Report throughput every five batches.
        if self.batch_count % 5 == 0:

            now = time.monotonic()
            elapsed = now - self.last_stats_time

            if elapsed > 0:

                fixed_delta = (
                    self.processed['fixed']
                    - self.last_stats_processed['fixed']
                )

                wrist_delta = (
                    self.processed['wrist']
                    - self.last_stats_processed['wrist']
                )

                fixed_hz = fixed_delta / elapsed
                wrist_hz = wrist_delta / elapsed

                # Cumulative paired-batch timestamp statistics.
                pair_skews = sorted(self.batch_stamp_skews_ms)
                pair_count = len(pair_skews)

                if pair_count:
                    mid = pair_count // 2

                    if pair_count % 2:
                        pair_median = pair_skews[mid]
                    else:
                        pair_median = (
                            pair_skews[mid - 1]
                            + pair_skews[mid]
                        ) / 2.0

                    p95_index = max(
                        0,
                        (95 * pair_count + 99) // 100 - 1
                    )

                    pair_p95 = pair_skews[p95_index]
                    pair_max = pair_skews[-1]

                    pair_le_100 = sum(
                        x <= 100.0 for x in pair_skews
                    )

                    pair_le_200 = sum(
                        x <= 200.0 for x in pair_skews
                    )
                else:
                    pair_median = 0.0
                    pair_p95 = 0.0
                    pair_max = 0.0
                    pair_le_100 = 0
                    pair_le_200 = 0

                pair_skew_text = (
                    f'{pair_skew_ms:.1f}'
                    if pair_skew_ms is not None
                    else 'NA'
                )

                self.get_logger().info(
                    f'BATCH {self.batch_count} | '
                    f'Batch size: {len(batch)} | '
                    f'Paired batches: {self.batch_sizes[2]} | '
                    f'Single Fixed: {self.single_batch_camera["fixed"]} | '
                    f'Single Wrist: {self.single_batch_camera["wrist"]} | '
                    f'Received F/W: {self.received["fixed"]}/'
                    f'{self.received["wrist"]} | '
                    f'Overwritten F/W: {self.overwritten["fixed"]}/'
                    f'{self.overwritten["wrist"]} | '
                    f'Pair rejects: {self.timestamp_pair_rejections} | '
                    f'Max rejected skew: '
                    f'{self.max_rejected_pair_skew_ms:.1f} ms | '
                    f'Pair skew last/median/P95/max: '
                    f'{pair_skew_text}/{pair_median:.1f}/'
                    f'{pair_p95:.1f}/{pair_max:.1f} ms | '
                    f'<=100ms: {pair_le_100}/{pair_count} | '
                    f'<=200ms: {pair_le_200}/{pair_count} | '
                    f'Inference: {inference_ms:.1f} ms | '
                    f'Fixed: {fixed_hz:.2f} Hz '
                    f'(persons={self.person_counts["fixed"]}, '
                    f'mask={self.mask_pixels["fixed"]}) | '
                    f'Wrist: {wrist_hz:.2f} Hz '
                    f'(persons={self.person_counts["wrist"]}, '
                    f'mask={self.mask_pixels["wrist"]})'
                )

                self.last_stats_time = now

                self.last_stats_processed = (
                    self.processed.copy()
                )


def main():

    rclpy.init()

    node = DualCameraYoloSegNode()

    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)

    try:
        executor.spin()

    except KeyboardInterrupt:
        pass

    finally:
        executor.shutdown()
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
