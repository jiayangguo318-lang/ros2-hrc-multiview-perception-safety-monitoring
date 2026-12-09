import csv
import time
import threading
from pathlib import Path
from datetime import datetime
from statistics import median
import math

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import (
    QoSProfile,
    ReliabilityPolicy,
    HistoryPolicy,
    DurabilityPolicy
)

from sensor_msgs.msg import Image, PointCloud2
from vision_msgs.msg import Detection2DArray


# ==========================================
# EXPERIMENT CONFIGURATION
# ==========================================

TRIALS = 3
DURATION = 15.0
COOLDOWN = 5.0

TOPICS = [
    # A-compatible fixed camera metrics
    ("CAMERA_RGB", "/fixed_cam/camera/image_raw", Image),
    ("YOLO_RGB", "/yolo/person_rgb", Image),
    ("MASK", "/yolo/person_mask", Image),
    ("DETECTION", "/yolo/person_detections", Detection2DArray),
    ("WORLD_CLOUD", "/human/visible_body_cloud_world", PointCloud2),

    # Wrist camera
    ("WRIST_CAMERA_RGB", "/wrist_cam/camera/image_raw", Image),
    ("WRIST_YOLO_RGB", "/yolo_wrist/person_rgb", Image),
    ("WRIST_MASK", "/yolo_wrist/person_mask", Image),
    ("WRIST_DETECTION", "/yolo_wrist/person_detections",
     Detection2DArray),
    ("WRIST_WORLD_CLOUD",
     "/human/wrist/visible_body_cloud_world", PointCloud2),

    # B fusion outputs (kept separate)
    ("B_FUSED_WORLD_RAW",
     "/stage4/abc/fused_body_cloud_world", PointCloud2),

    ("B_FUSED_WORLD_RGB",
     "/stage4/abc/fused_body_cloud_world_rgb", PointCloud2),
]

FIELDS = [
    "Topic",
    "Messages",
    "Duration_wall_s",
    "Rate_Hz",
    "Age_P50_ms",
    "Age_P95_ms",
    "Age_MAX_ms",
    "Max_Arrival_Gap_s",
]


def percentile(values, p):
    if not values:
        return None

    values = sorted(values)
    pos = (len(values) - 1) * p / 100.0

    lo = math.floor(pos)
    hi = math.ceil(pos)

    if lo == hi:
        return values[lo]

    return values[lo] * (hi - pos) + values[hi] * (pos - lo)


class Collector(Node):

    def __init__(self):
        super().__init__(
            "stage4_b_three_trial_collector",
            parameter_overrides=[
                Parameter("use_sim_time", value=True)
            ]
        )

        self.lock = threading.Lock()
        self.active = False
        self.data = {}

        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=20,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE
        )

        self.subscriptions = {}

        for label, topic, msg_type in TOPICS:

            self.data[label] = {
                "count": 0,
                "ages": [],
                "arrivals": []
            }

            sub = self.create_subscription(
                msg_type,
                topic,
                lambda msg, key=label: self.callback(key, msg),
                qos
            )

            self.subscriptions[label] = sub

    def callback(self, label, msg):

        arrival = time.monotonic()

        with self.lock:

            if not self.active:
                return

            self.data[label]["count"] += 1
            self.data[label]["arrivals"].append(arrival)

            header = getattr(msg, "header", None)

            if header is not None:

                stamp_ns = (
                    header.stamp.sec * 1_000_000_000
                    + header.stamp.nanosec
                )

                if stamp_ns > 0:

                    now_ns = self.get_clock().now().nanoseconds

                    age_ms = (now_ns - stamp_ns) / 1e6

                    self.data[label]["ages"].append(age_ms)

    def start_trial(self):

        with self.lock:

            self.data = {
                label: {
                    "count": 0,
                    "ages": [],
                    "arrivals": []
                }
                for label, _, _ in TOPICS
            }

            self.active = True

    def stop_trial(self):

        with self.lock:

            self.active = False

            return {
                k: {
                    "count": v["count"],
                    "ages": list(v["ages"]),
                    "arrivals": list(v["arrivals"])
                }
                for k, v in self.data.items()
            }


def make_rows(snapshot, duration):

    rows = []

    for label, _, _ in TOPICS:

        d = snapshot[label]

        count = d["count"]
        ages = d["ages"]
        arrivals = d["arrivals"]

        rate = count / duration if duration > 0 else 0

        gaps = [
            arrivals[i] - arrivals[i - 1]
            for i in range(1, len(arrivals))
        ]

        p50 = percentile(ages, 50)
        p95 = percentile(ages, 95)
        max_age = max(ages) if ages else None
        max_gap = max(gaps) if gaps else 0.0

        rows.append({
            "Topic": label,
            "Messages": count,
            "Duration_wall_s": f"{duration:.3f}",
            "Rate_Hz": f"{rate:.3f}",
            "Age_P50_ms": f"{p50:.3f}" if p50 is not None else "",
            "Age_P95_ms": f"{p95:.3f}" if p95 is not None else "",
            "Age_MAX_ms": f"{max_age:.3f}" if max_age is not None else "",
            "Max_Arrival_Gap_s": f"{max_gap:.4f}",
        })

    return rows


def save_sync_log(output, trial, offset):

    path = Path("/tmp/stage4_b_rgb_timestamp_gate.log")

    if not path.exists():
        return offset

    with path.open("r", encoding="utf-8", errors="replace") as f:
        f.seek(offset)
        content = f.read()
        new_offset = f.tell()

    (output / f"B_sync_gate_trial_{trial}.log").write_text(
        content, encoding="utf-8"
    )

    return new_offset


def main():

    rclpy.init()

    node = Collector()

    executor = SingleThreadedExecutor()
    executor.add_node(node)

    thread = threading.Thread(
        target=executor.spin,
        daemon=True
    )
    thread.start()

    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")

    output = (
        Path.home()
        / "Desktop/arm_ws/stage4_experiments/final_results"
        / f"B_naive_fusion_15s_3trials_{timestamp}"
    )

    output.mkdir(parents=True, exist_ok=False)

    log_path = Path("/tmp/stage4_b_rgb_timestamp_gate.log")
    sync_offset = log_path.stat().st_size if log_path.exists() else 0

    try:

        # Wait for Gazebo simulation clock
        print("\nWaiting for ROS simulation clock...")

        deadline = time.monotonic() + 20

        while (
            node.get_clock().now().nanoseconds == 0
            and time.monotonic() < deadline
        ):
            time.sleep(0.2)

        if node.get_clock().now().nanoseconds == 0:
            raise RuntimeError("Simulation clock unavailable.")

        print("\n===== PUBLISHER CHECK =====")

        for label, sub in node.subscriptions.items():
            print(
                f"{label:24s} "
                f"publishers={sub.get_publisher_count()}"
            )

        print("\nWarm-up: 5 seconds...")
        time.sleep(5)

        all_rows = []

        for trial in range(1, TRIALS + 1):

            print(f"\n===== B TRIAL {trial}/{TRIALS} =====")

            node.start_trial()

            start = time.monotonic()
            end = start + DURATION

            while time.monotonic() < end:

                remaining = end - time.monotonic()

                print(
                    f"\rRecording Trial {trial}: "
                    f"{max(0, remaining):.1f}s remaining",
                    end="",
                    flush=True
                )

                time.sleep(min(0.5, max(0, remaining)))

            finish = time.monotonic()

            snapshot = node.stop_trial()

            duration = finish - start

            rows = make_rows(snapshot, duration)

            filename = (
                f"B_runtime_latency_15s_trial_{trial}.csv"
            )

            with (output / filename).open(
                "w", newline="", encoding="utf-8"
            ) as f:

                writer = csv.DictWriter(
                    f, fieldnames=FIELDS
                )
                writer.writeheader()
                writer.writerows(rows)

            for row in rows:
                all_rows.append({
                    "Trial": trial,
                    **row
                })

            sync_offset = save_sync_log(
                output, trial, sync_offset
            )

            print(f"\nTrial {trial} completed.")
            print(f"Duration: {duration:.3f}s")

            for row in rows:
                print(
                    f"{row['Topic']:24s} "
                    f"N={row['Messages']:4d} "
                    f"Rate={row['Rate_Hz']} Hz"
                )

            if trial < TRIALS:
                print(f"\nCooldown: {COOLDOWN}s")
                time.sleep(COOLDOWN)

        # Combined CSV
        summary_fields = ["Trial"] + FIELDS

        with (output / "B_runtime_latency_15s.csv").open(
            "w", newline="", encoding="utf-8"
        ) as f:

            writer = csv.DictWriter(
                f, fieldnames=summary_fields
            )
            writer.writeheader()
            writer.writerows(all_rows)

        # README
        readme = f"""
STAGE 4 - BASELINE B
Naive Dual-Camera Fusion

Date: {datetime.now().isoformat()}
Method: B
Trials: {TRIALS}
Duration per trial: {DURATION} seconds
Cooldown: {COOLDOWN} seconds

A-compatible reference fields:
Topic, Messages, Duration_wall_s, Rate_Hz,
Age_P50_ms, Age_P95_ms, Age_MAX_ms,
Max_Arrival_Gap_s

Fixed camera, wrist camera, raw B fusion output
and RGB B visualization output are recorded separately.

Age:
ROS simulation time at callback minus message header timestamp.

Arrival gap:
Wall-clock callback arrival intervals.

No robot, camera, URDF or controller parameters
were modified by this collector.

Results:
B_runtime_latency_15s.csv
B_runtime_latency_15s_trial_1.csv
B_runtime_latency_15s_trial_2.csv
B_runtime_latency_15s_trial_3.csv
"""

        (output / "README.txt").write_text(
            readme, encoding="utf-8"
        )

        print("\n" + "=" * 55)
        print("ALL THREE B TRIALS COMPLETED")
        print("=" * 55)
        print(f"\nSaved to:\n{output}")

        print("\nFiles:")
        for p in sorted(output.iterdir()):
            print(" ", p.name)

    finally:

        node.active = False

        executor.shutdown()
        thread.join(timeout=2)

        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
