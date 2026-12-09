import rclpy
import csv
import time
import threading
import math

from pathlib import Path
from datetime import datetime
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from sensor_msgs.msg import Image, PointCloud2
from vision_msgs.msg import Detection2DArray


# ==========================================
# CONFIGURATION: MATCH METHOD A 416
# ==========================================

TRIALS = 3
DURATION = 15.0
COOLDOWN = 5.0

TOPICS = [
    # Fixed camera: same five measurements as A
    ("CAMERA_RGB", "/fixed_cam/camera/image_raw", Image),
    ("YOLO_RGB", "/yolo/person_segmentation", Image),
    ("PERSON_MASK", "/yolo/person_mask", Image),
    ("DETECTION", "/yolo/person_detections", Detection2DArray),
    ("WORLD_CLOUD", "/human/visible_body_cloud_world", PointCloud2),

    # Wrist camera
    ("WRIST_RGB", "/wrist_cam/camera/image_raw", Image),
    ("WRIST_YOLO_RGB", "/yolo_wrist/person_segmentation", Image),
    ("WRIST_MASK", "/yolo_wrist/person_mask", Image),
    ("WRIST_DETECTION", "/yolo_wrist/person_detections",
     Detection2DArray),
    ("WRIST_WORLD_CLOUD",
     "/human/wrist/visible_body_cloud_world", PointCloud2),

    # Actual B algorithm output (raw World-frame fusion)
    ("B_FUSED_RAW",
     "/stage4/abc/fused_body_cloud_world", PointCloud2),

    # Colored B visualization output
    ("B_FUSED_RGB",
     "/stage4/abc/fused_body_cloud_world_rgb", PointCloud2),
]

FIELDS = [
    "Topic",
    "Messages",
    "Duration_wall_s",
    "Rate_Hz",
    "Age_samples",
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
            "stage4_B_416_collector",
            parameter_overrides=[
                Parameter("use_sim_time", value=True)
            ]
        )

        self.active = False
        self.lock = threading.Lock()

        self.data = {}
        self.sub_handles = []

        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=50,
            reliability=ReliabilityPolicy.BEST_EFFORT
        )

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

            self.sub_handles.append(sub)

    def callback(self, label, msg):

        arrival = time.monotonic()

        with self.lock:

            if not self.active:
                return

            d = self.data[label]

            d["count"] += 1
            d["arrivals"].append(arrival)

            header = getattr(msg, "header", None)

            if header is not None:

                stamp_ns = (
                    header.stamp.sec * 1_000_000_000
                    + header.stamp.nanosec
                )

                if stamp_ns > 0:

                    now_ns = self.get_clock().now().nanoseconds

                    age_ms = (now_ns - stamp_ns) / 1e6
                    d["ages"].append(age_ms)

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


def build_rows(snapshot, duration):

    rows = []

    for label, _, _ in TOPICS:

        d = snapshot[label]

        count = d["count"]
        ages = d["ages"]
        arrivals = d["arrivals"]

        gaps = [
            arrivals[i] - arrivals[i - 1]
            for i in range(1, len(arrivals))
        ]

        p50 = percentile(ages, 50)
        p95 = percentile(ages, 95)

        row = {
            "Topic": label,
            "Messages": count,
            "Duration_wall_s": round(duration, 3),
            "Rate_Hz": round(count / duration, 3),
            "Age_samples": len(ages),
            "Age_P50_ms": round(p50, 3) if p50 is not None else "",
            "Age_P95_ms": round(p95, 3) if p95 is not None else "",
            "Age_MAX_ms": round(max(ages), 3) if ages else "",
            "Max_Arrival_Gap_s": round(max(gaps), 4) if gaps else 0
        }

        rows.append(row)

    return rows


def save_csv(path, rows, fields):

    with path.open("w", newline="", encoding="utf-8") as f:

        writer = csv.DictWriter(f, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)


def main():

    rclpy.init()

    node = Collector()

    executor = SingleThreadedExecutor()
    executor.add_node(node)

    spin_thread = threading.Thread(
        target=executor.spin,
        daemon=True
    )

    spin_thread.start()

    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")

    output = (
        Path.home()
        / "Desktop/arm_ws/stage4_experiments/final_results"
        / f"B_naive_fusion_416_{timestamp}"
    )

    output.mkdir(parents=True, exist_ok=False)

    log_path = Path("/tmp/stage4_b_rgb_timestamp_gate.log")

    log_offset = (
        log_path.stat().st_size if log_path.exists() else 0
    )

    try:

        print("\n===== WAITING FOR SIMULATION CLOCK =====")

        deadline = time.monotonic() + 20

        while (
            node.get_clock().now().nanoseconds == 0
            and time.monotonic() < deadline
        ):
            time.sleep(0.2)

        if node.get_clock().now().nanoseconds == 0:
            raise RuntimeError("Simulation clock unavailable.")

        print("\n===== PUBLISHER CHECK =====")

        publisher_status = []

        for label, topic, _ in TOPICS:

            count = node.count_publishers(topic)

            line = f"{label}: {topic} | Publishers={count}"

            print(line)
            publisher_status.append(line)

            if count == 0:
                print("WARNING: No publisher detected for", label)

        (output / "publisher_status.txt").write_text(
            "\n".join(publisher_status),
            encoding="utf-8"
        )

        print("\nWarm-up: 5 seconds")
        time.sleep(5)

        if log_path.exists():
            log_offset = log_path.stat().st_size

        combined_rows = []

        for trial in range(1, TRIALS + 1):

            print("\n" + "=" * 50)
            print(f"METHOD B - TRIAL {trial}/{TRIALS}")
            print("=" * 50)

            node.start_trial()

            start = time.monotonic()
            end = start + DURATION

            while time.monotonic() < end:

                remaining = max(0, end - time.monotonic())

                print(
                    f"\rTrial {trial}: "
                    f"{remaining:.1f}s remaining",
                    end="",
                    flush=True
                )

                time.sleep(min(0.5, remaining))

            finish = time.monotonic()

            snapshot = node.stop_trial()

            duration = finish - start

            rows = build_rows(snapshot, duration)

            save_csv(
                output / f"B_trial_{trial}.csv",
                rows,
                FIELDS
            )

            for row in rows:
                combined_rows.append({
                    "Trial": trial,
                    **row
                })

            # Save synchronization log for this trial
            if log_path.exists():

                with log_path.open(
                    "r", encoding="utf-8", errors="replace"
                ) as f:

                    f.seek(log_offset)
                    content = f.read()
                    log_offset = f.tell()

                (output / f"B_sync_trial_{trial}.log").write_text(
                    content,
                    encoding="utf-8"
                )

            print(f"\nTrial {trial} finished.")
            print(f"Duration: {duration:.3f}s")

            for row in rows:

                print(
                    f"{row['Topic']:22s} "
                    f"N={row['Messages']:5d} "
                    f"Rate={row['Rate_Hz']} Hz "
                    f"P95={row['Age_P95_ms']} ms"
                )

            if trial < TRIALS:

                print(f"\nCooldown: {COOLDOWN}s")
                time.sleep(COOLDOWN)

                if log_path.exists():
                    log_offset = log_path.stat().st_size

        save_csv(
            output / "B_all_trials_summary.csv",
            combined_rows,
            ["Trial"] + FIELDS
        )

        readme = f"""
Method: B - Naive Dual-Camera Fusion
Configuration: 416
Trials: {TRIALS}
Duration per trial: {DURATION}s
Total measurement duration: {TRIALS * DURATION}s
Cooldown: {COOLDOWN}s

Metrics:
Message count
Frequency
Age P50/P95/MAX
Maximum message arrival interval

Fixed camera, wrist camera and B fusion output
are recorded separately.

No video recording is performed.
No robot or camera configuration is modified.
"""

        (output / "README.txt").write_text(
            readme,
            encoding="utf-8"
        )

        print("\n" + "=" * 55)
        print("ALL THREE METHOD B TRIALS COMPLETED")
        print("=" * 55)

        print("\nDATA DIRECTORY:")
        print(output)

        print("\nSAVED FILES:")

        for f in sorted(output.iterdir()):
            print(f.name)

    finally:

        node.active = False

        executor.shutdown()
        spin_thread.join(timeout=3)

        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
