import csv
import time
import threading
from pathlib import Path
from datetime import datetime

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import (
    QoSProfile, ReliabilityPolicy, HistoryPolicy
)

from sensor_msgs.msg import Image, PointCloud2
from vision_msgs.msg import Detection2DArray


TRIALS = 3
DURATION = 15.0
COOLDOWN = 5.0

TOPICS = [
    ("CAMERA_RGB", "/fixed_cam/camera/image_raw", Image),
    ("YOLO_RGB", "/yolo/person_rgb", Image),
    ("PERSON_MASK", "/yolo/person_mask", Image),
    ("DETECTION", "/yolo/person_detections", Detection2DArray),
    ("WORLD_CLOUD", "/human/visible_body_cloud_world", PointCloud2),
]

FIELDS = [
    "Topic", "Messages", "Duration_wall_s", "Rate_Hz",
    "Age_samples", "Age_P50_ms", "Age_P95_ms",
    "Age_MAX_ms", "Max_Arrival_Gap_s"
]

ROOT = Path.home() / "Desktop/arm_ws/stage4_experiments/final_results"
STAMP = datetime.now().strftime("%Y%m%d_%H%M%S")
OUT = ROOT / f"A_fixed_camera_416_{STAMP}"


def percentile(values, p):
    if not values:
        return None

    values = sorted(values)
    pos = (len(values) - 1) * (p / 100.0)

    lo = int(pos)
    hi = min(lo + 1, len(values) - 1)

    return (
        values[lo] * (hi - pos)
        + values[hi] * (pos - lo)
    )


class Collector(Node):
    def __init__(self):
        super().__init__(
            "stage4_A_416_collector",
            parameter_overrides=[
                Parameter("use_sim_time", value=True)
            ]
        )

        self.lock = threading.Lock()
        self.active = False
        self.data = {}
        self.subs = []

        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=50,
            reliability=ReliabilityPolicy.BEST_EFFORT
        )

        for label, topic, msg_type in TOPICS:
            self.data[label] = self.empty_data()

            sub = self.create_subscription(
                msg_type,
                topic,
                lambda msg, key=label: self.callback(key, msg),
                qos
            )
            self.subs.append(sub)

    @staticmethod
    def empty_data():
        return {"count": 0, "ages": [], "arrivals": []}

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
                stamp = (
                    header.stamp.sec * 1_000_000_000
                    + header.stamp.nanosec
                )
                now = self.get_clock().now().nanoseconds

                if stamp > 0 and now > 0:
                    d["ages"].append((now - stamp) / 1e6)

    def start_trial(self):
        with self.lock:
            self.data = {
                label: self.empty_data()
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


def build_rows(snapshot, duration, trial):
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

        rows.append({
            "Trial": trial,
            "Topic": label,
            "Messages": count,
            "Duration_wall_s": round(duration, 3),
            "Rate_Hz": round(count / duration, 3),
            "Age_samples": len(ages),
            "Age_P50_ms": round(percentile(ages, 50), 3)
                if ages else "",
            "Age_P95_ms": round(percentile(ages, 95), 3)
                if ages else "",
            "Age_MAX_ms": round(max(ages), 3)
                if ages else "",
            "Max_Arrival_Gap_s": round(max(gaps), 4)
                if gaps else 0
        })

    return rows


def save_csv(path, rows):
    fields = ["Trial"] + FIELDS
    with path.open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)


def main():
    OUT.mkdir(parents=True, exist_ok=False)

    print("===== METHOD A - OFFICIAL EXPERIMENT =====")
    print("YOLO11n-seg | imgsz=416 | conf=0.05")
    print("CPU | classes=[0] | max_inference_hz=6")
    print(f"Trials: {TRIALS} | Duration: {DURATION}s")
    print("Output:", OUT)

    import subprocess

    available = set(subprocess.run(
        ["ros2", "topic", "list"],
        capture_output=True, text=True, check=True
    ).stdout.splitlines())

    missing = [
        topic for _, topic, _ in TOPICS
        if topic not in available
    ]

    if missing:
        raise RuntimeError(
            "Missing required topics:\n" + "\n".join(missing)
        )

    (OUT / "topic_map.txt").write_text(
        "\n".join(f"{label}: {topic}"
                  for label, topic, _ in TOPICS)
        + "\n",
        encoding="utf-8"
    )

    rclpy.init()
    node = Collector()
    executor = SingleThreadedExecutor()
    executor.add_node(node)

    thread = threading.Thread(
        target=executor.spin, daemon=True
    )
    thread.start()

    all_rows = []

    try:
        print("\nWarm-up: 5 seconds...")
        time.sleep(5)

        for trial in range(1, TRIALS + 1):
            print("\n" + "=" * 50)
            print(f"METHOD A - TRIAL {trial}/{TRIALS}")
            print("=" * 50)

            node.start_trial()
            start = time.monotonic()

            while time.monotonic() - start < DURATION:
                remaining = DURATION - (time.monotonic() - start)
                print(
                    f"\rTrial {trial}: {remaining:.1f}s remaining",
                    end="", flush=True
                )
                time.sleep(0.5)

            duration = time.monotonic() - start
            snapshot = node.stop_trial()

            rows = build_rows(snapshot, duration, trial)
            save_csv(OUT / f"A_trial_{trial}.csv", rows)
            all_rows.extend(rows)

            print(f"\nTrial {trial} finished: {duration:.3f}s")

            for row in rows:
                print(
                    f"{row['Topic']:15s} "
                    f"N={row['Messages']:4d} "
                    f"Rate={row['Rate_Hz']} Hz "
                    f"P95={row['Age_P95_ms']} ms"
                )

            if trial < TRIALS:
                print(f"\nCooldown: {COOLDOWN}s")
                time.sleep(COOLDOWN)

        save_csv(OUT / "A_all_trials_summary.csv", all_rows)

        readme = f"""
METHOD A - FIXED CAMERA ONLY
Configuration: YOLO11n-seg, 416, conf=0.05, CPU
Classes: [0]
Max inference rate: 6 Hz
RGB-D synchronization: queue=30, slop=0.10s

Trials: {TRIALS}
Duration per trial: {DURATION}s
Cooldown: {COOLDOWN}s

Metrics:
Message count, frequency, age P50/P95/MAX,
maximum message arrival gap.

YOLO_RGB topic: /yolo/person_rgb

Note:
B collector used /yolo/person_segmentation,
which had no publisher in the recorded B experiment.
YOLO_RGB rates should therefore not be treated
as a directly matched A/B metric.
"""
        (OUT / "README.txt").write_text(
            readme, encoding="utf-8"
        )

        print("\n" + "=" * 50)
        print("ALL METHOD A TRIALS COMPLETED")
        print("=" * 50)
        print("DATA DIRECTORY:", OUT)
        print("FILES:")
        for f in sorted(OUT.iterdir()):
            print(f.name)

    finally:
        node.active = False
        executor.shutdown()
        thread.join(timeout=3)
        executor.remove_node(node)
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
