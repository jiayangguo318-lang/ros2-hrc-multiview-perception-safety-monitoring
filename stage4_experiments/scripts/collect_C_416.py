import rclpy
import csv
import time
import threading
import math
import re

from pathlib import Path
from datetime import datetime
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from sensor_msgs.msg import Image, PointCloud2
from vision_msgs.msg import Detection2DArray
from diagnostic_msgs.msg import DiagnosticArray


TRIALS = 3
DURATION = 15.0
COOLDOWN = 5.0

TOPICS = [
    ("CAMERA_RGB", "/fixed_cam/camera/image_raw", Image),
    ("YOLO_RGB", "/yolo/person_segmentation", Image),
    ("PERSON_MASK", "/yolo/person_mask", Image),
    ("DETECTION", "/yolo/person_detections", Detection2DArray),
    ("WORLD_CLOUD", "/human/visible_body_cloud_world", PointCloud2),

    ("WRIST_RGB", "/wrist_cam/camera/image_raw", Image),
    ("WRIST_YOLO_RGB", "/yolo_wrist/person_segmentation", Image),
    ("WRIST_MASK", "/yolo_wrist/person_mask", Image),
    ("WRIST_DETECTION", "/yolo_wrist/person_detections",
     Detection2DArray),
    ("WRIST_WORLD_CLOUD",
     "/human/wrist/visible_body_cloud_world", PointCloud2),

    ("C_FUSED_RAW",
     "/stage4/abc/fused_body_cloud_world", PointCloud2),
    ("C_FUSED_RGB",
     "/stage4/abc/fused_body_cloud_world_rgb", PointCloud2),

    ("FIXED_QUALITY", "/human/fixed/quality", DiagnosticArray),
    ("WRIST_QUALITY", "/human/wrist/quality", DiagnosticArray),
]

REQUIRED = {
    "CAMERA_RGB",
    "WRIST_RGB",
    "PERSON_MASK",
    "WRIST_MASK",
    "DETECTION",
    "WRIST_DETECTION",
    "WORLD_CLOUD",
    "WRIST_WORLD_CLOUD",
    "C_FUSED_RAW",
    "FIXED_QUALITY",
    "WRIST_QUALITY",
}

FIELDS = [
    "Topic", "Messages", "Duration_wall_s", "Rate_Hz",
    "Age_samples", "Age_P50_ms", "Age_P95_ms",
    "Age_MAX_ms", "Max_Arrival_Gap_s"
]

QUALITY_FIELDS = [
    "Camera", "Stamp_ns", "Age_ms",
    "Detection_confidence", "Detection_count",
    "Mask_coverage", "Valid_depth_ratio",
    "Valid_depth_points", "Depth_MAD_m",
    "Valid_frame"
]

QUALITY_SUMMARY_FIELDS = [
    "Trial", "Camera", "Total_messages",
    "Valid_frames", "Valid_frame_ratio",
    "Confidence_Median", "Confidence_P95",
    "Coverage_Median", "Coverage_P95",
    "Depth_ratio_Median", "Depth_ratio_P95",
    "Depth_MAD_Median_m", "Depth_MAD_P95_m",
    "Valid_points_Median", "Valid_points_P95"
]

FUSION_FIELDS = [
    "Trial", "Pairs", "Fixed_points", "Wrist_points",
    "Output_points", "Skew_ms",
    "Q_fixed", "Q_wrist",
    "W_fixed", "W_wrist",
    "Confidence_fixed", "Confidence_wrist",
    "Coverage_fixed", "Coverage_wrist",
    "Depth_fixed", "Depth_wrist",
    "Processing_ms"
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


def save_csv(path, rows, fields):
    with path.open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)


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

        rows.append({
            "Topic": label,
            "Messages": count,
            "Duration_wall_s": round(duration, 3),
            "Rate_Hz": round(count / duration, 3),
            "Age_samples": len(ages),
            "Age_P50_ms": round(p50, 3) if p50 is not None else "",
            "Age_P95_ms": round(p95, 3) if p95 is not None else "",
            "Age_MAX_ms": round(max(ages), 3) if ages else "",
            "Max_Arrival_Gap_s": round(max(gaps), 4) if gaps else 0
        })

    return rows


class Collector(Node):

    def __init__(self):
        super().__init__(
            "stage4_C_416_collector",
            parameter_overrides=[
                Parameter("use_sim_time", value=True)
            ]
        )

        self.active = False
        self.lock = threading.Lock()

        self.data = {}
        self.quality_samples = {
            "FIXED_QUALITY": [],
            "WRIST_QUALITY": []
        }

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

            stamp_ns = 0
            age_ms = ""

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

            if label in self.quality_samples:

                values = {}

                for status in msg.status:
                    for item in status.values:
                        try:
                            values[item.key] = float(item.value)
                        except (ValueError, TypeError):
                            pass

                detection_count = values.get("detection_count", 0)
                valid_points = values.get("valid_depth_points", 0)

                valid_frame = (
                    detection_count >= 1
                    and valid_points >= 50
                )

                self.quality_samples[label].append({
                    "Camera": (
                        "Fixed" if label == "FIXED_QUALITY"
                        else "Wrist"
                    ),
                    "Stamp_ns": stamp_ns,
                    "Age_ms": age_ms,
                    "Detection_confidence":
                        values.get("detection_confidence", ""),
                    "Detection_count": detection_count,
                    "Mask_coverage":
                        values.get("mask_coverage", ""),
                    "Valid_depth_ratio":
                        values.get("valid_depth_ratio", ""),
                    "Valid_depth_points": valid_points,
                    "Depth_MAD_m":
                        values.get("depth_mad_m", ""),
                    "Valid_frame": int(valid_frame)
                })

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

            self.quality_samples = {
                "FIXED_QUALITY": [],
                "WRIST_QUALITY": []
            }

            self.active = True

    def stop_trial(self):

        with self.lock:

            self.active = False

            return (
                {
                    k: {
                        "count": v["count"],
                        "ages": list(v["ages"]),
                        "arrivals": list(v["arrivals"])
                    }
                    for k, v in self.data.items()
                },
                {
                    k: list(v)
                    for k, v in self.quality_samples.items()
                }
            )


def build_quality_summary(trial, samples):

    rows = []

    metrics = [
        ("Detection_confidence", "Confidence"),
        ("Mask_coverage", "Coverage"),
        ("Valid_depth_ratio", "Depth_ratio"),
        ("Depth_MAD_m", "Depth_MAD"),
        ("Valid_depth_points", "Valid_points")
    ]

    for label, camera in [
        ("FIXED_QUALITY", "Fixed"),
        ("WRIST_QUALITY", "Wrist")
    ]:

        all_samples = samples[label]

        valid = [
            x for x in all_samples
            if x["Valid_frame"] == 1
        ]

        row = {
            "Trial": trial,
            "Camera": camera,
            "Total_messages": len(all_samples),
            "Valid_frames": len(valid),
            "Valid_frame_ratio": (
                round(len(valid) / len(all_samples), 4)
                if all_samples else 0
            )
        }

        for field, prefix in metrics:

            vals = []

            for sample in valid:
                value = sample[field]
                if value != "":
                    vals.append(float(value))

            median = percentile(vals, 50)
            p95 = percentile(vals, 95)

            if prefix == "Depth_MAD":
                row[f"{prefix}_Median_m"] = (
                    round(median, 5) if median is not None else ""
                )
                row[f"{prefix}_P95_m"] = (
                    round(p95, 5) if p95 is not None else ""
                )
            else:
                row[f"{prefix}_Median"] = (
                    round(median, 5) if median is not None else ""
                )
                row[f"{prefix}_P95"] = (
                    round(p95, 5) if p95 is not None else ""
                )

        rows.append(row)

    return rows


NUM = r"([-+]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][-+]?\d+)?)"


def extract_number(pattern, line):
    match = re.search(pattern, line)
    return float(match.group(1)) if match else None


def extract_pair(pattern, line):
    match = re.search(pattern, line)

    if not match:
        return None, None

    return float(match.group(1)), float(match.group(2))


def parse_fusion_log(content, trial):

    rows = []

    for line in content.splitlines():

        if "Method=C" not in line:
            continue

        conf_f, conf_w = extract_pair(
            rf"Conf\(F/W\)={NUM}/{NUM}", line
        )

        cov_f, cov_w = extract_pair(
            rf"Coverage\(F/W\)={NUM}/{NUM}", line
        )

        depth_f, depth_w = extract_pair(
            rf"Depth\(F/W\)={NUM}/{NUM}", line
        )

        row = {
            "Trial": trial,
            "Pairs": extract_number(r"Pairs=(\d+)", line),
            "Fixed_points": extract_number(r"Fixed=(\d+)", line),
            "Wrist_points": extract_number(r"Wrist=(\d+)", line),
            "Output_points": extract_number(r"Output=(\d+)", line),
            "Skew_ms": extract_number(rf"Skew={NUM}\s*ms", line),
            "Q_fixed": extract_number(rf"Q_fixed={NUM}", line),
            "Q_wrist": extract_number(rf"Q_wrist={NUM}", line),
            "W_fixed": extract_number(rf"W_fixed={NUM}", line),
            "W_wrist": extract_number(rf"W_wrist={NUM}", line),
            "Confidence_fixed": conf_f,
            "Confidence_wrist": conf_w,
            "Coverage_fixed": cov_f,
            "Coverage_wrist": cov_w,
            "Depth_fixed": depth_f,
            "Depth_wrist": depth_w,
            "Processing_ms": extract_number(
                rf"Processing={NUM}\s*ms", line
            )
        }

        if all(row[k] is not None for k in [
            "Pairs", "Output_points", "Q_fixed",
            "Q_wrist", "W_fixed", "W_wrist"
        ]):
            rows.append(row)

    return rows


def read_new_log(path, offset):

    if not path.exists():
        return offset, ""

    with path.open("r", encoding="utf-8", errors="replace") as f:
        f.seek(min(offset, path.stat().st_size))
        content = f.read()
        return f.tell(), content


def build_fusion_summary(trial, rows):

    if not rows:
        return {
            "Trial": trial,
            "Log_samples": 0,
            "Pairs_last": "",
            "Output_points_Median": "",
            "Q_fixed_Median": "",
            "Q_wrist_Median": "",
            "W_fixed_Median": "",
            "W_wrist_Median": "",
            "Skew_Median_ms": "",
            "Processing_Median_ms": "",
            "Processing_P95_ms": ""
        }

    def med(key):
        vals = [r[key] for r in rows if r[key] is not None]
        result = percentile(vals, 50)
        return round(result, 4) if result is not None else ""

    processing = [
        r["Processing_ms"] for r in rows
        if r["Processing_ms"] is not None
    ]

    return {
        "Trial": trial,
        "Log_samples": len(rows),
        "Pairs_last": rows[-1]["Pairs"],
        "Output_points_Median": med("Output_points"),
        "Q_fixed_Median": med("Q_fixed"),
        "Q_wrist_Median": med("Q_wrist"),
        "W_fixed_Median": med("W_fixed"),
        "W_wrist_Median": med("W_wrist"),
        "Skew_Median_ms": med("Skew_ms"),
        "Processing_Median_ms": med("Processing_ms"),
        "Processing_P95_ms": (
            round(percentile(processing, 95), 4)
            if processing else ""
        )
    }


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
        / f"C_quality_aware_fusion_416_{timestamp}"
    )

    output.mkdir(parents=True, exist_ok=False)

    log_path = Path("/tmp/stage4_candidate_c_fusion.log")
    log_offset = log_path.stat().st_size if log_path.exists() else 0

    combined_rows = []
    combined_quality = []
    combined_fusion = []
    fusion_summaries = []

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

        print("\n===== WAITING FOR REQUIRED PUBLISHERS =====")

        publisher_deadline = time.monotonic() + 30.0
        missing = []

        while True:

            missing = []

            for label, topic, _ in TOPICS:

                count = node.count_publishers(topic)

                if label in REQUIRED and count < 1:
                    missing.append(label)

            if not missing:
                break

            remaining = publisher_deadline - time.monotonic()

            if remaining <= 0:
                break

            print(
                f"Waiting for: {', '.join(missing)} "
                f"| {remaining:.0f}s remaining",
                flush=True
            )

            time.sleep(1.0)

        print("\n===== FINAL PUBLISHER CHECK =====")

        publisher_status = []
        missing = []

        for label, topic, _ in TOPICS:

            count = node.count_publishers(topic)

            line = f"{label}: {topic} | Publishers={count}"

            print(line)
            publisher_status.append(line)

            if count == 0:

                print("WARNING: No publisher detected for", label)

                if label in REQUIRED:
                    missing.append(label)

        (output / "publisher_status.txt").write_text(
            "\n".join(publisher_status),
            encoding="utf-8"
        )

        if missing:
            raise RuntimeError(
                "Timed out waiting for required publishers: "
                + ", ".join(missing)
            )

        print("\nWarm-up: 5 seconds")
        time.sleep(5)

        if log_path.exists():
            log_offset = log_path.stat().st_size

        for trial in range(1, TRIALS + 1):

            print("\n" + "=" * 50)
            print(f"METHOD C - TRIAL {trial}/{TRIALS}")
            print("=" * 50)

            node.start_trial()

            start = time.monotonic()
            end = start + DURATION

            while time.monotonic() < end:

                remaining = max(0, end - time.monotonic())

                print(
                    f"\rTrial {trial}: {remaining:.1f}s remaining",
                    end="",
                    flush=True
                )

                time.sleep(min(0.5, remaining))

            finish = time.monotonic()

            snapshot, quality_snapshot = node.stop_trial()

            duration = finish - start

            # Runtime topic metrics
            rows = build_rows(snapshot, duration)

            save_csv(
                output / f"C_trial_{trial}.csv",
                rows,
                FIELDS
            )

            for row in rows:
                combined_rows.append({
                    "Trial": trial,
                    **row
                })

            # Raw quality samples
            quality_rows = (
                quality_snapshot["FIXED_QUALITY"]
                + quality_snapshot["WRIST_QUALITY"]
            )

            save_csv(
                output / f"C_quality_trial_{trial}.csv",
                quality_rows,
                QUALITY_FIELDS
            )

            # Quality statistics, valid frames only
            quality_summary = build_quality_summary(
                trial, quality_snapshot
            )

            combined_quality.extend(quality_summary)

            # Capture only this trial's fusion log
            log_offset, log_content = read_new_log(
                log_path, log_offset
            )

            (output / f"C_fusion_trial_{trial}.log").write_text(
                log_content,
                encoding="utf-8"
            )

            fusion_rows = parse_fusion_log(
                log_content, trial
            )

            save_csv(
                output / f"C_fusion_trial_{trial}_metrics.csv",
                fusion_rows,
                FUSION_FIELDS
            )

            combined_fusion.extend(fusion_rows)

            fusion_summary = build_fusion_summary(
                trial, fusion_rows
            )

            fusion_summaries.append(fusion_summary)

            print(f"\nTrial {trial} finished: {duration:.3f}s")

            for row in rows:
                print(
                    f"{row['Topic']:22s} "
                    f"N={row['Messages']:5d} "
                    f"Rate={row['Rate_Hz']} Hz "
                    f"P95={row['Age_P95_ms']} ms"
                )

            print("\nFusion log samples:", len(fusion_rows))

            for q in quality_summary:
                print(
                    f"{q['Camera']} valid frames: "
                    f"{q['Valid_frames']}/{q['Total_messages']} "
                    f"({q['Valid_frame_ratio']:.1%})"
                )

            if trial < TRIALS:

                print(f"\nCooldown: {COOLDOWN}s")
                time.sleep(COOLDOWN)

                # Exclude cooldown log entries from next trial
                if log_path.exists():
                    log_offset = log_path.stat().st_size

        # Combined files
        save_csv(
            output / "C_all_trials_summary.csv",
            combined_rows,
            ["Trial"] + FIELDS
        )

        save_csv(
            output / "C_quality_all_trials_summary.csv",
            combined_quality,
            QUALITY_SUMMARY_FIELDS
        )

        save_csv(
            output / "C_fusion_all_trials_metrics.csv",
            combined_fusion,
            FUSION_FIELDS
        )

        save_csv(
            output / "C_fusion_summary.csv",
            fusion_summaries,
            [
                "Trial", "Log_samples", "Pairs_last",
                "Output_points_Median",
                "Q_fixed_Median", "Q_wrist_Median",
                "W_fixed_Median", "W_wrist_Median",
                "Skew_Median_ms",
                "Processing_Median_ms",
                "Processing_P95_ms"
            ]
        )

        readme = f"""
Method: C - Quality-Aware Dual-Camera Fusion
Configuration: YOLO 416
Trials: {TRIALS}
Duration per trial: {DURATION}s
Cooldown: {COOLDOWN}s

Perception configuration:
YOLO imgsz=416, conf=0.05, iou=0.45
classes=[0], device=CPU
Dual-camera batch inference, batch_wait=0.06s
Per-camera minimum inference interval=0.24s

RGB-D synchronization:
queue_size=30, slop=0.10s

Fusion configuration:
method=C
sync_slop=0.10s
voxel_size=0.03m
quality_reference_coverage=0.02
quality_time_constant=0.10s

Current quality score:
Q=(Confidence * CoverageScore * DepthRatio * Freshness)^0.25
CoverageScore=Coverage/(Coverage+0.02)
Freshness=exp(-Age/0.10)

Global depth MAD is recorded as a diagnostic metric.
It is not directly included in the current Q calculation.

Recorded:
- Fixed and Wrist RGB, YOLO, masks and detections
- Fixed and Wrist world point clouds
- C fused world point cloud
- Runtime rate and age P50/P95/MAX
- Raw quality messages and valid-frame statistics
- Q_fixed, Q_wrist and fusion weights
- Fusion input/output point counts
- Synchronization skew and processing time
- Per-trial fusion logs

No robot or camera configuration is modified.
No A/B result is overwritten.
No video recording is performed.
"""

        (output / "README.txt").write_text(
            readme,
            encoding="utf-8"
        )

        print("\n" + "=" * 55)
        print("ALL THREE METHOD C TRIALS COMPLETED")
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
