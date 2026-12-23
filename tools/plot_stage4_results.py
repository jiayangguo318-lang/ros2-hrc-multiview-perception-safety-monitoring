#!/usr/bin/env python3

import csv
import statistics
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

ROOT = Path(__file__).resolve().parents[1]
BASE = ROOT / "stage4_experiments" / "final_results"
OUT = ROOT / "figures" / "stage4"

FILES = {
    "A": BASE / "A_fixed_camera_416_20261207_165253/A_all_trials_summary.csv",
    "B": BASE / "B_naive_fusion_416_20261207_162553/B_all_trials_summary.csv",
    "C": BASE / "C_quality_aware_fusion_416_20261207_192558/C_all_trials_summary.csv",
    "C_QUALITY": BASE / "C_quality_aware_fusion_416_20261207_192558/C_quality_all_trials_summary.csv",
}


def load_csv(path):
    with path.open(newline="") as f:
        return list(csv.DictReader(f))


def get_three(rows, field):
    values = sorted(rows, key=lambda r: int(r["Trial"]))
    if len(values) != 3:
        raise ValueError(f"Expected 3 trials, found {len(values)}")
    return [float(r[field]) for r in values]


def mean_sd(values):
    return statistics.mean(values), statistics.stdev(values)


def save(fig, name):
    path = OUT / name
    fig.savefig(path, dpi=200, bbox_inches="tight")
    plt.close(fig)
    print("CREATED:", path.relative_to(ROOT))


def output_rate_chart():
    specs = [
        ("A", "WORLD_CLOUD", "A — Fixed camera"),
        ("B", "B_FUSED_RAW", "B — Naive fusion"),
        ("C", "C_FUSED_RAW", "C — Quality-aware fusion"),
    ]

    means, deviations, labels = [], [], []

    for method, topic, label in specs:
        rows = [
            r for r in load_csv(FILES[method])
            if r["Topic"] == topic
        ]
        values = get_three(rows, "Rate_Hz")
        m, sd = mean_sd(values)
        means.append(m)
        deviations.append(sd)
        labels.append(label)
        print(f"{label}: {m:.3f} ± {sd:.3f} Hz")

    fig, ax = plt.subplots(figsize=(9, 5.5))
    bars = ax.bar(
        range(3), means,
        yerr=deviations, capsize=5
    )

    ax.set_xticks(range(3))
    ax.set_xticklabels(labels)
    ax.set_ylabel("Output rate (Hz)")
    ax.set_title("Primary Human Point-Cloud Output Throughput")
    ax.set_axisbelow(True)
    ax.grid(axis="y", alpha=0.25)
    ax.margins(y=0.15)

    for bar, value, sd in zip(bars, means, deviations):
        ax.annotate(
            f"{value:.3f} Hz",
            (bar.get_x() + bar.get_width() / 2, value + sd),
            xytext=(0, 8),
            textcoords="offset points",
            ha="center"
        )

    fig.text(
        0.5, 0.01,
        "Mean ± sample SD, n=3. "
        "A: WORLD_CLOUD; B: B_FUSED_RAW; C: C_FUSED_RAW.",
        ha="center", fontsize=8
    )
    fig.tight_layout(rect=[0, 0.06, 1, 1])
    save(fig, "stage4_primary_output_rate.png")


def latency_chart():
    specs = [
        ("B", "B_FUSED_RAW", "Method B"),
        ("C", "C_FUSED_RAW", "Method C"),
    ]

    metrics = [
        ("Age_P50_ms", "P50 message age"),
        ("Age_P95_ms", "P95 message age"),
    ]

    fig, ax = plt.subplots(figsize=(8, 5.5))
    x = [0, 1]
    width = 0.34

    for i, (method, topic, label) in enumerate(specs):
        rows = [
            r for r in load_csv(FILES[method])
            if r["Topic"] == topic
        ]

        means, deviations = [], []

        for field, _ in metrics:
            values = get_three(rows, field)
            m, sd = mean_sd(values)
            means.append(m)
            deviations.append(sd)
            print(f"{label} {field}: {m:.1f} ± {sd:.1f} ms")

        offset = (i - 0.5) * width
        bars = ax.bar(
            [v + offset for v in x],
            means,
            width,
            yerr=deviations,
            capsize=5,
            label=label
        )

        for bar, value, sd in zip(bars, means, deviations):
            ax.annotate(
                f"{value:.1f}",
                (bar.get_x() + bar.get_width() / 2, value + sd),
                xytext=(0, 6),
                textcoords="offset points",
                ha="center",
                fontsize=8
            )

    ax.set_xticks(x)
    ax.set_xticklabels([m[1] for m in metrics])
    ax.set_ylabel("Message age (ms)")
    ax.set_title("Raw Fusion Message Age: B vs C")
    ax.legend()
    ax.set_axisbelow(True)
    ax.grid(axis="y", alpha=0.25)
    ax.margins(y=0.15)

    fig.text(
        0.5, 0.01,
        "Mean ± sample SD across three 15-second trials. "
        "Lower is better.",
        ha="center", fontsize=8
    )
    fig.tight_layout(rect=[0, 0.06, 1, 1])
    save(fig, "stage4_raw_fusion_latency.png")


def camera_quality_chart(field, filename, title, ylabel, multiplier=1):
    rows = load_csv(FILES["C_QUALITY"])

    cameras = ["Fixed", "Wrist"]
    means, deviations = [], []

    for camera in cameras:
        selected = [r for r in rows if r["Camera"] == camera]
        values = get_three(selected, field)
        values = [v * multiplier for v in values]

        m, sd = mean_sd(values)
        means.append(m)
        deviations.append(sd)

        print(f"{camera} {field}: {m:.4f} ± {sd:.4f}")

    fig, ax = plt.subplots(figsize=(7, 5))

    bars = ax.bar(
        cameras, means,
        yerr=deviations, capsize=5
    )

    ax.set_ylabel(ylabel)
    ax.set_title(title)
    ax.set_axisbelow(True)
    ax.grid(axis="y", alpha=0.25)
    ax.margins(y=0.15)

    for bar, value, sd in zip(bars, means, deviations):
        ax.annotate(
            f"{value:.2f}",
            (bar.get_x() + bar.get_width() / 2, value + sd),
            xytext=(0, 7),
            textcoords="offset points",
            ha="center"
        )

    fig.text(
        0.5, 0.01,
        "Candidate C; mean ± sample SD across three trials.",
        ha="center", fontsize=8
    )
    fig.tight_layout(rect=[0, 0.06, 1, 1])
    save(fig, filename)


def main():
    OUT.mkdir(parents=True, exist_ok=True)

    for path in FILES.values():
        if not path.is_file():
            raise FileNotFoundError(path)

    output_rate_chart()
    latency_chart()

    camera_quality_chart(
        "Valid_frame_ratio",
        "stage4_candidate_c_valid_frame_ratio.png",
        "Candidate C: Valid Frame Ratio",
        "Valid frames (%)",
        100
    )

    camera_quality_chart(
        "Coverage_Median",
        "stage4_candidate_c_coverage.png",
        "Candidate C: Median Human Mask Coverage",
        "Coverage (%)",
        100
    )

    camera_quality_chart(
        "Depth_ratio_Median",
        "stage4_candidate_c_depth_valid_ratio.png",
        "Candidate C: Median Valid Depth Ratio",
        "Valid depth ratio (%)",
        100
    )

    camera_quality_chart(
        "Confidence_Median",
        "stage4_candidate_c_confidence.png",
        "Candidate C: Median Detection Confidence",
        "Confidence (0–1)"
    )

    print("\nALL SIX FIGURES GENERATED.")


if __name__ == "__main__":
    main()
