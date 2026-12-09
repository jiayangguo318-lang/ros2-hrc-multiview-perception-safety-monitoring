#!/usr/bin/env python3

import re
from pathlib import Path
from collections import Counter, defaultdict

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "figures/stage5"

FILTER_LOG = ROOT / (
    "stage5_experiments/diagnostics/"
    "stage5_robot_self_filter_chunked_test.log"
)

SAFETY_LOG = ROOT / (
    "stage5_experiments/diagnostics/"
    "stage5_safety_supervisor.log"
)

OUTPUTS = [
    "stage5_self_filter_statistics.png",
    "stage5_filter_frame_examples.png",
    "stage5_safety_state_messages.png",
    "stage5_safety_distance_ranges.png",
]

if any((OUT / name).exists() for name in OUTPUTS):
    raise FileExistsError(
        "At least one target figure already exists. "
        "No figures overwritten."
    )


def read_logs():
    filter_text = FILTER_LOG.read_text(errors="replace")
    safety_text = SAFETY_LOG.read_text(errors="replace")

    frames = []

    for line in filter_text.splitlines():
        m = re.search(
            r'Frame=(\d+)\s*\|\s*Input=(\d+)\s*'
            r'\|\s*Removed=(\d+)\s*\|\s*Output=(\d+)',
            line
        )

        if m:
            frames.append(tuple(map(int, m.groups())))

    states = Counter()
    distances = defaultdict(list)
    invalid = Counter()

    for line in safety_text.splitlines():
        m = re.search(
            r'\b(NORMAL|WARNING|STOP|SENSOR_INVALID):\s*(.*)',
            line
        )

        if not m:
            continue

        state, detail = m.groups()
        states[state] += 1

        dm = re.search(r'Distance\s+([0-9.]+)m', detail)

        if dm:
            distances[state].append(float(dm.group(1)))

        if state == "SENSOR_INVALID":
            if "timeout" in detail.lower():
                invalid["Timeout"] += 1
            elif "nan" in detail.lower():
                invalid["NaN"] += 1
            else:
                invalid["Other"] += 1

    return frames, states, distances, invalid


def save(fig, name):
    path = OUT / name
    fig.savefig(path, dpi=200, bbox_inches="tight")
    plt.close(fig)
    print("CREATED:", path.relative_to(ROOT))


def plot_point_accounting(frames):
    total_in = sum(x[1] for x in frames)
    total_removed = sum(x[2] for x in frames)
    total_out = sum(x[3] for x in frames)

    assert total_in == total_removed + total_out

    ratio = 100 * total_removed / total_in

    fig, ax = plt.subplots(figsize=(9, 4.8))

    ax.barh(
        ["All 845 parsed frames"],
        [total_removed],
        label="Removed"
    )

    ax.barh(
        ["All 845 parsed frames"],
        [total_out],
        left=[total_removed],
        label="Retained"
    )

    ax.set_xlabel("Number of points")
    ax.set_title("Robot Geometry-based Self-filtering")
    ax.legend()
    ax.grid(axis="x", alpha=0.25)

    ax.text(
        total_in * 0.5, 0,
        f"Removed: {total_removed:,} ({ratio:.2f}%)\n"
        f"Retained: {total_out:,}",
        ha="center", va="center", fontsize=10
    )

    fig.text(
        0.5, 0.01,
        "Point-weighted accounting across all parsed frames.",
        ha="center", fontsize=8
    )

    fig.tight_layout(rect=[0, 0.06, 1, 1])
    save(fig, OUTPUTS[0])

    print(
        f"POINTS: input={total_in:,}, "
        f"removed={total_removed:,}, "
        f"output={total_out:,}, ratio={ratio:.2f}%"
    )


def plot_frame_examples(frames):
    removed = [x for x in frames if x[2] > 0]

    if len(removed) < 5:
        raise ValueError("Insufficient removal frames.")

    removed.sort(key=lambda x: x[2] / x[1])

    # Select five frames at different removal-ratio quantiles.
    selected = []

    for q in [0.1, 0.3, 0.5, 0.7, 0.9]:
        idx = round(q * (len(removed) - 1))
        item = removed[idx]

        if item not in selected:
            selected.append(item)

    labels = [
        f"Frame {x[0]} ({x[2]:,}/{x[1]:,})"
        for x in selected
    ]

    ratios = [100 * x[2] / x[1] for x in selected]

    fig, ax = plt.subplots(figsize=(9, 5.2))

    bars = ax.barh(labels, ratios)

    ax.set_xlabel("Removed points (%)")
    ax.set_title("Representative Self-filtering Frames")
    ax.grid(axis="x", alpha=0.25)

    for bar, value in zip(bars, ratios):
        ax.text(
            value + 0.5,
            bar.get_y() + bar.get_height() / 2,
            f"{value:.2f}%",
            va="center"
        )

    fig.text(
        0.5, 0.01,
        "Five illustrative frames selected by removal-ratio quantiles "
        "among frames with removals.",
        ha="center", fontsize=8
    )

    fig.tight_layout(rect=[0, 0.06, 1, 1])
    save(fig, OUTPUTS[1])


def plot_safety_messages(states, invalid):
    labels = ["NORMAL", "WARNING", "STOP", "SENSOR_INVALID"]

    values = [
        states["NORMAL"],
        states["WARNING"],
        states["STOP"],
        states["SENSOR_INVALID"]
    ]

    fig, ax = plt.subplots(figsize=(9, 5.2))

    x = range(4)

    for i in range(3):
        ax.bar(i, values[i])

    ax.bar(
        3, invalid["NaN"],
        label="NaN"
    )

    ax.bar(
        3, invalid["Timeout"],
        bottom=invalid["NaN"],
        label="Timeout"
    )

    if invalid["Other"]:
        ax.bar(
            3, invalid["Other"],
            bottom=invalid["NaN"] + invalid["Timeout"],
            label="Other invalid"
        )

    ax.set_xticks(list(x))
    ax.set_xticklabels(labels)
    ax.set_ylabel("Logged status messages")
    ax.set_title("Safety Supervisor State Messages")
    ax.legend()
    ax.grid(axis="y", alpha=0.25)

    for i, value in enumerate(values):
        ax.text(i, value + 10, str(value), ha="center")

    fig.text(
        0.5, 0.01,
        "Log message counts, not unique state transitions. "
        "Invalid messages are subdivided by reason.",
        ha="center", fontsize=8
    )

    fig.tight_layout(rect=[0, 0.06, 1, 1])
    save(fig, OUTPUTS[2])


def plot_distance_ranges(distances):
    labels = ["NORMAL", "WARNING", "STOP"]

    fig, ax = plt.subplots(figsize=(9, 5.2))

    for i, state in enumerate(labels):
        values = distances[state]

        if not values:
            continue

        lo, hi = min(values), max(values)

        ax.hlines(i, lo, hi, linewidth=5)
        ax.scatter([lo, hi], [i, i], s=45, zorder=3)

        ax.text(
            hi + 0.015, i,
            f"{lo:.4f}–{hi:.4f} m",
            va="center", fontsize=8
        )

    ax.axvline(
        0.30, linestyle="--",
        label="WARNING threshold (0.30 m)"
    )

    ax.axvline(
        0.15, linestyle=":",
        label="STOP threshold (0.15 m)"
    )

    ax.set_yticks(range(3))
    ax.set_yticklabels(labels)
    ax.set_xlim(left=0)
    ax.set_xlabel("Observed distance (m)")
    ax.set_title("Safety Supervisor Observed Distance Ranges")
    ax.legend(fontsize=8)
    ax.grid(axis="x", alpha=0.25)

    fig.text(
        0.5, 0.01,
        "Min–max of logged distance samples; "
        "not a time-series or state-duration plot.",
        ha="center", fontsize=8
    )

    fig.tight_layout(rect=[0, 0.06, 1, 1])
    save(fig, OUTPUTS[3])


def main():
    if not FILTER_LOG.is_file() or not SAFETY_LOG.is_file():
        raise FileNotFoundError("Required original log is missing.")

    frames, states, distances, invalid = read_logs()

    if not frames:
        raise ValueError("No filter frames parsed.")

    print("Filter frames:", len(frames))
    print("Safety messages:", dict(states))
    print("Invalid reasons:", dict(invalid))

    plot_point_accounting(frames)
    plot_frame_examples(frames)
    plot_safety_messages(states, invalid)
    plot_distance_ranges(distances)

    print("\nALL FOUR STAGE 5 FIGURES GENERATED.")


if __name__ == "__main__":
    main()
