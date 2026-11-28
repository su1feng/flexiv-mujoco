#!/usr/bin/env python3
"""Measure how often RDK robot states update and whether the sim runs in real time.

Run with Studio + bridge already running:

  python3 scripts/measure_rate.py Rizon4-1fNpx0 --duration 10 [--poll-interval 0.0002]
"""

from __future__ import annotations

import argparse
import time

import flexivrdk
import numpy as np


def summarize(name: str, values: np.ndarray, scale: float, unit: str) -> None:
    scaled = values * scale
    print(
        f"{name}: n={len(values)} mean={scaled.mean():.4f}{unit} "
        f"std={scaled.std():.4f}{unit} min={scaled.min():.4f}{unit} p50={np.percentile(scaled, 50):.4f}{unit} "
        f"p99={np.percentile(scaled, 99):.4f}{unit} max={scaled.max():.4f}{unit}"
    )


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("robot_sn")
    parser.add_argument("--duration", type=float, default=10.0)
    parser.add_argument(
        "--poll-interval",
        type=float,
        default=0.0,
        help="sleep between polls [s]; 0 = busy polling",
    )
    args = parser.parse_args()

    robot = flexivrdk.Robot(args.robot_sn)
    robot.Enable()

    wall_times: list[float] = []
    timestamps: list[float] = []
    last_timestamp = None
    start = time.perf_counter()
    polls = 0
    while time.perf_counter() - start < args.duration:
        seconds, nanoseconds = robot.states().timestamp
        timestamp = seconds + nanoseconds * 1e-9
        observed_at = time.perf_counter()
        polls += 1
        if timestamp != last_timestamp:
            wall_times.append(observed_at)
            timestamps.append(timestamp)
            last_timestamp = timestamp
        if args.poll_interval > 0.0:
            time.sleep(args.poll_interval)

    wall = np.array(wall_times)
    stamps = np.array(timestamps)
    wall_span = wall[-1] - wall[0]
    stamp_span = stamps[-1] - stamps[0]
    wall_dt = np.diff(wall)
    stamp_dt = np.diff(stamps)

    print(f"raw timestamp deltas (first 10): {stamp_dt[:10].tolist()}")
    print(f"polls={polls} unique state updates={len(stamps)}")
    print(f"wall span={wall_span:.3f}s  timestamp span={stamp_span:.6f} (raw units)")
    print(f"update rate by wall clock = {len(stamps) / wall_span:.1f} Hz")
    print(f"timestamp advance per wall second = {stamp_span / wall_span:.6f} (raw units/s)")
    summarize("wall dt between updates", wall_dt, 1e3, "ms")
    summarize("timestamp dt between updates", stamp_dt, 1.0, " raw")
    print(f"timestamp non-monotonic steps (dt <= 0): {int((stamp_dt <= 0).sum())}")
    print(f"updates with wall dt > 2 ms: {int((wall_dt > 0.002).sum())}")
    print(f"updates with wall dt > 5 ms: {int((wall_dt > 0.005).sum())}")


if __name__ == "__main__":
    main()
