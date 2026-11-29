#!/usr/bin/env python3
"""Measure how often RDK robot states actually update, and what polling costs.

Answers the two questions the Part 3 recorder depends on:
  1. Does ``robot.states()`` deliver ~1000 unique timestamps per second (i.e. is a 1 kHz
     capture through RDK possible), and how large are the gaps?
  2. How much CPU does the polling loop itself take, busy vs. with a short sleep?

Run with Studio + bridge already up:

  python3 scripts/measure_state_rate.py Rizon4-1fNpx0 --duration 10
  python3 scripts/measure_state_rate.py Rizon4-1fNpx0 --duration 10 --poll-interval 0.0005

The robot is not enabled: states stream regardless, and enabling would need a fault-free
controller. Two instances at once also tell whether Studio accepts a second RDK client.
"""

from __future__ import annotations

import argparse
import time

import flexivrdk
import numpy as np


def pct(values: np.ndarray, q: float) -> float:
    return float(np.percentile(values, q)) if len(values) else float("nan")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("robot_sn")
    parser.add_argument("--duration", type=float, default=10.0)
    parser.add_argument(
        "--poll-interval",
        type=float,
        default=0.0,
        help="sleep between polls [s]; 0 = busy polling",
    )
    args = parser.parse_args()

    robot = None
    for attempt in range(1, 11):
        try:
            robot = flexivrdk.Robot(args.robot_sn)
            break
        except RuntimeError as exc:
            print(f"connect attempt {attempt} failed: {str(exc)[:70]}")
            time.sleep(4)
    if robot is None:
        raise SystemExit("could not connect to the robot")
    print(f"connected={robot.connected()} status={robot.operational_status().name} mode={robot.mode().name}")

    last_timestamp = None
    wall_times: list[float] = []
    stamps: list[float] = []
    polls = 0
    cpu0 = time.process_time()
    start = time.perf_counter()
    while time.perf_counter() - start < args.duration:
        seconds, nanoseconds = robot.states().timestamp
        timestamp = seconds + nanoseconds * 1e-9
        polls += 1
        if timestamp != last_timestamp:
            wall_times.append(time.perf_counter())
            stamps.append(timestamp)
            last_timestamp = timestamp
        if args.poll_interval > 0.0:
            time.sleep(args.poll_interval)
    wall_span = time.perf_counter() - start
    cpu = time.process_time() - cpu0

    wall = np.array(wall_times)
    ts = np.array(stamps)
    wall_dt = np.diff(wall)
    ts_dt = np.diff(ts)
    span = wall[-1] - wall[0]
    print(f"polls={polls}  unique state updates={len(stamps)}  wall span={span:.3f}s")
    print(f"update rate by wall clock      = {len(stamps) / span:.1f} Hz")
    print(f"robot timestamp advance / wall = {(ts[-1] - ts[0]) / span:.4f}  (1.0 = real time)")
    print(f"polls per update               = {polls / max(1, len(stamps)):.1f}")
    print(f"polling CPU                    = {cpu / wall_span * 100:.1f}% of one core")
    for name, d in (("wall dt between updates [ms]", wall_dt * 1e3), ("timestamp dt [ms]", ts_dt * 1e3)):
        print(
            f"{name}: mean={d.mean():.3f} p50={pct(d, 50):.3f} p99={pct(d, 99):.3f} "
            f"max={d.max():.3f} min={d.min():.3f}"
        )
    print(f"non-monotonic timestamp steps : {int((ts_dt <= 0).sum())}")
    for limit in (1.5, 2.0, 5.0, 10.0):
        print(f"gaps > {limit:>4.1f} ms                : {int((wall_dt * 1e3 > limit).sum())}")


if __name__ == "__main__":
    main()
