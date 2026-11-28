#!/usr/bin/env python3
"""run_bridge.py with a per-second report of the bridge's real loop rate.

Prints physics cycles per wall second and the real-time factor
(simulated seconds / wall seconds). Use exactly like run_bridge.py:

  python3 scripts/run_bridge_probe.py Rizon4-1fNpx0 --seed 1 --headless
"""

from __future__ import annotations

import argparse
import logging
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1] / "starter_kit"
for sub in ("sim_bridges", "hex_example", ""):
    path = str(ROOT / sub) if sub else str(ROOT)
    if path not in sys.path:
        sys.path.insert(0, path)

from armgripper_mujoco_bridge import GN01_DEFAULT_VEL, GravMujocoBridge  # noqa: E402
from bridge_ipc import BridgeIpcServer, default_ipc_socket_path  # noqa: E402
from build_scene import DEFAULT_OUT_SCENE, build_scene  # noqa: E402
from rizon_mujoco_bridge import DEFAULT_SCENE  # noqa: E402

REPORT_PERIOD_S = 1.0


class RateReporter:
    def __init__(self, physics_hz: int) -> None:
        self.period = 1.0 / physics_hz
        self.window_start = time.perf_counter()
        self.window_cycles = 0

    def __call__(self, bridge: GravMujocoBridge) -> None:
        self.window_cycles += 1
        now = time.perf_counter()
        elapsed = now - self.window_start
        if elapsed < REPORT_PERIOD_S:
            return
        rate = self.window_cycles / elapsed
        logging.info(
            "loop %.0f Hz  real-time factor %.3f  connected=%s",
            rate,
            rate * self.period,
            bridge.last_connected,
        )
        self.window_start = now
        self.window_cycles = 0


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("robot_sn")
    parser.add_argument("--physics-hz", type=int, default=2000)
    parser.add_argument("--headless", action="store_true")
    parser.add_argument("--seed", type=int, default=None)
    args = parser.parse_args()

    logging.basicConfig(level=logging.INFO, format="%(levelname)s %(message)s")

    model, gen_scene = build_scene(
        DEFAULT_SCENE,
        timestep=1.0 / args.physics_hz,
        with_gripper=True,
        out_scene=DEFAULT_OUT_SCENE,
        seed=args.seed,
    )
    bridge = GravMujocoBridge(
        robot_sn=args.robot_sn,
        scene_path=gen_scene,
        physics_hz=args.physics_hz,
        headless=args.headless,
        local_control=False,
        gripper_vel=GN01_DEFAULT_VEL,
        model=model,
    )
    ipc = BridgeIpcServer(default_ipc_socket_path(args.robot_sn, root=ROOT), bridge)
    ipc.start()
    try:
        bridge.run(on_step=RateReporter(args.physics_hz))
    finally:
        ipc.stop()


if __name__ == "__main__":
    main()
