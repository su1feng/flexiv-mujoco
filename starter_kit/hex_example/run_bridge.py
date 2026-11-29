#!/usr/bin/env python3

"""MuJoCo hex workcell bridge for Elements Studio.

Example::

  python3 hex_example/run_bridge.py [robot_sn]
"""

from __future__ import annotations

import argparse
import logging
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SIM_BRIDGES = ROOT / "sim_bridges"
HEX_DIR = Path(__file__).resolve().parent
for p in (SIM_BRIDGES, HEX_DIR, ROOT):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

from armgripper_mujoco_bridge import (  # noqa: E402
    GN01_DEFAULT_VEL,
    GravMujocoBridge,
)
from bridge_ipc import BridgeIpcServer, default_ipc_socket_path  # noqa: E402
from build_scene import DEFAULT_OUT_SCENE, build_scene  # noqa: E402
from rizon_mujoco_bridge import DEFAULT_SCENE  # noqa: E402


def main() -> None:
    parser = argparse.ArgumentParser(description="MuJoCo hex workcell bridge")
    parser.add_argument("robot_sn", nargs="?", default="Rizon4-Vqby2L")
    parser.add_argument("--scene", type=Path, default=DEFAULT_SCENE)
    parser.add_argument("--physics-hz", type=int, default=2000)
    parser.add_argument("--headless", action="store_true")
    parser.add_argument("--gripper-vel", type=float, default=GN01_DEFAULT_VEL)
    parser.add_argument("--seed", type=int, default=None)
    parser.add_argument(
        "--command-wait-ms",
        type=int,
        default=100,
        help="Per-step timeout waiting for Studio commands [ms] (must be > 0).",
    )
    args = parser.parse_args()
    if args.command_wait_ms < 1:
        parser.error("--command-wait-ms must be > 0")

    logging.basicConfig(level=logging.INFO, format="%(levelname)s %(message)s")

    timestep = 1.0 / args.physics_hz
    model, gen_scene = build_scene(
        args.scene,
        timestep=timestep,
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
        gripper_vel=args.gripper_vel,
        model=model,
        command_wait_ms=args.command_wait_ms,
    )

    ipc_path = default_ipc_socket_path(args.robot_sn, root=ROOT)
    ipc = BridgeIpcServer(ipc_path, bridge)
    ipc.start()
    logging.info("Bridge IPC listening on %s", ipc_path)
    try:
        bridge.run()
    finally:
        ipc.stop()


if __name__ == "__main__":
    main()
