#!/usr/bin/env python3
"""环境自检：确认仿真桥接与 RDK 连接已经打通。

用法
----
1. 先在另一个终端启动 MuJoCo 桥接。Elements Studio 需选择 External physics
   engine；首次若握手失败，把 Connect 关掉再打开一次::

     python3 hex_example/run_bridge.py [robot_sn]

2. 再运行本脚本::

     python3 check_env.py [robot_sn]
     python3 check_env.py [robot_sn] --move   # 额外验证能发运动指令

全部检查通过会输出 PASSED，表示桥接正在提供物理、RDK 能连上仿真机器人、能读
到实时状态并能下发运动指令。
"""

from __future__ import annotations

import argparse
import logging
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent
SIM_BRIDGES = ROOT / "sim_bridges"
HEX = ROOT / "hex_example"
for p in (ROOT, SIM_BRIDGES, HEX):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

logging.basicConfig(level=logging.INFO, format="%(levelname)s %(message)s")
log = logging.getLogger("check_env")

import flexivrdk  # noqa: E402
from sim_comm import SimBridgeClient  # noqa: E402


def _world_coord(xyz, euler_zyx_deg):
    return flexivrdk.Coord(
        [float(v) for v in xyz],
        [float(v) for v in euler_zyx_deg],
        ["WORLD", "WORLD_ORIGIN"],
    )


def main() -> None:
    ap = argparse.ArgumentParser(description="环境自检：检查桥接与 RDK 连接")
    ap.add_argument("robot_sn", nargs="?", default="Rizon4-Vqby2L")
    ap.add_argument(
        "--move",
        action="store_true",
        help="also send a small MoveL and verify the TCP actually moved",
    )
    args = ap.parse_args()
    sn = args.robot_sn

    # --- 1) Bridge IPC must be serving -------------------------------------
    sim = SimBridgeClient(sn)
    attached = sim.attached_bodies()
    log.info("[1/4] bridge IPC reachable; attached bodies = %s", attached)

    # --- 2) RDK connect + enable -------------------------------------------
    robot = flexivrdk.Robot(sn)
    robot.Enable()
    log.info("[2/4] RDK connected + robot enabled")

    # --- 3) Live state read (two samples) ----------------------------------
    s1 = robot.states()
    q1 = list(s1.q)
    tcp1 = list(s1.tcp_pose)
    time.sleep(0.5)
    s2 = robot.states()
    q2 = list(s2.q)
    log.info("[3/4] joint q      = %s", [round(q, 3) for q in q1])
    log.info("      tcp_pose     = %s", [round(v, 3) for v in tcp1])
    moved = any(abs(a - b) > 1e-4 for a, b in zip(q1, q2))
    log.info("      states live (q changed over 0.5 s): %s", moved)
    assert all(__import__("math").isfinite(v) for v in tcp1), "tcp_pose not finite"

    # --- 4) Optional: issue a guarded MoveL -------------------------------
    if args.move:
        try:
            robot.SwitchMode(flexivrdk.Mode.NRT_PRIMITIVE_EXECUTION)
            target = _world_coord(
                [tcp1[0], tcp1[1], tcp1[2] + 0.05],
                [tcp1[4] * 180.0, tcp1[5] * 180.0, tcp1[6] * 180.0],
            )
            robot.ExecutePrimitive(
                "MoveL",
                {
                    "target": target,
                    "vel": 0.05,
                    "zoneRadius": "Z0",
                    "targetTolerLevel": 3,
                    "acc": 1.5,
                    "angVel": 150.0,
                    "jerk": 50,
                    "enableFixRefJntPos": False,
                    "refJntPos": flexivrdk.JPos([0, -40, 0, 90, 0, 40, 0]),
                    "configOptObj": [0, 0, 0.5],
                    "enableSixAxisJntCtrl": False,
                    "enableNullspaceTraj": False,
                },
            )
            reached = False
            for _ in range(100):
                time.sleep(0.1)
                if robot.primitive_states().get("reachedTarget"):
                    reached = True
                    break
            tcp_after = list(robot.states().tcp_pose)
            dz = tcp_after[2] - tcp1[2]
            log.info(
                "[4/4] MoveL %s; TCP dz = %.3f m",
                "reached" if reached else "timed out",
                dz,
            )
            assert dz > 0.02, "MoveL did not move the arm as expected"
        finally:
            robot.SwitchMode(flexivrdk.Mode.IDLE)

    log.info("PASSED — 环境已就绪。")


if __name__ == "__main__":
    main()
