#!/usr/bin/env python3
"""Bridge-side client for the workflow process (weld attach / detach over IPC).

The bridge (``hex_example/run_bridge.py``) runs in a separate process and serves
physics for Elements Studio. Your RDK program drives the arm and the gripper
through ``flexivrdk``; use this client only to couple/decouple the hex bolt to
the gripper with a MuJoCo weld constraint — closing the fingers alone does not
hold the part. See README.md for the full sequence.

Example
-------
    from sim_comm import SimBridgeClient

    sim = SimBridgeClient("[robot_sn]")
    sim.attach_to_gripper("hex_bolt")     # weld bolt -> gripper
    # ... move the arm with RDK ...
    sim.detach_from_gripper("hex_bolt")   # release
    print(sim.attached_bodies())
"""

from __future__ import annotations

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent
SIM_BRIDGES = ROOT / "sim_bridges"
if str(SIM_BRIDGES) not in sys.path:
    sys.path.insert(0, str(SIM_BRIDGES))

from bridge_ipc import BridgeIpcClient  # noqa: E402

SimBridgeClient = BridgeIpcClient

__all__ = ["SimBridgeClient"]
