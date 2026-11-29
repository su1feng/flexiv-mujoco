#!/usr/bin/env python3
"""Put the hex bolt back on the table without restarting the bridge.

Restarting the bridge leaves Elements Studio without physics for about 20 s; the
controller logs ``MotionBarSimulation step not trigger`` and ends in
FAULT_EXTERNAL_AUTO, which has to be cleared by hand in the UI. Resetting the
bolt in place keeps the physics loop and the controller running, so back-to-back
assembly runs need no manual step in between.

The script talks only to the bridge IPC socket; it never opens an RDK connection.
The robot is left wherever the previous run stopped it, and the next run's
``prepare`` stage moves it away from the bolt before the grasp descends.

Usage (bridge already running)::

    python3 scripts/reset_bolt.py Rizon4-1fNpx0
    python3 scripts/reset_bolt.py Rizon4-1fNpx0 --check-only

Exit codes: 0 = bolt at its MJCF pose, 1 = reset failed or pose not confirmed,
2 = bridge IPC unreachable.
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

import mujoco
import numpy as np

SK = Path(__file__).resolve().parents[1] / "starter_kit"
sys.path.insert(0, str(SK))
sys.path.insert(0, str(SK / "sim_bridges"))
sys.path.insert(0, str(SK / "hex_example"))

from build_scene import DEFAULT_OUT_SCENE  # noqa: E402
from sim_comm import SimBridgeClient  # noqa: E402

BOLT_JOINT = "hex_bolt_free"
SETTLE_S = 1.5  # physics time the bolt gets to come to rest on the table
# The MJCF puts the bolt axis at z=0.0104 m, but a hexagon on a flat rests on its
# apothem, so the bolt drops a little after the reset. The reference is therefore
# the settled pose, simulated offline with the same model.
POS_TOLERANCE_M = 1e-3
POLL_S = 0.1
STABLE_READS = 5  # consecutive reads inside the tolerance before the bolt counts as at rest
STABLE_DELTA_M = 2e-4  # and not moving more than this between reads
MODEL_TIMESTEP_S = 0.0005  # 2000 Hz, the rate the bridge steps physics at


def bolt_reference_pose(scene_path: Path) -> np.ndarray:
    """Bolt world position after a reset and ``SETTLE_S`` of free physics."""
    model = mujoco.MjModel.from_xml_path(str(scene_path))
    body_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "hex_bolt")
    joint_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, BOLT_JOINT)
    if body_id < 0 or joint_id < 0:
        raise RuntimeError("hex_bolt / hex_bolt_free not found in %s" % scene_path)
    data = mujoco.MjData(model)
    data.qpos[:] = model.qpos0
    for _ in range(int(round(SETTLE_S / MODEL_TIMESTEP_S))):
        mujoco.mj_step(model, data)
    return np.array(data.xpos[body_id], dtype=float)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("robot_sn")
    parser.add_argument("--scene", type=Path, default=DEFAULT_OUT_SCENE)
    parser.add_argument("--check-only", action="store_true", help="only report where the bolt is")
    args = parser.parse_args()

    sim = SimBridgeClient(args.robot_sn)
    try:
        positions = sim.free_body_positions()
    except (ConnectionError, OSError) as exc:
        print("FAIL: bridge IPC unreachable: %s" % exc)
        return 2
    if BOLT_JOINT not in positions:
        print("FAIL: bridge reports no free joint %r (got %s)" % (BOLT_JOINT, sorted(positions)))
        return 1

    reference_pos = bolt_reference_pose(args.scene)
    before = np.array(positions[BOLT_JOINT], dtype=float)
    error_before = float(np.linalg.norm(before - reference_pos))
    print("bolt before: %s  |err|=%.2f mm" % (np.round(before, 4).tolist(), error_before * 1e3))
    if args.check_only:
        print("PASS: bolt at its MJCF pose" if error_before <= POS_TOLERANCE_M else "bolt is away from its MJCF pose")
        return 0

    sim.reset_body("hex_bolt")
    deadline = time.monotonic() + SETTLE_S + 2.0
    position_error = float("inf")
    stable = 0
    previous = np.array(sim.free_body_positions()[BOLT_JOINT], dtype=float)
    current = previous
    while time.monotonic() < deadline:
        time.sleep(POLL_S)
        current = np.array(sim.free_body_positions()[BOLT_JOINT], dtype=float)
        position_error = float(np.linalg.norm(current - reference_pos))
        moved = float(np.linalg.norm(current - previous))
        # The bolt falls onto the table after the reset; passing through the
        # tolerance band while still moving is not "at its pose".
        stable = stable + 1 if (position_error <= POS_TOLERANCE_M and moved <= STABLE_DELTA_M) else 0
        previous = current
        if stable >= STABLE_READS:
            break
    attached = sim.attached_bodies()
    settled = stable >= STABLE_READS
    print(
        "bolt after:  %s  |err|=%.2f mm  settled=%s  attached=%s"
        % (current.round(4).tolist(), position_error * 1e3, settled, attached)
    )
    result = {
        "bolt_before": before.round(5).tolist(),
        "bolt_after": current.round(5).tolist(),
        "reference": reference_pos.round(5).tolist(),
        "error_mm": round(position_error * 1e3, 3),
        "settled": settled,
        "attached": attached,
    }
    ok = settled and "hex_bolt" not in attached
    print("%s: %s" % ("PASS" if ok else "FAIL", json.dumps(result)))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
