#!/usr/bin/env python3
"""Measure the world-z wrench with and without the bolt, by yaw and gripper width.

Loaded readings (bolt welded, gripper closed) are taken at the carry hover pose above the
nut for three tool yaws. Unloaded readings (bolt released over a free spot of the table,
gripper open) are taken at the same height and yaws, plus one unloaded reading with the
gripper closed. Comparing the pairs tells whether the wrench offset depends on the pose
or on the gripper width, and what step the bolt itself produces.

A 5 s force-control hold at the end counts reached_timeliness_failure_limit() hits and
gives the sim/wall time ratio under the current host load.
"""

from __future__ import annotations

import argparse
import json
import logging
import math
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1] / "starter_kit"
sys.path.insert(0, str(ROOT))

from assembly import config as C  # noqa: E402
from assembly import stages  # noqa: E402
from assembly.geometry import rot_z  # noqa: E402
from assembly.session import Session  # noqa: E402

log = logging.getLogger("diag_release_weight")

# A short settle before each reading, the length of each reading, the tool yaws that are
# sampled, and the free spot of the table where the bolt is let go.
SETTLE_S = 0.5
MEASURE_S = 3.0
YAW_DEG = (0.0, 28.0, -29.0)
UNLOADED_XY = (0.40, 0.0)

def _rot(yaw_deg: float):
    return rot_z(math.radians(yaw_deg)) @ C.R_CARRY



def _measure(session: Session, seconds: float = MEASURE_S) -> dict:
    session.wait_sim(SETTLE_S)
    samples = [float(snap.wrench[2]) for snap, _ in session.sim_loop(seconds)]
    return {"n": len(samples), "fz_mean_n": float("%.4f" % np.mean(samples)), "fz_std_n": float("%.4f" % np.std(samples))}


def _point(yaw_deg: float, xy, z: float):
    return {
        "yaw_deg": yaw_deg,
        "xy_m": [float("%.4f" % value) for value in xy],
        "z_m": float("%.4f" % z),
    }


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("robot_sn")
    args = parser.parse_args()
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")

    session = Session(args.robot_sn)
    records = []
    try:
        session.connect()
        stages.prepare(session)
        stages.grasp(session)
        carry_pose = [C.NUT_NOMINAL_XY[0], C.NUT_NOMINAL_XY[1], C.HOVER_Z]

        for yaw_deg in YAW_DEG:
            session.move_l(carry_pose, _rot(yaw_deg), vel=0.1)
            loaded = _measure(session)
            records.append({"state": "loaded", "gripper": "closed", **_point(yaw_deg, carry_pose[:2], C.HOVER_Z), **loaded})

        session.detach_bolt()
        session.set_gripper(C.GRIPPER_MAX_WIDTH)
        for yaw_deg in YAW_DEG:
            pose = [UNLOADED_XY[0], UNLOADED_XY[1], C.HOVER_Z]
            session.move_l(pose, _rot(yaw_deg), vel=0.1)
            unloaded = _measure(session)
            records.append({"state": "unloaded_open", "gripper": "open", **_point(yaw_deg, pose[:2], C.HOVER_Z), **unloaded})
        session.move_l([UNLOADED_XY[0], UNLOADED_XY[1], C.HOVER_Z], _rot(0.0), vel=0.1)
        session.set_gripper(C.GRIPPER_GRIP_WIDTH)
        closed = _measure(session)
        records.append({"state": "unloaded_closed", "gripper": "closed", "yaw_deg": 0.0, **closed})

        pairs = []
        for yaw_deg in YAW_DEG:
            loaded = next(row for row in records if row["state"] == "loaded" and row["yaw_deg"] == yaw_deg)
            unloaded = next(row for row in records if row["state"] == "unloaded_open" and row["yaw_deg"] == yaw_deg)
            pairs.append({"yaw_deg": yaw_deg, "delta_n": float("%.4f" % (loaded["fz_mean_n"] - unloaded["fz_mean_n"])), "bolt_weight_n": float("%.4f" % C.BOLT_WEIGHT_N)})

        session.begin_cart(False, label="diag_release_weight")
        start = time.monotonic()
        timeliness_hits = 0
        sample_count = 0
        first_t = session.snap().t
        while time.monotonic() - start < 5.0:
            snap = session.snap()
            if snap.t >= first_t + 5.0:
                break
            sample_count += 1
            if session.robot.reached_timeliness_failure_limit():
                timeliness_hits += 1
            session.send(snap.pos, snap.quat)
            time.sleep(C.LOOP_DT)
        session.end_cart()

        outcome = {
            "robot_sn": args.robot_sn,
            "written": time.strftime("%Y-%m-%d %H:%M:%S"),
            "hold_s": MEASURE_S,
            "yaw_deg": list(YAW_DEG),
            "records": records,
            "loaded_minus_unloaded_open": pairs,
            "timeliness": {"sim_s": 5.0, "wall_s": round(time.monotonic() - start, 3), "hits": timeliness_hits, "samples": sample_count},
        }
        print(json.dumps(outcome, indent=2))
        path = ROOT / "logs" / ("diag_release_weight_%s.json" % time.strftime("%Y%m%d_%H%M%S"))
        path.write_text(json.dumps(outcome, indent=2) + "\n", encoding="utf-8")
        log.info("diagnostics written to %s", path)
    finally:
        try:
            session.end_cart()
        except Exception:
            session.in_cart = False
        session.retreat_up()
        session.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
