#!/usr/bin/env python3
"""Verify that the ``_seat`` wiggle can recover a bolt blocked on the nut top face.

The script runs the normal pipeline up to the hole search, lets ``_yaw_search``
find the real hole angle, then lifts the bolt back above the nut, rotates it by
an extra offset (so it cannot drop in), presses down again and hands control to
``_seat``. The recovery ladder (retreat, wiggle, reenter) either walks the bolt into
the window (RECOVERED) or the stage gives up (NOT RECOVERED). If the offset happens
to still be inside the acceptance window the run is VOID and the offset must be
increased.

The verdicts go to ``logs/test_wiggle_<stamp>.json`` as well as to the terminal.

NOTE: reset the bolt with scripts/reset_bolt.py before each run; no bridge restart is needed. After any previous assembly the bolt is left inserted in the nut, and grasping an empty gripper only drags that bolt out of the hole.

Sign convention: ``_yaw_search`` returns the angle at which the bolt first drops in,
i.e. the lower edge of the acceptance window. A negative ``--yaw-offset`` moves the
bolt *below* that edge (genuinely blocked), a positive one moves it further inside
the window (still valid, so the run usually ends VOID).

Usage::

  python3 scripts/test_wiggle.py Rizon4-1fNpx0 --yaw-offset -2
  python3 scripts/test_wiggle.py Rizon4-1fNpx0 --yaw-offset -5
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
from assembly.geometry import mat_to_quat, rot_z  # noqa: E402
from assembly.session import Session, StageError  # noqa: E402

log = logging.getLogger("test_wiggle")


def cart_goto(s: Session, xy, z: float, psi: float, seconds: float, press=None) -> None:
    """Drive in Cartesian force mode until the pose is reached or the time runs out."""
    quat = mat_to_quat(rot_z(psi) @ C.R_CARRY)
    target = [float(xy[0]), float(xy[1]), float(z)]
    for snap, elapsed in s.cycles(seconds):
        s.send(target, quat, press, max_lin=0.02, max_ang=0.15)
        err_xy = float(np.hypot(snap.pos[0] - xy[0], snap.pos[1] - xy[1]))
        if err_xy < 5e-4 and abs(float(snap.pos[2]) - z) < 5e-4 and elapsed > 0.4:
            return
    raise StageError("cart_goto did not reach the target pose")


def write_summary(records: list, args) -> Path:
    """Keep the verdicts in a file: a terminal scrollback is easy to lose."""
    log_dir = ROOT / "logs"
    log_dir.mkdir(exist_ok=True)
    path = log_dir / ("test_wiggle_%s.json" % time.strftime("%Y%m%d_%H%M%S"))
    payload = {"yaw_offset_deg": args.yaw_offset, "lift_m": args.lift, "trials": records}
    path.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
    return path


def main() -> None:
    parser = argparse.ArgumentParser(description="verify the _seat wiggle recovery")
    parser.add_argument("robot_sn")
    parser.add_argument(
        "--yaw-offset",
        type=float,
        default=-2.0,
        help="yaw added to the found entry angle, deg. Negative moves the bolt to the "
        "blocked side of the window; a larger negative offset, such as -12, is needed for a genuinely blocked case",
    )
    parser.add_argument("--lift", type=float, default=0.004, help="lift above the top face in m")
    parser.add_argument("--repeat", type=int, default=1, help="repeat the trial this many times")
    args = parser.parse_args()

    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")

    session = Session(args.robot_sn)
    verdicts = []
    records = []
    try:
        session.connect()
        stages.prepare(session)
        stages.grasp(session)
        stages.carry(session)
        located = stages.locate_nut(session)
        center = np.array(located["center"], dtype=float)
        log.info("locate offset [mm] = %s", located["offset_mm"])

        for trial in range(1, args.repeat + 1):
            record = {"trial": trial, "yaw_offset_deg": args.yaw_offset, "forced_yaw_deg": None, "verdict": None}
            psi_forced = None
            session.move_l([center[0], center[1], C.HOVER_Z], C.R_CARRY, vel=0.1)
            session.measure_baseline()
            session.begin_cart(True, (0.1, 0.1, C.DESCENT_VEL), C.SEARCH_K_SCALE, label="test_wiggle")
            try:
                quat = mat_to_quat(C.R_CARRY)
                z_contact, direct = stages._descend_to_contact(session, center, quat)
                if direct:
                    raise StageError("bolt dropped through before the test even started")
                psi_real, _ = stages._yaw_search(session, center, z_contact)
                log.info("trial %d: hole angle = %.2f deg", trial, math.degrees(psi_real))

                psi_forced = psi_real + math.radians(args.yaw_offset)
                session.robot.SetForceControlAxis([False] * 6, [0.1, 0.1, 0.05])
                cart_goto(session, center, z_contact + args.lift, psi_real, 6.0)
                cart_goto(session, center, z_contact + args.lift, psi_forced, 6.0)
                session.robot.SetForceControlAxis(
                    [False, False, True, False, False, False], [0.1, 0.1, C.DESCENT_VEL]
                )
                log.info("trial %d: forced yaw = %.2f deg (offset %+.1f deg)",
                         trial, math.degrees(psi_forced), args.yaw_offset)

                started = time.time()
                z_contact2, direct2 = stages._descend_to_contact(session, center, mat_to_quat(rot_z(psi_forced) @ C.R_CARRY))
                if direct2:
                    verdict = "VOID"
                    log.warning("trial %d: bolt dropped in at the forced angle, increase --yaw-offset", trial)
                else:
                    result = stages._seat(session, z_contact2, psi_forced)
                    record["seat"] = result
                    verdict = "RECOVERED" if result["recovery_actions"] else "VOID"
                    log.info("trial %d: %s seat=%s after %.1f s wall",
                             trial, verdict, result, time.time() - started)
            except StageError as exc:
                verdict = "NOT RECOVERED"
                record["error"] = str(exc)
                log.warning("trial %d: %s (%s)", trial, verdict, exc)
            finally:
                session.end_cart()
            record["verdict"] = verdict
            if psi_forced is not None:
                record["forced_yaw_deg"] = round(math.degrees(psi_forced), 3)
            records.append(record)
            verdicts.append((trial, verdict, args.yaw_offset))
            log.info("trial %d: RESULT %s at offset %+.1f deg", trial, verdict, args.yaw_offset)

        log.info("SUMMARY %s", verdicts)
        path = write_summary(records, args)
        log.info("verdicts written to %s", path)
    finally:
        try:
            stages.release(session)
        except Exception as exc:
            log.warning("release failed: %s", exc)
            try:
                session.retreat_up()
            except Exception as inner:
                log.warning("retreat failed: %s", inner)
        session.shutdown()


if __name__ == "__main__":
    main()
