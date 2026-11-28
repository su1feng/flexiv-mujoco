#!/usr/bin/env python3
import argparse
import logging
import os
import signal
import sys
import threading
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1] / "starter_kit"
sys.path.insert(0, str(ROOT))

from assembly import config as C  # noqa: E402
from assembly import stages  # noqa: E402
from assembly.session import Session, StageError  # noqa: E402

log = logging.getLogger("fault_injection")


def expect_stage_error(label: str, needle: str, action) -> None:
    try:
        action()
    except StageError as exc:
        verdict = "PASS" if needle in str(exc) else "FAIL (unexpected message)"
        log.info("%s %s: %s", verdict, label, exc)
        return
    log.error("FAIL %s: no StageError raised", label)


def freeze_bridge(pid: int, delay: float, duration: float) -> threading.Thread:
    def worker():
        time.sleep(delay)
        log.info("freezing bridge pid=%d for %.0f s", pid, duration)
        os.kill(pid, signal.SIGSTOP)
        time.sleep(duration)
        os.kill(pid, signal.SIGCONT)
        log.info("bridge resumed")

    thread = threading.Thread(target=worker, daemon=True)
    thread.start()
    return thread


def count_reconnects(session: Session) -> list:
    events = []
    original = session.wait_connected

    def wrapped():
        restored = original()
        if restored:
            events.append(time.time())
        return restored

    session.wait_connected = wrapped
    return events


def test_limits(session: Session, args) -> None:
    expect_stage_error(
        "move_l outside workspace", "outside workspace",
        lambda: session.move_l([0.45, -0.60, 0.10], C.R_CARRY),
    )
    session.begin_cart(False, label="limits")
    log.info("%s controller accepted the contact wrench limit (active=%s)",
             "PASS" if session.contact_limit_active else "FAIL", session.contact_limit_active)
    snap = session.snap()
    expect_stage_error(
        "send outside workspace", "outside workspace",
        lambda: session.send([snap.pos[0], snap.pos[1], 0.45], snap.quat),
    )
    session.end_cart()
    after = session.snap()
    log.info("robot did not move: dz=%.3f mm", (after.pos[2] - snap.pos[2]) * 1e3)


def test_bolt_loss(session: Session, args) -> None:
    stages.prepare(session)
    stages.grasp(session)
    session.sim.detach_from_gripper(C.BOLT_BODY)
    time.sleep(1.0)
    log.info("bolt detached externally, attached=%s", session.sim.attached_bodies())
    expect_stage_error("carry notices lost bolt", "no longer attached", lambda: stages.carry(session))
    expect_stage_error(
        "insert notices lost bolt", "no longer attached",
        lambda: stages.insert(session, np.array(C.NUT_NOMINAL_XY)),
    )


def test_disconnect_movel(session: Session, args) -> None:
    events = count_reconnects(session)
    start = session.snap()
    target = start.pos + np.array([-0.05, 0.10, 0.05])
    thread = freeze_bridge(args.bridge_pid, delay=1.5, duration=args.freeze_s)
    began = time.time()
    session.move_l(target, start.rot, vel=0.03)
    thread.join()
    end = session.snap()
    log.info(
        "move_l finished after %.1f s, final error %.2f mm, reconnect events=%d",
        time.time() - began, np.linalg.norm(end.pos - target) * 1e3, len(events),
    )
    log.info("%s", "PASS move_l survived the freeze" if np.linalg.norm(end.pos - target) < 0.003 else "FAIL target not reached")


def test_disconnect_cart(session: Session, args) -> None:
    events = count_reconnects(session)
    session.measure_baseline()
    hold = session.snap()
    session.begin_cart(False, (0.1, 0.1, 0.1), label="disconnect-cart")
    thread = freeze_bridge(args.bridge_pid, delay=4.0, duration=args.freeze_s)
    try:
        for _, _ in session.cycles(40.0):
            session.send(hold.pos, hold.quat)
    except StageError as exc:
        interrupted = "connection interrupted" in str(exc)
        log.info("%s force-control stage ended: %s (reconnect events=%d)",
                 "PASS" if interrupted else "NOTE", exc, len(events))
    thread.join()
    session.retreat_up()
    log.info("retreat_up after interruption done, operational=%s", session.robot.operational())


def test_fault(session: Session, args) -> None:
    session.move_l([0.45, -0.30, 0.20], C.R_CARRY, vel=0.1)
    session.begin_cart(True, (0.1, 0.1, 0.1), label="fault")
    snap = session.snap()
    wrench = [0.0, 0.0, args.fault_fz, 0.0, 0.0, 0.0]
    began = time.time()
    faulted = False
    while time.time() - began < args.fault_wait_s and not faulted:
        try:
            session.send(snap.pos, snap.quat, wrench, max_lin=0.1)
        except RuntimeError as exc:
            log.info("send raised after %.1f s: %s", time.time() - began, exc)
            faulted = True
        faulted = faulted or session.robot.fault()
        time.sleep(0.02)
    log.info("pressed for %.1f s, z=%.4f, ending force control while pressed", time.time() - began, session.snap().pos[2])
    try:
        session.end_cart()
    except RuntimeError as exc:
        log.info("end_cart raised: %s", exc)
        faulted = True
    time.sleep(1.0)
    faulted = faulted or session.robot.fault()
    log.info("fault=%s after pushing %.0f N down for %.1f s", faulted, args.fault_fz, time.time() - began)
    if not faulted:
        log.error("NOTE could not provoke a fault, nothing to recover")
        return
    session.in_cart = False
    session.recover_fault()
    recovered = session.robot.operational() and not session.robot.fault()
    log.info("%s recover_fault: operational=%s fault=%s", "PASS" if recovered else "FAIL",
             session.robot.operational(), session.robot.fault())
    session.retreat_up()
    log.info("retreat_up after recovery done, z=%.4f", session.snap().pos[2])


def test_release_weight(session: Session, args) -> None:
    """Measure fz with and without the bolt on the gripper: the numbers behind the release weight check.

    The bolt is let go above the nut, so the bridge needs a restart before the next run.
    """
    stages.prepare(session)
    stages.grasp(session)
    loaded = stages.carry(session)["fz_loaded"]
    session.sim.detach_from_gripper(C.BOLT_BODY)
    time.sleep(1.0)
    try:
        outcome = stages._weight_check(session, loaded)
    except StageError as exc:
        log.info("release weight check would REJECT a real run: %s", exc)
    else:
        log.info("release weight check would ACCEPT a real run: %s", outcome)
    session.set_gripper(C.GRIPPER_MAX_WIDTH)


TESTS = {
    "limits": test_limits,
    "bolt-loss": test_bolt_loss,
    "release-weight": test_release_weight,
    "disconnect-movel": test_disconnect_movel,
    "disconnect-cart": test_disconnect_cart,
    "fault": test_fault,
}


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("robot_sn")
    parser.add_argument("test", choices=sorted(TESTS))
    parser.add_argument("--bridge-pid", type=int)
    parser.add_argument("--freeze-s", type=float, default=10.0)
    parser.add_argument("--fault-fz", type=float, default=200.0)
    parser.add_argument("--fault-wait-s", type=float, default=20.0)
    args = parser.parse_args()
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")
    if args.test.startswith("disconnect") and not args.bridge_pid:
        parser.error("--bridge-pid is required for disconnect tests")
    session = Session(args.robot_sn)
    try:
        session.connect()
        TESTS[args.test](session, args)
    finally:
        session.shutdown()


if __name__ == "__main__":
    main()
