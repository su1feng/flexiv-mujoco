#!/usr/bin/env python3
"""Offline check of the contact wrench limit and the wrench envelope (no simulator needed).

A real ``Session`` runs against a scripted fake robot, so the RDK calls it makes are the
ones being checked:

* limit-set        : begin_cart() sends SetMaxContactWrench once, with C.MAX_CONTACT_WRENCH
* limit-rejected   : SetMaxContactWrench raises twice -> StageError "contact wrench limit"
* limit-retried    : it raises once (mode-switch race) -> retried, then the limit is active
* limit-rotational : a rotational axis force-controlled -> limit skipped, contact_limit_active False
* envelope         : 3 samples in cycles(), then end_cart() -> 1 phase, n == 3, correct maxima, stage name
* envelope-file    : write_envelope() -> JSON that the calibration script accepts (exit 0)
* calibrate-tight  : hand-made envelope above the limit -> "TOO TIGHT" on fx only, exit code 1
* guards           : check_sample() raises on robot fault, force above FORCE_ABORT_N, timeliness limit

Usage::

  cd starter_kit && python3 ../scripts/test_force_limit.py
"""

from __future__ import annotations

import logging
import json
import subprocess
import sys
import tempfile
import types
from pathlib import Path

import numpy as np

import flexivrdk

ROOT = Path(__file__).resolve().parents[1] / "starter_kit"
sys.path.insert(0, str(ROOT))

from assembly import config as C  # noqa: E402
from assembly.session import Session, StageError  # noqa: E402

CALIBRATE = Path(__file__).resolve().parent / "calibrate_wrench_envelope.py"
RECOMMENDED = "MAX_CONTACT_WRENCH = ["
LIMIT = [float(v) for v in C.MAX_CONTACT_WRENCH]
AXES = ("fx", "fy", "fz", "mx", "my", "mz")


class FakeRobot:
    """Scripted RDK robot: ``wrenches`` is the ext_wrench_in_world of each states() call."""

    def __init__(self, wrenches) -> None:
        self.wrenches = [list(w) for w in wrenches]
        self.samples = 0
        self.calls = []
        self.reject_limit = False
        self.refusals_left = 0  # leading SetMaxContactWrench calls that are refused
        self.faulted = False
        self.timeliness = False

    def mode(self):
        return flexivrdk.Mode.NRT_CARTESIAN_MOTION_FORCE

    def sim_loop(self, seconds):
        return iter(())

    def connected(self) -> bool:
        return True

    def fault(self) -> bool:
        return self.faulted

    def reached_timeliness_failure_limit(self) -> bool:
        return self.timeliness

    def info(self) -> types.SimpleNamespace:
        return types.SimpleNamespace(K_x_nom=[10000.0] * 3 + [1500.0] * 3)

    def SetForceControlFrame(self, *args) -> None:
        self.calls.append(("SetForceControlFrame",))

    def SetForceControlAxis(self, axes, vel_limits=(1.0, 1.0, 1.0)) -> None:
        self.calls.append(("SetForceControlAxis", [bool(a) for a in axes]))

    def SetCartesianImpedance(self, gains) -> None:
        self.calls.append(("SetCartesianImpedance",))

    def SendCartesianMotionForce(self, *args) -> None:
        self.calls.append(("SendCartesianMotionForce",))

    def SetMaxContactWrench(self, max_wrench) -> None:
        if self.reject_limit or self.refusals_left > 0:
            self.refusals_left -= 1
            raise RuntimeError("[flexiv::rdk::Robot] Failed to set max contact wrench")
        self.calls.append(("SetMaxContactWrench", [float(v) for v in max_wrench]))

    def states(self) -> types.SimpleNamespace:
        wrench = self.wrenches[min(self.samples, len(self.wrenches) - 1)]
        nanoseconds = self.samples * int(round(C.LOOP_DT * 1e9))
        self.samples += 1
        return types.SimpleNamespace(
            tcp_pose=[0.45, -0.30, 0.145, 1.0, 0.0, 0.0, 0.0],
            timestamp=(0, nanoseconds),
            tcp_vel=[0.0] * 6,
            ext_wrench_in_world=list(wrench),
        )


class StrictLogHandler(logging.Handler):
    """Formats every record on the spot, so a bad "%s" argument list fails the test."""

    def emit(self, record: logging.LogRecord) -> None:
        record.getMessage()


def make_session(wrenches=((0.0,) * 6,)) -> tuple[Session, FakeRobot]:
    """A real Session on a fake robot. connect() is never called, so no flexivrdk.Robot."""
    robot = FakeRobot(wrenches)
    session = Session("Rizon4-offline")
    session.robot = robot
    return session, robot


def called(robot: FakeRobot, name: str) -> list:
    return [call for call in robot.calls if call[0] == name]


def drain(session: Session, seconds: float) -> None:
    """Consume cycles() until its budget runs out; the closing timeout is the expected end."""
    try:
        for _ in session.cycles(seconds):
            pass
    except StageError as exc:
        if "timed out" not in str(exc):
            raise


def calibrate(path: Path) -> subprocess.CompletedProcess:
    return subprocess.run([sys.executable, str(CALIBRATE), str(path)], capture_output=True, text=True)


def recommended(stdout: str) -> list:
    """The numbers on the MAX_CONTACT_WRENCH = [...] line the calibration script prints."""
    for line in stdout.splitlines():
        if line.startswith(RECOMMENDED):
            return [float(v) for v in line[len(RECOMMENDED) : -1].split(", ")]
    return []


def verdicts_by_axis(stdout: str) -> dict:
    """The per-axis verdict of the calibration script: "TOO TIGHT" or "ok"."""
    verdicts = {}
    for line in stdout.splitlines():
        parts = line.split()
        if len(parts) >= 7 and parts[0] in AXES and parts[-1] in ("ok", "TIGHT"):
            verdicts[parts[0]] = "TOO TIGHT" if parts[-1] == "TIGHT" else "ok"
    return verdicts


def phase(index: int, f_p99, m_p99, label: str = "") -> dict:
    """A hand-made envelope phase whose maxima sit a little above its p99."""
    return {
        "index": index,
        "label": label,
        "n": 500,
        "f_max": [round(1.4 * v, 3) for v in f_p99],
        "f_p99": list(f_p99),
        "m_max": [round(1.4 * v, 3) for v in m_p99],
        "m_p99": list(m_p99),
    }


def main() -> None:
    logging.getLogger("assembly").addHandler(StrictLogHandler(level=logging.INFO))
    problems = []

    session, robot = make_session()
    session.begin_cart(True)
    limit = called(robot, "SetMaxContactWrench")
    print(
        "limit-set        : SetMaxContactWrench x%d with %s, contact_limit_active=%s"
        % (len(limit), limit[0][1] if limit else None, session.contact_limit_active)
    )
    if len(limit) != 1 or limit[0][1] != LIMIT:
        problems.append("limit-set: begin_cart must send C.MAX_CONTACT_WRENCH exactly once")
    if session.contact_limit_active is not True:
        problems.append("limit-set: contact_limit_active must be True after the limit is accepted")
    if session._phase is None or session._phase["index"] != 1:
        problems.append("limit-set: begin_cart must open envelope phase 1")

    session, robot = make_session()
    robot.reject_limit = True
    outcome = "no exception"
    try:
        session.begin_cart(True)
    except StageError as exc:
        outcome = "StageError: %s" % exc
    print("limit-rejected   : %s" % outcome)
    if "contact wrench limit" not in outcome:
        problems.append("limit-rejected: a refused SetMaxContactWrench must raise StageError")
    if session.contact_limit_active is not False:
        problems.append("limit-rejected: contact_limit_active must stay False")
    if session._phase is not None:
        problems.append("limit-rejected: no envelope phase may open when the limit is refused")

    session, robot = make_session()
    robot.refusals_left = 1
    session.begin_cart(True)
    limits = called(robot, "SetMaxContactWrench")
    print(
        "limit-retried    : SetMaxContactWrench accepted x%d, contact_limit_active=%s"
        % (len(limits), session.contact_limit_active)
    )
    if len(limits) != 1 or limits[0][1] != LIMIT or session.contact_limit_active is not True:
        problems.append("limit-retried: one refusal right after the mode switch must be retried, not fail the stage")
    if session._phase is None:
        problems.append("limit-retried: the envelope phase must open once the retry goes through")
    session.end_cart()

    rotational = [False, False, True, False, False, True]
    session, robot = make_session()
    session.begin_cart(True, axes=rotational)
    print(
        "limit-rotational : SetMaxContactWrench x%d, contact_limit_active=%s"
        % (len(called(robot, "SetMaxContactWrench")), session.contact_limit_active)
    )
    if called(robot, "SetMaxContactWrench") or session.contact_limit_active is not False:
        problems.append("limit-rotational: the limit is not applicable with moment control on an axis")
    if session.force_axes != rotational:
        problems.append("limit-rotational: begin_cart must keep the axes it was given")
    session.end_cart()

    session, robot = make_session(
        [[0.1, -0.2, 1.0, 0.01, 0.0, -0.05], [0.2, -0.4, 1.2, 0.02, 0.0, -0.1], [0.0] * 6]
    )
    session.begin_cart(True, label="probe")
    drain(session, 0.05)
    session.end_cart()
    phases = session.envelope
    print("envelope         : %s" % phases)
    if len(phases) != 1:
        problems.append("envelope: one begin_cart/end_cart pair must give exactly one phase")
    else:
        record = phases[0]
        if record["index"] != 1 or record["n"] != 3:
            problems.append("envelope: the phase must hold the 3 samples of cycles(), got n=%s" % record["n"])
        if record["f_max"] != [0.2, 0.4, 1.2] or record["m_max"] != [0.02, 0.0, 0.1]:
            problems.append("envelope: f_max / m_max must be the per-axis maxima of |wrench|")
        # Three samples [0, a, b]: numpy's linear 99th percentile is a + 0.98 * (b - a).
        if abs(record["f_p99"][2] - 1.196) > 1e-6 or abs(record["m_p99"][2] - 0.099) > 1e-6:
            problems.append("envelope: f_p99 / m_p99 must be the per-axis 99th percentile of |wrench|")
        if record["label"] != "probe":
            problems.append("envelope: the phase must carry the stage name given to begin_cart()")

    with tempfile.TemporaryDirectory() as tmp:
        path = session.write_envelope(Path(tmp))
        print("envelope-file    : %s" % (path.name if path else "nothing written"))
        if path is None or not path.is_file():
            problems.append("envelope-file: write_envelope must write envelope_<stamp>.json")
        else:
            saved = json.loads(path.read_text(encoding="utf-8"))
            if saved["phases"] != phases or saved["max_contact_wrench"] != LIMIT:
                problems.append("envelope-file: the JSON must hold the phases and the limit in force")
            run = calibrate(path)
            print("                 : calibrate exit=%d, %s" % (run.returncode, recommended(run.stdout)))
            if run.returncode != 0 or "TOO TIGHT" in run.stdout:
                problems.append("envelope-file: an envelope far below the limit must calibrate with exit code 0")
            highest = np.max(
                [np.maximum(p["f_p99"] + p["m_p99"], p["f_max"] + p["m_max"]) for p in phases], axis=0
            ) * C.ENVELOPE_MARGIN
            if not recommended(run.stdout) or not np.allclose(recommended(run.stdout), highest, atol=0.05):
                problems.append("envelope-file: the recommendation must be the highest max(p99, f_max) x ENVELOPE_MARGIN")
            if "probe" not in run.stdout:
                problems.append("envelope-file: the script must list each phase under its stage name")

        # The working peaks are built from the configured limit, so the case does not depend
        # on the numbers in config.py: fx sits 10 % above its limit, every other axis at half
        # of its limit. fx is then the one axis the script has to flag.
        working = [C.MAX_CONTACT_WRENCH[0] * 1.1] + [0.5 * value for value in C.MAX_CONTACT_WRENCH[1:]]
        peaks = [value / 1.4 for value in working]
        tight = Path(tmp) / "envelope_tight.json"
        tight.write_text(
            json.dumps(
                {
                    "robot_sn": "Rizon4-offline",
                    "phases": [
                        phase(1, peaks[0:3], [peaks[3], 0.1, 0.1], "probe"),
                        phase(2, [0.5, 0.5, 0.5], [0.1, peaks[4], peaks[5]], "insert"),
                    ],
                }
            ),
            encoding="utf-8",
        )
        run = calibrate(tight)
        verdicts = verdicts_by_axis(run.stdout)
        print("calibrate-tight  : exit=%d, %s, %s" % (run.returncode, recommended(run.stdout), verdicts))
        expected = {"fx": "TOO TIGHT", **{axis: "ok" for axis in AXES[1:]}}
        if run.returncode != 1 or verdicts != expected:
            problems.append("calibrate-tight: only fx is above MAX_CONTACT_WRENCH / 1.2, so only fx must be TOO TIGHT")
        if not np.allclose(recommended(run.stdout), [1.5 * value for value in working], atol=0.06):
            problems.append("calibrate-tight: the recommendation must use the highest max(p99, f_max) x margin")
        if "probe" not in run.stdout or "insert" not in run.stdout:
            problems.append("calibrate-tight: the script must list each phase under its stage name")
        run = calibrate(Path(tmp) / "missing.json")
        if run.returncode != 2:
            problems.append("calibrate: a missing envelope must exit with code 2")

    session, robot = make_session()
    guards = (
        ("robot fault", "faulted", True, [0.0] * 6, "robot fault"),
        ("force above FORCE_ABORT_N", None, None, [0.0, 0.0, -(C.FORCE_ABORT_N + 5.0), 0.0, 0.0, 0.0], "abort limit"),
        ("timeliness limit", "timeliness", True, [0.0] * 6, "real-time timeliness limit reached"),
    )
    for label, flag, value, wrench, needle in guards:
        robot.faulted = False
        robot.timeliness = False
        robot.wrenches = [wrench]
        if flag is not None:
            setattr(robot, flag, value)
        outcome = "no exception"
        try:
            session.check_sample(session.snap())
        except StageError as exc:
            outcome = str(exc)
        print("guard %-26s: %s" % (label, outcome))
        if needle not in outcome:
            problems.append("guard %s: check_sample must raise StageError containing %r" % (label, needle))
    robot.faulted = False
    robot.timeliness = False
    robot.wrenches = [[0.0] * 6]
    session.check_sample(session.snap())

    if problems:
        raise SystemExit("FAIL: " + "; ".join(problems))
    print("PASS")


if __name__ == "__main__":
    main()
