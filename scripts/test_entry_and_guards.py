#!/usr/bin/env python3
"""Offline check of entry validation, safe abort/shutdown, and baseline guards (P1, P2, P4).

Runs entirely offline without Elements Studio or the MuJoCo bridge:

* cli-attempts      : run_assembly.py --attempts 0 / -3 exits non-zero before logging/connecting
* abort-robot-none  : robot=None -> can_retreat() False, safe_status_summary() readable, shutdown() safe
* abort-states      : disconnected / faulted / non-READY -> can_retreat() False; READY -> True
* baseline-empty    : 0 samples from sim_loop raises StageError without NaN/warning; 5 samples sets base
* run-and-abort-e2e : run() happy path + main() abort paths (connect fail, disconnected, READY retreat)

Usage::

  cd starter_kit && ../.venv/bin/python ../scripts/test_entry_and_guards.py
"""

from __future__ import annotations

import logging
import subprocess
import sys
import tempfile
import types
import warnings
from pathlib import Path
from unittest import mock

import numpy as np

import flexivrdk

ROOT = Path(__file__).resolve().parents[1] / "starter_kit"
sys.path.insert(0, str(ROOT))

import run_assembly  # noqa: E402
from assembly import stages  # noqa: E402
from assembly.session import Session, Snap, StageError  # noqa: E402

Status = flexivrdk.OperationalStatus
Mode = flexivrdk.Mode


class StrictLogHandler(logging.Handler):
    """Formats every record on the spot, so a bad '%s' argument list fails the test."""

    def __init__(self) -> None:
        super().__init__(level=logging.INFO)
        self.lines: list[str] = []

    def emit(self, record: logging.LogRecord) -> None:
        self.lines.append("%s: %s" % (record.levelname, record.getMessage()))


class FakeRobot:
    """Minimal scripted robot for testing abort, status summary, and shutdown guards."""

    def __init__(
        self,
        *,
        is_connected: bool = True,
        is_fault: bool = False,
        status=Status.READY,
        mode=Mode.IDLE,
        raise_on_status: bool = False,
    ) -> None:
        self._connected = is_connected
        self._fault = is_fault
        self._status = status
        self._mode = mode
        self._raise_on_status = raise_on_status
        self.calls: list[tuple] = []

    def connected(self) -> bool:
        return self._connected

    def fault(self) -> bool:
        return self._fault

    def mode(self):
        return self._mode

    def operational_status(self):
        if self._raise_on_status:
            raise RuntimeError("status RPC failed")
        return self._status

    def SwitchMode(self, mode) -> None:
        self.calls.append(("SwitchMode", mode))
        self._mode = mode


def test_cli_attempts_validation(problems: list[str]) -> None:
    script = ROOT / "run_assembly.py"
    log_dir = ROOT / "logs"
    before_logs = set(log_dir.glob("assembly_*.log")) if log_dir.exists() else set()

    for bad in ("0", "-3"):
        proc = subprocess.run(
            [sys.executable, str(script), "Rizon4-offline", "--attempts", bad],
            cwd=str(ROOT),
            capture_output=True,
            text=True,
            timeout=15,
        )
        print("cli-attempts (%2s) : rc=%d, stderr=%r" % (bad, proc.returncode, proc.stderr.strip().splitlines()[-1] if proc.stderr.strip() else ""))
        if proc.returncode == 0:
            problems.append("cli-attempts: --attempts %s must exit non-zero" % bad)
        if "--attempts" not in proc.stderr:
            problems.append("cli-attempts: --attempts %s stderr must mention --attempts, got %r" % (bad, proc.stderr))

    after_logs = set(log_dir.glob("assembly_*.log")) if log_dir.exists() else set()
    if after_logs != before_logs:
        problems.append("cli-attempts: bad CLI args must fail before creating log files")


def test_abort_when_robot_none(problems: list[str]) -> None:
    session = Session("Rizon4-offline")
    closed = []
    session.sim = types.SimpleNamespace(close=lambda: closed.append("closed"))

    can = session.can_retreat()
    summary = session.safe_status_summary()
    shutdown_err = None
    try:
        session.shutdown()
    except Exception as exc:
        shutdown_err = exc

    print(
        "abort-robot-none  : can_retreat=%s, summary=%r, shutdown_err=%s, sim_closed=%s"
        % (can, summary, shutdown_err, closed)
    )
    if can is not False:
        problems.append("abort-robot-none: can_retreat() must be False when robot is None")
    if not isinstance(summary, str) or "None" not in summary:
        problems.append("abort-robot-none: safe_status_summary() must return readable text mentioning None")
    if shutdown_err is not None:
        problems.append("abort-robot-none: shutdown() must not raise when robot is None, got %r" % shutdown_err)
    if closed != ["closed"]:
        problems.append("abort-robot-none: shutdown() should close sim if present")


def test_abort_when_disconnected_or_faulted(problems: list[str]) -> None:
    cases = (
        ("disconnected", FakeRobot(is_connected=False, is_fault=False, status=Status.READY), False),
        ("faulted", FakeRobot(is_connected=True, is_fault=True, status=Status.MINOR_FAULT), False),
        ("not-ready", FakeRobot(is_connected=True, is_fault=False, status=Status.NOT_ENABLED), False),
        ("rpc-error", FakeRobot(is_connected=True, is_fault=False, raise_on_status=True), False),
        ("ready", FakeRobot(is_connected=True, is_fault=False, status=Status.READY, mode=Mode.NRT_CARTESIAN_MOTION_FORCE), True),
    )
    for label, robot, expected in cases:
        session = Session("Rizon4-offline")
        session.robot = robot
        got = session.can_retreat()
        summary = session.safe_status_summary()
        print("abort-state %-12s: can_retreat=%s (expected %s), summary=%s" % (label, got, expected, summary))
        if got is not expected:
            problems.append("abort-state %s: expected can_retreat()=%s, got %s" % (label, expected, got))
        if not summary or "connected=" not in summary:
            problems.append("abort-state %s: safe_status_summary() missing expected fields: %r" % (label, summary))


def test_measure_baseline_empty_raises_stage_error(problems: list[str]) -> None:
    # 1. Empty sim_loop -> StageError, no RuntimeWarning, self.base stays finite (all zeros)
    session = Session("Rizon4-offline")
    with mock.patch.object(session, "wait_sim", return_value=None), mock.patch.object(
        session, "sim_loop", return_value=iter(())
    ):
        with warnings.catch_warnings(record=True) as caught:
            warnings.simplefilter("always")
            outcome = "no exception"
            try:
                session.measure_baseline()
            except StageError as exc:
                outcome = "StageError: %s" % exc
    runtime_warnings = [w for w in caught if issubclass(w.category, RuntimeWarning)]
    print(
        "baseline-empty    : %s, warnings=%d, base_finite=%s"
        % (outcome, len(runtime_warnings), bool(np.all(np.isfinite(session.base))))
    )
    if "0 samples" not in outcome:
        problems.append("baseline-empty: 0 samples must raise StageError mentioning '0 samples', got %r" % outcome)
    if runtime_warnings:
        problems.append("baseline-empty: must not emit RuntimeWarning, got %s" % runtime_warnings)
    if not np.all(np.isfinite(session.base)):
        problems.append("baseline-empty: self.base must not become NaN on empty sample list")

    # 2. Normal 5-sample baseline -> accurate mean stored in self.base
    session_ok = Session("Rizon4-offline")
    wrenches = [
        np.array([0.1, -0.2, 1.0, 0.01, -0.02, 0.03]),
        np.array([0.3, -0.4, 1.2, 0.03, -0.04, 0.05]),
        np.array([0.5, -0.6, 1.4, 0.05, -0.06, 0.07]),
        np.array([0.7, -0.8, 1.6, 0.07, -0.08, 0.09]),
        np.array([0.9, -1.0, 1.8, 0.09, -0.10, 0.11]),
    ]
    snaps = [
        (Snap(np.zeros(3), np.array([1.0, 0.0, 0.0, 0.0]), np.eye(3), np.zeros(6), w, 0.02 * i), 0.02 * i)
        for i, w in enumerate(wrenches)
    ]
    with mock.patch.object(session_ok, "wait_sim", return_value=None), mock.patch.object(
        session_ok, "sim_loop", return_value=iter(snaps)
    ):
        base = session_ok.measure_baseline()
    expected = np.mean(wrenches, axis=0)
    print("baseline-5-sample : base=%s" % np.round(base, 4).tolist())
    if not np.allclose(base, expected) or not np.allclose(session_ok.base, expected):
        problems.append("baseline-5-sample: expected %s, got %s" % (expected, base))


def test_run_happy_path_and_abort_skips_retreat(problems: list[str], log_lines: list[str]) -> None:
    # 1. Happy path of run_assembly.run()
    session = Session("Rizon4-offline")
    order: list[str] = []

    def stub(name: str, out: dict):
        def _stage(s, *args):
            order.append(name)
            return dict(out)

        return _stage

    with mock.patch.multiple(
        stages,
        prepare=stub("prepare", {"pregrasp_z": 0.12}),
        grasp=stub("grasp", {"grasp_error_mm": [0.0, 0.0, 0.0]}),
        carry=stub("carry", {"hover_z": 0.145, "fz_loaded": 0.06, "fz_loaded_std": 0.002}),
        locate_nut=stub("locate", {"center": [0.45, -0.30]}),
        insert=stub("insert", {"depth_mm": 10.0}),
        release=stub("release", {"weight_ok": True}),
    ):
        res = run_assembly.run(session, "release", attempts=1)
    print("run-happy         : order=%s, keys=%s" % (order, sorted(res)))
    if order != ["prepare", "grasp", "carry", "locate", "insert", "release"]:
        problems.append("run-happy: unexpected stage order %s" % order)
    if res["release"].get("weight_ok") is not True:
        problems.append("run-happy: release verdict missing")

    # 2. Top-level main() abort when connect() fails (robot is None) -> no retreat, no NoneType crash
    with tempfile.TemporaryDirectory() as tmp:
        fake_log = Path(tmp) / "assembly_test.log"
        retreat_calls = []

        class ConnectFailSession(Session):
            def connect(self) -> None:
                raise RuntimeError("RDK connect failed")

            def retreat_up(self, dz: float = 0.03) -> None:
                retreat_calls.append(dz)

        start_idx = len(log_lines)
        raised = None
        with mock.patch.object(sys, "argv", ["run_assembly.py", "Rizon4-offline"]), mock.patch.object(
            run_assembly, "setup_logging", return_value=fake_log
        ), mock.patch.object(run_assembly, "Session", ConnectFailSession):
            try:
                run_assembly.main()
            except Exception as exc:
                raised = exc
        new_lines = log_lines[start_idx:]
        print(
            "main-connect-fail : raised=%r, retreat_calls=%d"
            % (str(raised), len(retreat_calls))
        )
        if not isinstance(raised, RuntimeError) or "RDK connect failed" not in str(raised):
            problems.append("main-connect-fail: root RuntimeError must propagate, got %r" % raised)
        if retreat_calls:
            problems.append("main-connect-fail: retreat_up must not be called when robot is None")
        if any("NoneType" in line for line in new_lines):
            problems.append("main-connect-fail: must not log cascading NoneType errors: %s" % new_lines)
        if not any("skipping retreat_up" in line and "not connected" in line for line in new_lines):
            problems.append("main-connect-fail: expected warning about skipping retreat_up when not connected")

    # 3. Top-level main() abort when robot disconnected mid-run -> skips retreat_up cleanly
    with tempfile.TemporaryDirectory() as tmp:
        fake_log = Path(tmp) / "assembly_test.log"
        retreat_calls = []

        class DisconnectedAbortSession(Session):
            def connect(self) -> None:
                self.robot = FakeRobot(is_connected=False, is_fault=False, status=Status.UNKNOWN)

            def retreat_up(self, dz: float = 0.03) -> None:
                retreat_calls.append(dz)

        start_idx = len(log_lines)
        raised = None
        with mock.patch.object(sys, "argv", ["run_assembly.py", "Rizon4-offline"]), mock.patch.object(
            run_assembly, "setup_logging", return_value=fake_log
        ), mock.patch.object(run_assembly, "Session", DisconnectedAbortSession), mock.patch.object(
            run_assembly, "run", side_effect=StageError("connection interrupted during force control")
        ):
            try:
                run_assembly.main()
            except Exception as exc:
                raised = exc
        new_lines = log_lines[start_idx:]
        print(
            "main-disconn-abort: raised=%r, retreat_calls=%d"
            % (str(raised), len(retreat_calls))
        )
        if not isinstance(raised, StageError) or "connection interrupted" not in str(raised):
            problems.append("main-disconn-abort: root StageError must propagate, got %r" % raised)
        if retreat_calls:
            problems.append("main-disconn-abort: retreat_up must be skipped when robot is disconnected")
        if not any("skipping retreat_up: robot state unsafe/disconnected" in line for line in new_lines):
            problems.append("main-disconn-abort: expected warning about unsafe/disconnected state")

    # 4. Top-level main() abort when robot is connected & READY -> retreat_up IS called
    with tempfile.TemporaryDirectory() as tmp:
        fake_log = Path(tmp) / "assembly_test.log"
        retreat_calls = []
        created: list[Session] = []

        class ReadyAbortSession(Session):
            def connect(self) -> None:
                self.robot = FakeRobot(is_connected=True, is_fault=False, status=Status.READY)
                created.append(self)

            def retreat_up(self, dz: float = 0.03) -> None:
                retreat_calls.append(dz)

        raised = None
        with mock.patch.object(sys, "argv", ["run_assembly.py", "Rizon4-offline"]), mock.patch.object(
            run_assembly, "setup_logging", return_value=fake_log
        ), mock.patch.object(run_assembly, "Session", ReadyAbortSession), mock.patch.object(
            run_assembly, "run", side_effect=StageError("stage timed out")
        ):
            try:
                run_assembly.main()
            except Exception as exc:
                raised = exc
        switched_idle = ("SwitchMode", Mode.IDLE) in (created[0].robot.calls if created else [])
        print(
            "main-ready-abort  : raised=%r, retreat_calls=%d, shutdown_idle=%s"
            % (str(raised), len(retreat_calls), switched_idle)
        )
        if not isinstance(raised, StageError):
            problems.append("main-ready-abort: root StageError must propagate, got %r" % raised)
        if len(retreat_calls) != 1:
            problems.append("main-ready-abort: retreat_up must be called once when robot is READY")
        if not switched_idle:
            problems.append("main-ready-abort: shutdown() must switch connected robot to IDLE")


def main() -> int:
    handler = StrictLogHandler()
    logger = logging.getLogger("assembly")
    logger.setLevel(logging.INFO)
    logger.addHandler(handler)
    problems: list[str] = []

    test_cli_attempts_validation(problems)
    test_abort_when_robot_none(problems)
    test_abort_when_disconnected_or_faulted(problems)
    test_measure_baseline_empty_raises_stage_error(problems)
    test_run_happy_path_and_abort_skips_retreat(problems, handler.lines)

    if problems:
        raise SystemExit("FAIL: " + "; ".join(problems))
    print("PASS")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
