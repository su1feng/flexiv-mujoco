#!/usr/bin/env python3
"""Offline check of the fault routing in ``session.recover_fault()`` (pure mock robot).

A scripted fake robot answers ``operational_status()`` with a preset sequence, one value
per call, the last one repeating. Each case asserts which RDK calls the routing made and
whether it ended in READY or in a StageError.

Cases:

* routing-table                  : classify() for all 11 statuses that are not READY
* MINOR_FAULT -> READY           : ClearFault called once, no exception
* CRITICAL_FAULT persists        : ClearFault exactly once, then StageError
* connect critical x5             : connect() retries ClearFault with a gap and survives
* connect clear keeps fault       : connect() stops after its configured attempt limit
* IN_RECOVERY_STATE              : no ClearFault, StageError at once, log says "recovery state"
* ESTOP_NOT_RELEASED timeout     : no ClearFault, StageError once ESTOP_WAIT_S has passed
* ESTOP_NOT_RELEASED -> released : waits for the e-stop, then recovers with one Enable
* IN_REDUCED_STATE               : SetVelocityScale applied, no exception
* UNKNOWN                        : StageError, nothing cleared
* 3 x MINOR_FAULT in a row        : the third recovery is FATAL (CLEAR_FAULT_MAX_REPEAT = 2)

Extra cases:

* reduced-deferred : SetVelocityScale waits for a plan/primitive mode, then move_l() applies it
* enable-timeout   : brakes never release -> StageError once ENABLE_WAIT_S has passed
* count-reset      : a completed move_l() zeroes the repeat counter
* event-fields     : event formatting survives fields the Python binding cannot convert

Usage::

  cd starter_kit && python3 ../scripts/test_fault_classification.py
"""

from __future__ import annotations

import logging
import sys
import time
from pathlib import Path
from unittest import mock

import flexivrdk

ROOT = Path(__file__).resolve().parents[1] / "starter_kit"
sys.path.insert(0, str(ROOT))

from assembly import config as C  # noqa: E402
from assembly import faults  # noqa: E402
from assembly.session import Session, StageError  # noqa: E402

Status = flexivrdk.OperationalStatus
Level = flexivrdk.RobotEvent_Level
FAULTS = (Status.MINOR_FAULT, Status.CRITICAL_FAULT)


class StrictLogHandler(logging.Handler):
    """Formats every record on the spot, so a bad "%s" argument list fails the test."""

    def __init__(self) -> None:
        super().__init__(level=logging.INFO)
        self.lines: list[str] = []

    def emit(self, record: logging.LogRecord) -> None:
        self.lines.append("%s: %s" % (record.levelname, record.getMessage()))


class FakeEvent:
    def __init__(self, event_id, level, description, recommended_actions=()) -> None:
        self.id = event_id
        self.level = level
        self.description = description
        self.recommended_actions = list(recommended_actions)


class BrokenEvent:
    """Like the real pybind11 RobotEvent: some fields raise when they are read."""

    id = 7
    level = Level.CRITICAL
    description = "encoder cross-check failed"

    @property
    def recommended_actions(self):
        raise RuntimeError("Unable to convert function return value to a Python type!")

    @property
    def timestamp(self):
        raise RuntimeError("Unable to convert function return value to a Python type!")


class FakeRobot:
    """Answers operational_status() with ``script``.

    ``estop_false_calls`` is how often estop_released() still says "pressed" before it
    says "released"; None means the e-stop is never released.
    """

    def __init__(self, script, estop_false_calls=0, mode=flexivrdk.Mode.IDLE, events=()) -> None:
        self.script = list(script)
        self.status = Status.READY
        self.estop_false_calls = estop_false_calls
        self.current_mode = mode
        self.events = list(events)
        self.calls = []

    def operational_status(self):
        self.calls.append(("operational_status",))
        self.status = self.script.pop(0) if len(self.script) > 1 else self.script[0]
        return self.status

    def estop_released(self) -> bool:
        self.calls.append(("estop_released",))
        if self.estop_false_calls is None:
            return False
        if self.estop_false_calls > 0:
            self.estop_false_calls -= 1
            return False
        return True

    def event_log(self) -> list:
        return self.events

    def ClearFault(self, timeout_sec: int = 30) -> bool:
        self.calls.append(("ClearFault", timeout_sec))
        return True

    def Enable(self) -> None:
        self.calls.append(("Enable",))

    def SetVelocityScale(self, velocity_scale: int) -> None:
        self.calls.append(("SetVelocityScale", velocity_scale))

    def mode(self):
        return self.current_mode

    def SwitchMode(self, mode) -> None:
        self.calls.append(("SwitchMode", mode))
        self.current_mode = mode

    def connected(self) -> bool:
        return True

    def fault(self) -> bool:
        return self.status in FAULTS

    def ExecutePrimitive(self, *args) -> None:
        self.calls.append(("ExecutePrimitive",))

    def primitive_states(self) -> dict:
        return {"reachedTarget": True}


def session_on(script, **kwargs) -> Session:
    """A real Session on a scripted robot. connect() is never called, so no flexivrdk.Robot."""
    session = Session("Rizon4-offline")
    session.robot = FakeRobot(script, **kwargs)
    return session


def called(session: Session, *names: str) -> list:
    return [call for call in session.robot.calls if call[0] in names]


def recover(script, log_lines: list, *, connecting: bool = False, **kwargs) -> tuple:
    """Run recover_fault() on a fresh session. Returns (outcome, session, log lines, wall seconds)."""
    session = session_on(script, **kwargs)
    first = len(log_lines)
    started = time.monotonic()
    try:
        session.recover_fault(connecting=connecting)
        outcome = "RECOVERED"
    except StageError as exc:
        outcome = "StageError: %s" % exc
    return outcome, session, log_lines[first:], time.monotonic() - started


def main() -> None:
    log_handler = StrictLogHandler()
    logging.getLogger("assembly").addHandler(log_handler)
    lines = log_handler.lines
    problems = []

    expected = {
        Status.MINOR_FAULT: "RECOVERABLE",
        Status.CRITICAL_FAULT: "RECOVERABLE",
        Status.NOT_ENABLED: "RECOVERABLE",
        Status.RELEASING_BRAKE: "RECOVERABLE",
        Status.IN_AUTO_MODE: "RECOVERABLE",
        Status.IN_REDUCED_STATE: "RECOVERABLE",
        Status.ESTOP_NOT_RELEASED: "RECOVERABLE",
        Status.IN_RECOVERY_STATE: "FATAL",
        Status.IN_MANUAL_MODE: "FATAL",
        Status.BOOTING: "FATAL",
        Status.UNKNOWN: "FATAL",
    }
    table = {}
    for status in Status.__members__.values():
        if status != Status.READY:
            table[status.name] = faults.classify(status, [])[0].name
    print("routing-table   : %s" % ", ".join("%s=%s" % (name, cls) for name, cls in table.items()))
    if table != {status.name: name for status, name in expected.items()}:
        problems.append("routing-table: classify() disagrees with the routing table")
    if sorted(member.name for member in faults.FaultClass) != ["FATAL", "RECOVERABLE"]:
        problems.append("routing-table: FaultClass must have exactly RECOVERABLE and FATAL")

    outcome, session, _, _ = recover([Status.MINOR_FAULT, Status.READY], lines)
    clears = called(session, "ClearFault")
    print("minor->ready    : %s, ClearFault x%d %s" % (outcome, len(clears), clears))
    if outcome != "RECOVERED" or clears != [("ClearFault", C.CLEAR_FAULT_TIMEOUT_MINOR_S)]:
        problems.append("minor->ready: one ClearFault with the minor timeout must be the whole recovery")

    outcome, session, _, _ = recover([Status.CRITICAL_FAULT, Status.CRITICAL_FAULT], lines)
    clears = called(session, "ClearFault")
    print("critical-stays  : %s, ClearFault x%d" % (outcome, len(clears)))
    if "unrecoverable robot state: CRITICAL_FAULT" not in outcome:
        problems.append("critical-stays: a critical fault that survives ClearFault must be FATAL")
    if clears != [("ClearFault", C.CLEAR_FAULT_TIMEOUT_CRITICAL_S)]:
        problems.append("critical-stays: ClearFault must run exactly once, with the critical timeout")

    with mock.patch.object(time, "sleep") as sleep:
        outcome, session, _, _ = recover(
            [
                Status.CRITICAL_FAULT,
                Status.CRITICAL_FAULT,
                Status.CRITICAL_FAULT,
                Status.CRITICAL_FAULT,
                Status.CRITICAL_FAULT,
                Status.READY,
            ],
            lines,
            connecting=True,
        )
    clears = called(session, "ClearFault")
    print(
        "connect-clear  : %s, ClearFault x%d %s, gaps=%d"
        % (outcome, len(clears), clears[0] if clears else None, sleep.call_count)
    )
    if outcome != "RECOVERED":
        problems.append("connect-clear: five critical faults followed by READY must recover")
    if clears != [("ClearFault", C.CLEAR_FAULT_CONNECT_TIMEOUT_S)] * C.CLEAR_FAULT_CONNECT_ATTEMPTS:
        problems.append("connect-clear: connect() must use its own timeout and attempt count")
    expected_gaps = [mock.call(C.CLEAR_FAULT_CONNECT_RETRY_GAP_S)] * (
        C.CLEAR_FAULT_CONNECT_ATTEMPTS - 1
    )
    if sleep.call_args_list != expected_gaps:
        problems.append("connect-clear: connect() must wait between failed ClearFault calls")

    with mock.patch.object(time, "sleep"):
        outcome, session, _, _ = recover([Status.CRITICAL_FAULT] * 10, lines, connecting=True)
    print("connect-giveup : %s, ClearFault x%d" % (outcome, len(called(session, "ClearFault"))))
    if "connect ClearFault attempts" not in outcome:
        problems.append("connect-giveup: connect() must give up after its attempt budget")
    if len(called(session, "ClearFault")) != C.CLEAR_FAULT_CONNECT_ATTEMPTS:
        problems.append("connect-giveup: connect() must not clear past its attempt budget")

    events = [FakeEvent(3, Level.CRITICAL, "joint out of range", ["run automatic recovery", "reboot the robot"])]
    outcome, session, new_lines, _ = recover([Status.IN_RECOVERY_STATE], lines, events=events)
    print("recovery-state  : %s, ClearFault x%d" % (outcome, len(called(session, "ClearFault"))))
    if called(session, "ClearFault"):
        problems.append("recovery-state: a recovery state must not be met with ClearFault")
    if "unrecoverable robot state: IN_RECOVERY_STATE" not in outcome:
        problems.append("recovery-state: the recovery state must end in StageError at once")
    if not any("recovery state" in line for line in new_lines):
        problems.append("recovery-state: the log must say why: the recovery state needs RunAutoRecovery()")
    if not any("#3 [CRITICAL] joint out of range" in line and "reboot the robot" in line for line in new_lines):
        problems.append("recovery-state: the FATAL branch must log the robot events with their recommended actions")

    original = (C.ESTOP_WAIT_S, C.ENABLE_WAIT_S)
    C.ESTOP_WAIT_S, C.ENABLE_WAIT_S = 0.3, 0.3
    try:
        outcome, session, _, seconds = recover([Status.ESTOP_NOT_RELEASED], lines, estop_false_calls=None)
        print("estop-timeout   : %s after %.1f s, ClearFault x%d" % (outcome, seconds, len(called(session, "ClearFault"))))
        if "ESTOP_NOT_RELEASED" not in outcome or called(session, "ClearFault", "Enable"):
            problems.append("estop-timeout: an e-stop that stays pressed must end in StageError without ClearFault")
        if seconds > C.ESTOP_WAIT_S + 1.0:
            problems.append("estop-timeout: the e-stop wait must give up after ESTOP_WAIT_S, not run on")

        outcome, session, _, _ = recover(
            [Status.ESTOP_NOT_RELEASED] * 3 + [Status.NOT_ENABLED, Status.RELEASING_BRAKE, Status.READY],
            lines,
            estop_false_calls=2,
        )
        enables = called(session, "Enable")
        polls = called(session, "estop_released")
        print(
            "estop-released  : %s, e-stop polled x%d, ClearFault x%d, Enable x%d"
            % (outcome, len(polls), len(called(session, "ClearFault")), len(enables))
        )
        if outcome != "RECOVERED" or called(session, "ClearFault") or len(enables) != 1:
            problems.append("estop-released: a released e-stop must recover with a single Enable and no ClearFault")
        if len(polls) != 3 or session.robot.calls.index(("Enable",)) < session.robot.calls.index(("estop_released",)):
            problems.append("estop-released: the e-stop must be polled until it is released, before Enable")

        outcome, session, _, seconds = recover([Status.RELEASING_BRAKE], lines)
        enables = called(session, "Enable")
        print("enable-timeout  : %s after %.1f s, Enable x%d" % (outcome, seconds, len(enables)))
        if "RELEASING_BRAKE" not in outcome or len(enables) != 1:
            problems.append("enable-timeout: brakes that never release must end in StageError after one Enable")
        if seconds > C.ENABLE_WAIT_S + 1.0:
            problems.append("enable-timeout: the wait for the brakes must give up after ENABLE_WAIT_S, not run on")
    finally:
        C.ESTOP_WAIT_S, C.ENABLE_WAIT_S = original

    percent = faults.velocity_percent()
    outcome, session, _, _ = recover(
        [Status.IN_REDUCED_STATE], lines, mode=flexivrdk.Mode.NRT_PRIMITIVE_EXECUTION
    )
    scales = called(session, "SetVelocityScale")
    print("reduced         : %s, SetVelocityScale %s" % (outcome, scales))
    if outcome != "RECOVERED" or scales != [("SetVelocityScale", percent)]:
        problems.append("reduced: a reduced state must set REDUCED_VELOCITY_SCALE and continue")
    if percent != 30:
        problems.append(
            "reduced: REDUCED_VELOCITY_SCALE = %s must reach the robot as 30 percent" % C.REDUCED_VELOCITY_SCALE
        )

    session = session_on([Status.IN_REDUCED_STATE], mode=flexivrdk.Mode.IDLE)
    session.recover_fault()
    deferred = not called(session, "SetVelocityScale")
    session.move_l([0.45, -0.30, 0.20], C.R_CARRY)
    scaled = session.robot.calls.index(("SetVelocityScale", percent))
    switched = session.robot.calls.index(("SwitchMode", flexivrdk.Mode.NRT_PRIMITIVE_EXECUTION))
    print(
        "reduced-deferred: SetVelocityScale x%d, %s during recovery, applied %s the mode switch"
        % (
            len(called(session, "SetVelocityScale")),
            "not called" if deferred else "called",
            "after" if scaled > switched else "before",
        )
    )
    if not deferred or len(called(session, "SetVelocityScale")) != 1 or scaled < switched:
        problems.append(
            "reduced-deferred: SetVelocityScale must wait for a plan/primitive mode and be applied by move_l()"
        )

    outcome, session, _, _ = recover([Status.UNKNOWN], lines)
    print(
        "unknown         : %s, ClearFault x%d, Enable x%d"
        % (outcome, len(called(session, "ClearFault")), len(called(session, "Enable")))
    )
    if "unrecoverable robot state: UNKNOWN" not in outcome or called(session, "ClearFault", "Enable"):
        problems.append("unknown: an unknown state must be refused without calling anything")

    back_and_forth = [Status.MINOR_FAULT, Status.READY] * 3
    session = session_on(back_and_forth)
    outcomes = []
    for _ in range(3):
        try:
            session.recover_fault()
            outcomes.append("RECOVERED")
        except StageError as exc:
            outcomes.append("StageError: %s" % exc)
    print("minor-x3        : %s, ClearFault x%d" % (outcomes, len(called(session, "ClearFault"))))
    if outcomes[:2] != ["RECOVERED", "RECOVERED"] or "fault recurring" not in outcomes[2]:
        problems.append(
            "minor-x3: the third MINOR_FAULT in a row must be FATAL (CLEAR_FAULT_MAX_REPEAT = %d)"
            % C.CLEAR_FAULT_MAX_REPEAT
        )
    if len(called(session, "ClearFault")) != C.CLEAR_FAULT_MAX_REPEAT:
        problems.append("minor-x3: the refused recovery must not call ClearFault")

    session = session_on(back_and_forth, mode=flexivrdk.Mode.NRT_PRIMITIVE_EXECUTION)
    session.recover_fault()
    session.recover_fault()
    session.move_l([0.45, -0.30, 0.20], C.R_CARRY)
    outcome = "RECOVERED"
    try:
        session.recover_fault()
    except StageError as exc:
        outcome = "StageError: %s" % exc
    print("count-reset     : %s for a third MINOR_FAULT after a completed move_l()" % outcome)
    if outcome != "RECOVERED":
        problems.append("count-reset: a completed move_l() must zero the repeat counter")

    shown = [
        faults.describe_event(BrokenEvent()),
        faults.describe_event(FakeEvent(12, Level.ERROR, "Joint 2 torque limit exceeded", ["clear the fault"])),
        faults.classify(Status.MINOR_FAULT, [FakeEvent(12, Level.ERROR, "Joint 2 torque limit exceeded")])[1],
    ]
    print("event-fields    : %s" % shown)
    if shown[0] != "#7 [CRITICAL] encoder cross-check failed":
        problems.append("event-fields: an event with unconvertible fields must still be described")
    if shown[1] != "#12 [ERROR] Joint 2 torque limit exceeded | recommended: ['clear the fault']":
        problems.append("event-fields: id, level, description and recommended actions must be logged")
    if not shown[2].endswith("last error event: Joint 2 torque limit exceeded"):
        problems.append("event-fields: the reason must quote the newest error event")

    if problems:
        raise SystemExit("FAIL: " + "; ".join(problems))
    print("PASS")


if __name__ == "__main__":
    main()
