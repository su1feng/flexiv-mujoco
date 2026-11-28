from __future__ import annotations

from enum import Enum, auto

import flexivrdk

from . import config as C

Status = flexivrdk.OperationalStatus
FAULT_STATUSES = frozenset({Status.MINOR_FAULT, Status.CRITICAL_FAULT})
ENABLE_STATUSES = frozenset({Status.NOT_ENABLED, Status.RELEASING_BRAKE, Status.IN_AUTO_MODE})
ERROR_LEVELS = (flexivrdk.RobotEvent_Level.ERROR, flexivrdk.RobotEvent_Level.CRITICAL)


class FaultClass(Enum):
    RECOVERABLE = auto()  # the task may continue after an automatic clear or enable
    FATAL = auto()  # stop, record the evidence, hand over to a human


def velocity_percent() -> int:
    """REDUCED_VELOCITY_SCALE as SetVelocityScale() wants it: whole percent."""
    return int(round(C.REDUCED_VELOCITY_SCALE * 100))


def _field(event, name: str):
    """getattr() that tolerates fields the Python binding cannot convert (e.g. timestamps)."""
    try:
        return getattr(event, name)
    except Exception:
        return ""


def describe_event(event) -> str:
    """One line per robot event: id, level, description and, when present, recommended actions."""
    level = _field(event, "level")
    text = "#%s [%s] %s" % (_field(event, "id"), getattr(level, "name", level), _field(event, "description"))
    actions = _field(event, "recommended_actions")
    if actions:
        text += " | recommended: %s" % actions
    return text


def _last_error(events) -> str:
    for event in reversed(list(events or [])):
        if _field(event, "level") in ERROR_LEVELS:
            return "%s" % _field(event, "description")
    return ""


def classify(status, events, *, connecting: bool = False) -> tuple[FaultClass, str]:
    """Return (class, one-line handling reason) for a status that is not READY.

    The reason goes straight into the logs: it says what recover_fault() is about to do
    and why, so the routing table below is the single place that decision is made.
    """
    if status in FAULT_STATUSES:
        fault_class = FaultClass.RECOVERABLE
        kind = "minor" if status == Status.MINOR_FAULT else "critical"
        timeout = C.CLEAR_FAULT_TIMEOUT_MINOR_S if kind == "minor" else C.CLEAR_FAULT_TIMEOUT_CRITICAL_S
        if connecting:
            reason = (
                "%s fault: connect() allows up to %d ClearFault attempts, %d s timeout, "
                "%.0f s between attempts"
                % (
                    kind,
                    C.CLEAR_FAULT_CONNECT_ATTEMPTS,
                    C.CLEAR_FAULT_CONNECT_TIMEOUT_S,
                    C.CLEAR_FAULT_CONNECT_RETRY_GAP_S,
                )
            )
        else:
            reason = "%s fault: one ClearFault attempt, %d s timeout" % (kind, timeout)
    elif status in ENABLE_STATUSES:
        fault_class = FaultClass.RECOVERABLE
        reason = "not enabled: send Enable and wait for the brakes to release"
    elif status == Status.ESTOP_NOT_RELEASED:
        fault_class = FaultClass.RECOVERABLE
        reason = "e-stop pressed: wait up to %.0f s for it to be released" % C.ESTOP_WAIT_S
    elif status == Status.IN_REDUCED_STATE:
        fault_class = FaultClass.RECOVERABLE
        reason = "reduced state: continue at %d%% velocity scale" % velocity_percent()
    elif status == Status.IN_RECOVERY_STATE:
        fault_class = FaultClass.FATAL
        reason = "recovery state needs RunAutoRecovery() and a reboot afterwards, so the task cannot continue"
    else:
        fault_class = FaultClass.FATAL
        reason = "%s is not a state the task may resume from" % getattr(status, "name", status)
    last_error = _last_error(events)
    if last_error:
        reason = "%s; last error event: %s" % (reason, last_error)
    return fault_class, reason
