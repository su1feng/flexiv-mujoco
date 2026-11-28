#!/usr/bin/env python3
"""Offline check of the ``_seat`` acceptance logic (no simulator needed).

Scenarios, all against a fake session:

* clean        : bolt goes straight to z = 0.0995 m      -> SEATED, no wiggle
* recovery     : stalls on the top face, the ladder backs off and starts wiggling, and
                 the bolt drops to 0.0990 m two seconds into the wiggle
                 -> SEATED with wiggle=True; rejected by the old 1 mm tolerance
* jammed       : stuck on the top face forever            -> StageError "jammed"
* jammed-noisy : same, but the measured z wobbles by 0.05 mm, below the progress
                 threshold. Must still raise "jammed", not sit until the timeout.

Usage::

  python3 scripts/test_seat_logic.py
"""

from __future__ import annotations

import logging
import math
import sys
import types
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1] / "starter_kit"
sys.path.insert(0, str(ROOT))

from assembly import config as C  # noqa: E402
from assembly import stages  # noqa: E402
from assembly.session import StageError  # noqa: E402

Z_CONTACT = 0.1096
ID_QUAT = np.array([1.0, 0.0, 0.0, 0.0])


class StrictLogHandler(logging.Handler):
    """Formats every record on the spot, so a bad "%s" argument list fails the test."""

    def emit(self, record: logging.LogRecord) -> None:
        record.getMessage()


class Snap:
    def __init__(self, z: float, vz: float = 0.0) -> None:
        self.pos = np.array([0.45, -0.30, z])
        self.vel = np.array([0.0, 0.0, vz])
        self.wrench = np.zeros(6)
        self.quat = np.array([1.0, 0.0, 0.0, 0.0])


class FakeRobot:
    def __init__(self) -> None:
        self.force_axes = [False, False, True, False, False, False]

    def SetCartesianImpedance(self, gains) -> None:
        pass

    def SetForceControlAxis(self, axes, vel_limits=(1.0, 1.0, 1.0)) -> None:
        self.force_axes = [bool(a) for a in axes]

    def info(self) -> types.SimpleNamespace:
        return types.SimpleNamespace(K_x_nom=[10000.0] * 3 + [1500.0] * 3)


class FakeSession:
    """Feeds ``Z_CONTACT`` until the bolt drops, then ``z_after`` (None = never drops).

    The bolt drops ``drop_after_wiggle_s`` after the first yawed command, i.e. once the
    wiggle level is running (None = seated from the first sample). z ignores the
    commands: nothing the ladder does moves the bolt by itself.
    """

    def __init__(self, z_after: float | None, drop_after_wiggle_s: float | None = 2.0, noisy: bool = False) -> None:
        self.robot = FakeRobot()
        self.base = np.zeros(6)
        self.z_after = z_after
        self.drop_after_wiggle_s = drop_after_wiggle_s
        self.noisy = noisy
        self.steps = 0
        self.wiggle_at = None
        self.force_axes = [False, False, True, False, False, False]
        self.vel_limits = [0.1, 0.1, C.DESCENT_VEL]

    def sim_loop(self, seconds: float):
        # The budget is measured on the shared clock, as in Session.sim_loop(): time spent
        # in a nested recovery level counts against the budget of the loop around it.
        start = self.steps
        while (self.steps - start) * C.LOOP_DT < seconds:
            t = self.steps * C.LOOP_DT
            if self.z_after is None:
                z = Z_CONTACT
            elif self.drop_after_wiggle_s is None:
                z = self.z_after  # seated from the first sample
            elif self.wiggle_at is not None and t >= self.wiggle_at + self.drop_after_wiggle_s:
                z = self.z_after
            else:
                z = Z_CONTACT
            if self.noisy:
                z += 0.00005 * (1.0 if (self.steps // 5) % 2 == 0 else -1.0)
            vz = 0.001 * math.sin(2.0 * math.pi * t) if self.noisy else 0.0
            yield Snap(z, vz), t - start * C.LOOP_DT
            self.steps += 1

    def cycles(self, timeout: float):
        for snap, elapsed in self.sim_loop(timeout):
            self.check_sample(snap)
            yield snap, elapsed
        raise StageError("stage timed out after %.0f s sim time" % timeout)

    def check_sample(self, snap: Snap) -> None:
        pass

    def send(self, pos, quat, wrench=None, **limits) -> None:
        if self.wiggle_at is None and not np.allclose(quat, ID_QUAT):
            self.wiggle_at = self.steps * C.LOOP_DT

    def press_wrench(self, force_n: float) -> list[float]:
        return [0.0, 0.0, float(force_n), 0.0, 0.0, 0.0]


def run(z_after: float | None, drop_after_wiggle_s: float | None = 2.0, noisy: bool = False) -> str:
    try:
        result = stages._seat(FakeSession(z_after, drop_after_wiggle_s, noisy), Z_CONTACT, 0.0)
    except StageError as exc:
        return "REJECTED: %s" % exc
    return "SEATED wiggled=%s depth=%.2f mm actions=%s" % (
        result["wiggled"],
        result["depth_mm"],
        result["recovery_actions"],
    )


def main() -> None:
    logging.getLogger("assembly").addHandler(StrictLogHandler(level=logging.INFO))
    print("SEAT_Z_TOLERANCE = %.3f m" % C.SEAT_Z_TOLERANCE)

    results = {
        "clean": run(0.0995, drop_after_wiggle_s=None),
        "recovery": run(0.0990),
        "jammed": run(None),
        "jammed-noisy": run(None, noisy=True),
    }
    for name, out in results.items():
        print("%-13s: %s" % (name, out))

    original = C.SEAT_Z_TOLERANCE
    C.SEAT_Z_TOLERANCE = 0.001
    try:
        legacy = run(0.0990)
    finally:
        C.SEAT_Z_TOLERANCE = original
    print("legacy 1 mm  :", legacy)

    problems = []
    if not (results["clean"].startswith("SEATED") and "wiggled=False" in results["clean"]):
        problems.append("clean insert should seat without wiggling")
    if not (results["recovery"].startswith("SEATED") and "wiggled=True" in results["recovery"]):
        problems.append("recovered insert should be accepted with the wider tolerance")
    if "actions=['retreat', 'wiggle+progress']" not in results["recovery"]:
        problems.append("a level that freed the bolt must be reported with +progress")
    if "jammed" not in results["jammed"]:
        problems.append("a bolt stuck on the top face must still raise jammed")
    if "jammed" not in results["jammed-noisy"]:
        problems.append("a stuck bolt with dithering velocity must still raise jammed")
    if legacy.startswith("SEATED"):
        problems.append("the legacy 1 mm tolerance should reject z=0.0990")
    if problems:
        raise SystemExit("FAIL: " + "; ".join(problems))
    print("PASS")


if __name__ == "__main__":
    main()
