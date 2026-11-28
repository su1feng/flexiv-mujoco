#!/usr/bin/env python3
"""Offline check of the jam-recovery ladder in ``stages._seat`` (no simulator needed).

A one-dimensional bolt model stands in for the robot: while it is free, the bolt follows
the z command, and it never goes below a scripted floor. The floor is wherever the bolt
gets support: the nut top face, a ledge half way in, or the bottom of the hole.

Ladder cases:

* clean        : the bolt is seated from the start             -> SEATED, no recovery action
* half-in      : stuck 3 mm in, the ledge gives way after 2 s  -> SEATED, first action "retreat+progress"
* top-face     : the bolt never leaves the nut top face        -> StageError "jammed" after all 3 levels
* noisy-stall  : top-face with +/-0.05 mm measurement noise    -> still "jammed", in finite time
* budget       : top-face                                   -> sim time <= JAM_TOTAL + JAM_LEVEL timeout

Extra cases:

* stall-monitor  : StallMonitor on its own (progress, noise below the threshold, reset)
* wiggle-ok      : the bolt drops in while L2 wiggles          -> SEATED by "wiggle+progress"
* reenter-ok     : the bolt drops in when L3 comes down again  -> SEATED by "reenter"
* reenter-sign   : L3 yaws to psi + limit on the first jam, to psi - limit on the next
* axes-restored  : every run hands the stage its force-control axes back
* choreography   : L1 is JAM_L1_TRIES x (back off, press again), L3 is lift, turn, descend, restore
* press          : each level presses with its own configured force, the wiggle never harder
                  than the normal seat

Usage::

  cd starter_kit && python3 ../scripts/test_jam_recovery.py
"""

from __future__ import annotations

import ast
import logging
import math
import sys
import types
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1] / "starter_kit"
sys.path.insert(0, str(ROOT))

from assembly import config as C  # noqa: E402
from assembly import recovery  # noqa: E402
from assembly import stages  # noqa: E402
from assembly.geometry import mat_to_quat, quat_to_mat, rot_z, yaw_about_world_z  # noqa: E402
from assembly.session import StageError  # noqa: E402

Z_CONTACT = 0.1096
Z_SEATED = 0.0995
Z_LEDGE = Z_CONTACT - 0.003
NOISE_M = 0.00005
LOOP_DT = C.LOOP_DT
TIME_BUDGET_S = C.JAM_TOTAL_TIMEOUT_S + C.JAM_LEVEL_TIMEOUT_S
STAGE_AXES = [False, False, True, False, False, False]


class StrictLogHandler(logging.Handler):
    """Formats every record on the spot.

    A bad "%s" argument list in a log call then fails the test here, instead of being
    swallowed the way it is when no handler is attached.
    """

    def __init__(self) -> None:
        super().__init__(level=logging.INFO)
        self.lines: list[str] = []

    def emit(self, record: logging.LogRecord) -> None:
        self.lines.append(record.getMessage())


class Snap:
    def __init__(self, pos, quat) -> None:
        self.pos = np.array(pos, dtype=float)
        self.quat = np.array(quat, dtype=float)
        self.vel = np.zeros(6)
        self.wrench = np.zeros(6)


class FakeRobot:
    def __init__(self) -> None:
        self.force_axes = list(STAGE_AXES)
        self.axis_vel = [0.1, 0.1, C.DESCENT_VEL]
        self.axis_calls = []

    def info(self) -> types.SimpleNamespace:
        return types.SimpleNamespace(K_x_nom=[10000.0] * 3 + [1500.0] * 3)

    def SetCartesianImpedance(self, gains) -> None:
        pass

    def SetForceControlAxis(self, axes, vel_limits=(1.0, 1.0, 1.0)) -> None:
        self.force_axes = [bool(a) for a in axes]
        self.axis_vel = [float(v) for v in vel_limits]
        self.axis_calls.append((tuple(self.force_axes), tuple(self.axis_vel)))

    def fault(self) -> bool:
        return False


class Floor:
    """Lowest z the bolt can reach. A scenario changes it from on_command()."""

    def __init__(self, z: float) -> None:
        self.z = float(z)

    def height(self, clock: float) -> float:
        return self.z

    def on_command(self, cmd_z: float, cmd_yaw: float, z: float) -> None:
        pass


class Ledge(Floor):
    """Stuck at ``z_ledge`` until ``drop_at`` sim seconds, then free down to ``z_bottom``."""

    def __init__(self, z_ledge: float, z_bottom: float, drop_at: float) -> None:
        super().__init__(z_ledge)
        self.z_bottom = z_bottom
        self.drop_at = drop_at

    def height(self, clock: float) -> float:
        return self.z if clock < self.drop_at else self.z_bottom


class GivesWayOnWiggle(Floor):
    """The hole takes the bolt as soon as the yaw starts to move (L2)."""

    def on_command(self, cmd_z: float, cmd_yaw: float, z: float) -> None:
        if abs(cmd_yaw) > math.radians(0.5):
            self.z = Z_SEATED


class GivesWayOnRelift(Floor):
    """The hole takes the bolt once it has been lifted clear of the top face (L3)."""

    def on_command(self, cmd_z: float, cmd_yaw: float, z: float) -> None:
        if cmd_z - z > 0.5 * C.JAM_L3_LIFT_M:
            self.z = Z_SEATED


class FakeSession:
    """One-dimensional bolt model, moved only by the commands the stages send."""

    def __init__(self, z_start: float, floor: Floor, noise_m: float = 0.0) -> None:
        self.steps = 0
        self.z = float(z_start)
        self.floor = floor
        self.noise_m = noise_m
        self.yaw = 0.0
        self.peak_yaw = 0.0
        self.trough_yaw = 0.0
        self.cmd_z = self.z
        self.cmd_yaw = 0.0
        self.max_lin = 0.0
        self.max_ang = 0.0
        self.press_n = 0.0
        self.presses = set()
        self.base = np.zeros(6)
        self.robot = FakeRobot()
        self.force_axes = list(STAGE_AXES)
        self.vel_limits = [0.1, 0.1, C.DESCENT_VEL]

    @property
    def clock(self) -> float:
        return self.steps * LOOP_DT

    def send(self, pos, quat, wrench=None, max_lin: float = 0.05, max_ang: float = 0.5) -> None:
        self.cmd_z = float(pos[2])
        self.cmd_yaw = yaw_about_world_z(quat_to_mat(quat), C.R_CARRY)
        self.peak_yaw = max(self.peak_yaw, self.cmd_yaw)
        self.trough_yaw = min(self.trough_yaw, self.cmd_yaw)
        self.max_lin = float(max_lin)
        self.max_ang = float(max_ang)
        self.press_n = float(wrench[2] - self.base[2]) if wrench is not None else 0.0
        self.presses.add(self.press_n)
        self.floor.on_command(self.cmd_z, self.cmd_yaw, self.z)

    def press_wrench(self, force_n: float) -> list:
        return [0.0, 0.0, float(force_n), 0.0, 0.0, 0.0]

    def check_sample(self, snap: Snap) -> None:
        pass

    def _advance(self) -> None:
        if self.robot.force_axes[2]:
            # Force-controlled z: a downward press moves at the axis velocity limit.
            if self.press_n > 0.0:
                self.z = max(self.floor.height(self.clock), self.z - self.robot.axis_vel[2] * LOOP_DT)
        else:
            # Motion-controlled z: track the commanded height.
            step = self.max_lin * LOOP_DT
            self.z = max(
                self.floor.height(self.clock),
                self.z + float(np.clip(self.cmd_z - self.z, -step, step)),
            )
        turn = self.max_ang * LOOP_DT
        self.yaw += float(np.clip(self.cmd_yaw - self.yaw, -turn, turn))

    def _snap(self) -> Snap:
        wobble = 1.0 if (self.steps // 5) % 2 == 0 else -1.0
        pressing = self.press_n > 0.0 and self.z <= self.floor.height(self.clock) + 1e-9
        snap = Snap(
            [0.45, -0.30, self.z + self.noise_m * wobble],
            mat_to_quat(rot_z(self.yaw) @ C.R_CARRY),
        )
        snap.wrench[2] = self.press_n if pressing else 0.0
        return snap

    def sim_loop(self, seconds: float):
        """Like Session.sim_loop(): the budget is measured on the one sim clock, so the time
        a nested level loop consumes counts against the budget of the loop around it."""
        start = self.steps
        while (self.steps - start) * LOOP_DT < seconds:
            self._advance()
            yield self._snap(), (self.steps - start) * LOOP_DT
            self.steps += 1

    def cycles(self, timeout: float):
        for snap, elapsed in self.sim_loop(timeout):
            self.check_sample(snap)
            yield snap, elapsed
        raise StageError("stage timed out after %.0f s sim time" % timeout)


def run(z_start: float, floor: Floor, noise_m: float = 0.0):
    session = FakeSession(z_start, floor, noise_m)
    try:
        return stages._seat(session, Z_CONTACT, 0.0), None, session
    except StageError as exc:
        return None, exc, session


def actions_of(exc: StageError) -> list:
    """The jammed message lists the levels that ran; read them back."""
    return ast.literal_eval(str(exc).split(" after ", 1)[1])


def near(actual: float, expected: float) -> bool:
    return abs(actual - expected) < 1e-9


def main() -> None:
    log_handler = StrictLogHandler()
    logging.getLogger("assembly").addHandler(log_handler)
    problems = []
    print(
        "stall after %.1f s without %.1f mm of progress; level budget %.0f s, total budget %.0f s"
        % (C.JAM_WINDOW_S, C.JAM_PROGRESS_M * 1e3, C.JAM_LEVEL_TIMEOUT_S, C.JAM_TOTAL_TIMEOUT_S)
    )

    # StallMonitor on its own: (time, z, expected quiet_for)
    timeline = [
        (0.0, 0.10960, 0.0),  # first sample initializes
        (0.5, 0.10960, 0.5),
        (1.0, 0.10965, 1.0),  # 0.05 mm up is not progress
        (1.5, 0.10955, 1.5),  # 0.05 mm down is below JAM_PROGRESS_M: not progress either
        (2.0, 0.10900, 0.0),  # 0.6 mm down: progress
        (2.5, 0.10900, 0.5),
    ]
    monitor = recovery.StallMonitor()
    quiet = [monitor.update(t, z) for t, z, _ in timeline]
    monitor.reset(3.0)
    quiet += [monitor.update(3.5, 0.10900), monitor.update(4.0, 0.10900)]
    expected = [row[2] for row in timeline] + [0.0, 0.5]
    print("stall-monitor : quiet_for = %s" % ["%.1f" % v for v in quiet])
    if not all(near(a, b) for a, b in zip(quiet, expected)):
        problems.append("StallMonitor: quiet_for must follow %s" % expected)

    cases = {
        "clean": (Z_SEATED, Floor(Z_SEATED), 0.0),
        "half-in": (Z_LEDGE, Ledge(Z_LEDGE, Z_SEATED, drop_at=2.0), 0.0),
        "top-face": (Z_CONTACT, Floor(Z_CONTACT), 0.0),
        "noisy-stall": (Z_CONTACT, Floor(Z_CONTACT), NOISE_M),
        "budget": (Z_CONTACT, Floor(Z_CONTACT), 0.0),
        "wiggle-ok": (Z_CONTACT, GivesWayOnWiggle(Z_CONTACT), 0.0),
        "reenter-ok": (Z_CONTACT, GivesWayOnRelift(Z_CONTACT), 0.0),
    }
    outcomes = {name: run(*setup) for name, setup in cases.items()}
    for name, (result, exc, session) in outcomes.items():
        if result is None:
            print("%-13s: REJECTED: %s  [%.1f s sim]" % (name, exc, session.clock))
        else:
            print(
                "%-13s: SEATED level=%d actions=%s  [%.1f s sim]"
                % (name, result["recovery_level"], result["recovery_actions"], session.clock)
            )

    result = outcomes["clean"][0]
    if result is None or result["recovery_actions"] != [] or result["wiggled"]:
        problems.append("clean: a bolt that is seated from the start must not trigger any recovery level")

    result = outcomes["half-in"][0]
    if result is None or result["recovery_actions"][:1] != ["retreat+progress"] or result["recovery_level"] != 0:
        problems.append("half-in: progress in retreat must seat without climbing to the next level")

    for name in ("top-face", "noisy-stall"):
        result, exc, session = outcomes[name]
        if result is not None or "jammed" not in str(exc):
            problems.append("%s: a bolt stuck on the top face must end in jammed" % name)
        elif actions_of(exc) != ["retreat", "wiggle", "reenter"]:
            problems.append("%s: every level must run once and in order, got %s" % (name, actions_of(exc)))
        if session.clock > TIME_BUDGET_S + LOOP_DT:
            problems.append(
                "%s: %.1f s sim exceeds the budget of %.0f s" % (name, session.clock, TIME_BUDGET_S)
            )

    used = outcomes["budget"][2].clock
    if used > TIME_BUDGET_S + LOOP_DT:
        problems.append("budget: %.1f s sim exceeds JAM_TOTAL_TIMEOUT_S + JAM_LEVEL_TIMEOUT_S" % used)

    result = outcomes["wiggle-ok"][0]
    if result is None or result["recovery_actions"] != ["retreat", "wiggle+progress"] or not result["wiggled"]:
        problems.append("wiggle-ok: progress in wiggle must seat with wiggled=True")

    result = outcomes["reenter-ok"][0]
    if result is None or result["recovery_actions"] != ["retreat", "wiggle", "reenter"]:
        problems.append("reenter-ok: a bolt that drops in on the second entry must seat after reenter")

    # L3 sign alternates from one jam to the next.
    session = FakeSession(Z_CONTACT, Floor(Z_CONTACT))
    errors = []
    for _ in range(2):
        try:
            stages._seat(session, Z_CONTACT, 0.0)
            errors.append("seated")
        except StageError as exc:
            errors.append(str(exc))
    print(
        "reenter-sign : yaw commanded peak=%+.1f deg trough=%+.1f deg over two jams"
        % (math.degrees(session.peak_yaw), math.degrees(session.trough_yaw))
    )
    if not all("jammed" in error for error in errors):
        problems.append("reenter-sign: both jams must end in jammed")
    if abs(session.peak_yaw - C.JAM_L3_YAW_LIMIT) > 1e-9 or abs(session.trough_yaw + C.JAM_L3_YAW_LIMIT) > 1e-9:
        problems.append("reenter-sign: L3 must alternate between psi + and psi - JAM_L3_YAW_LIMIT")

    for name, (_, _, session) in outcomes.items():
        if session.robot.force_axes != STAGE_AXES or session.robot.axis_vel != session.vel_limits:
            problems.append("%s: the stage's force-control axes and velocity limits were not restored" % name)

    all_motion, z_force = (False,) * 6, tuple(STAGE_AXES)
    switches = [axes for axes, _ in outcomes["top-face"][2].robot.axis_calls]
    expected_switches = [all_motion, z_force] * C.JAM_L1_TRIES + [all_motion, all_motion, z_force, z_force]
    print(
        "choreography    : force-control axis switches on the top face: %s"
        % " ".join("M" if axes == all_motion else "Z" for axes in switches)
    )
    if switches != expected_switches:
        problems.append("choreography: expected L1 = %d x (back off, press), then L3 = lift, turn, descend, restore")

    free, seat, wiggle, reenter = 0.0, C.SEAT_PRESS_N, C.JAM_L2_PRESS_N, C.SEARCH_PRESS_N
    expected_presses = {
        "clean": {seat},
        "half-in": {free, seat},
        "top-face": {free, seat, wiggle, reenter},
        "noisy-stall": {free, seat, wiggle, reenter},
        "wiggle-ok": {free, seat, wiggle},
        "reenter-ok": {free, seat, wiggle, reenter},
    }
    print(
        "press          : back-off/lift/turn=%.1f N, seat=%.1f N, L2 wiggle=%.1f N, L3 re-entry=%.1f N; presses seen %s"
        % (
            free,
            seat,
            wiggle,
            reenter,
            {name: sorted(run.presses) for name, (_, _, run) in outcomes.items() if name != "budget"},
        )
    )
    if not wiggle < seat:
        problems.append("press: JAM_L2_PRESS_N must stay below SEAT_PRESS_N, a harder press only locks the friction")
    for name, expected in expected_presses.items():
        if outcomes[name][2].presses != expected:
            problems.append("%s: expected presses %s" % (name, sorted(expected)))

    if problems:
        raise SystemExit("FAIL: " + "; ".join(problems))
    print("PASS")


if __name__ == "__main__":
    main()
