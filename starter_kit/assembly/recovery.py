from __future__ import annotations

import logging
import math

import numpy as np

from . import config as C
from .geometry import mat_to_quat, quat_to_mat, rot_z, yaw_about_world_z
from .session import Session

log = logging.getLogger("assembly")

LEVEL_NAMES = ("retreat", "wiggle", "reenter")

# Values that only the recovery levels use.
RETREAT_DWELL_S = 0.3  # L1: how long to stay backed off before pressing again (s)
RETREAT_SETTLE_S = 0.3  # L1: minimum press time at the stall depth before judging a try (s)
REENTER_POS_TOL_M = 0.0003  # L3: height error that counts as "reached" (m)
REENTER_YAW_TOL_RAD = math.radians(1.0)  # L3: yaw error that counts as "reached"
REENTER_PHASE_CAP_S = 3.0  # L3: a phase that has not reached its target by then fails the level (s)
PRESS_MAX_LIN_VEL = 0.02  # same ceiling as the normal seating press (m/s)
PRESS_MAX_ANG_VEL = 0.2  # same ceiling as the normal seating press (rad/s)


class StallMonitor:
    """Sliding-window "no progress" detector.

    Progress means the TCP goes ``min_progress_m`` deeper than the deepest position seen
    since the last reset. Moving up, or noise smaller than ``min_progress_m``, keeps the
    clock running, so a chattering height cannot postpone a stall forever.
    """

    def __init__(self, window_s: float = C.JAM_WINDOW_S, min_progress_m: float = C.JAM_PROGRESS_M):
        self.window_s = window_s
        self.min_progress_m = min_progress_m
        self._z_deepest: float | None = None
        self._t_last_progress = 0.0

    def reset(self, elapsed: float) -> None:
        self._z_deepest = None
        self._t_last_progress = elapsed

    @property
    def z_deepest(self) -> float | None:
        """Deepest z seen since the last reset; None before the first update()."""
        return self._z_deepest

    def update(self, elapsed: float, z: float) -> float:
        """Return quiet_for: the sim time since the last progress. The first call initializes."""
        if self._z_deepest is None:
            self._z_deepest = z
            self._t_last_progress = elapsed
        elif z < self._z_deepest - self.min_progress_m:
            self._z_deepest = z
            self._t_last_progress = elapsed
        return elapsed - self._t_last_progress


class _Level:
    """One rung of the ladder, driven sample by sample by run_level()."""

    name = ""
    axes_changed = False  # set by levels that touch SetForceControlAxis()

    def start(self, s: Session, start_snap) -> None:
        pass

    def step(self, s: Session, snap, elapsed: float) -> bool:
        """Send one command. Return True once the level has run out of things to try."""
        raise NotImplementedError

    def finish(self, s: Session) -> None:
        """Put the stage's force-control setup back; also runs when the level is aborted."""
        if not self.axes_changed:
            return
        try:
            s.robot.SetForceControlAxis(list(s.force_axes), list(s.vel_limits))
        except Exception as exc:
            log.warning("could not restore the force-control axes after %s: %s", self.name, exc)
        self.axes_changed = False


class _Retreat(_Level):
    """L1, static friction: back off JAM_L1_RETREAT_M, dwell, press back to the stall depth.

    The z axis is force-controlled while pressing, so backing off needs motion control for
    the dwell; the press phase puts force control back.
    """

    name = LEVEL_NAMES[0]

    def __init__(self, z_stall: float) -> None:
        self.z_stall = float(z_stall)
        self.tries = 0
        self.phase = "backoff"
        self.phase_start = 0.0
        self.quat = None
        self.axes_changed = False

    def start(self, s: Session, start_snap) -> None:
        self.quat = start_snap.quat
        self._switch(s, "backoff", 0.0)

    def _switch(self, s: Session, phase: str, elapsed: float) -> None:
        if phase == "backoff":
            s.robot.SetForceControlAxis([False] * 6, list(s.vel_limits))
        else:
            s.robot.SetForceControlAxis(list(s.force_axes), list(s.vel_limits))
        self.axes_changed = phase == "backoff"
        self.phase = phase
        self.phase_start = elapsed

    def step(self, s: Session, snap, elapsed: float) -> bool:
        phase_time = elapsed - self.phase_start
        if self.phase == "backoff":
            s.send(
                [snap.pos[0], snap.pos[1], self.z_stall + C.JAM_L1_RETREAT_M],
                self.quat,
                max_lin=PRESS_MAX_LIN_VEL,
                max_ang=PRESS_MAX_ANG_VEL,
            )
            if phase_time >= RETREAT_DWELL_S:
                self._switch(s, "press", elapsed)
            return False
        s.send(
            snap.pos,
            self.quat,
            s.press_wrench(C.SEAT_PRESS_N),
            max_lin=PRESS_MAX_LIN_VEL,
            max_ang=PRESS_MAX_ANG_VEL,
        )
        back_at_stall_depth = float(snap.pos[2]) <= self.z_stall + C.JAM_PROGRESS_M
        if back_at_stall_depth and phase_time >= RETREAT_SETTLE_S:
            self.tries += 1
            if self.tries >= C.JAM_L1_TRIES:
                return True
            self._switch(s, "backoff", elapsed)
        return False


class _Wiggle(_Level):
    """L2, angle or centre still off: sine yaw about psi plus the search dither circle.

    The press drops to JAM_L2_PRESS_N: more normal force only locks the friction.
    """

    name = LEVEL_NAMES[1]

    def __init__(self, psi: float) -> None:
        self.psi = float(psi)

    def start(self, s: Session, start_snap) -> None:
        self.xy = np.array(start_snap.pos[:2], dtype=float)

    def step(self, s: Session, snap, elapsed: float) -> bool:
        if elapsed >= C.JAM_L2_WIGGLE_CYCLES * C.JAM_L2_WIGGLE_PERIOD_S:
            return True
        turns = 2.0 * math.pi * elapsed / C.JAM_L2_WIGGLE_PERIOD_S
        yaw = self.psi + C.JAM_L2_WIGGLE_RAD * math.sin(turns)
        xy = self.xy + C.SEARCH_DITHER_RADIUS * np.array([math.cos(turns), math.sin(turns)])
        s.send(
            [xy[0], xy[1], snap.pos[2]],
            mat_to_quat(rot_z(yaw) @ C.R_CARRY),
            s.press_wrench(C.JAM_L2_PRESS_N),
            max_lin=PRESS_MAX_LIN_VEL,
            max_ang=PRESS_MAX_ANG_VEL,
        )
        return False


class _Reenter(_Level):
    """L3, the entry angle was wrong: lift clear of the top face, yaw to
    psi + sign * JAM_L3_YAW_LIMIT, press down to the top face again at JAM_L3_DESCENT_VEL.
    """

    name = LEVEL_NAMES[2]

    def __init__(self, z_contact: float, psi: float, sign: float) -> None:
        self.z_contact = float(z_contact)
        self.z_lift = float(z_contact) + C.JAM_L3_LIFT_M
        self.yaw_target = float(psi) + float(sign) * C.JAM_L3_YAW_LIMIT
        self.phase = "lift"
        self.phase_start = 0.0
        self.axes_changed = False

    def start(self, s: Session, start_snap) -> None:
        self.xy = [float(v) for v in start_snap.pos[:2]]
        self.hold_quat = start_snap.quat
        self.turn_quat = mat_to_quat(rot_z(self.yaw_target) @ C.R_CARRY)
        self._switch(s, "lift", 0.0)

    def _switch(self, s: Session, phase: str, elapsed: float) -> None:
        axes = [False, False, True, False, False, False] if phase == "descend" else [False] * 6
        s.robot.SetForceControlAxis(axes, [s.vel_limits[0], s.vel_limits[1], C.JAM_L3_DESCENT_VEL])
        self.axes_changed = True
        self.phase = phase
        self.phase_start = elapsed

    def step(self, s: Session, snap, elapsed: float) -> bool:
        phase_time = elapsed - self.phase_start
        z = float(snap.pos[2])
        lifted = [self.xy[0], self.xy[1], self.z_lift]
        if self.phase == "lift":
            s.send(lifted, self.hold_quat, max_lin=C.JAM_L3_DESCENT_VEL, max_ang=PRESS_MAX_ANG_VEL)
            if z < self.z_lift - REENTER_POS_TOL_M:
                # Never cleared the top face: give up instead of twisting a wedged bolt.
                return phase_time >= REENTER_PHASE_CAP_S
            self._switch(s, "turn", elapsed)
        elif self.phase == "turn":
            s.send(lifted, self.turn_quat, max_lin=C.JAM_L3_DESCENT_VEL, max_ang=C.SEARCH_YAW_RATE)
            yaw = yaw_about_world_z(quat_to_mat(snap.quat), C.R_CARRY)
            if abs(yaw - self.yaw_target) > REENTER_YAW_TOL_RAD:
                return phase_time >= REENTER_PHASE_CAP_S
            self._switch(s, "descend", elapsed)
        else:
            s.send(
                [self.xy[0], self.xy[1], z],
                self.turn_quat,
                s.press_wrench(C.SEARCH_PRESS_N),
                max_lin=C.JAM_L3_DESCENT_VEL,
                max_ang=C.SEARCH_YAW_RATE,
            )
            if z > self.z_contact + REENTER_POS_TOL_M:
                return phase_time >= REENTER_PHASE_CAP_S
            return True  # back on the top face
        return False


def make_level(index: int, start_snap, z_stall: float, z_contact: float, psi: float, sign: float) -> _Level:
    if index == 0:
        return _Retreat(z_stall)
    if index == 1:
        return _Wiggle(psi)
    if index == 2:
        return _Reenter(z_contact, psi, sign)
    raise ValueError("no recovery level %d" % index)


def next_reenter_sign(s: Session) -> float:
    """L3 yaws to psi +/- JAM_L3_YAW_LIMIT; the sign alternates from one jam to the next."""
    count = int(getattr(s, "reenter_count", 0))
    s.reenter_count = count + 1
    return 1.0 if count % 2 == 0 else -1.0


def run_level(s: Session, level: _Level, start_snap, z_stall: float) -> bool:
    """Run one level on its own JAM_LEVEL_TIMEOUT_S budget.

    The loop runs on sim_loop(), not cycles(), so the budget running out is not an error
    here: it just means the level failed. check_sample() keeps the fault and force guards.

    Returns whether the bolt went deeper than the stall depth, so the caller can keep
    retrying a level that freed the bolt instead of burning through the remaining rungs.
    """
    level.start(s, start_snap)
    progressed = False
    elapsed = 0.0
    try:
        for snap, elapsed in s.sim_loop(C.JAM_LEVEL_TIMEOUT_S):
            s.check_sample(snap)
            progressed = float(snap.pos[2]) < z_stall - C.JAM_PROGRESS_M
            if progressed or level.step(s, snap, elapsed):
                break
        else:
            elapsed = C.JAM_LEVEL_TIMEOUT_S
    finally:
        level.finish(s)
    log.info(
        "recovery %s finished after %.1f s sim: %s",
        level.name,
        elapsed,
        "bolt is moving again" if progressed else "no progress",
    )
    return progressed
