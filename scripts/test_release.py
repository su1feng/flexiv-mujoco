#!/usr/bin/env python3
"""Offline check of the release stage and its wiring (no simulator needed).

A recording fake session stands in for the robot: every call goes into a list, so the
required order is asserted instead of being checked by eye.

* order          : end_cart -> detach -> weld check -> open gripper -> straight up
* straight-up    : one MoveL straight up, then in-place stable reading
* weight-ok      : stable readings differ by BOLT_WEIGHT_N -> weight_ok True, numbers kept
* unstable       : fz std stays above WEIGHT_STD_MAX_N -> StageError with mean/std/wait
* field-steps    : the steps measured in the simulator on seeds 1-3 -> accepted
* single-arg     : release(s) still works; the weight check is skipped with a warning
* disabled       : VERIFY_WEIGHT_ENABLED = False -> skipped, weight_ok None
* still-loaded   : the wrench does not step          -> StageError "bolt still on the gripper"
* gap            : the wrench steps by 0.8 N         -> StageError, release not confirmed
* too-large      : a step above RELEASE_STEP_MAX_N   -> StageError, it cannot be the bolt
* weld-active    : the bolt is still attached after detach -> StageError, the gripper never opens
* lateral        : RELEASE_LATERAL_RETREAT = True    -> sideways first, exit_path "lateral"
* carry          : carry() reports the mean fz while hovering with the bolt
* run-wiring     : run_assembly.run() hands carry's fz_loaded to release and keeps the result keys

Usage::

  cd starter_kit && python3 ../scripts/test_release.py
"""

from __future__ import annotations

import json
import logging
import sys
import types
from pathlib import Path
from unittest import mock

import numpy as np

ROOT = Path(__file__).resolve().parents[1] / "starter_kit"
sys.path.insert(0, str(ROOT))

import run_assembly  # noqa: E402
from assembly import config as C  # noqa: E402
from assembly import stages  # noqa: E402
from assembly.geometry import mat_to_quat  # noqa: E402
from assembly.session import StageError  # noqa: E402

Z_SEATED = 0.0995
XY = [0.45, -0.30]
LOADED_FZ = 0.05
NOT_GIVEN = object()


class StrictLogHandler(logging.Handler):
    """Formats every record on the spot, so a bad "%s" argument list fails the test."""

    def __init__(self) -> None:
        super().__init__(level=logging.INFO)
        self.lines: list[str] = []

    def emit(self, record: logging.LogRecord) -> None:
        self.lines.append("%s: %s" % (record.levelname, record.getMessage()))


LOG = StrictLogHandler()


class FakeSim:
    def __init__(self, calls: list) -> None:
        self.calls = calls
        self.attached = [C.BOLT_BODY]

    def attached_bodies(self) -> list:
        self.calls.append("attached_bodies")
        return list(self.attached)


class FakeSession:
    """Records every call. MoveL teleports; sim_loop() and cycles() hand out scripted wrenches.

    In cycles() the bolt height z sinks at DESCENT_VEL until it rests on ``contact_floor``;
    the full press comes back as measured wrench only while it rests there.
    """

    def __init__(self, keep_weld: bool = False, contact_floor: float = 0.0) -> None:
        self.calls: list = []
        self.sim = FakeSim(self.calls)
        self.in_cart = False
        self.pos = np.array([XY[0], XY[1], Z_SEATED])
        self.rot = C.R_CARRY
        self.quat = mat_to_quat(C.R_CARRY)
        self.base = np.zeros(6)
        self.keep_weld = keep_weld
        self.contact_floor = contact_floor
        self.contact_press = 0.0
        self.fz_pattern = None
        self.fz_next = [LOADED_FZ]

    def _snap(self, z: float, fz: float):
        return types.SimpleNamespace(
            pos=np.array([self.pos[0], self.pos[1], z]),
            quat=self.quat,
            rot=self.rot,
            vel=np.zeros(6),
            wrench=np.array([0.0, 0.0, fz, 0.45, 0.0, 0.0]),
        )

    def snap(self):
        return self._snap(float(self.pos[2]), self.fz_next[0])

    def sim_loop(self, seconds: float):
        self.calls.append(("sim_loop", seconds))
        elapsed = 0.0
        index = 0
        while elapsed < seconds:
            if self.fz_pattern is None:
                fz = self.fz_next[0]
            else:
                fz = self.fz_pattern[index % len(self.fz_pattern)]
            yield self._snap(float(self.pos[2]), fz), elapsed
            elapsed += C.LOOP_DT
            index += 1

    def cycles(self, timeout: float):
        self.calls.append("cycles")
        z = float(self.pos[2])
        fz = 0.0
        try:
            for _ in range(int(round(timeout / C.LOOP_DT))):
                yield self._snap(z, fz), 0.0
                z = max(self.contact_floor, z - C.DESCENT_VEL * C.LOOP_DT)
                resting = self.contact_press > 0.0 and z <= self.contact_floor + 1e-12
                fz = self.contact_press if resting else 0.0
        finally:
            self.pos[2] = z

    def move_l(self, pos, rot, vel: float = 0.1, timeout_wall: float = 400.0) -> None:
        self.calls.append(("move_l", [float(v) for v in pos]))
        self.pos = np.array(pos, dtype=float)

    def send(self, pos, quat, wrench=None, max_lin: float = 0.05, max_ang: float = 0.5) -> None:
        self.calls.append(("send", float(pos[2])))

    def press_wrench(self, force_n: float) -> list:
        self.contact_press = float(force_n)
        return [0.0, 0.0, float(self.base[2] + force_n), 0.0, 0.0, 0.0]

    def end_cart(self) -> None:
        self.calls.append("end_cart")

    def begin_cart(self, *args, **kwargs) -> None:
        self.calls.append(("begin_cart", args))

    def measure_baseline(self):
        self.calls.append("measure_baseline")
        return self.base

    def detach_bolt(self) -> None:
        self.calls.append("detach_bolt")
        if not self.keep_weld:
            self.sim.attached.clear()

    def require_bolt(self) -> None:
        self.calls.append("require_bolt")

    def wait_sim(self, seconds: float) -> None:
        self.calls.append("wait_sim")

    def set_gripper(self, width: float) -> None:
        self.calls.append(("set_gripper", width))

    def mark_stage(self, label: str) -> None:
        pass


def release(unloaded_fz: float, fz_loaded=LOADED_FZ, **kwargs) -> tuple:
    """Run stages.release() on a fresh fake. Returns (result or StageError, session, log lines).

    With ``fz_loaded=NOT_GIVEN`` the stage is called the single-argument way, as test_wiggle.py does.
    """
    fz_pattern = kwargs.pop("fz_pattern", None)
    session = FakeSession(**kwargs)
    session.fz_next = [unloaded_fz]
    session.fz_pattern = fz_pattern
    first = len(LOG.lines)
    try:
        result = stages.release(session) if fz_loaded is NOT_GIVEN else stages.release(session, fz_loaded)
    except StageError as exc:
        return exc, session, LOG.lines[first:]
    return result, session, LOG.lines[first:]


def names(session: FakeSession) -> list:
    calls = []
    for call in session.calls:
        if isinstance(call, tuple) and call[0] == "sim_loop":
            calls.append(("sim_loop", call[1]))
        elif isinstance(call, tuple):
            calls.append(call[0])
        else:
            calls.append(call)
    return calls


def moves(session: FakeSession) -> list:
    return [call[1] for call in session.calls if isinstance(call, tuple) and call[0] == "move_l"]


def same(points: list, expected: list, tol: float = 1e-9) -> bool:
    return len(points) == len(expected) and all(
        len(a) == len(b) and all(abs(x - y) <= tol for x, y in zip(a, b)) for a, b in zip(points, expected)
    )


def main() -> None:
    logging.getLogger("assembly").addHandler(LOG)
    problems = []
    step = C.BOLT_WEIGHT_N  # the wrench step the simulator should show for a released bolt

    result, session, _ = release(LOADED_FZ - step)
    print("order           : %s" % names(session))
    if names(session) != [
        "end_cart",
        "detach_bolt",
        "wait_sim",
        "attached_bodies",
        "set_gripper",
        "move_l",
        ("sim_loop", C.WEIGHT_MAX_WAIT_S),
    ]:
        problems.append("order: detach, weld check, open gripper, and only then leave")
    order = names(session)
    positions = [order.index(step) if step in order else -1 for step in ("detach_bolt", "attached_bodies", "set_gripper")]
    if not positions[0] < positions[1] < positions[2]:
        problems.append("order: set_gripper must come after detach_bolt, with the weld check in between")
    expected_moves = [
        [XY[0], XY[1], Z_SEATED + C.RELEASE_EXIT_M],
    ]
    print("straight-up     : MoveL targets %s, exit_path=%s" % (moves(session), result.get("exit_path")))
    if not same(moves(session), expected_moves) or result.get("exit_path") != "straight_up":
        problems.append("straight-up: the default exit is one MoveL straight up by RELEASE_EXIT_M")
    if ("set_gripper", C.GRIPPER_MAX_WIDTH) not in session.calls:
        problems.append("straight-up: the gripper must be fully open before the exit")

    print("weight-ok       : %s" % result)
    if result.get("weight_ok") is not True or result.get("delta_n") != round(step, 4):
        problems.append("weight-ok: a wrench step of BOLT_WEIGHT_N means the bolt stayed in the nut")
    if result.get("fz_loaded") != LOADED_FZ or result.get("fz_unloaded") != round(LOADED_FZ - step, 4):
        problems.append("weight-ok: fz_loaded, fz_unloaded and delta_n must be kept in the result")
    json.dumps(result)

    error, session, _ = release(LOADED_FZ, fz_pattern=[0.0, 5.0])
    print("unstable        : %s" % error)
    if not isinstance(error, StageError) or "did not stabilize" not in str(error) or "mean=" not in str(error):
        problems.append("unstable: a std above WEIGHT_STD_MAX_N must fail with mean, std and wait time")

    result, session, lines = release(LOADED_FZ, fz_loaded=NOT_GIVEN)
    print("single-arg      : weight_ok=%s, sim_loop calls=%d" % (result.get("weight_ok"), names(session).count("sim_loop")))
    if result.get("weight_ok") is not None or names(session).count("sim_loop"):
        problems.append("single-arg: release(s) must work and skip the weight check")
    if not any(line.startswith("WARNING") and "release weight check skipped" in line for line in lines):
        problems.append("single-arg: a skipped weight check must be logged as a warning, not passed silently")

    with mock.patch.multiple(C, VERIFY_WEIGHT_ENABLED=False):
        result, session, lines = release(LOADED_FZ - step)
    print("disabled        : weight_ok=%s" % result.get("weight_ok"))
    if result.get("weight_ok") is not None or not any("skipped" in line for line in lines):
        problems.append("disabled: VERIFY_WEIGHT_ENABLED = False must skip the check with a log line")

    for label, unloaded, needle in (
        ("still-loaded", LOADED_FZ, "bolt still on the gripper after release"),
        ("gap", LOADED_FZ - 0.8, "release not confirmed"),
        ("too-large", LOADED_FZ - (C.RELEASE_STEP_MAX_N + 0.5), "cannot come from the bolt"),
    ):
        error, _, _ = release(unloaded)
        print("%-16s: %s" % (label, error))
        if not isinstance(error, StageError) or needle not in str(error):
            problems.append("%s: expected StageError containing %r" % (label, needle))
        if "fz_loaded=" not in str(error) or "delta=" not in str(error):
            problems.append("%s: the message must carry fz_loaded, fz_unloaded and delta for the first real run" % label)
    low = C.BOLT_WEIGHT_N - C.BOLT_WEIGHT_TOL_N
    if not (stages.STILL_LOADED_DELTA_N < 0.8 < low < C.RELEASE_STEP_MAX_N):
        problems.append("gap: the 0.8 N probe must fall between the still-loaded and the accepted windows")

    # fz_loaded and fz_unloaded as run_assembly.py logged them on 2026-11-28: the wrench read
    # after letting go overshoots the bolt weight, which the former symmetric window rejected.
    for seed, loaded, unloaded in (("1", 0.0761, 1.6544), ("2", 0.0723, 2.6920), ("3", 0.0847, 2.6230)):
        result, _, _ = release(unloaded, fz_loaded=loaded)
        print("field-seed-%s   : %s" % (seed, result))
        if not isinstance(result, dict) or result.get("weight_ok") is not True:
            problems.append(
                "field-seed-%s: fz_loaded=%.4f, fz_unloaded=%.4f is a released bolt" % (seed, loaded, unloaded)
            )

    error, session, _ = release(LOADED_FZ - step, keep_weld=True)
    print("weld-active     : %s, calls=%s" % (error, names(session)))
    if not isinstance(error, StageError) or "weld still active" not in str(error):
        problems.append("weld-active: a weld that survived detach must stop the release")
    if "set_gripper" in names(session) or "move_l" in names(session):
        problems.append("weld-active: the gripper must not open, and nothing may move, while the weld is active")

    with mock.patch.multiple(C, RELEASE_LATERAL_RETREAT=True):
        result, session, _ = release(LOADED_FZ - step)
    side_y = XY[1] + C.RETREAT_DISTANCE
    print("lateral         : MoveL targets %s, exit_path=%s" % (moves(session), result.get("exit_path")))
    if not same(
        moves(session),
        [
            [XY[0], side_y, Z_SEATED],
            [XY[0], side_y, Z_SEATED + C.RELEASE_EXIT_M],
        ],
    ):
        problems.append("lateral: RELEASE_LATERAL_RETREAT = True must give the sideways-then-up exit")
    if result.get("exit_path") != "lateral" or result.get("weight_ok") is not True:
        problems.append("lateral: the optional exit must report itself and still run the weight check")

    session.pos = np.array([0.40, 0.28, 0.009])
    session.fz_pattern = [0.06]
    carried = stages.carry(session)
    print("carry           : %s" % carried)
    if carried.get("fz_loaded") != 0.06 or names(session)[-2:] != ["require_bolt", ("sim_loop", C.WEIGHT_MAX_WAIT_S)]:
        problems.append("carry: fz_loaded must be the mean wrench while hovering with the bolt attached")

    seen = {}

    def stub(name: str, outcome: dict):
        def stage(session, *args):
            seen[name] = args
            return dict(outcome)

        return stage

    release_outcome = {"exit_path": "straight_up", "fz_loaded": 0.052, "fz_unloaded": -1.65, "delta_n": 1.702, "weight_ok": True}
    with mock.patch.multiple(
        stages,
        prepare=stub("prepare", {"pregrasp_z": 0.12}),
        grasp=stub("grasp", {"grasp_error_mm": [0.0, 0.0, 0.0]}),
        carry=stub("carry", {"hover_z": 0.145, "fz_loaded": 0.052, "fz_loaded_std": 0.003}),
        locate_nut=stub("locate", {"center": [0.45, -0.3]}),
        insert=stub("insert", {"depth_mm": 10.1}),
        release=stub("release", release_outcome),
    ):
        results = run_assembly.run(FakeSession(), "release", attempts=1)
    printed = json.dumps(results)
    print("run-wiring      : release got %s, result has %s" % (seen.get("release"), sorted(results["release"])))
    if seen.get("release") != (0.052, 0.003):
        problems.append("run-wiring: run() must hand carry's fz_loaded and fz_loaded_std to stages.release")
    if any(results["release"].get(key) != value for key, value in release_outcome.items()):
        problems.append("run-wiring: the release keys must survive into the results")
    if '"weight_ok": true' not in printed:
        problems.append("run-wiring: the RESULT json must carry the release verdict")

    if problems:
        raise SystemExit("FAIL: " + "; ".join(problems))
    print("PASS")


if __name__ == "__main__":
    main()
