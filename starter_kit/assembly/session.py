from __future__ import annotations

import json
import logging
import sys
import time
from pathlib import Path
from collections.abc import Generator
from typing import NoReturn

import numpy as np

import flexivrdk

from . import config as C
from .faults import ENABLE_STATUSES, FAULT_STATUSES, FaultClass, classify, describe_event, velocity_percent
from .geometry import euler_deg, mat_to_quat, quat_to_mat

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))
from sim_comm import SimBridgeClient  # noqa: E402

log = logging.getLogger("assembly")

READY = flexivrdk.OperationalStatus.READY
VELOCITY_SCALE_MODES = (flexivrdk.Mode.NRT_PLAN_EXECUTION, flexivrdk.Mode.NRT_PRIMITIVE_EXECUTION)
POLL_DT_S = 0.2  # recover_fault() polling step while waiting for the brakes or the e-stop (s)
# Studio may still be booting when the RDK connects, so retry connect() before giving up.
CONNECT_ATTEMPTS = 15
CONNECT_RETRY_GAP_S = 4.0
# Wall-clock ceiling for one recover_fault(): the worst case of each of its blocking waits.
RECOVERY_BUDGET_S = (
    C.CLEAR_FAULT_TIMEOUT_CRITICAL_S + C.CLEAR_FAULT_TIMEOUT_MINOR_S + C.ESTOP_WAIT_S + C.ENABLE_WAIT_S
)
CONNECT_RECOVERY_BUDGET_S = (
    C.CLEAR_FAULT_CONNECT_ATTEMPTS
    * (C.CLEAR_FAULT_CONNECT_TIMEOUT_S + C.CLEAR_FAULT_CONNECT_RETRY_GAP_S)
)


class StageError(RuntimeError):
    pass


class Snap:
    __slots__ = ("pos", "quat", "rot", "vel", "wrench", "t")

    def __init__(self, pos, quat, rot, vel, wrench, t):
        self.pos = pos
        self.quat = quat
        self.rot = rot
        self.vel = vel
        self.wrench = wrench
        self.t = t


class Session:
    def __init__(self, robot_sn: str):
        self.sn = robot_sn
        self.robot = None
        self.sim = None
        self.base = np.zeros(6)
        self.gripper_width = 0.0
        self.in_cart = False
        self.force_axes = [False] * 6
        self.vel_limits = [0.1, 0.1, 0.1]
        self.contact_limit_active = False
        self.envelope = []
        self._phase = None
        self._phase_no = 0
        self._recover_count = 0
        self.velocity_scale = None
        self._velocity_scale_applied = False

    def connect(self) -> None:
        last_exc: Exception | None = None
        for attempt in range(1, CONNECT_ATTEMPTS + 1):
            try:
                self.robot = flexivrdk.Robot(self.sn)
                break
            except RuntimeError as exc:
                last_exc = exc
                log.warning(
                    "RDK connect attempt %d/%d failed: %s",
                    attempt,
                    CONNECT_ATTEMPTS,
                    str(exc)[:160],
                )
                if attempt < CONNECT_ATTEMPTS:
                    time.sleep(CONNECT_RETRY_GAP_S)
        else:
            raise RuntimeError("RDK connect failed") from last_exc
        self.sim = SimBridgeClient(self.sn)
        self.recover_fault(connecting=True)
        self.ensure_tool()
        log.info("K_x_nom = %s", [round(float(v), 1) for v in self.robot.info().K_x_nom])

    def mark_stage(self, label: str) -> None:
        """Tag the Part 3 recording."""
        if self.sim is None:
            return
        try:
            self.sim.mark_event(label)
        except Exception as exc:
            log.debug("stage marker %s not recorded: %s", label, exc)

    def recover_fault(self, *, connecting: bool = False) -> None:
        """Bring the robot back to READY by routing on operational_status(), see faults.classify().

        A fault that comes back CLEAR_FAULT_MAX_REPEAT times without a completed move in
        between has a cause the task cannot fix, so it is refused.

        During connect() a fault gets the old, patient treatment: several ClearFault
        attempts with a gap in between. Runtime faults stay strict: one attempt per
        severity per recovery.
        """
        robot = self.robot
        status = robot.operational_status()
        if status == READY:
            self.in_cart = False
            return
        if not connecting:
            self._recover_count += 1
            if self._recover_count > C.CLEAR_FAULT_MAX_REPEAT:
                self._fail(
                    status,
                    "fault recurring: %d recoveries since the last completed move, limit %d"
                    % (self._recover_count - 1, C.CLEAR_FAULT_MAX_REPEAT),
                )
            log.warning(
                "robot not ready, recovery %d of at most %d",
                self._recover_count,
                C.CLEAR_FAULT_MAX_REPEAT,
            )
        enabled = False
        enable_deadline = None
        estop_deadline = None
        clear_attempts = {}
        budget_s = CONNECT_RECOVERY_BUDGET_S if connecting else RECOVERY_BUDGET_S
        budget_deadline = time.monotonic() + budget_s
        while status != READY:
            if time.monotonic() > budget_deadline:
                self._fail(status, "recovery did not converge within %.0f s" % budget_s)
            fault_class, reason = classify(status, robot.event_log(), connecting=connecting)
            log.warning("robot state %s: %s (%s)", status.name, reason, fault_class.name)
            if fault_class is FaultClass.FATAL:
                self._fail(status, reason)
            if status in FAULT_STATUSES:
                kind = "minor" if status == flexivrdk.OperationalStatus.MINOR_FAULT else "critical"
                attempt = clear_attempts.get(kind, 0) + 1
                clear_attempts[kind] = attempt
                if connecting:
                    if attempt > C.CLEAR_FAULT_CONNECT_ATTEMPTS:
                        self._fail(
                            status,
                            "still in %s fault after %d connect ClearFault attempts"
                            % (kind, C.CLEAR_FAULT_CONNECT_ATTEMPTS),
                        )
                    if attempt > 1:
                        time.sleep(C.CLEAR_FAULT_CONNECT_RETRY_GAP_S)
                    if not robot.ClearFault(C.CLEAR_FAULT_CONNECT_TIMEOUT_S):
                        log.warning(
                            "%s fault: ClearFault #%d returned false after %d s, retrying",
                            kind,
                            attempt,
                            C.CLEAR_FAULT_CONNECT_TIMEOUT_S,
                        )
                else:
                    if attempt > 1:
                        self._fail(status, "still in %s fault after one ClearFault attempt, not retrying" % kind)
                    timeout = (
                        C.CLEAR_FAULT_TIMEOUT_MINOR_S if kind == "minor" else C.CLEAR_FAULT_TIMEOUT_CRITICAL_S
                    )
                    if not robot.ClearFault(timeout):
                        self._fail(status, "ClearFault returned false after %d s" % timeout)
            elif status == flexivrdk.OperationalStatus.ESTOP_NOT_RELEASED:
                if estop_deadline is None:
                    estop_deadline = time.monotonic() + C.ESTOP_WAIT_S
                if not robot.estop_released():
                    if time.monotonic() > estop_deadline:
                        self._fail(status, "e-stop not released within %.0f s" % C.ESTOP_WAIT_S)
                    time.sleep(POLL_DT_S)
            elif status in ENABLE_STATUSES:
                if enable_deadline is None:
                    enable_deadline = time.monotonic() + C.ENABLE_WAIT_S
                if not enabled:
                    robot.Enable()
                    enabled = True
                if time.monotonic() > enable_deadline:
                    self._fail(status, "not ready within %.0f s after Enable" % C.ENABLE_WAIT_S)
                time.sleep(POLL_DT_S)
            elif status == flexivrdk.OperationalStatus.IN_REDUCED_STATE:
                self._degrade_velocity()
                log.warning("continuing in reduced state at %d%% velocity scale", self.velocity_scale)
                break
            else:
                self._fail(status, "no recovery action for this state")
            status = robot.operational_status()
        self.in_cart = False

    def _fail(self, status, reason: str) -> NoReturn:
        """Log the newest robot events as evidence, then raise for a state the task cannot leave."""
        try:
            events = list(self.robot.event_log())[-C.EVENT_LOG_TAIL:]
        except Exception as exc:
            log.warning("robot event log unavailable: %s", exc)
            events = []
        for event in events:
            log.error("robot event %s", describe_event(event))
        raise StageError("unrecoverable robot state: %s (%s)" % (getattr(status, "name", status), reason))

    def _degrade_velocity(self) -> None:
        """SetVelocityScale() takes whole percent and only exists in plan/primitive execution."""
        self.velocity_scale = velocity_percent()
        self._velocity_scale_applied = False
        self._apply_velocity_scale()

    def _apply_velocity_scale(self) -> None:
        """Apply the reduced velocity scale, now or when an applicable mode is entered."""
        if self.velocity_scale is None or self._velocity_scale_applied:
            return
        if self.robot.mode() not in VELOCITY_SCALE_MODES:
            return
        self.robot.SetVelocityScale(self.velocity_scale)
        self._velocity_scale_applied = True
        log.info("velocity scale -> %d%%", self.velocity_scale)

    def ensure_tool(self) -> None:
        self.use_mode(flexivrdk.Mode.IDLE)
        tool = flexivrdk.Tool(self.robot)
        if not tool.exist(C.TOOL_NAME):
            params = flexivrdk.ToolParams()
            params.mass = C.TOOL_MASS
            params.CoM = list(C.TOOL_COM)
            params.inertia = list(C.TOOL_INERTIA)
            params.tcp_location = [0.0, 0.0, C.TCP_Z, 1.0, 0.0, 0.0, 0.0]
            tool.Add(C.TOOL_NAME, params)
        tool.Switch(C.TOOL_NAME)

    def use_mode(self, mode) -> None:
        if self.robot.mode() != mode:
            self.robot.SwitchMode(mode)
            time.sleep(C.MODE_SETTLE_S)

    def snap(self) -> Snap:
        states = self.robot.states()
        pose = list(states.tcp_pose)
        seconds, nanoseconds = states.timestamp
        return Snap(
            pos=np.array(pose[:3]),
            quat=np.array(pose[3:]),
            rot=quat_to_mat(pose[3:]),
            vel=np.array(states.tcp_vel),
            wrench=np.array(states.ext_wrench_in_world),
            t=seconds + nanoseconds * 1e-9,
        )

    def wait_connected(self) -> bool:
        if self.robot.connected():
            return False
        log.warning("connection to robot lost, waiting for reconnection")
        deadline = time.time() + C.RECONNECT_WAIT_S
        while not self.robot.connected():
            if time.time() > deadline:
                raise StageError("connection lost for more than %.0f s" % C.RECONNECT_WAIT_S)
            time.sleep(0.2)
        log.warning("connection restored")
        return True

    def check_target(self, pos) -> None:
        point = np.asarray(pos, dtype=float)[:3]
        if np.any(point < C.WORKSPACE_MIN) or np.any(point > C.WORKSPACE_MAX):
            raise StageError("target %s outside workspace limits" % point.round(4).tolist())

    def require_bolt(self) -> None:
        if C.BOLT_BODY not in self.sim.attached_bodies():
            raise StageError("bolt is no longer attached to the gripper")

    def sim_loop(self, seconds: float) -> Generator[tuple[Snap, float], None, None]:
        wall_cap = seconds * C.WALL_PER_SIM_CAP + 5.0
        wall_start = time.time()
        first = None
        while True:
            if self.wait_connected() and self.in_cart:
                raise StageError("connection interrupted during force control")
            snap = self.snap()
            if first is None:
                first = snap.t
            elapsed = snap.t - first
            if elapsed >= seconds or time.time() - wall_start > wall_cap:
                return
            self._record(snap)
            yield snap, elapsed
            time.sleep(C.LOOP_DT)

    def cycles(self, timeout_sim: float) -> Generator[tuple[Snap, float], None, None]:
        for snap, elapsed in self.sim_loop(timeout_sim):
            self.check_sample(snap)
            yield snap, elapsed
        raise StageError("stage timed out after %.0f s sim time" % timeout_sim)

    def check_sample(self, snap: Snap) -> None:
        """Guards for one force-control sample.

        cycles() runs them for every stage; the jam-recovery levels in recovery.py run on
        sim_loop() and call this themselves, so they get the same protection.
        """
        if self.robot.fault():
            raise StageError("robot fault")
        excess = np.abs(snap.wrench[:3] - self.base[:3]).max()
        if excess > C.FORCE_ABORT_N:
            raise StageError("contact force %.1f N exceeds abort limit" % excess)
        if self.robot.reached_timeliness_failure_limit():
            raise StageError("real-time timeliness limit reached")

    def _record(self, snap: Snap) -> None:
        """Add one yielded wrench sample to the open envelope phase, if any."""
        if self._phase is None:
            return
        self._phase["f"].append([round(float(v), 4) for v in snap.wrench[0:3]])
        self._phase["m"].append([float(v) for v in snap.wrench[3:6]])

    def _close_phase(self) -> None:
        """Fold the open envelope phase into per-axis statistics."""
        phase, self._phase = self._phase, None
        if phase is None or not phase["f"]:
            return
        forces = np.abs(np.array(phase["f"], dtype=float))
        moments = np.abs(np.array(phase["m"], dtype=float))
        self.envelope.append(
            {
                "index": phase["index"],
                "label": phase["label"],
                "n": len(forces),
                "f_max": [round(float(v), 4) for v in forces.max(axis=0)],
                "f_p99": [round(float(v), 4) for v in np.percentile(forces, 99, axis=0)],
                "m_max": [round(float(v), 4) for v in moments.max(axis=0)],
                "m_p99": [round(float(v), 4) for v in np.percentile(moments, 99, axis=0)],
            }
        )

    def write_envelope(self, log_dir: Path = ROOT / "logs") -> Path | None:
        """Save the recorded phases as envelope_<stamp>.json; None when there is nothing to save."""
        self._close_phase()
        if not self.envelope:
            log.info("no force-control phase recorded, wrench envelope file skipped")
            return None
        path = Path(log_dir) / ("envelope_%s.json" % time.strftime("%Y%m%d_%H%M%S"))
        payload = {
            "robot_sn": self.sn,
            "written": time.strftime("%Y-%m-%d %H:%M:%S"),
            "max_contact_wrench": [float(v) for v in C.MAX_CONTACT_WRENCH],
            "phases": self.envelope,
        }
        try:
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
        except OSError as exc:
            log.warning("wrench envelope not written: %s", exc)
            return None
        log.info("wrench envelope written to %s (%d phases)", path, len(self.envelope))
        return path

    def wait_sim(self, seconds: float) -> None:
        for _ in self.sim_loop(seconds):
            pass

    def measure_baseline(self) -> np.ndarray:
        self.wait_sim(C.SETTLE_SIM_S)
        samples = []
        for snap, _ in self.sim_loop(C.BASELINE_SIM_S):
            samples.append(snap.wrench)
        if not samples:
            raise StageError("measure_baseline collected 0 samples")
        self.base = np.mean(samples, axis=0)
        log.info("wrench baseline = %s", [round(float(v), 3) for v in self.base])
        return self.base

    def set_gripper(self, width: float) -> None:
        count = int(round(max(0.0, min(1.0, width / C.GRIPPER_MAX_WIDTH)) * 255))
        outputs = {0: False, 1: False, 2: True}
        for bit in range(8):
            outputs[3 + bit] = bool((count >> bit) & 1)
        self.robot.SetDigitalOutputs(outputs)
        travel = abs(width - self.gripper_width) / C.GRIPPER_VEL
        self.gripper_width = width
        self.wait_sim(travel + 0.8)
        log.info("gripper width -> %.4f m", width)

    def attach_bolt(self) -> None:
        self.sim.attach_to_gripper(C.BOLT_BODY)
        for _ in range(20):
            if C.BOLT_BODY in self.sim.attached_bodies():
                log.info("bolt attached (weld active)")
                return
            time.sleep(0.2)
        raise StageError("bolt weld did not activate")

    def detach_bolt(self) -> None:
        self.sim.detach_from_gripper(C.BOLT_BODY)
        log.info("bolt detached")

    def move_l(self, pos, rot, vel: float = 0.1, timeout_wall: float = 400.0) -> None:
        self.check_target(pos)
        self.use_mode(flexivrdk.Mode.NRT_PRIMITIVE_EXECUTION)
        self._apply_velocity_scale()
        target = flexivrdk.Coord(
            [float(v) for v in pos], euler_deg(rot), ["WORLD", "WORLD_ORIGIN"]
        )
        self.robot.ExecutePrimitive(
            "MoveL",
            {
                "target": target,
                "vel": float(vel),
                "zoneRadius": "Z0",
                "targetTolerLevel": 3,
                "acc": 1.5,
                "angVel": 150.0,
                "jerk": 50,
                "enableFixRefJntPos": False,
                "refJntPos": flexivrdk.JPos([0, -40, 0, 90, 0, 40, 0]),
                "configOptObj": [0, 0, 0.5],
                "enableSixAxisJntCtrl": False,
                "enableNullspaceTraj": False,
            },
        )
        deadline = time.time() + timeout_wall
        while time.time() < deadline:
            time.sleep(0.1)
            self.wait_connected()
            if self.robot.fault():
                raise StageError("robot fault during MoveL")
            if self.robot.primitive_states().get("reachedTarget"):
                self._recover_count = 0
                return
        raise StageError("MoveL timed out")

    def begin_cart(
        self,
        force_z: bool,
        vel_limits=(0.1, 0.1, 0.02),
        k_scale=(1.0,) * 6,
        axes=None,
        label: str = "",
    ) -> None:
        """Enter Cartesian motion-force control.

        ``axes`` overrides the default z-only force axes. ``label`` names the stage in the
        wrench envelope (probe, insert, ...), so that the phases can be told apart later.
        """
        self.use_mode(flexivrdk.Mode.NRT_CARTESIAN_MOTION_FORCE)
        robot = self.robot
        robot.SetForceControlFrame(flexivrdk.CoordType.WORLD)
        axes = [False, False, bool(force_z), False, False, False] if axes is None else [bool(a) for a in axes]
        robot.SetForceControlAxis(
            axes,
            list(vel_limits),
        )
        nominal = [float(v) for v in robot.info().K_x_nom]
        robot.SetCartesianImpedance([k * s for k, s in zip(nominal, k_scale)])
        self.in_cart = True
        self.force_axes = list(axes)
        self.vel_limits = [float(value) for value in vel_limits]

        # Controller-level saturation of the contact wrench for the motion-controlled part.
        # It sits above the working envelope, so it only clips abnormal contact; without it
        # the 50 Hz poll in check_sample() would be the only guard.
        self.contact_limit_active = False
        if any(axes[3:]):
            log.warning("rotational axes force-controlled: SetMaxContactWrench not applicable, skipped")
        else:
            self._set_contact_wrench_limit(robot)

        self._close_phase()
        self._phase_no += 1
        self._phase = {"index": self._phase_no, "label": label, "f": [], "m": []}

    def _set_contact_wrench_limit(self, robot) -> None:
        """Send the controller-level limit, with one retry for the mode-switch race.

        use_mode() already waits MODE_SETTLE_S after a switch, but Studio has been seen to
        answer "switched" about 1.5 ms before the mode really changed (report 2.8). A refusal
        right after the switch gets one more try; a second refusal ends the stage.
        """
        limit = [float(v) for v in C.MAX_CONTACT_WRENCH]
        for attempt in (1, 2):
            try:
                robot.SetMaxContactWrench(limit)
            except Exception as exc:
                if attempt == 1:
                    log.warning("SetMaxContactWrench refused, retrying after MODE_SETTLE_S: %s", exc)
                    time.sleep(C.MODE_SETTLE_S)
                    continue
                raise StageError("failed to set contact wrench limit: %s" % exc)
            self.contact_limit_active = True
            log.info("contact wrench limit [N, Nm] = %s", limit)
            return

    def send(self, pos, quat, wrench=None, max_lin: float = 0.05, max_ang: float = 0.5) -> None:
        self.check_target(pos)
        self.robot.SendCartesianMotionForce(
            [float(v) for v in list(pos) + list(quat)],
            [float(v) for v in (wrench if wrench is not None else [0.0] * 6)],
            [0.0] * 6,
            float(max_lin),
            float(max_ang),
        )

    def press_wrench(self, force_n: float) -> list[float]:
        return [0.0, 0.0, float(self.base[2] + force_n), 0.0, 0.0, 0.0]

    def hold(self, seconds: float, wrench=None) -> None:
        for snap, _ in self.sim_loop(seconds):
            self.send(snap.pos, snap.quat, wrench)

    def end_cart(self) -> None:
        self._close_phase()
        if not self.in_cart:
            return
        self.hold(0.5, [0.0, 0.0, float(self.base[2]), 0.0, 0.0, 0.0])
        self.robot.SetForceControlAxis([False] * 6, [0.1, 0.1, 0.1])
        self.robot.SetCartesianImpedance([float(v) for v in self.robot.info().K_x_nom])
        self.hold(0.3)
        self.in_cart = False
        self.contact_limit_active = False

    def retreat_up(self, dz: float = 0.03) -> None:
        if self.robot.fault():
            # After a recovery nothing is where the stage left it: re-measure before moving.
            self.recover_fault()
            self.measure_baseline()
        else:
            try:
                self.end_cart()
            except Exception as exc:
                log.warning("end_cart failed during retreat: %s", exc)
                self.in_cart = False
        snap = self.snap()
        self.move_l([snap.pos[0], snap.pos[1], snap.pos[2] + dz], snap.rot, vel=0.03)

    def safe_status_summary(self) -> str:
        """Best-effort one-line robot state for abort logging; never raises."""
        robot = self.robot
        if robot is None:
            return "robot=None (not connected)"

        def _read(attr: str, label: str) -> str:
            try:
                val = getattr(robot, attr)()
                return "%s=%s" % (label, getattr(val, "name", val))
            except Exception as exc:
                return "%s=<error: %s>" % (label, exc)

        return ", ".join(
            (
                _read("connected", "connected"),
                _read("fault", "fault"),
                _read("mode", "mode"),
                _read("operational_status", "status"),
            )
        )

    def can_retreat(self) -> bool:
        """True only when the robot is connected, not faulted, and in READY state."""
        robot = self.robot
        if robot is None:
            return False
        try:
            if not robot.connected():
                return False
            if robot.fault():
                return False
            if robot.operational_status() != READY:
                return False
        except Exception as exc:
            log.warning("robot state check failed: %s", exc)
            return False
        return True

    def shutdown(self) -> None:
        if self.robot is not None:
            try:
                self.robot.SwitchMode(flexivrdk.Mode.IDLE)
            except Exception as exc:
                log.warning("SwitchMode(IDLE) failed: %s", exc)
        close_sim = getattr(self.sim, "close", None)
        if callable(close_sim):
            try:
                close_sim()
            except Exception as exc:
                log.warning("sim.close() failed: %s", exc)
        self.write_envelope()
