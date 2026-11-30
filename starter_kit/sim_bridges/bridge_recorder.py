"""Physics-synchronous recorder for the external MuJoCo co-simulation.

``robot.states()`` is not a 1 kHz channel: its stream updates at roughly 330 Hz. This recorder
therefore captures the bridge's control inputs and MuJoCo truth on the physics thread, one row
per ``mj_step`` (2 kHz sim time); ``recorder.write_1khz()`` decimates the file to exact 1 kHz.
Each row carries the age and repeat count of the latest Studio command.
"""

from __future__ import annotations

import json
import threading
import time
from pathlib import Path

import mujoco
import numpy as np

TCP_OFFSET_M = 0.004
GRIPPER_ROOT_BODY = "grav_base_link"
BOLT_BODY = "hex_bolt"

SAMPLE_FIELDS = (
    ("q", 7, "f4"),
    ("dq", 7, "f4"),
    ("tau_cmd", 7, "f4"),
    ("qfrc_constraint", 7, "f4"),
    ("tcp_pos", 3, "f4"),
    ("tcp_quat", 4, "f4"),
    ("wrench_truth", 6, "f4"),
    ("bolt_pos", 3, "f4"),
    ("bolt_quat", 4, "f4"),
    ("gripper_width", 1, "f4"),
    ("ncon_tool", 1, "i4"),
    ("f_contact_max", 1, "f4"),
)
META_FIELDS = (
    ("t_wall", "f8"),
    ("t_sim", "f8"),
    ("sample_index", "i8"),
    ("latest_command_index", "i8"),
    ("command_age_s", "f8"),
    ("command_repeats", "i8"),
    ("command_is_local", "?"),
)
EVENT_FIELDS = (
    ("event_t_wall", "f8"),
    ("event_t_sim", "f8"),
    ("event_sample_index", "i8"),
    ("event_label", "U64"),
)

IDLE, RECORDING, STOPPED, SAVING = "idle", "recording", "stopped", "saving"

LIVE_STRIDE = 2  # live file keeps every 2nd physics row: 2 kHz -> 1 kHz
LIVE_ALIGN_ROWS = 20  # live window start is a multiple of this many live rows (the monitor's chart stride)


def tool_body_ids(model: mujoco.MjModel, root: str = GRIPPER_ROOT_BODY) -> frozenset[int]:
    """Ids of the gripper root and every body below it in the tree."""
    root_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, root)
    if root_id < 0:
        return frozenset()
    ids = {root_id}
    for body_id in range(model.nbody):
        parent_id = int(model.body_parentid[body_id])
        while parent_id > 0:
            if parent_id == root_id:
                ids.add(body_id)
                break
            parent_id = int(model.body_parentid[parent_id])
    return frozenset(ids)


def contact_wrench(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    tool_bodies: set[int],
    point: np.ndarray,
) -> tuple[np.ndarray, int, float]:
    """External wrench on tool bodies, expressed in world coordinates at ``point``."""
    wrench = np.zeros(6)
    n_tool = 0
    f_max = 0.0
    force = np.zeros(6)
    for contact_index in range(data.ncon):
        contact = data.contact[contact_index]
        body1 = int(model.geom_bodyid[contact.geom1])
        body2 = int(model.geom_bodyid[contact.geom2])
        tool1 = body1 in tool_bodies
        tool2 = body2 in tool_bodies
        if tool1 == tool2:
            continue
        mujoco.mj_contactForce(model, data, contact_index, force)
        force_world = contact.frame.reshape(3, 3).T @ force[:3]
        force_tool = force_world if tool2 else -force_world
        n_tool += 1
        f_max = max(f_max, abs(float(force[0])))
        wrench[:3] += force_tool
        wrench[3:] += np.cross(contact.pos - point, force_tool)
    return wrench, n_tool, f_max


def capture_bridge_snapshot(bridge) -> dict:
    """Capture MuJoCo state and contact wrench as an immutable snapshot.

    Must run on the physics thread right after ``mj_step``: reading ``data.contact`` from
    another thread races with ``mj_step`` resetting ``data.ncon`` (observed as ``IndexError``).
    """
    model, data = bridge.model, bridge.data
    site = getattr(bridge, "tcp_site_id", None)
    if site is None or site < 0:
        raise RuntimeError("tcp_site_id missing")
    matrix = data.site_xmat[site].reshape(3, 3)
    tcp = (data.site_xpos[site] - TCP_OFFSET_M * matrix[:, 2]).copy()
    quat = np.zeros(4, dtype=np.float64)
    mujoco.mju_mat2Quat(quat, matrix.ravel())
    bolt_body_id = getattr(bridge, "bolt_body_id", -1)
    has_bolt = bolt_body_id is not None and bolt_body_id >= 0
    tool_bodies = set(bridge.tool_body_ids)
    if has_bolt and BOLT_BODY in bridge.attached_bodies:
        tool_bodies.add(bolt_body_id)
    wrench, n_tool, f_max = contact_wrench(model, data, tool_bodies, tcp)
    if has_bolt:
        bolt_pos = data.xpos[bolt_body_id].copy()
        bolt_quat = data.xquat[bolt_body_id].copy()
    else:
        bolt_pos = np.full(3, np.nan, dtype=np.float64)
        bolt_quat = np.full(4, np.nan, dtype=np.float64)
    return {
        "t_sim": float(data.time),
        "q": data.qpos[bridge.dofadr].copy(),
        "dq": data.qvel[bridge.dofadr].copy(),
        "tau_cmd": data.ctrl[bridge.arm_act_ids].copy(),
        "qfrc_constraint": data.qfrc_constraint[bridge.dofadr].copy(),
        "tcp_pos": tcp,
        "tcp_quat": quat,
        "wrench_truth": wrench,
        "bolt_pos": bolt_pos,
        "bolt_quat": bolt_quat,
        "gripper_width": float(bridge.gripper_width_cmd),
        "ncon_tool": int(n_tool),
        "f_contact_max": float(f_max),
        "studio_command_wall": bridge._studio_command_wall,
        "studio_command_repeat_count": int(bridge._studio_command_repeat_count),
        "studio_command_is_local": bool(bridge._studio_command_is_local),
    }


class BridgeRecorder:
    """Bounded-buffer recorder fed by ``record_step()`` once per physics step; saves in the background.

    While recording, a background thread rewrites ``<out>.live.npz`` every ``live_period_s``
    with the last ``live_window_s`` seconds at ``physics_hz / LIVE_STRIDE`` (same fields as the
    final file, all events), so a monitor can follow the run. It is removed once the final
    file is saved. ``live_period_s = 0`` turns it off.
    """

    def __init__(
        self,
        physics_hz: int,
        max_seconds: float = 1200.0,
        logger=None,
        live_period_s: float = 1.0,
        live_window_s: float = 70.0,
    ) -> None:
        self.physics_hz = int(physics_hz)
        self.sample_hz = float(self.physics_hz)
        self.capacity = int(self.sample_hz * max_seconds)
        self.logger = logger
        self.live_period_s = float(live_period_s)
        self.live_window_s = float(live_window_s)
        self.state = IDLE
        self.out_path: Path | None = None
        self.saved_path: Path | None = None
        self.error: str | None = None
        self.n = 0
        self.missed_slots = 0
        self.overrun = 0
        self.t_wall_span: float | None = None
        self._buffers: dict[str, np.ndarray] = {}
        self._stop_requested = False
        self._save_thread: threading.Thread | None = None
        self._live_thread: threading.Thread | None = None
        self._live_stop = threading.Event()
        self._meta: dict = {}
        self._events: list[tuple[float, float, int, str]] = []
        self._state_lock = threading.Lock()
        self._write_lock = threading.Lock()
        self._event_lock = threading.Lock()

    def _allocate(self) -> None:
        self._buffers = {name: np.empty(self.capacity, dtype=dtype) for name, dtype in META_FIELDS}
        self._buffers.update(
            {name: np.empty((self.capacity, width), dtype=dtype) for name, width, dtype in SAMPLE_FIELDS}
        )

    def start(self, out_path: Path, meta: dict | None = None) -> dict:
        out_path = Path(out_path).expanduser().resolve()
        with self._state_lock:
            if self.state in (RECORDING, SAVING):
                raise RuntimeError(f"recorder is {self.state}; stop and wait for the file first")
            out_path.parent.mkdir(parents=True, exist_ok=True)
            self.out_path = out_path
            self.saved_path = None
            self.error = None
            self.n = 0
            self.missed_slots = 0
            self.overrun = 0
            self.t_wall_span = None
            self._stop_requested = False
            with self._event_lock:
                self._events = []
            self._allocate()
            self._meta = dict(meta or {})
            self.state = RECORDING
            status = self._status_locked()
        if self.live_period_s > 0.0:
            self._live_stop = threading.Event()
            self._live_thread = threading.Thread(
                target=self._live_loop, args=(self._live_stop,), name="recorder-live", daemon=True
            )
            self._live_thread.start()
        self._log("info", f"recording -> {out_path} ({self.sample_hz:.0f} Hz physics-sync)")
        return status

    def stop(self) -> dict:
        with self._state_lock:
            if self.state != RECORDING:
                return self._status_locked()
            self._stop_requested = True
        self._live_stop.set()
        with self._write_lock:
            with self._state_lock:
                if self.state not in (RECORDING, STOPPED):
                    return self._status_locked()
                self.t_wall_span = self._span()
                self.state = SAVING
                self._save_thread = threading.Thread(target=self._save, name="recorder-save", daemon=True)
                self._save_thread.start()
                return self._status_locked()

    def _span(self) -> float | None:
        if self.n < 2 or "t_wall" not in self._buffers:
            return self.t_wall_span
        values = self._buffers["t_wall"][: self.n]
        return float(values[-1] - values[0])

    def mark(self, label: str, *, cycle: int, t_sim: float) -> None:
        label = str(label)[:64]
        with self._event_lock:
            if self.n:
                sample_index = self.n - 1
            elif "t_wall" in self._buffers:
                sample_index = 0
            else:
                sample_index = -1
            self._events.append((time.time(), float(t_sim), int(sample_index), label))

    def _status_locked(self) -> dict:
        span = self._span() if self.state == RECORDING else self.t_wall_span
        with self._event_lock:
            n_events = len(self._events)
        return {
            "state": self.state,
            "n": self.n,
            "n_events": n_events,
            "missed_slots": self.missed_slots,
            "wall_span_s": None if span is None else round(span, 3),
            "out_path": str(self.out_path) if self.out_path else None,
            "saved_path": str(self.saved_path) if self.saved_path else None,
            "error": self.error,
        }

    def status(self) -> dict:
        with self._state_lock:
            return self._status_locked()

    def _write_snapshot(self, index: int, sample_wall: float, snap: dict) -> None:
        buffer = self._buffers
        cmd_wall = snap["studio_command_wall"]
        command_age = 0.0 if cmd_wall is None else sample_wall - cmd_wall
        buffer["t_wall"][index] = sample_wall
        buffer["t_sim"][index] = snap["t_sim"]
        buffer["sample_index"][index] = index
        buffer["latest_command_index"][index] = index if cmd_wall is None else -1
        buffer["command_age_s"][index] = command_age
        buffer["command_repeats"][index] = snap["studio_command_repeat_count"]
        buffer["command_is_local"][index] = snap["studio_command_is_local"]

        buffer["q"][index] = snap["q"]
        buffer["dq"][index] = snap["dq"]
        buffer["tau_cmd"][index] = snap["tau_cmd"]
        buffer["qfrc_constraint"][index] = snap["qfrc_constraint"]
        buffer["tcp_pos"][index] = snap["tcp_pos"]
        buffer["tcp_quat"][index] = snap["tcp_quat"]
        buffer["wrench_truth"][index] = snap["wrench_truth"]
        buffer["bolt_pos"][index] = snap["bolt_pos"]
        buffer["bolt_quat"][index] = snap["bolt_quat"]
        buffer["gripper_width"][index] = snap["gripper_width"]
        buffer["ncon_tool"][index] = snap["ncon_tool"]
        buffer["f_contact_max"][index] = snap["f_contact_max"]

    def record_step(self, bridge) -> None:
        """Synchronous physics-thread capture: one exact sample per physics step (zero cross-thread race)."""
        if self.state != RECORDING or self._stop_requested:
            return
        with self._write_lock:
            if self.state != RECORDING or self._stop_requested:
                return
            try:
                if self.n >= self.capacity:
                    self.overrun += 1
                    return
                snap = capture_bridge_snapshot(bridge)
                self._write_snapshot(self.n, time.time(), snap)
                self.n += 1
            except Exception as exc:
                err = f"{type(exc).__name__}: {exc}"
                with self._state_lock:
                    self.error = err
                    self.state = STOPPED
                self._log("warn", f"recording stopped: {err}")

    def _save(self) -> None:
        temporary: Path | None = None
        if self._live_thread is not None:
            self._live_thread.join(timeout=10.0)
            self._live_thread = None
        with self._state_lock:
            self.state = SAVING
            out_path = self.out_path
            n = self.n
            buffers = self._buffers
            missed_slots = self.missed_slots
            overrun = self.overrun
            raw_meta = dict(self._meta)
        try:
            if out_path is None:
                raise RuntimeError("output path is not set")
            arrays = {name: values[:n].copy() for name, values in buffers.items()}
            with self._event_lock:
                events = list(self._events)
            event_array = np.array(events, dtype=[(name, dtype) for name, dtype in EVENT_FIELDS])
            for name, _ in EVENT_FIELDS:
                arrays[name] = event_array[name]
            safe_user_meta = {
                k: v for k, v in raw_meta.items() if not str(k).startswith("_")
            }
            reserved_meta = {
                "source": "bridge_physics_sync",
                "sample_hz": self.sample_hz,
                "sample_period_s": 1.0 / self.sample_hz,
                "physics_hz": self.physics_hz,
                "n": n,
                "n_events": len(events),
                "missed_slots": missed_slots,
                "overrun": overrun,
                "fields": [name for name, _, _ in SAMPLE_FIELDS]
                + [name for name, _ in META_FIELDS]
                + [name for name, _ in EVENT_FIELDS],
                "tcp_offset_m": TCP_OFFSET_M,
                "written": time.strftime("%Y-%m-%d %H:%M:%S"),
            }
            meta = {**safe_user_meta, **reserved_meta}
            arrays["meta"] = np.array(json.dumps(meta, ensure_ascii=False))
            temporary = out_path.with_name(out_path.name + ".part")
            with open(temporary, "wb") as file_handle:
                np.savez_compressed(file_handle, **arrays)
            temporary.replace(out_path)
            with self._state_lock:
                self.saved_path = out_path
            self._live_path(out_path).unlink(missing_ok=True)
            self._log("info", f"recording saved: {out_path} ({n} samples)")
        except Exception as exc:
            if temporary is not None:
                try:
                    temporary.unlink(missing_ok=True)
                except OSError:
                    pass
            err = f"save failed: {exc}"
            with self._state_lock:
                self.error = err
            self._log("error", err)
        finally:
            with self._state_lock:
                self._buffers = {}
                with self._event_lock:
                    self._events = []
                self.state = IDLE

    @staticmethod
    def _live_path(out_path: Path) -> Path:
        return out_path.with_name(out_path.stem + ".live.npz")

    def _live_loop(self, stop: threading.Event) -> None:
        while not stop.wait(self.live_period_s):
            if self.state != RECORDING:
                return
            try:
                self._write_live()
            except Exception as exc:
                self._log("warn", f"live snapshot failed: {type(exc).__name__}: {exc}")

    def _write_live(self) -> None:
        """Write the tail of the buffer to the live file.

        Rows below ``self.n`` are complete and never rewritten, so they are copied without
        taking ``_write_lock``; the physics thread is not blocked. The window start is aligned
        so the same wall time lands on the same row stride from one snapshot to the next.
        """
        buffers = self._buffers
        n = self.n
        out_path = self.out_path
        if not buffers or out_path is None or n < LIVE_STRIDE:
            return
        first = max(0, n - int(self.live_window_s * self.sample_hz))
        first -= first % (LIVE_STRIDE * LIVE_ALIGN_ROWS)
        arrays = {name: values[first:n:LIVE_STRIDE].copy() for name, values in buffers.items()}
        with self._event_lock:
            events = list(self._events)
        event_array = np.array(events, dtype=[(name, dtype) for name, dtype in EVENT_FIELDS])
        for name, _ in EVENT_FIELDS:
            arrays[name] = event_array[name]
        meta = {
            **{k: v for k, v in self._meta.items() if not str(k).startswith("_")},
            "source": "bridge_physics_sync_live",
            "live": True,
            "sample_hz": self.sample_hz / LIVE_STRIDE,
            "physics_hz": self.physics_hz,
            "n": int(len(arrays["t_wall"])),
            "n_total": n,
            "t_wall_start": float(buffers["t_wall"][0]),
            "n_events": len(events),
            "written": time.strftime("%Y-%m-%d %H:%M:%S"),
        }
        arrays["meta"] = np.array(json.dumps(meta, ensure_ascii=False))
        live_path = self._live_path(out_path)
        temporary = live_path.with_name(live_path.name + ".part")
        with open(temporary, "wb") as file_handle:
            np.savez(file_handle, **arrays)
        temporary.replace(live_path)

    def _log(self, level: str, message: str) -> None:
        if self.logger is not None:
            getattr(self.logger, level)(message)
        else:
            print(f"[{level}] {message}")
