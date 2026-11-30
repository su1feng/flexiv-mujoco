#!/usr/bin/env python3
"""Offline tests for the Part 3 recorder (no Studio, no bridge process).

    cd starter_kit && python3 ../scripts/test_capture.py

Covers the things that would silently corrupt a recording:
  * sign and frame of the contact wrench (box on a plane must read +m g in z, both geom orders)
  * tool body set from the body tree
  * BridgeRecorder lifecycle: buffer shapes, stop -> background save -> idle, restart while
    saving is refused, a full buffer stops counting instead of crashing, physics-synchronous
    2 kHz capture decimated to 1 kHz, meta sanitization, and concurrent physics/IPC access
  * RdkCapture: duplicate timestamps, backward timestamps and gaps are counted, kept
    samples are strictly increasing, saved fields and stats are consistent
"""

from __future__ import annotations

import json
import socket
import sys
import tempfile
import threading
import time
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
for p in (ROOT / "starter_kit", ROOT / "starter_kit" / "sim_bridges"):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

from bridge_ipc import BridgeIpcClient, BridgeIpcServer  # noqa: E402
from bridge_recorder import contact_wrench, tool_body_ids  # noqa: E402
from bridge_recorder import BridgeRecorder, IDLE, RECORDING, SAVING, STOPPED  # noqa: E402
from recorder import RdkCapture, rate_stats, recording_stats, write_1khz  # noqa: E402


def box_scene(box_first: bool) -> mujoco.MjModel:
    plane = '<geom name="plane" type="plane" size="1 1 0.1"/>'
    box = (
        '<body name="box" pos="0 0 0.05"><freejoint/>'
        '<geom name="boxg" type="box" size="0.05 0.05 0.05" mass="0.175"/></body>'
    )
    world = box + plane if box_first else plane + box
    return mujoco.MjModel.from_xml_string(f"<mujoco><option timestep='0.001'/><worldbody>{world}</worldbody></mujoco>")


def test_contact_wrench_sign() -> None:
    mass_g = 0.175 * 9.81
    for box_first in (False, True):
        m = box_scene(box_first)
        d = mujoco.MjData(m)
        for _ in range(3000):
            mujoco.mj_step(m, d)
        box = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "box")
        wrench, n_tool, f_max = contact_wrench(m, d, {box}, np.array(d.xpos[box]))
        assert n_tool == 4, n_tool
        assert abs(wrench[2] - mass_g) < 1e-2, wrench
        assert abs(wrench[0]) < 1e-6 and abs(wrench[1]) < 1e-6, wrench
        assert abs(f_max - mass_g / 4) < 1e-2, f_max
        assert np.abs(wrench[3:]).max() < 1e-3, wrench[3:]  # expressed at the box centre: ~0 torque
    wrench, n_tool, _ = contact_wrench(m, d, {999}, np.zeros(3))
    assert n_tool == 0 and np.all(wrench == 0)


def test_tool_body_ids() -> None:
    xml = """
    <mujoco><worldbody>
      <body name="link7"><body name="grav_base_link"><body name="left_finger_tip"/></body></body>
      <body name="other"/>
    </worldbody></mujoco>"""
    m = mujoco.MjModel.from_xml_string(xml)
    name = lambda i: mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, i)
    ids = tool_body_ids(m, "grav_base_link")
    assert sorted(name(i) for i in ids) == ["grav_base_link", "left_finger_tip"], ids
    assert tool_body_ids(m, "missing") == frozenset()


ARM_XML = """
<mujoco>
  <option timestep="0.0005"/>
  <worldbody>
    <body name="link1" pos="0 0 0.1"><joint name="joint1" axis="0 0 1"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/>
      <body name="link2" pos="0 0 0.1"><joint name="joint2" axis="0 1 0"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/>
        <body name="link3" pos="0 0 0.1"><joint name="joint3" axis="0 1 0"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/>
          <body name="link4" pos="0 0 0.1"><joint name="joint4" axis="0 0 1"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/>
            <body name="link5" pos="0 0 0.1"><joint name="joint5" axis="0 1 0"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/>
              <body name="link6" pos="0 0 0.1"><joint name="joint6" axis="0 1 0"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/>
                <body name="link7" pos="0 0 0.1"><joint name="joint7" axis="0 0 1"/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/>
                  <site name="tcp" pos="0 0 0.2"/>
                  <body name="grav_base_link" pos="0 0 0.2"><geom name="finger" type="box" size="0.01 0.01 0.01"/></body>
                </body>
              </body>
            </body>
          </body>
        </body>
      </body>
    </body>
    <body name="table"><geom name="top" type="box" pos="0 0 0" size="0.5 0.5 0.01"/></body>
    <body name="hex_bolt" pos="0 0 1"><freejoint/><geom type="box" size="0.01 0.01 0.01"/></body>
  </worldbody>
  <actuator><motor name="joint1" joint="joint1"/><motor name="joint2" joint="joint2"/><motor name="joint3" joint="joint3"/>
  <motor name="joint4" joint="joint4"/><motor name="joint5" joint="joint5"/><motor name="joint6" joint="joint6"/><motor name="joint7" joint="joint7"/></actuator>
</mujoco>"""


class FakeBridge:
    """Just the attributes capture_bridge_snapshot() reads, backed by a real MjModel/MjData."""

    def __init__(self) -> None:
        self.model = mujoco.MjModel.from_xml_string(ARM_XML)
        self.data = mujoco.MjData(self.model)
        self.dofadr = np.arange(7)
        self.arm_act_ids = np.arange(7)
        self.tcp_site_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SITE, "tcp")
        self.bolt_body_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, "hex_bolt")
        self.tool_body_ids = tool_body_ids(self.model)
        self.attached_bodies: tuple[str, ...] = ()
        self.gripper_width_cmd = 0.1
        self.servo_cycle = 0
        self._studio_command_wall = None
        self._studio_command_repeat_count = 0
        self._studio_command_is_local = False
        mujoco.mj_forward(self.model, self.data)

    def step(self) -> None:
        mujoco.mj_step(self.model, self.data)
        self.servo_cycle += 1


def test_bridge_recorder_lifecycle() -> None:
    bridge = FakeBridge()
    rec = BridgeRecorder(physics_hz=2000, max_seconds=0.04)  # capacity 80 samples
    assert rec.status()["state"] == IDLE
    with tempfile.TemporaryDirectory() as tmp:
        out = Path(tmp) / "nested" / "rec_test_sim.npz"
        rec.start(out, meta={"robot_sn": "test"})
        assert rec.state == RECORDING
        try:
            rec.start(out)
            raise AssertionError("start while recording must be refused")
        except RuntimeError:
            pass
        for _ in range(50):
            bridge.step()
            rec.record_step(bridge)
        assert rec.n == 50, rec.n
        assert rec.status()["n"] == rec.n
        for _ in range(45):
            bridge.step()
            rec.record_step(bridge)
        assert rec.n == 80, rec.n
        assert rec.overrun == 15, rec.overrun
        rec.mark("stage:grasp:start", cycle=10, t_sim=0.005)
        rec.mark("stage:grasp:done", cycle=80, t_sim=0.040)
        st = rec.stop()
        assert st["state"] in (SAVING, IDLE), st
        if rec.state == SAVING:
            try:
                rec.start(out)
                raise AssertionError("start while saving must be refused")
            except RuntimeError:
                pass
        rec._save_thread.join(timeout=30)
        assert rec.state == IDLE and rec.saved_path == out, rec.status()
        with np.load(out) as z:
            names = set(z.files)
            for f in ("q", "dq", "tau_cmd", "qfrc_constraint", "tcp_pos", "tcp_quat", "wrench_truth",
                      "bolt_pos", "bolt_quat", "gripper_width", "ncon_tool", "f_contact_max",
                      "t_wall", "t_sim", "sample_index", "latest_command_index", "command_age_s",
                      "command_repeats", "command_is_local", "meta"):
                assert f in names, f
            assert z["q"].shape == (80, 7) and z["tcp_quat"].shape == (80, 4) and z["sample_index"].shape == (80,)
            assert np.all(np.diff(z["sample_index"]) == 1)
            assert list(z["event_label"]) == ["stage:grasp:start", "stage:grasp:done"]
            assert list(z["event_sample_index"]) == [79, 79]
            assert np.all(np.diff(z["t_wall"]) >= 0)
            assert z["tcp_pos"].shape == (80, 3)
            meta = json.loads(str(z["meta"]))
            assert meta["physics_hz"] == 2000 and meta["robot_sn"] == "test" and meta["n"] == 80
            assert meta["sample_hz"] == 2000.0
            assert meta["n_events"] == 2
            assert abs(z["tcp_pos"][0][2] - (0.7 + 0.2 - 0.004)) < 1e-6, z["tcp_pos"][0]  # site minus 4 mm along tool z
        assert not out.with_name(out.name + ".part").exists()

        khz = Path(tmp) / "rec_test_1khz.npz"
        stats = write_1khz(out, khz, target_hz=1000)
        with np.load(khz, allow_pickle=False) as z:
            assert z["q"].shape == (40, 7) and z["t_wall"].shape == (40,)
            assert list(z["event_label"]) == ["stage:grasp:start", "stage:grasp:done"]
            meta = json.loads(str(z["meta"]))
            assert meta["source"] == "bridge_1khz" and meta["decimation"] == 2
        assert stats["target_rate_hz"] == 1000.0 and stats["stride"] == 2 and stats["n"] == 40
        quality = recording_stats(out)
        assert quality["n"] == 80 and quality["physics_hz"] == 2000


class FakeStates:
    def __init__(self, ts: float) -> None:
        self.timestamp = (int(ts), int(round((ts - int(ts)) * 1e9)))
        self.q = [0.0] * 7
        self.dq = [0.0] * 7
        self.tau = [0.0] * 7
        self.tau_ext = [0.0] * 7
        self.tcp_pose = [0.0] * 7
        self.tcp_vel = [0.0] * 6
        self.ext_wrench_in_world = [0.0] * 6


class FakeMode:
    def __init__(self, name: str) -> None:
        self.name = name


class FakeRobot:
    def __init__(self, sequence: list[float]) -> None:
        self.sequence = list(sequence)
        self.calls = 0

    def states(self) -> FakeStates:
        ts = self.sequence[min(self.calls, len(self.sequence) - 1)]
        self.calls += 1
        return FakeStates(ts)

    def mode(self) -> FakeMode:
        return FakeMode("NRT_PRIMITIVE_EXECUTION")

    def operational_status(self) -> FakeMode:
        return FakeMode("READY")

    def connected(self) -> bool:
        return True


def test_rdk_capture() -> None:
    base = 1_700_000_000.0
    seq = [base + 0.003 * i for i in range(50)]
    seq[10] = seq[9]  # duplicate
    seq.insert(20, base + 0.003 * 5)  # backward by 45 ms (< threshold 50 ms): dropped, counted
    seq.insert(30, base - 1.0)  # backward by ~1 s: dropped and logged as a jump
    seq.append(base + 0.5)  # forward gap at the end: kept, logged
    cap = RdkCapture(lambda: FakeRobot(seq), poll_interval_s=0.0, status_hz=1e9)
    cap.connect(attempts=1, gap_s=0.0)
    for _ in range(len(seq)):
        cap.poll_once()
    kept = [r[0] for r in cap.rows]
    assert cap.polls == len(seq)
    assert cap.duplicates == 1, cap.duplicates
    assert cap.backwards == 2, cap.backwards
    assert all(b > a for a, b in zip(kept, kept[1:])), "kept timestamps must strictly increase"
    kinds = sorted(e["kind"] for e in cap.jump_events)
    assert kinds == ["backward", "gap"], cap.jump_events
    assert len(cap.status) >= 1
    with tempfile.TemporaryDirectory() as tmp:
        path = Path(tmp) / "rec_test_rdk.npz"
        st = cap.save(path, meta={"robot_sn": "test"})
        with np.load(path) as z:
            for f in ("t_robot", "t_wall", "q", "dq", "tau", "tau_ext", "tcp_pose", "tcp_vel", "ext_wrench_in_world", "status_mode", "meta"):
                assert f in z.files, f
            assert z["q"].shape == (len(kept), 7) and z["tcp_vel"].shape == (len(kept), 6)
            meta = json.loads(str(z["meta"]))
            assert meta["stats"]["duplicates"] == 1 and meta["stats"]["backwards"] == 2
        assert st["n"] == len(kept) and st["backwards"] == 2 and st["path"] == str(path) and st["bytes"] > 0
        assert st["rate_hz"] is not None and st["dt_wall_ms"]["p50"] is not None


def test_connect_retry() -> None:
    attempts = {"n": 0}

    def factory():
        attempts["n"] += 1
        if attempts["n"] < 3:
            raise RuntimeError("Failed to sync RDK server version")
        return FakeRobot([1.0])

    cap = RdkCapture(factory, poll_interval_s=0.0)
    st = cap.connect(attempts=10, gap_s=0.0)
    assert attempts["n"] == 3 and st["connected"] is True
    try:
        def always_fail():
            raise RuntimeError("Failed to connect")
        RdkCapture(always_fail, poll_interval_s=0.0).connect(attempts=2, gap_s=0.0)
        raise AssertionError("must raise")
    except ConnectionError:
        pass


class FakeIpcBridge:
    """Minimal bridge implementing the BridgeIpcServer GraspBridge protocol."""

    def __init__(self, *, big_blob: str = "") -> None:
        self._attached: tuple[str, ...] = ()
        self._positions: dict[str, list[float]] = {"hex_bolt_free": [0.4, 0.3, 0.02]}
        self.big_blob = big_blob
        self.last_meta: dict | None = None

    def attach_to_gripper(self, body_name: str = "hex_bolt") -> None:
        self._attached = (body_name,)

    def detach_from_gripper(self, body_name: str | None = None) -> None:
        self._attached = ()

    def reset_free_body(self, body_name: str = "hex_bolt") -> None:
        pass

    def start_recording(self, out_path: str, meta: dict | None = None) -> dict:
        self.last_meta = dict(meta or {})
        return {"state": "recording", "out_path": out_path}

    def stop_recording(self) -> dict:
        return {"state": "saving"}

    def record_status(self) -> dict:
        return {"state": "idle"}

    def mark_event(self, label: str) -> dict:
        return {"label": label}

    def bridge_info(self) -> dict:
        return {"physics_hz": 2000, "command_wait_ms": 100, "blob": self.big_blob}

    @property
    def attached_bodies(self) -> tuple[str, ...]:
        return self._attached

    @property
    def free_body_pos(self) -> dict[str, list[float]]:
        return self._positions


def test_bridge_ipc_resilience() -> None:
    big_blob = "X" * 20_000  # > 8192 bytes response payload
    fake = FakeIpcBridge(big_blob=big_blob)
    with tempfile.TemporaryDirectory() as tmp:
        sock_path = Path(tmp) / "test_bridge.sock"
        server = BridgeIpcServer(sock_path, fake)
        server.start()
        try:
            deadline = time.monotonic() + 2.0
            while not sock_path.is_socket() and time.monotonic() < deadline:
                time.sleep(0.01)
            assert sock_path.is_socket(), "IPC server failed to bind socket"

            # 1. Malformed JSON must return an error response and NOT kill the server.
            with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as raw:
                raw.settimeout(2.0)
                raw.connect(str(sock_path))
                raw.sendall(b"{not valid json")
                raw.shutdown(socket.SHUT_WR)
                err_resp = json.loads(raw.recv(4096).decode("utf-8"))
            assert err_resp.get("ok") is False and "error" in err_resp, err_resp

            # 2. Normal request after malformed JSON proves server stayed alive.
            client = BridgeIpcClient("test", socket_path=sock_path, timeout_s=2.0)
            client.attach_to_gripper("hex_bolt")
            assert client.attached_bodies() == ["hex_bolt"]

            # 3. Response > 8192 bytes must arrive intact without truncation.
            info = client.bridge_info()
            assert info["blob"] == big_blob and len(info["blob"]) == 20_000

            # 4. Exact 4096-byte request must not stall until server's 1.0s socket timeout.
            base_req = {"cmd": "start_record", "out": "/tmp/fake.npz", "meta": {"pad": ""}}
            overhead = len(json.dumps(base_req).encode("utf-8"))
            pad = "A" * (4096 - overhead)
            req_4096 = {"cmd": "start_record", "out": "/tmp/fake.npz", "meta": {"pad": pad}}
            payload = json.dumps(req_4096).encode("utf-8")
            assert len(payload) == 4096, len(payload)

            t0 = time.monotonic()
            resp = client.start_record("/tmp/fake.npz", meta={"pad": pad})
            elapsed = time.monotonic() - t0
            assert resp["ok"] is True and elapsed < 0.5, (resp, elapsed)
            assert fake.last_meta == {"pad": pad}

            # Also verify a legacy raw client (no SHUT_WR) sending exact 4096 bytes does not hang.
            t0 = time.monotonic()
            with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as raw:
                raw.settimeout(2.0)
                raw.connect(str(sock_path))
                raw.sendall(payload)
                chunks: list[bytes] = []
                while True:
                    part = raw.recv(4096)
                    if not part:
                        break
                    chunks.append(part)
            elapsed_legacy = time.monotonic() - t0
            legacy_resp = json.loads(b"".join(chunks).decode("utf-8"))
            assert legacy_resp["ok"] is True and elapsed_legacy < 0.5, (legacy_resp, elapsed_legacy)
        finally:
            server.stop()


def test_bridge_recorder_meta_sanitization_and_missing_bolt() -> None:
    bridge = FakeBridge()
    bridge.bolt_body_id = -1
    bridge.attached_bodies = ("hex_bolt",)  # must not add -1 to tool_bodies
    rec = BridgeRecorder(physics_hz=2000, max_seconds=0.05)  # capacity 100 samples
    with tempfile.TemporaryDirectory() as tmp:
        out = Path(tmp) / "rec_sanitized_sim.npz"
        rec.start(
            out,
            meta={
                "_bridge": bridge,
                "_private_obj": object(),
                "n": 999,
                "source": "forged",
                "robot_sn": "test-sn",
            },
        )
        for _ in range(25):
            bridge.step()
            rec.record_step(bridge)
        st = rec.stop()
        assert st["state"] in (SAVING, IDLE), st
        rec._save_thread.join(timeout=30)
        assert rec.state == IDLE and rec.error is None and rec.saved_path == out, rec.status()
        with np.load(out, allow_pickle=False) as z:
            n_actual = z["q"].shape[0]
            assert n_actual == 25
            meta = json.loads(str(z["meta"]))
            assert "_bridge" not in meta and "_private_obj" not in meta, meta
            assert meta["n"] == n_actual and meta["n"] != 999, meta
            assert meta["source"] == "bridge_physics_sync", meta
            assert meta["robot_sn"] == "test-sn", meta
            assert np.all(np.isnan(z["bolt_pos"])), z["bolt_pos"][:3]
            assert np.all(np.isnan(z["bolt_quat"])), z["bolt_quat"][:3]

        # Missing tcp_site_id must fail explicitly instead of indexing site -1.
        bridge_bad_tcp = FakeBridge()
        bridge_bad_tcp.tcp_site_id = -1
        rec2 = BridgeRecorder(physics_hz=2000, max_seconds=0.05)
        rec2.start(Path(tmp) / "rec_bad_tcp.npz")
        rec2.record_step(bridge_bad_tcp)
        assert rec2.state == STOPPED and rec2.error is not None and "tcp_site_id missing" in rec2.error, rec2.status()


def test_rdk_capture_empty_and_status_errors() -> None:
    # 0-row stats() must expose full uniform schema without KeyError.
    cap_empty = RdkCapture(lambda: FakeRobot([1.0]), poll_interval_s=0.0)
    st = cap_empty.stats()
    assert st["n"] == 0 and st["rate_hz"] is None and st["wall_span_s"] == 0.0, st
    assert st["dt_wall_ms"] == {"p50": None, "p99": None, "max": None, "over_2ms": 0, "over_5ms": 0}, st
    assert st["jump_events"] == [] and st["status_errors"] == 0, st
    assert st["first_t_wall"] is None and st["last_t_wall"] is None, st

    # Failing mode() during poll_once() must increment status_errors.
    class FailingModeRobot(FakeRobot):
        def mode(self) -> FakeMode:
            if self.calls > 0:
                raise RuntimeError("mode RPC transient failure")
            return FakeMode("READY")

    cap_err = RdkCapture(lambda: FailingModeRobot([1.0, 1.003]), poll_interval_s=0.0, status_hz=1e9)
    cap_err.connect(attempts=1, gap_s=0.0)
    cap_err.poll_once()
    cap_err.poll_once()
    assert cap_err.status_errors == 2, cap_err.status_errors
    assert cap_err.stats()["status_errors"] == 2

    # Argument validation checks.
    for kwargs in (
        {"poll_interval_s": -0.001},
        {"status_hz": 0.0},
        {"jump_threshold_s": -1.0},
    ):
        try:
            RdkCapture(lambda: FakeRobot([1.0]), **kwargs)
            raise AssertionError(f"must reject invalid kwargs {kwargs}")
        except ValueError:
            pass
    for attempts, gap_s in ((0, 0.0), (1, -0.5)):
        try:
            cap_empty.connect(attempts=attempts, gap_s=gap_s)
            raise AssertionError(f"must reject connect({attempts}, {gap_s})")
        except ValueError:
            pass


def test_downsample_sim_time_stats() -> None:
    t_wall = np.arange(100, dtype=np.float64) * 0.001  # 1000 Hz
    t_wall[50] = t_wall[49] - 0.0005  # 1 backward wall step
    t_sim = np.arange(100, dtype=np.float64) * 0.002  # 500 Hz sim progress per sample
    t_sim[20] = t_sim[19] - 0.001  # backward sim step #1
    t_sim[70] = t_sim[69]  # non-advancing sim step #2

    st = rate_stats(t_wall, target_hz=1000.0, t_sim=t_sim)
    assert st["wall_backwards"] == 1, st
    assert st["sim_backwards"] == 2, st
    assert abs(st["sim_rate_hz"] - 500.0) < 1.0, st
    assert abs(st["sim_span_s"] - round(float(t_sim[-1] - t_sim[0]), 3)) < 1e-6, st
    assert st["dt_sim_ms"]["p50"] is not None, st

    # Backward compatibility when t_sim=None.
    st_no_sim = rate_stats(t_wall, target_hz=1000.0)
    assert st_no_sim["wall_backwards"] == 1 and st_no_sim["sim_rate_hz"] == 0.0 and st_no_sim["sim_span_s"] == 0.0

    # recording_stats() and write_1khz() pass t_sim through.
    with tempfile.TemporaryDirectory() as tmp:
        src = Path(tmp) / "rec_sim_time_sim.npz"
        dst = Path(tmp) / "rec_sim_time_1khz.npz"
        np.savez_compressed(
            src,
            t_wall=t_wall,
            t_sim=t_sim,
            meta=np.array(json.dumps({"physics_hz": 2000, "sample_hz": 1000})),
        )
        rec_st = recording_stats(src)
        assert abs(rec_st["sim_rate_hz"] - 500.0) < 1.0 and rec_st["sim_backwards"] == 2, rec_st
        assert rec_st["wall_backwards"] == 1 and rec_st["sim_span_s"] > 0.1, rec_st
        khz_st = write_1khz(src, dst, target_hz=1000)
        assert abs(khz_st["sim_rate_hz"] - 500.0) < 1.0 and khz_st["sim_backwards"] == 2, khz_st


def test_concurrent_physics_and_ipc() -> None:
    """Physics thread calling record_step() concurrently with IPC-thread mark(), status(), and stop()."""
    bridge = FakeBridge()
    rec = BridgeRecorder(physics_hz=2000, max_seconds=2.0)

    stop_phys = threading.Event()
    phys_err: list[Exception] = []

    def physics_loop() -> None:
        try:
            while not stop_phys.is_set():
                bridge.step()
                rec.record_step(bridge)
                time.sleep(0.0002)
        except Exception as exc:
            phys_err.append(exc)

    with tempfile.TemporaryDirectory() as tmp:
        out = Path(tmp) / "rec_concurrent_sim.npz"
        phys = threading.Thread(target=physics_loop, daemon=True)
        phys.start()
        try:
            rec.start(out, meta={"robot_sn": "concurrent"})
            for i in range(10):
                time.sleep(0.02)
                st_poll = rec.status()
                assert st_poll["state"] == RECORDING, st_poll
                if i == 2:
                    rec.mark("stage:approach", cycle=int(bridge.servo_cycle), t_sim=float(bridge.data.time))
                elif i == 6:
                    rec.mark("stage:grasp", cycle=int(bridge.servo_cycle), t_sim=float(bridge.data.time))
            st = rec.stop()
            assert st["state"] in (SAVING, IDLE), st
            rec._save_thread.join(timeout=30)
        finally:
            stop_phys.set()
            phys.join(timeout=2.0)
        assert not phys_err, phys_err
        assert rec.error is None and rec.state == IDLE and rec.saved_path == out, rec.status()
        assert rec.n > 0, rec.n
        with np.load(out, allow_pickle=False) as z:
            assert z["q"].shape[0] > 0 and z["q"].shape[0] == rec.n
            assert list(z["event_label"]) == ["stage:approach", "stage:grasp"]
            assert len(z["event_sample_index"]) == 2


def test_physics_step_2khz_to_1khz() -> None:
    """Synchronous physics-step 2 kHz recording decimates cleanly to exact 1000.0 Hz sim-time."""
    bridge = FakeBridge()
    rec = BridgeRecorder(physics_hz=2000, max_seconds=1.0)
    with tempfile.TemporaryDirectory() as tmp:
        raw = Path(tmp) / "rec_phys_sim.npz"
        khz = Path(tmp) / "rec_phys_1khz.npz"
        rec.start(raw, meta={"robot_sn": "phys"})
        for step_i in range(200):
            bridge.step()
            rec.record_step(bridge)
            if step_i == 40:
                rec.mark("stage:grasp:start", cycle=step_i, t_sim=float(bridge.data.time))
            elif step_i == 120:
                rec.mark("stage:grasp:done", cycle=step_i, t_sim=float(bridge.data.time))
        st = rec.stop()
        assert st["state"] in (SAVING, IDLE), st
        rec._save_thread.join(timeout=30)
        assert rec.state == IDLE and rec.error is None and rec.n == 200, rec.status()

        raw_st = recording_stats(raw)
        assert abs(raw_st["sim_rate_hz"] - 2000.0) < 1.0 and raw_st["sim_backwards"] == 0, raw_st

        k_st = write_1khz(raw, khz, target_hz=1000)
        assert k_st["stride"] == 2 and k_st["n"] == 100, k_st
        assert abs(k_st["sim_rate_hz"] - 1000.0) < 1.0 and k_st["sim_rate_ok"] is True, k_st
        assert k_st["sim_backwards"] == 0 and k_st["dt_sim_ms"]["p50"] == 1.0, k_st
        with np.load(khz, allow_pickle=False) as z:
            assert z["q"].shape == (100, 7) and z["t_sim"].shape == (100,)
            assert list(z["event_label"]) == ["stage:grasp:start", "stage:grasp:done"]
            assert list(z["event_sample_index"]) == [20, 60], list(z["event_sample_index"])


def test_live_snapshot() -> None:
    bridge = FakeBridge()
    rec = BridgeRecorder(physics_hz=2000, max_seconds=5.0, live_period_s=0.05, live_window_s=0.2)
    with tempfile.TemporaryDirectory() as tmp:
        out = Path(tmp) / "rec_live_sim.npz"
        live = Path(tmp) / "rec_live_sim.live.npz"
        rec.start(out, meta={"robot_sn": "test"})
        for step_i in range(600):
            bridge.step()
            rec.record_step(bridge)
            if step_i == 100:
                rec.mark("stage:grasp:start", cycle=step_i, t_sim=float(bridge.data.time))
            if step_i % 100 == 99:
                time.sleep(0.08)
        assert live.exists(), "live file was not written during recording"
        with np.load(live, allow_pickle=False) as z:
            meta = json.loads(str(z["meta"]))
            assert meta["live"] is True and meta["sample_hz"] == 1000.0
            assert meta["t_wall_start"] <= z["t_wall"][0]
            assert 0 < meta["n_total"] <= 600 and meta["n"] == len(z["t_wall"])
            assert len(z["t_wall"]) <= 0.2 * 1000 + 1
            assert np.all(np.diff(z["sample_index"]) == 2)
            assert z["sample_index"][0] % (2 * 20) == 0, z["sample_index"][0]
            assert list(z["event_label"]) == ["stage:grasp:start"]
            assert z["q"].shape == (len(z["t_wall"]), 7)
        rec.stop()
        rec._save_thread.join(timeout=30)
        assert rec.state == IDLE and rec.saved_path == out and rec.error is None, rec.status()
        assert out.exists() and not live.exists(), "live file must be removed after the final save"
        with np.load(out) as z:
            assert z["q"].shape == (600, 7)

    off = BridgeRecorder(physics_hz=2000, max_seconds=1.0, live_period_s=0.0)
    with tempfile.TemporaryDirectory() as tmp:
        off.start(Path(tmp) / "rec_off_sim.npz")
        for _ in range(50):
            bridge.step()
            off.record_step(bridge)
        time.sleep(0.1)
        assert not list(Path(tmp).glob("*.live.npz"))
        off.stop()
        off._save_thread.join(timeout=30)


def main() -> int:
    tests = [
        test_contact_wrench_sign,
        test_tool_body_ids,
        test_bridge_recorder_lifecycle,
        test_rdk_capture,
        test_connect_retry,
        test_bridge_ipc_resilience,
        test_bridge_recorder_meta_sanitization_and_missing_bolt,
        test_rdk_capture_empty_and_status_errors,
        test_downsample_sim_time_stats,
        test_concurrent_physics_and_ipc,
        test_physics_step_2khz_to_1khz,
        test_live_snapshot,
    ]
    for t in tests:
        t0 = time.perf_counter()
        t()
        print(f"PASS {t.__name__} ({time.perf_counter() - t0:.2f} s)")
    print(f"PASS test_capture.py ({len(tests)} cases)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
