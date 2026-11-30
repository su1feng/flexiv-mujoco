#!/usr/bin/env python3
"""Offline tests for the Part 3 monitor UI (scripts/monitor_recording.py & monitor_ui.html).

    cd starter_kit && python3 ../scripts/test_monitor_ui.py

Builds a 500-sample synthetic 1 kHz recording (same fields as the bridge's
rec_*_1khz.npz: t_wall, q(7), dq, tau_cmd, tcp_pos, tcp_quat, wrench_truth(6),
gripper_width, ncon_tool, event_* stage markers) in a temp directory, then
exercises the pure, non-HTTP parts of the monitor: npz loading, stage
detection, window statistics, trailing 60 s series slicing, the
JSON-serialisable GET /data payload (including manipulability scores and
sub-metrics from starter_kit/assembly/manipulability.py), and the embedded JS
syntax in scripts/monitor_ui.html. The HTTP server thread is intentionally not
tested here.
"""

from __future__ import annotations

import json
import re
import shutil
import subprocess
import sys
import tempfile
import threading
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
for p in (ROOT, ROOT / "starter_kit", ROOT / "scripts"):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

N = 500                              # samples in the synthetic recording
FS = 1000.0                          # sample rate, Hz
BASE_T = 1_700_000_000.0             # arbitrary wall-clock origin
GRASP_START, GRASP_DONE = 200, 400   # sample indices of the two stage events
JOINT_NAMES = tuple(f"joint{i}" for i in range(1, 8))


class _Skip(Exception):
    """A case that cannot run yet (module missing, evaluator/model missing)."""


def _monitor_or_skip():
    """Import the monitor module inside a function: it may not exist yet."""
    try:
        import monitor_recording as mr
    except (ImportError, FileNotFoundError) as e:
        raise _Skip(f"scripts/monitor_recording.py not importable: {e}") from e
    return mr


def _evaluator_or_skip():
    try:
        from assembly.manipulability import Evaluator

        return Evaluator()
    except (ImportError, FileNotFoundError, RuntimeError) as e:
        raise _Skip(f"manipulability Evaluator unavailable: {e}") from e


def make_synthetic_npz(path: Path) -> None:
    """500 samples @ 1 kHz, bridge-recorder fields, one grasp stage."""
    rng = np.random.default_rng(11)
    t = np.arange(N, dtype=np.float64) / FS
    t_wall = BASE_T + t
    grasp = (t >= GRASP_START / FS) & (t < GRASP_DONE / FS)

    q = np.zeros((N, 7), dtype=np.float64)
    q[:, 1], q[:, 3], q[:, 5] = -0.7, 1.5, 0.7
    q += 0.02 * np.sin(2 * np.pi * 0.5 * t)[:, None] + 1e-3 * rng.standard_normal((N, 7))
    dq = np.gradient(q, axis=0) * FS
    tau_cmd = np.tile(2.0 * np.sin(2 * np.pi * 0.3 * t)[:, None], (1, 7))
    tcp_pos = np.stack((0.4 + 0.01 * t, 0.1 * np.cos(0.5 * t), 0.25 + 0.005 * t), axis=1)
    tcp_quat = np.tile((1.0, 0.0, 0.0, 0.0), (N, 1))
    wrench = np.zeros((N, 6), dtype=np.float64)
    wrench[grasp, 2] = -2.0  # bolt weight pressing on the tool during grasp
    gripper = np.where(grasp, 0.0205, 0.10)[:, None]
    ncon = (2 * grasp.astype(np.int32))[:, None]

    ev_idx = np.array((GRASP_START, GRASP_DONE), dtype=np.int64)
    np.savez(
        path,
        t_wall=t_wall,
        t_sim=t,
        sample_index=np.arange(N, dtype=np.int64),
        q=q.astype(np.float32),
        dq=dq.astype(np.float32),
        tau_cmd=tau_cmd.astype(np.float32),
        tcp_pos=tcp_pos.astype(np.float32),
        tcp_quat=tcp_quat.astype(np.float32),
        wrench_truth=wrench.astype(np.float32),
        gripper_width=gripper.astype(np.float32),
        ncon_tool=ncon,
        event_t_wall=t_wall[ev_idx],
        event_t_sim=t[ev_idx],
        event_sample_index=ev_idx,
        event_label=np.array(("stage:grasp:start", "stage:grasp:done"), dtype="U64"),
        meta=json.dumps({"sample_hz": 1000.0, "physics_hz": 2000, "n": N, "robot_sn": "synthetic"}),
    )


def _ordered(st: dict, eps: float = 1e-6) -> None:
    """min <= mean <= max, elementwise for per-column stats."""
    mn, mean, mx = (np.asarray(st[k], dtype=np.float64) for k in ("min", "mean", "max"))
    assert np.all(mn <= mean + eps) and np.all(mean <= mx + eps), st


def test_load_recording(path: Path) -> None:
    mr = _monitor_or_skip()
    rec = mr.load_recording(path)
    assert rec["t_wall"].shape == (N,) and rec["q"].shape == (N, 7)
    assert rec["dq"].shape == (N, 7) and rec["tau_cmd"].shape == (N, 7)
    assert rec["tcp_pos"].shape == (N, 3) and rec["tcp_quat"].shape == (N, 4)
    assert rec["wrench_truth"].shape == (N, 6) and rec["gripper_width"].shape == (N, 1)
    assert rec["ncon_tool"].shape == (N, 1)
    assert np.all(np.diff(rec["t_wall"]) > 0)
    events = rec["events"]
    assert [e["label"] for e in events] == ["stage:grasp:start", "stage:grasp:done"], events
    assert [int(e["sample_index"]) for e in events] == [GRASP_START, GRASP_DONE]
    assert all(events[i]["t_wall"] <= events[i + 1]["t_wall"] for i in range(len(events) - 1))
    assert isinstance(rec["meta"], dict) and rec["meta"]["sample_hz"] == 1000.0


def test_current_stage(path: Path) -> None:
    mr = _monitor_or_skip()
    rec = mr.load_recording(path)
    assert mr.current_stage(rec, BASE_T + 0.1) == ""       # before the start event
    assert mr.current_stage(rec, BASE_T + 0.3) == "grasp"  # between the events
    assert mr.current_stage(rec, BASE_T + 0.45) == ""      # after the done event
    assert mr.current_stage(rec) == ""                     # default: last sample


def test_window_stats(path: Path) -> None:
    mr = _monitor_or_skip()
    rec = mr.load_recording(path)
    st = mr.window_stats(rec["wrench_truth"])  # (k, 6) -> one stat per column
    assert {"min", "mean", "max", "latest"} <= set(st)
    for key in ("min", "mean", "max", "latest"):
        assert np.asarray(st[key]).shape == (6,), (key, st[key])
    _ordered(st)
    assert np.array_equal(np.asarray(st["latest"], dtype=np.float64),
                          rec["wrench_truth"][-1].astype(np.float64))
    flat = rec["gripper_width"].reshape(-1)  # (k,) -> scalars
    s1 = mr.window_stats(flat)
    assert all(type(s1[k]) is float for k in s1), s1  # plain Python floats, no numpy types
    _ordered(s1)
    s2 = mr.window_stats(rec["gripper_width"])  # (k, 1) -> one stat per column
    for key in ("min", "mean", "max", "latest"):
        assert np.asarray(s2[key]).shape == (1,)
    _ordered(s2)
    one = mr.window_stats(rec["q"][:1])  # single-row window: min == mean == max
    assert np.array_equal(np.asarray(one["min"], dtype=np.float64),
                          np.asarray(one["max"], dtype=np.float64))

    # empty arrays: 1D returns scalar None values, 2D returns list of None per column
    empty1 = mr.window_stats(np.array([]))
    assert empty1 == {"min": None, "mean": None, "max": None, "latest": None}, empty1
    empty2 = mr.window_stats(np.empty((0, 3)))
    assert empty2 == {"min": [None, None, None], "mean": [None, None, None],
                      "max": [None, None, None], "latest": [None, None, None]}, empty2


def test_snapshot_payload(path: Path) -> None:
    mr = _monitor_or_skip()
    rec = mr.load_recording(path)
    ev = _evaluator_or_skip()

    p = mr.snapshot_payload(rec, window_s=5.0, evaluator=ev)
    for key in ("t", "t_rel", "n", "n_window", "stage", "score", "score_subs", "q_norm",
                "wrench", "tcp_pos", "q", "dq", "tau_cmd", "gripper_width", "ncon_tool",
                "events", "score_series", "wrench_series", "tcp_series"):
        assert key in p, key
    assert p["n"] == N and type(p["n"]) is int
    assert p["n_window"] == N and type(p["n_window"]) is int
    assert type(p["t"]) is float and abs(p["t"] - (BASE_T + (N - 1) / FS)) < 1e-6
    assert type(p["t_rel"]) is float and abs(p["t_rel"] - (N - 1) / FS) < 1e-6
    assert p["stage"] == ""  # grasp is already done at the last sample
    assert p["ncon_tool"] == 0 and type(p["ncon_tool"]) is int

    # stage + contact force + events as seen from inside the grasp window
    pin = mr.snapshot_payload(rec, window_s=5.0, t_end=BASE_T + 0.3, evaluator=ev)
    assert pin["stage"] == "grasp"
    assert pin["ncon_tool"] == 2
    # wrench is keyed per axis: {"fx": {...}, ..., "fz": {latest: ...}}
    assert float(pin["wrench"]["fz"]["latest"]) < -1.0  # bolt weight on fz
    assert [e["label"] for e in pin["events"]] == ["stage:grasp:start"]
    assert abs((pin["t"] - BASE_T) - 0.3) < 1e-3
    assert type(pin["t_rel"]) is float and abs(pin["t_rel"] - 0.3) < 1e-3

    # score + score_subs: window stats of ev.evaluate(q, ...)
    sc = p["score"]
    assert sc is not None
    for key in ("latest", "min", "mean", "max"):
        assert type(sc[key]) is float and 0.0 <= sc[key] <= 1.0, (key, sc[key])
    _ordered({"min": [sc["min"]], "mean": [sc["mean"]], "max": [sc["max"]]})
    ps = pin["score"]
    assert ps is not None and 0.0 <= ps["latest"] <= 1.0

    sub_keys = {"lin", "ang", "ins", "yaw", "iso", "margin"}
    subs = p["score_subs"]
    assert isinstance(subs, dict) and set(subs) == sub_keys, subs
    for sk, st_sub in subs.items():
        for k in ("min", "mean", "max", "latest"):
            assert type(st_sub[k]) is float and 0.0 <= st_sub[k] <= 1.0, (sk, k, st_sub[k])
        _ordered({k: [st_sub[k]] for k in ("min", "mean", "max")})

    # q_norm: all 7 joints present and normalized to [0, 1]
    qn = p["q_norm"]
    assert isinstance(qn, dict) and set(qn) == set(JOINT_NAMES), qn
    for jn, val in qn.items():
        assert type(val) is float and 0.0 <= val <= 1.0, (jn, val)

    # wrench: per-axis dicts; min <= mean <= max on every axis
    wr = p["wrench"]
    assert set(wr) == {"fx", "fy", "fz", "mx", "my", "mz"}, wr.keys()
    for axis, stats in wr.items():
        for key in ("min", "mean", "max", "latest"):
            assert type(stats[key]) is float, (axis, key, stats[key])
        _ordered({k: [stats[k]] for k in ("min", "mean", "max")})

    # the other channels are keyed per component, one stat each
    widths = {"tcp_pos": ("x", "y", "z"), "q": JOINT_NAMES, "dq": JOINT_NAMES, "tau_cmd": JOINT_NAMES}
    for key, names in widths.items():
        assert set(p[key]) == set(names), (key, p[key].keys())
        for name, stats in p[key].items():
            for st_k in ("min", "mean", "max", "latest"):
                assert type(stats[st_k]) is float, (key, name, st_k, stats[st_k])
            _ordered({k: [stats[k]] for k in ("min", "mean", "max")})
    assert type(p["gripper_width"]["latest"]) is float

    # JSON round trip: native types only, no NaN/inf leaks
    rt = json.loads(json.dumps(p, allow_nan=False))
    assert rt["stage"] == p["stage"] and rt["n"] == N
    assert type(rt["score"]["latest"]) is float and type(rt["wrench"]["fz"]["latest"]) is float

    # without an evaluator the payload stays JSON-serialisable, score & score_subs are null
    p0 = mr.snapshot_payload(rec, window_s=5.0)
    assert p0["score"] is None and p0["score_subs"] is None
    assert p0["q_norm"] is not None and set(p0["q_norm"]) == set(JOINT_NAMES)
    json.dumps(p0, allow_nan=False)

    # the window really is the *recent* window
    small = mr.snapshot_payload(rec, window_s=0.1)
    big = mr.snapshot_payload(rec, window_s=0.4)
    assert 0 < small["n_window"] < big["n_window"] < p["n_window"]


def test_series_60s_window(_path: Path) -> None:
    """score_series, wrench_series, tcp_series are sliced to the trailing 60 s window."""
    mr = _monitor_or_skip()
    ev = _evaluator_or_skip()

    # 80 s synthetic recording at 100 Hz (8000 samples -> 400 decimated points total)
    n_long = 8000
    fs_long = 100.0
    t_rel = np.arange(n_long, dtype=np.float64) / fs_long
    t_wall = BASE_T + t_rel
    q = np.zeros((n_long, 7), dtype=np.float64)
    q[:, 1], q[:, 3], q[:, 5] = -0.7, 1.5, 0.7
    q += 0.02 * np.sin(2 * np.pi * 0.1 * t_rel)[:, None]
    rec: dict = {
        "t_wall": t_wall,
        "q": q,
        "dq": np.zeros_like(q),
        "tau_cmd": np.zeros_like(q),
        "tcp_pos": np.stack((0.4 + 0.001 * t_rel, np.zeros(n_long), np.full(n_long, 0.25)), axis=1),
        "wrench_truth": np.zeros((n_long, 6), dtype=np.float64),
        "gripper_width": np.full((n_long, 1), 0.05, dtype=np.float64),
        "ncon_tool": np.zeros((n_long, 1), dtype=np.int32),
        "events": [],
        "meta": {},
    }

    p = mr.snapshot_payload(rec, window_s=5.0, evaluator=ev)
    assert abs(p["t_rel"] - t_rel[-1]) < 1e-6
    for sname, fields in (
        ("score_series", ("v",)),
        ("wrench_series", ("fz", "fxy")),
        ("tcp_series", ("x", "y", "z")),
    ):
        ser = p[sname]
        ts = ser["t"]
        assert len(ts) > 10, (sname, len(ts))
        assert ts[0] >= p["t_rel"] - mr.SERIES_S - 1e-6, (sname, ts[0], p["t_rel"])
        assert ts[-1] <= p["t_rel"] + 1e-6, (sname, ts[-1], p["t_rel"])
        assert ts[-1] - ts[0] <= mr.SERIES_S + 1e-6, (sname, ts[0], ts[-1])
        # older points before t_rel - 60s (~19.99 s) must have been trimmed
        assert ts[0] > 15.0, (sname, ts[0])
        for f in fields:
            assert len(ser[f]) == len(ts), (sname, f)
    assert all(isinstance(v, float) and 0.0 <= v <= 1.0 for v in p["score_series"]["v"])

    # mid-recording t_end = 70 s -> trailing window covers [10 s, 70 s]
    p70 = mr.snapshot_payload(rec, window_s=5.0, t_end=BASE_T + 70.0, evaluator=ev)
    ts70 = p70["score_series"]["t"]
    assert abs(p70["t_rel"] - 70.0) < 0.02
    assert ts70[0] >= 10.0 - 0.02 and ts70[-1] <= 70.0 + 1e-6
    assert ts70[-1] - ts70[0] <= mr.SERIES_S + 1e-6

    # repeat call reuses cache and produces identical score_series
    p_cached = mr.snapshot_payload(rec, window_s=5.0, evaluator=ev)
    assert p_cached["score_series"] == p["score_series"]
    assert "_score_cache" in rec


def test_html_script_syntax(_path: Path) -> None:
    """Embedded <script> in scripts/monitor_ui.html is present and valid JS syntax."""
    html_path = ROOT / "scripts" / "monitor_ui.html"
    assert html_path.is_file(), html_path
    html = html_path.read_text(encoding="utf-8")
    m = re.search(r"<script[^>]*>(.*?)</script>", html, flags=re.DOTALL)
    assert m is not None, "missing <script> block in monitor_ui.html"
    js_src = m.group(1)
    assert len(js_src.strip()) > 100

    node = shutil.which("node")
    if node is None:
        return
    with tempfile.NamedTemporaryFile("w", suffix=".js", encoding="utf-8", delete=True) as tf:
        tf.write(js_src)
        tf.flush()
        proc = subprocess.run([node, "--check", tf.name], capture_output=True, text=True, check=False)
    assert proc.returncode == 0, f"node --check failed:\n{proc.stderr}"


def test_nan_safe_window_stats(_path: Path) -> None:
    """Arrays with partial NaN return finite min <= mean <= max; all-NaN returns None."""
    mr = _monitor_or_skip()

    s1 = mr.window_stats(np.array([1.0, np.nan, 3.0, 5.0]))
    assert s1["min"] == 1.0 and s1["mean"] == 3.0 and s1["max"] == 5.0 and s1["latest"] == 5.0, s1
    assert s1["min"] <= s1["mean"] <= s1["max"]

    s2 = mr.window_stats(np.array([[1.0, np.nan], [np.nan, np.nan], [3.0, np.nan]]))
    assert s2["min"] == [1.0, None] and s2["mean"] == [2.0, None] and s2["max"] == [3.0, None], s2
    assert s2["latest"] == [3.0, None], s2


def test_replay_provider_thread_safety(path: Path) -> None:
    """4 concurrent threads calling ReplayProvider.payload() 5x each produce strict JSON without races."""
    mr = _monitor_or_skip()
    ev = _evaluator_or_skip()
    provider = mr.ReplayProvider(path, speed=10.0, evaluator=ev)

    errors: list[BaseException] = []
    results: list[dict] = []
    lock = threading.Lock()

    def _worker() -> None:
        try:
            for _ in range(5):
                p = provider.payload()
                encoded = json.dumps(p, allow_nan=False)
                parsed = json.loads(encoded)
                with lock:
                    results.append(parsed)
        except BaseException as exc:
            with lock:
                errors.append(exc)

    threads = [threading.Thread(target=_worker) for _ in range(4)]
    for th in threads:
        th.start()
    for th in threads:
        th.join(timeout=30.0)
        assert not th.is_alive(), "worker thread timed out"

    assert not errors, f"concurrent ReplayProvider errors: {errors}"
    assert len(results) == 20, len(results)
    for p in results:
        assert p["n"] == N and p["score"] is not None


def test_live_provider_follows_live_file(path: Path) -> None:
    """A rolling .live.npz tail keeps the absolute start time and total count; a newer final file wins."""
    mr = _monitor_or_skip()
    with np.load(path, allow_pickle=False) as z:
        full = {k: z[k] for k in z.files}
    tail = 300
    live = {k: (v[tail:] if v.ndim >= 1 and len(v) == N else v) for k, v in full.items()}
    live["meta"] = np.array(json.dumps({"live": True, "n_total": N, "t_wall_start": BASE_T}))
    with tempfile.TemporaryDirectory(prefix="monitor_live_") as td:
        log_dir = Path(td)
        np.savez(log_dir / "rec_x_sim.live.npz", **live)
        provider = mr.LiveProvider(log_dir, None)
        p = provider.payload()
        assert p["n"] == N and p["n_window"] == N - tail, p["n"]
        assert abs(p["t_rel"] - (N - 1) / FS) < 1e-6, p["t_rel"]
        assert [round(e["t_wall"], 3) for e in p["events"]] == [GRASP_START / FS, GRASP_DONE / FS]
        time.sleep(0.05)
        final = log_dir / "rec_x_sim.npz"
        np.savez(final, **full)
        assert provider.payload()["n"] == N
        assert provider.path == final, provider.path

    ev = _evaluator_or_skip()
    with tempfile.TemporaryDirectory(prefix="monitor_live_") as td:
        np.savez(Path(td) / "rec_y_sim.live.npz", **live)
        provider = mr.LiveProvider(Path(td), ev)
        provider.payload()
        assert provider._score_memo, "scores of the first load must be remembered"
        memo_size = len(provider._score_memo)
        np.savez(Path(td) / "rec_y_sim.live.npz", **live)
        provider.payload()
        assert len(provider._score_memo) == memo_size, "a reload of the same rows must not rescore"


def main() -> int:
    t_start = time.perf_counter()
    ran, skipped = 0, 0
    tests = (
        test_load_recording,
        test_current_stage,
        test_window_stats,
        test_snapshot_payload,
        test_series_60s_window,
        test_html_script_syntax,
        test_nan_safe_window_stats,
        test_replay_provider_thread_safety,
        test_live_provider_follows_live_file,
    )
    with tempfile.TemporaryDirectory(prefix="monitor_ui_") as td:
        path = Path(td) / "rec_synthetic_1khz.npz"
        make_synthetic_npz(path)
        for t in tests:
            t0 = time.perf_counter()
            try:
                t(path)
            except _Skip as e:
                skipped += 1
                print(f"SKIP {t.__name__} ({e})")
                continue
            ran += 1
            print(f"PASS {t.__name__} ({time.perf_counter() - t0:.2f} s)")
    if ran == 0:
        print("SKIP test_monitor_ui.py — scripts/monitor_recording.py not implemented yet")
    else:
        tail = f", {skipped} skipped" if skipped else ""
        print(f"PASS test_monitor_ui.py ({ran} cases{tail}, {time.perf_counter() - t_start:.2f} s)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
