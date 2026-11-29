#!/usr/bin/env python3
"""Part 3 live monitor: serve the bridge recording as a web dashboard.

    python scripts/monitor_recording.py --live  [--port 8765]
    python scripts/monitor_recording.py --replay starter_kit/logs/rec_X_1khz.npz [--speed 1.0]

Two modes, one read-only data path:
  * --live: polls the newest ``rec_*_1khz.npz`` / ``rec_*_sim.npz`` in the log
    directory. The recorder replaces files atomically at stop, but an in-progress
    run writes nothing until it ends, so live monitoring during a run reads the
    *running* file the moment it appears; before that the page shows 0 samples.
    It never opens a second RDK client (that would halve the capture rate).
  * --replay: serves a finished recording as if it were live, at ``--speed``
    times real time — used for UI screenshots and offline verification.

The page itself is ``scripts/monitor_ui.html`` (native JS + canvas, no
third-party dependencies). ``GET /data`` returns the JSON payload described in
that file's header comment; this module owns the pure functions
(``load_recording``, ``current_stage``, ``window_stats``, ``snapshot_payload``)
which are unit-tested in ``scripts/test_monitor_ui.py``.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
for p in (ROOT, ROOT / "starter_kit"):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

UI_PATH = ROOT / "scripts" / "monitor_ui.html"
LOG_DIR = ROOT / "starter_kit" / "logs"
WINDOW_S = 5.0  # window for min/mean/max statistics
SERIES_S = 60.0  # history shown in the line charts
HISTORY_STRIDE_TARGET_HZ = 50.0  # decimation for series arrays
HISTORY_STRIDE = max(1, int(round(1000.0 / HISTORY_STRIDE_TARGET_HZ)))
LIVE_POLL_S = 1.0

JOINT_NAMES = tuple(f"joint{i}" for i in range(1, 8))
WRENCH_KEYS = ("fx", "fy", "fz", "mx", "my", "mz")
TCP_KEYS = ("x", "y", "z")
NUMERIC_EPS = 1e-12

_JNT_RANGE_LOCK = threading.Lock()
_CACHED_JNT_RANGE: np.ndarray | None = None
_CACHED_JNT_RANGE_TRIED: bool = False


def _jnt_range(evaluator: Any | None) -> np.ndarray | None:
    """Return (7, 2) joint limits without reloading Evaluator XML on every call."""
    global _CACHED_JNT_RANGE, _CACHED_JNT_RANGE_TRIED
    if evaluator is not None and getattr(evaluator, "jnt_range", None) is not None:
        return np.asarray(evaluator.jnt_range, dtype=np.float64)
    with _JNT_RANGE_LOCK:
        if not _CACHED_JNT_RANGE_TRIED:
            _CACHED_JNT_RANGE_TRIED = True
            try:
                from assembly.manipulability import Evaluator  # noqa: PLC0415

                _CACHED_JNT_RANGE = np.asarray(Evaluator(ensure_model=False).jnt_range, dtype=np.float64)
            except Exception:  # noqa: BLE001
                _CACHED_JNT_RANGE = None
        return _CACHED_JNT_RANGE


# ------------------------------------------------------------------ loading ---
def load_recording(path: str | Path) -> dict[str, Any]:
    """Load one bridge recording; tolerate both ``cycle`` and ``sample_index``."""
    path = Path(path).expanduser().resolve()
    with np.load(path, allow_pickle=False) as data:
        if "t_wall" not in data.files:
            raise ValueError(f"{path.name}: not a bridge recording (missing t_wall)")
        rec: dict[str, Any] = {k: data[k] for k in data.files}
    rec["path"] = str(path)
    rec["meta"] = json.loads(str(rec["meta"])) if "meta" in rec else {}
    # events -> sorted list; both naming schemes are accepted
    idx_key = "event_sample_index" if "event_sample_index" in rec else "event_cycle"
    labels = np.asarray(rec.get("event_label", np.array([]))).reshape(-1)
    n = len(labels)
    rec["events"] = [
        {
            "t_wall": float(np.asarray(rec["event_t_wall"]).reshape(-1)[i]),
            "t_sim": float(np.asarray(rec["event_t_sim"]).reshape(-1)[i]) if "event_t_sim" in rec else 0.0,
            "sample_index": int(np.asarray(rec[idx_key]).reshape(-1)[i]) if idx_key in rec else -1,
            "label": str(labels[i]),
        }
        for i in range(n)
    ]
    rec["events"].sort(key=lambda e: e["t_wall"])
    return rec


def current_stage(rec: dict[str, Any], t_wall: float | None = None) -> str:
    """Stage open at ``t_wall`` (default: last sample); "" when none is open."""
    if t_wall is None:
        if len(rec["t_wall"]) == 0:
            return ""
        t_wall = float(rec["t_wall"][-1])
    stage = ""
    for ev in rec["events"]:
        if ev["t_wall"] > t_wall:
            break
        label = ev["label"]
        if label.startswith("stage:") and label.count(":") >= 2:
            _, name, kind = label.split(":", 2)
            if kind == "start":
                stage = name
            elif kind in ("done", "error"):
                if stage == name:
                    stage = ""
    return stage


# ---------------------------------------------------------------- statistics ---
def _finite_float(x: Any) -> float | None:
    try:
        v = float(x)
    except (TypeError, ValueError):
        return None
    return v if math.isfinite(v) else None


def _stats(arr: np.ndarray) -> dict[str, Any]:  # noqa: RETU010 - thin alias
    return window_stats(arr)


def window_stats(arr: np.ndarray) -> dict[str, Any]:
    """min/mean/max/latest of one window; plain Python numbers, NaN-safe.

    (k,) -> scalars, like a (k,1) input. (k,m) -> one value per column, lists.
    """
    a = np.asarray(arr, dtype=np.float64)
    if a.ndim == 0:
        a = a.reshape(1)
    if a.ndim == 1:
        return _columns(a.reshape(-1, 1), squeeze=True)
    return _columns(a, squeeze=False)


def _columns(a: np.ndarray, *, squeeze: bool) -> dict[str, Any]:
    """Column stats; ``squeeze`` turns the (k,1) case into plain scalars."""
    n_cols = a.shape[1]
    if a.size == 0:
        if squeeze and n_cols == 1:
            return {"min": None, "mean": None, "max": None, "latest": None}
        return {k: [None] * n_cols for k in ("min", "mean", "max", "latest")}
    all_nan = np.all(np.isnan(a), axis=0)
    mn = np.full(n_cols, np.nan, dtype=np.float64)
    mean = np.full(n_cols, np.nan, dtype=np.float64)
    mx = np.full(n_cols, np.nan, dtype=np.float64)
    valid = ~all_nan
    if np.any(valid):
        sub = a[:, valid]
        mn[valid] = np.nanmin(sub, axis=0)
        mean[valid] = np.nanmean(sub, axis=0)
        mx[valid] = np.nanmax(sub, axis=0)
    latest = a[-1]
    if squeeze and n_cols == 1:
        return {
            "min": _finite_float(mn[0]),
            "mean": _finite_float(mean[0]),
            "max": _finite_float(mx[0]),
            "latest": _finite_float(latest[0]),
        }
    return {
        "min": [_finite_float(v) for v in mn],
        "mean": [_finite_float(v) for v in mean],
        "max": [_finite_float(v) for v in mx],
        "latest": [_finite_float(v) for v in latest],
    }


def _hold_mask(rec: dict[str, Any]) -> np.ndarray:
    """True while a stage sequence implies the bolt is held (grasp done -> release)."""
    t = rec["t_wall"]
    mask = np.zeros(len(t), dtype=bool)
    holding = False
    start = None
    for ev in rec["events"]:
        label = ev["label"]
        if label.startswith("stage:") and label.count(":") >= 2:
            _, name, kind = label.split(":", 2)
            if name == "grasp" and kind == "done":
                holding, start = True, ev["t_wall"]
            elif name == "release" and kind == "start" and holding:
                mask |= (t >= start) & (t <= ev["t_wall"])
                holding = False
    if holding:
        mask |= t >= start
    if not mask.any() and "gripper_width" in rec:
        near = np.zeros(len(t), dtype=bool)
        if "bolt_pos" in rec:
            near = np.linalg.norm(np.asarray(rec["bolt_pos"]).reshape(len(t), 3) - rec["tcp_pos"], axis=1) < 0.10
        mask = (np.asarray(rec["gripper_width"]).reshape(-1) < 0.03) & near
    return mask


def _cached_hold_mask(rec: dict[str, Any]) -> np.ndarray:
    """Cached bolt-held boolean mask on ``rec`` keyed by recording length & event count."""
    key = (len(rec["t_wall"]), len(rec.get("events", ())))
    cached = rec.get("_hold_cache")
    if isinstance(cached, tuple) and len(cached) == 2 and cached[0] == key:
        return cached[1]
    mask = _hold_mask(rec)
    rec["_hold_cache"] = (key, mask)
    return mask


def _score_series(rec: dict[str, Any], ev: Any | None, hold: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Decimated (t_rel, score) series; scores need an evaluator, else NaN."""
    t = rec["t_wall"]
    idx = np.arange(0, len(t), HISTORY_STRIDE)
    if ev is None:
        return (t[idx] - t[0]), np.full(len(idx), np.nan)
    out = np.zeros(len(idx))
    for k, i in enumerate(idx):
        m = ev.evaluate(rec["q"][i], "tip" if hold[i] else "tcp")
        out[k] = m.score
    return (t[idx] - t[0]), out


def _cached_score_window(
    rec: dict[str, Any],
    evaluator: Any | None,
    hold: np.ndarray,
    idx_all: np.ndarray,
    sel: np.ndarray,
) -> np.ndarray:
    """Return decimated scores for boolean selection ``sel``, caching per ``(id(evaluator), len(t))``."""
    if evaluator is None:
        return np.full(int(np.count_nonzero(sel)), np.nan, dtype=np.float64)
    n = len(rec["t_wall"])
    cache_key = (id(evaluator), n)
    cache = rec.get("_score_cache")
    if not isinstance(cache, dict) or cache.get("key") != cache_key:
        cache = {
            "key": cache_key,
            "sc": np.full(len(idx_all), np.nan, dtype=np.float64),
            "done": np.zeros(len(idx_all), dtype=bool),
        }
        rec["_score_cache"] = cache
    sc_all = cache["sc"]
    done = cache["done"]
    need = np.flatnonzero(sel & ~done)
    if need.size:
        q_arr = rec["q"]
        for k in need:
            i = int(idx_all[k])
            sc_all[k] = evaluator.evaluate(q_arr[i], "tip" if hold[i] else "tcp").score
        done[need] = True
    return sc_all[sel]


def _empty_payload() -> dict[str, Any]:
    """JSON-ready empty snapshot when no samples exist yet."""
    return {
        "t": 0.0,
        "t_rel": 0.0,
        "n": 0,
        "n_window": 0,
        "stage": "",
        "events": [],
        "wrench": {},
        "tcp_pos": {},
        "q": {},
        "dq": {},
        "tau_cmd": {},
        "gripper_width": {},
        "ncon_tool": 0,
        "score": None,
        "score_subs": None,
        "q_norm": None,
        "score_series": {"t": [], "v": []},
        "wrench_series": {"t": [], "fz": [], "fxy": []},
        "tcp_series": {"t": [], "x": [], "y": [], "z": []},
    }


def snapshot_payload(
    rec: dict[str, Any],
    window_s: float = WINDOW_S,
    *,
    t_end: float | None = None,
    evaluator: Any | None = None,
    score_stride: int = 10,
) -> dict[str, Any]:
    """JSON-ready payload for ``GET /data`` (see monitor_ui.html header).

    ``t_end`` is the wall time of the "now" sample (default: last); in replay
    "t" in the payload is the absolute wall time of the "now" sample, "t_rel"
    is elapsed seconds since recording start, and series/events timestamps are
    relative to the recording start.
    """
    t = np.asarray(rec["t_wall"], dtype=np.float64)
    n = len(t)
    if n == 0:
        return _empty_payload()
    t_end = float(t[-1]) if t_end is None else float(t_end)
    i_end = int(np.searchsorted(t, t_end, side="right"))  # samples <= t_end
    i_end = max(1, min(i_end, n))
    t0 = float(t[0])
    t_now = float(t[i_end - 1])
    t_rel_now = t_now - t0
    i_win = min(i_end - 1, max(0, int(np.searchsorted(t, t_now - window_s, side="left"))))

    w = slice(i_win, i_end)
    payload: dict[str, Any] = {
        "t": t_now,  # absolute wall time of the "now" sample
        "t_rel": t_rel_now,  # elapsed seconds since recording start
        "n": int(n),
        "n_window": int(i_end - i_win),
        "stage": current_stage(rec, t_end),
        "events": [
            {"t_wall": _finite_float(e["t_wall"] - t0), "label": e["label"]}
            for e in rec["events"]
            if e["t_wall"] <= t_end
        ][-10:],
    }

    wr = np.asarray(rec["wrench_truth"], dtype=np.float64)[w]
    st = window_stats(wr)
    payload["wrench"] = {
        k: {
            kk: (_finite_float(v[j]) if isinstance(v, list) else _finite_float(v))
            for kk, v in st.items()
        }
        for j, k in enumerate(WRENCH_KEYS)
    }

    tp = np.asarray(rec["tcp_pos"], dtype=np.float64)[w]
    stp = window_stats(tp)
    payload["tcp_pos"] = {
        k: {kk: (_finite_float(v[j]) if isinstance(v, list) else _finite_float(v)) for kk, v in stp.items()}
        for j, k in enumerate(TCP_KEYS)
    }

    for name, key in (("q", "q"), ("dq", "dq"), ("tau_cmd", "tau_cmd")):
        arr = np.asarray(rec[key], dtype=np.float64)[w]
        stats = window_stats(arr)
        payload[name] = {
            jn: {kk: (_finite_float(v[j]) if isinstance(v, list) else _finite_float(v)) for kk, v in stats.items()}
            for j, jn in enumerate(JOINT_NAMES)
        }
    gw = np.asarray(rec["gripper_width"], dtype=np.float64).reshape(-1)[w] if "gripper_width" in rec else np.array([])
    payload["gripper_width"] = window_stats(gw)
    nc = np.asarray(rec["ncon_tool"], dtype=np.float64).reshape(-1)[w] if "ncon_tool" in rec else np.array([])
    payload["ncon_tool"] = int(nc[-1]) if nc.size else 0

    hold = _cached_hold_mask(rec)

    # scores: window stats + sub-metric stats from the last score_stride samples
    score = None
    subs = None
    if evaluator is not None and i_end > i_win:
        lo = max(i_win, i_end - score_stride)
        vals = []
        sub_vals = {k: [] for k in ("lin", "ang", "ins", "yaw", "iso", "margin")}
        for i in range(lo, i_end):
            m = evaluator.evaluate(rec["q"][i], "tip" if hold[i] else "tcp")
            vals.append(m.score)
            for k in sub_vals:
                sub_vals[k].append(m.subs[k])
        score = window_stats(np.asarray(vals))
        subs = {k: window_stats(np.asarray(v)) for k, v in sub_vals.items()}
    payload["score"] = score
    payload["score_subs"] = subs

    # trailing 60 s line-chart series (decimated); NaN -> None when no evaluator
    idx_all = np.arange(0, n, HISTORY_STRIDE)
    t_rel_idx = t[idx_all] - t0
    sel = (idx_all < i_end) & (t_rel_idx >= t_rel_now - SERIES_S)
    idx = idx_all[sel]
    sc_win = _cached_score_window(rec, evaluator, hold, idx_all, sel)
    t_series = [_finite_float(v) for v in t_rel_idx[sel]]
    payload["score_series"] = {
        "t": t_series,
        "v": [_finite_float(v) for v in sc_win],
    }
    f = np.asarray(rec["wrench_truth"], dtype=np.float64)
    payload["wrench_series"] = {
        "t": list(t_series),
        "fz": [_finite_float(v) for v in f[idx, 2]],
        "fxy": [_finite_float(v) for v in np.linalg.norm(f[idx, :2], axis=1)],
    }
    p = np.asarray(rec["tcp_pos"], dtype=np.float64)
    payload["tcp_series"] = {
        "t": list(t_series),
        **{k: [_finite_float(v) for v in p[idx, j]] for j, k in enumerate(TCP_KEYS)},
    }

    # joint normalization vs limits, for the bar chart
    qn = None
    jrange = _jnt_range(evaluator)
    if jrange is not None and jrange.shape[0] >= len(JOINT_NAMES):
        lo_lim, hi_lim = jrange[:, 0], jrange[:, 1]
        q_last = np.asarray(rec["q"][i_end - 1], dtype=np.float64)
        qn = {
            jn: (
                _finite_float((q_last[j] - lo_lim[j]) / (hi_lim[j] - lo_lim[j]))
                if (hi_lim[j] - lo_lim[j]) > 0.0
                else None
            )
            for j, jn in enumerate(JOINT_NAMES)
        }
    payload["q_norm"] = qn
    return payload


# -------------------------------------------------------------------- server ---
def _json_bytes(payload: dict[str, Any]) -> bytes:
    return json.dumps(payload, allow_nan=False).encode("utf-8")


class MonitorHandler(BaseHTTPRequestHandler):
    provider: Any = None  # set by run_server: object with .payload() -> dict

    def do_GET(self) -> None:  # noqa: N802
        try:
            if self.path in ("/", "/index.html"):
                body = UI_PATH.read_bytes()
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
            elif self.path.startswith("/data"):
                payload = self.provider.payload()
                body = _json_bytes(payload)
                self.send_response(200)
                self.send_header("Content-Type", "application/json; charset=utf-8")
                self.send_header("Content-Length", str(len(body)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(body)
            else:
                self.send_error(404)
        except BrokenPipeError:
            pass
        except Exception as exc:  # noqa: BLE001
            try:
                body = _json_bytes({"error": str(exc)})
                self.send_response(500)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
            except Exception:  # noqa: BLE001
                pass

    def log_message(self, fmt: str, *args: Any) -> None:  # keep stdout clean
        return


class LiveProvider:
    """Poll the newest recording file; payload reflects everything seen so far."""

    def __init__(self, log_dir: Path, evaluator: Any | None) -> None:
        self.log_dir = log_dir
        self.evaluator = evaluator
        self.rec: dict[str, Any] | None = None
        self.path: Path | None = None
        self.mtime = 0.0
        self.lock = threading.Lock()
        self._eval_lock = threading.Lock()

    def _latest(self) -> Path | None:
        candidates = sorted(
            list(self.log_dir.glob("rec_*_1khz.npz")) + list(self.log_dir.glob("rec_*_sim.npz")),
            key=lambda p: p.stat().st_mtime,
        )
        return candidates[-1] if candidates else None

    def refresh(self) -> None:
        try:
            path = self._latest()
            if path is None:
                return
            mtime = path.stat().st_mtime
            with self.lock:
                if path == self.path and mtime == self.mtime:
                    return
            rec = load_recording(path)
            with self.lock:
                self.path, self.rec, self.mtime = path, rec, mtime
        except Exception:  # noqa: BLE001 - keep serving the last good snapshot
            return

    def payload(self) -> dict[str, Any]:
        self.refresh()
        with self.lock:
            rec = self.rec
        if rec is None:
            return _empty_payload()
        with self._eval_lock:
            return snapshot_payload(rec, WINDOW_S, evaluator=self.evaluator)


class ReplayProvider:
    """Serve a finished recording as if live, at ``speed`` × real time."""

    def __init__(self, path: Path, speed: float, evaluator: Any | None) -> None:
        self.rec = load_recording(path)
        self.speed = max(0.01, float(speed))
        self.evaluator = evaluator
        self._eval_lock = threading.Lock()
        self.t_start_wall = time.monotonic()
        if len(self.rec["t_wall"]) > 0:
            self.t0 = float(self.rec["t_wall"][0])
            self.span = float(self.rec["t_wall"][-1] - self.t0)
        else:
            self.t0 = 0.0
            self.span = 0.0

    def payload(self) -> dict[str, Any]:
        elapsed = (time.monotonic() - self.t_start_wall) * self.speed
        t_end = self.t0 + min(elapsed, self.span)
        with self._eval_lock:
            return snapshot_payload(self.rec, WINDOW_S, t_end=t_end, evaluator=self.evaluator)


def _evaluator() -> Any | None:
    try:
        from assembly.manipulability import Evaluator  # noqa: PLC0415

        return Evaluator(ensure_model=False)
    except Exception as exc:  # noqa: BLE001
        print(f"[warn] manipulability evaluator unavailable: {exc}")
        return None


def run_server(provider: Any, port: int) -> None:
    handler = type("BoundHandler", (MonitorHandler,), {"provider": provider})
    httpd = ThreadingHTTPServer(("0.0.0.0", port), handler)
    print(f"[ok] monitor on http://127.0.0.1:{port}/  (Ctrl+C to stop)")
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        httpd.server_close()


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    mode = ap.add_mutually_exclusive_group(required=True)
    mode.add_argument("--live", action="store_true", help=f"poll newest recording in {LOG_DIR}")
    mode.add_argument("--replay", metavar="NPZ", help="replay a finished recording")
    ap.add_argument("--port", type=int, default=8765)
    ap.add_argument("--speed", type=float, default=1.0, help="replay speed multiplier (default 1.0)")
    ap.add_argument("--log-dir", type=Path, default=LOG_DIR, help="directory polled in --live mode")
    args = ap.parse_args()

    ev = _evaluator()
    if args.live:
        provider: Any = LiveProvider(args.log_dir, ev)
    else:
        path = Path(args.replay).expanduser().resolve()
        if not path.is_file():
            print(f"[error] no such recording: {path}")
            return 2
        provider = ReplayProvider(path, args.speed, ev)
    run_server(provider, args.port)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
