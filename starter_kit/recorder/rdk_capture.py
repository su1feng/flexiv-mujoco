"""Slow-polling RDK capture: the controller-side estimates, at whatever rate Studio sends them.

Measured 2026-11-29 (``logs/rdk_state_rate_*.txt``): ``robot.states()`` updates at ~330 Hz
regardless of how fast it is polled, two clients get ~240 Hz each, a fresh RobotControlApp
refuses the version handshake for up to a minute, and the timestamp jumps backwards by ~1 s
about once per 10 s of busy polling. Hence: 0.5 ms sleeps (18% of a core, same capture rate
as busy polling), connection retry, strict de-duplication by timestamp, and backward
timestamps are dropped and counted instead of written out of order.

Read-only: no Enable, no SwitchMode, nothing but ``states()`` plus ``mode()`` /
``operational_status()`` at a low rate for the status track.
"""

from __future__ import annotations

import json
import time
from pathlib import Path

import numpy as np

STATE_VECTOR_FIELDS = (
    ("q", 7),
    ("dq", 7),
    ("tau", 7),
    ("tau_ext", 7),
    ("tcp_pose", 7),
    ("tcp_vel", 6),
    ("ext_wrench_in_world", 6),
)
MAX_JUMP_EVENTS = 1000


def _vec(value, width: int) -> list[float]:
    out = [float(v) for v in value]
    if len(out) != width:
        raise ValueError(f"expected {width} values, got {len(out)}")
    return out


class RdkCapture:
    """Poll ``robot.states()`` once per call; buffers in plain lists, saved as an .npz."""

    def __init__(
        self,
        robot_factory,
        *,
        poll_interval_s: float = 0.0005,
        status_hz: float = 10.0,
        jump_threshold_s: float = 0.05,
    ) -> None:
        poll_interval_s = float(poll_interval_s)
        status_hz = float(status_hz)
        jump_threshold_s = float(jump_threshold_s)
        if not (poll_interval_s >= 0.0):
            raise ValueError(f"poll_interval_s must be >= 0, got {poll_interval_s}")
        if not (status_hz > 0.0):
            raise ValueError(f"status_hz must be > 0, got {status_hz}")
        if not (jump_threshold_s > 0.0):
            raise ValueError(f"jump_threshold_s must be > 0, got {jump_threshold_s}")
        self.robot_factory = robot_factory
        self.poll_interval_s = poll_interval_s
        self.status_period = 1.0 / status_hz
        self.jump_threshold_s = jump_threshold_s
        self.robot = None
        self.connected_at: float | None = None
        self.rows: list[list[float]] = []  # t_robot, t_wall, then STATE_VECTOR_FIELDS
        self.status: list[tuple[float, str, str]] = []  # t_wall, mode, operational status
        self.polls = 0
        self.duplicates = 0
        self.backwards = 0
        self.status_errors = 0
        self.jump_events: list[dict] = []
        self.jump_events_dropped = 0
        self._last_ts: float | None = None
        self._last_status_t = 0.0
        self._row_width = 2 + sum(w for _, w in STATE_VECTOR_FIELDS)

    def _record_jump(self, event: dict) -> None:
        if len(self.jump_events) < MAX_JUMP_EVENTS:
            self.jump_events.append(event)
        else:
            self.jump_events_dropped += 1

    # -- connection ------------------------------------------------------------------------
    def connect(self, attempts: int = 15, gap_s: float = 4.0) -> dict:
        """Robot(sn) with retries: a fresh RobotControlApp fails the version sync for ~1 min."""
        if attempts < 1:
            raise ValueError(f"attempts must be >= 1, got {attempts}")
        gap_s = float(gap_s)
        if not (gap_s >= 0.0):
            raise ValueError(f"gap_s must be >= 0, got {gap_s}")
        last_exc: Exception | None = None
        for attempt in range(1, attempts + 1):
            try:
                self.robot = self.robot_factory()
                self.connected_at = time.time()
                return self.robot_status()
            except RuntimeError as exc:
                last_exc = exc
                print(f"[rdk-capture] connect attempt {attempt}/{attempts} failed: {str(exc)[:80]}")
                if attempt < attempts and gap_s > 0.0:
                    time.sleep(gap_s)
        raise ConnectionError(f"could not connect to the robot after {attempts} attempts: {last_exc}")

    def robot_status(self) -> dict:
        r = self.robot
        return {
            "connected": bool(r.connected()),
            "mode": r.mode().name,
            "status": r.operational_status().name,
        }

    # -- polling ---------------------------------------------------------------------------
    def poll_once(self) -> bool:
        """One ``states()`` call. True if a new (not duplicate, not backwards) sample was kept."""
        if self.robot is None:
            raise RuntimeError("not connected")
        states = self.robot.states()
        sec, nsec = states.timestamp
        ts = sec + nsec * 1e-9
        wall = time.time()
        self.polls += 1
        kept = False
        if self._last_ts is None or ts > self._last_ts:
            row = [ts, wall]
            for name, width in STATE_VECTOR_FIELDS:
                row.extend(_vec(getattr(states, name), width))
            self.rows.append(row)
            kept = True
            if self._last_ts is not None and ts - self._last_ts > self.jump_threshold_s:  # a gap in the stream
                self._record_jump({"kind": "gap", "t_prev": self._last_ts, "t": ts, "t_wall": wall})
        elif ts == self._last_ts:
            self.duplicates += 1
        else:
            self.backwards += 1
            if self._last_ts - ts > self.jump_threshold_s:
                self._record_jump({"kind": "backward", "t_prev": self._last_ts, "t": ts, "t_wall": wall})
        if kept:
            self._last_ts = ts
        if wall - self._last_status_t >= self.status_period:
            self._last_status_t = wall
            try:
                self.status.append((wall, self.robot.mode().name, self.robot.operational_status().name))
            except Exception:  # status track is best effort
                self.status_errors += 1
        return kept

    def run(self, should_stop, *, idle_check=None) -> None:
        """Poll until ``should_stop()`` is true; ``idle_check(capture, now)`` may extend/shorten."""
        while True:
            self.poll_once()
            now = time.time()
            if should_stop(now):
                break
            if idle_check is not None and idle_check(self, now):
                break
            time.sleep(self.poll_interval_s)

    @property
    def last_wall(self) -> float | None:
        return self.rows[-1][1] if self.rows else None

    def current_mode(self) -> str | None:
        return self.status[-1][1] if self.status else None

    # -- output ----------------------------------------------------------------------------
    def arrays(self) -> dict[str, np.ndarray]:
        rows = np.array(self.rows, dtype=np.float64).reshape(len(self.rows), self._row_width)
        out = {"t_robot": rows[:, 0], "t_wall": rows[:, 1]}
        col = 2
        for name, width in STATE_VECTOR_FIELDS:
            out[name] = rows[:, col : col + width].astype(np.float32)
            col += width
        if self.status:
            st = np.array(self.status, dtype=object)
            out["status_t_wall"] = st[:, 0].astype(np.float64)
            out["status_mode"] = st[:, 1].astype(str)
            out["status_state"] = st[:, 2].astype(str)
        return out

    def stats(self) -> dict:
        if not self.rows:
            return {
                "n": 0,
                "polls": self.polls,
                "duplicates": self.duplicates,
                "backwards": self.backwards,
                "jump_events": self.jump_events,
                "jump_events_dropped": self.jump_events_dropped,
                "status_errors": self.status_errors,
                "wall_span_s": 0.0,
                "rate_hz": None,
                "robot_time_advance_per_wall": None,
                "dt_wall_ms": {
                    "p50": None,
                    "p99": None,
                    "max": None,
                    "over_2ms": 0,
                    "over_5ms": 0,
                },
                "first_t_wall": None,
                "last_t_wall": None,
                "first_t_robot": None,
                "last_t_robot": None,
                "latency_wall_minus_robot_ms_p50": None,
            }
        t_wall = np.array([r[1] for r in self.rows])
        t_robot = np.array([r[0] for r in self.rows])
        dt_wall = np.diff(t_wall)
        pct = lambda a, q: float(np.percentile(a, q)) if len(a) else None  # noqa: E731
        span = float(t_wall[-1] - t_wall[0]) if len(t_wall) > 1 else 0.0
        return {
            "n": len(self.rows),
            "polls": self.polls,
            "duplicates": self.duplicates,
            "backwards": self.backwards,
            "jump_events": self.jump_events,
            "jump_events_dropped": self.jump_events_dropped,
            "status_errors": self.status_errors,
            "wall_span_s": round(span, 3),
            "rate_hz": round(len(self.rows) / span, 1) if span > 0 else None,
            "robot_time_advance_per_wall": round(float((t_robot[-1] - t_robot[0]) / span), 4) if span > 0 else None,
            "dt_wall_ms": {
                "p50": round(pct(dt_wall, 50) * 1e3, 3) if len(dt_wall) else None,
                "p99": round(pct(dt_wall, 99) * 1e3, 3) if len(dt_wall) else None,
                "max": round(float(dt_wall.max()) * 1e3, 3) if len(dt_wall) else None,
                "over_2ms": int((dt_wall > 2e-3).sum()),
                "over_5ms": int((dt_wall > 5e-3).sum()),
            },
            "first_t_wall": float(t_wall[0]),
            "last_t_wall": float(t_wall[-1]),
            "first_t_robot": float(t_robot[0]),
            "last_t_robot": float(t_robot[-1]),
            "latency_wall_minus_robot_ms_p50": round(pct(t_wall - t_robot, 50) * 1e3, 3),
        }

    def save(self, path: Path, meta: dict | None = None) -> dict:
        path = Path(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        arrays = self.arrays()
        stats = self.stats()
        arrays["meta"] = np.array(
            json.dumps(
                {
                    "source": "rdk",
                    "fields": [name for name, _ in STATE_VECTOR_FIELDS] + ["t_robot", "t_wall"],
                    "poll_interval_s": self.poll_interval_s,
                    "stats": stats,
                    **(meta or {}),
                },
                ensure_ascii=False,
            )
        )
        tmp = path.with_name(path.name + ".part")
        with open(tmp, "wb") as fh:
            np.savez_compressed(fh, **arrays)
        tmp.replace(path)
        stats["path"] = str(path)
        stats["bytes"] = path.stat().st_size
        return stats
