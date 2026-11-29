#!/usr/bin/env python3
"""Quality checks for a fixed-rate recording."""

from __future__ import annotations

import json
import time
from pathlib import Path

import numpy as np


def _percentile_ms(values: np.ndarray) -> dict[str, float | None]:
    if len(values) == 0:
        return {"p50": None, "p99": None, "max": None}
    return {
        "p50": round(float(np.percentile(values, 50)) * 1e3, 3),
        "p99": round(float(np.percentile(values, 99)) * 1e3, 3),
        "max": round(float(values.max()) * 1e3, 3),
    }


def rate_stats(t_wall: np.ndarray, *, target_hz: float, t_sim: np.ndarray | None = None) -> dict:
    """Compute wall-clock (and optional sim-clock) rate, jitter, gaps and backward-time diagnostics."""
    t_wall = np.asarray(t_wall, dtype=np.float64)
    dt_wall = np.diff(t_wall)
    positive_wall = dt_wall[dt_wall > 0.0]
    wall_rate = float(1.0 / np.median(positive_wall)) if len(positive_wall) else 0.0
    wall_backwards = int((dt_wall <= 0).sum())

    if t_sim is not None:
        t_sim_arr = np.asarray(t_sim, dtype=np.float64)
        dt_sim = np.diff(t_sim_arr)
        positive_sim = dt_sim[dt_sim > 0.0]
        sim_span_s = round(float(t_sim_arr[-1] - t_sim_arr[0]), 3) if len(t_sim_arr) > 1 else 0.0
        sim_rate = float(1.0 / np.median(positive_sim)) if len(positive_sim) else 0.0
        dt_sim_ms = _percentile_ms(dt_sim)
        sim_backwards = int((dt_sim <= 0).sum())
    else:
        sim_span_s = 0.0
        sim_rate = 0.0
        dt_sim_ms = {"p50": None, "p99": None, "max": None}
        sim_backwards = 0

    return {
        "n": int(len(t_wall)),
        "wall_span_s": round(float(t_wall[-1] - t_wall[0]), 3) if len(t_wall) > 1 else 0.0,
        "sim_span_s": sim_span_s,
        "sim_rate_hz": round(sim_rate, 1),
        "sim_rate_ok": bool(t_sim is not None and len(positive_sim) and sim_rate >= 0.99 * target_hz),
        "wall_rate_hz": round(wall_rate, 1),
        "target_rate_hz": float(target_hz),
        "wall_rate_ok": bool(len(positive_wall) and wall_rate >= 0.99 * target_hz),
        "dt_sim_ms": dt_sim_ms,
        "dt_wall_ms": _percentile_ms(dt_wall),
        "wall_gaps_over_2ms": int((dt_wall > 2e-3).sum()),
        "wall_backwards": wall_backwards,
        "sim_backwards": sim_backwards,
    }


def recording_stats(path: str | Path, *, target_hz: float = 1000.0) -> dict:
    """Read one bridge recording and return strict wall-clock quality statistics."""
    path = Path(path).expanduser().resolve()
    with np.load(path, allow_pickle=False) as data:
        if "t_wall" not in data.files:
            raise ValueError(f"not a fixed-rate bridge recording: {path.name}")
        meta = json.loads(str(data["meta"])) if "meta" in data.files else {}
        t_sim = data["t_sim"] if "t_sim" in data.files else None
        stats = rate_stats(data["t_wall"], target_hz=target_hz, t_sim=t_sim)
        stats["missed_slots"] = int(meta.get("missed_slots", 0))
        stats["overrun"] = int(meta.get("overrun", 0))
        stats["physics_hz"] = int(meta.get("physics_hz", 0))
        stats["source_hz"] = int(meta.get("sample_hz", target_hz))
        stats["source_n"] = stats["n"]
    stats["path"] = str(path)
    stats["bytes"] = path.stat().st_size
    return stats


def write_1khz(sim_path: str | Path, out_path: str | Path, target_hz: int = 1000) -> dict:
    """Validate/decimate a bridge recording to 1 kHz and write a normalized copy."""
    if target_hz != 1000:
        raise ValueError("the bridge recorder output is fixed at 1 kHz")
    source = Path(sim_path).expanduser().resolve()
    output = Path(out_path).expanduser().resolve()
    output.parent.mkdir(parents=True, exist_ok=True)
    with np.load(source, allow_pickle=False) as data:
        if "t_wall" not in data.files:
            raise ValueError(f"{source.name} is not a bridge recording: {data.files}")
        t_sim_raw = data["t_sim"] if "t_sim" in data.files else None
        raw_stats = rate_stats(data["t_wall"], target_hz=target_hz, t_sim=t_sim_raw)
        meta = json.loads(str(data["meta"])) if "meta" in data.files else {}
        src_hz = float(meta.get("sample_hz") or (meta.get("physics_hz") if meta.get("source") == "bridge_physics_sync" else target_hz) or target_hz)
        stride = max(1, int(round(src_hz / float(target_hz))))
        raw_n = len(data["t_wall"])
        arrays: dict[str, np.ndarray] = {}
        for key, value in data.items():
            if key == "meta":
                continue
            if key.startswith("event_"):
                arr = value.copy()
                if key == "event_sample_index" and stride > 1 and len(arr) > 0:
                    n_out = len(range(0, raw_n, stride))
                    arr = np.where(arr >= 0, np.clip(arr // stride, 0, max(0, n_out - 1)), arr)
                arrays[key] = arr
            elif value.ndim >= 1 and value.shape[0] == raw_n:
                arrays[key] = value[::stride].copy()
            else:
                arrays[key] = value.copy()
    t_sim_out = arrays["t_sim"] if "t_sim" in arrays else None
    stats = rate_stats(arrays["t_wall"], target_hz=target_hz, t_sim=t_sim_out)
    n_out = len(arrays["t_wall"])
    new_meta = {
        **meta,
        "source": "bridge_1khz",
        "raw_source": meta.get("source"),
        "raw_path": str(source),
        "raw_n": raw_n,
        "target_rate_hz": int(target_hz),
        "decimation": stride,
        "stride": stride,
        "n": n_out,
        "rate_hz": stats["sim_rate_hz"] if meta.get("source") == "bridge_physics_sync" else stats["wall_rate_hz"],
        "sim_rate_hz": stats["sim_rate_hz"],
        "wall_rate_hz": stats["wall_rate_hz"],
        "written": time.strftime("%Y-%m-%d %H:%M:%S"),
    }
    arrays["meta"] = np.array(json.dumps(new_meta, ensure_ascii=False))
    temporary = output.with_name(output.name + ".part")
    with open(temporary, "wb") as file_handle:
        np.savez_compressed(file_handle, **arrays)
    temporary.replace(output)
    stats.update(
        {
            "path": str(output),
            "bytes": output.stat().st_size,
            "raw": raw_stats,
            "stride": stride,
            "source_hz": int(round(src_hz)),
            "source_n": raw_n,
        }
    )
    return stats
