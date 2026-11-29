#!/usr/bin/env python3
"""Offline analysis of one assembly recording, or baseline-vs-optimized comparison.

Works on the bridge truth channel written by ``scripts/record_task.py``
(``rec_<stamp>_1khz.npz`` / ``rec_<stamp>_sim.npz``); tolerates recordings that
carry no stage events (e.g. rate smoke tests) by reporting the un-staged metrics
only.

Examples
--------
python scripts/analyze_recording.py starter_kit/logs/rec_20260101_000000_1khz.npz
python scripts/analyze_recording.py starter_kit/logs/rec_X.npz --out out/baseline
python scripts/analyze_recording.py --compare out/baseline/summary.json out/optimized/summary.json
"""

from __future__ import annotations

import argparse
import csv
from datetime import datetime
import json
import logging
import math
import re
import sys
from pathlib import Path
from typing import Any

import numpy as np

logger = logging.getLogger(__name__)
_UNSET: Any = object()

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))
SK = ROOT / "starter_kit"
if str(SK) not in sys.path:
    sys.path.insert(0, str(SK))

from recorder.downsample import recording_stats  # noqa: E402
from assembly import config as C  # noqa: E402

FORCE_KEYS = ("fx", "fy", "fz", "mx", "my", "mz")
SERIES_STRIDE_TARGET_HZ = 50.0  # series.csv / score-eval decimation
SCORE_STRIDE_MAX = 20  # never evaluate scores at more than this stride


def _jsonable(obj: Any) -> Any:
    if isinstance(obj, dict):
        return {str(k): _jsonable(v) for k, v in obj.items()}
    if isinstance(obj, (list, tuple)):
        return [_jsonable(v) for v in obj]
    if isinstance(obj, (np.floating, float)):
        return None if not math.isfinite(float(obj)) else float(obj)
    if isinstance(obj, (np.integer, int, bool, str)) or obj is None:
        return obj
    if isinstance(obj, np.ndarray):
        return _jsonable(obj.tolist())
    return str(obj)


# ---------------------------------------------------------------- recording ---
def load_recording(path: str | Path) -> dict[str, Any]:
    path = Path(path).expanduser().resolve()
    with np.load(path, allow_pickle=False) as data:
        if "t_wall" not in data.files:
            raise ValueError(f"{path.name}: not a bridge recording (missing t_wall)")
        rec: dict[str, Any] = {k: data[k] for k in data.files}
    rec["path"] = str(path)
    rec["meta"] = json.loads(str(rec["meta"])) if "meta" in rec else {}
    # events -> (t_wall, t_sim, sample_index, label) dicts, sorted by time
    rec["events"] = []
    if "event_label" in rec and len(rec["event_label"]):
        idx_key = "event_sample_index" if "event_sample_index" in rec else "event_cycle"
        has_sim = "event_t_sim" in rec
        has_idx = idx_key in rec
        for i in range(len(rec["event_label"])):
            rec["events"].append(
                {
                    "t_wall": float(rec["event_t_wall"][i]),
                    "t_sim": float(rec["event_t_sim"][i]) if has_sim else 0.0,
                    "sample_index": int(rec[idx_key][i]) if has_idx else -1,
                    "label": str(rec["event_label"][i]),
                }
            )
        rec["events"].sort(key=lambda e: e["t_wall"])
    return rec


_LOG_STAGE_START = re.compile(r"^(\d{4}-\d{2}-\d{2} \d{2}:\d{2}:\d{2}),(\d{3})\s+\w+\s+=====\s+stage\s+(\w+)\s+=====")
_LOG_STAGE_DONE = re.compile(r"^(\d{4}-\d{2}-\d{2} \d{2}:\d{2}:\d{2}),(\d{3})\s+\w+\s+stage\s+(\w+)\s+done:")


def parse_assembly_log_events(log_path: str | Path) -> list[dict[str, Any]]:
    """Parse ``assembly_*.log`` stage lines into event dicts matching the bridge event schema."""
    events: list[dict[str, Any]] = []
    for line in Path(log_path).expanduser().read_text(encoding="utf-8", errors="replace").splitlines():
        m_start = _LOG_STAGE_START.match(line)
        if m_start:
            ts = datetime.strptime(m_start.group(1), "%Y-%m-%d %H:%M:%S").timestamp() + int(m_start.group(2)) * 1e-3
            events.append({"t_wall": ts, "t_sim": 0.0, "sample_index": -1, "label": f"stage:{m_start.group(3)}:start"})
            continue
        m_done = _LOG_STAGE_DONE.match(line)
        if m_done:
            ts = datetime.strptime(m_done.group(1), "%Y-%m-%d %H:%M:%S").timestamp() + int(m_done.group(2)) * 1e-3
            events.append({"t_wall": ts, "t_sim": 0.0, "sample_index": -1, "label": f"stage:{m_done.group(3)}:done"})
    events.sort(key=lambda e: e["t_wall"])
    return events


def stage_segments(rec: dict[str, Any]) -> list[dict[str, Any]]:
    """Turn ``stage:<name>:start/done/error`` events into [start, end) wall ranges."""
    starts: dict[str, dict[str, Any]] = {}
    out: list[dict[str, Any]] = []
    for ev in rec["events"]:
        label = ev["label"]
        if not label.startswith("stage:") or label.count(":") < 2:
            continue
        _, name, kind = label.split(":", 2)
        if kind == "start":
            starts[name] = ev
        elif kind in ("done", "error"):
            if name in starts:
                out.append(
                    {
                        "name": name,
                        "ok": kind == "done",
                        "t0": starts.pop(name)["t_wall"],
                        "t1": ev["t_wall"],
                    }
                )
    t_wall = rec["t_wall"]
    for name, ev in starts.items():  # unterminated (crash / early stop)
        t1 = float(t_wall[-1]) if len(t_wall) else float(ev["t_wall"])
        out.append({"name": name, "ok": False, "t0": ev["t_wall"], "t1": t1})
    out.sort(key=lambda s: s["t0"])
    return out


def _hold_mask(rec: dict[str, Any], segments: list[dict[str, Any]]) -> np.ndarray:
    """True while the bolt is held: after stage 'grasp' succeeded until 'release'."""
    n = len(rec["t_wall"])
    mask = np.zeros(n, dtype=bool)
    if n == 0:
        return mask
    holding = False
    start = 0.0
    segs = [s for s in segments if s["name"] in ("grasp", "release")]
    for s in segs:
        if s["name"] == "grasp" and s["ok"]:
            holding = True
            start = s["t1"]
            end = rec["t_wall"][-1]
        elif s["name"] == "release" and holding:
            end = s["t0"]
            mask |= (rec["t_wall"] >= start) & (rec["t_wall"] <= end)
            holding = False
    if holding:  # recording stopped before release
        mask |= rec["t_wall"] >= start
    if not mask.any() and "gripper_width" in rec:
        # fallback: closed gripper + bolt near TCP
        bolt = rec.get("bolt_pos")
        if bolt is not None:
            near = np.linalg.norm(bolt - rec["tcp_pos"], axis=1) < 0.10
            gw = np.asarray(rec["gripper_width"]).reshape(-1)
            mask = (gw < 0.03) & near
    return mask


def _quat_x_axis(quat: np.ndarray) -> np.ndarray:
    """World x-axis of the tool from wxyz quaternions (n,4) -> (n,3)."""
    w, x, y, z = quat[:, 0], quat[:, 1], quat[:, 2], quat[:, 3]
    return np.stack(
        (
            1 - 2 * (y * y + z * z),
            2 * (x * y + w * z),
            2 * (x * z - w * y),
        ),
        axis=1,
    )


# ------------------------------------------------------------------ metrics ---
def sampling_metrics(rec: dict[str, Any]) -> dict[str, Any]:
    return recording_stats(rec["path"])


def stage_metrics(
    rec: dict[str, Any], segments: list[dict[str, Any]], hold: np.ndarray
) -> list[dict[str, Any]]:
    t = rec["t_wall"]
    tcp = rec["tcp_pos"]
    w = rec.get("wrench_truth")
    rows = []
    for s in segments:
        m = (t >= s["t0"]) & (t < s["t1"])
        if not m.any():
            continue
        i0, i1 = int(np.argmax(m)), int(len(m) - np.argmax(m[::-1]))
        dt = t[m]
        seg: dict[str, Any] = {
            "stage": s["name"],
            "ok": s["ok"],
            "duration_s": round(float(dt[-1] - dt[0]), 3),
            "n_samples": int(m.sum()),
        }
        d = np.linalg.norm(np.diff(tcp[m], axis=0), axis=1)
        seg["tcp_path_m"] = round(float(d.sum()), 4)
        if len(dt) > 1:
            dt_step = np.diff(dt)
            pos = dt_step > 0
            seg["tcp_max_speed_mps"] = round(float((d[pos] / dt_step[pos]).max()), 4) if pos.any() else 0.0
        if w is not None:
            f = w[m][:, :3]
            seg["force_peak_n"] = round(float(np.linalg.norm(f, axis=1).max()), 2)
            seg["fz_min_n"] = round(float(f[:, 2].min()), 2)
            seg["fz_max_n"] = round(float(f[:, 2].max()), 2)
        rows.append(seg)
    return rows


def joint_metrics(
    rec: dict[str, Any],
    segments: list[dict[str, Any]],
    *,
    jnt_range: np.ndarray | None = None,
    evaluator: Any = _UNSET,
) -> list[dict[str, Any]]:
    """Per-stage joint usage: min limit margin and the joint that is closest."""
    q = rec["q"]
    jr: np.ndarray | None = None
    if jnt_range is not None:
        jr = np.asarray(jnt_range, dtype=np.float64)
    elif evaluator is _UNSET:
        try:
            from assembly.manipulability import Evaluator  # noqa: PLC0415

            ref = Evaluator(ensure_model=False)
            jr = np.asarray(ref.jnt_range, dtype=np.float64)
            del ref
        except Exception as exc:  # noqa: BLE001 - fall back to unbounded reporting
            logger.warning("joint_metrics: joint limits unavailable (%s); skipping joint margins", exc)
            return []
    elif evaluator is None or getattr(evaluator, "jnt_range", None) is None:
        logger.warning("joint_metrics: evaluator/jnt_range unavailable; skipping joint margins")
        return []
    else:
        jr = np.asarray(evaluator.jnt_range, dtype=np.float64)
    lo, hi = jr[:, 0], jr[:, 1]
    margins = np.minimum(q - lo, hi - q)  # (n,7) rad
    margins_deg = np.degrees(margins)
    rows = []
    for s in segments:
        m = (rec["t_wall"] >= s["t0"]) & (rec["t_wall"] < s["t1"])
        if not m.any():
            continue
        mg = margins_deg[m]
        j = int(np.unravel_index(np.argmin(mg), mg.shape)[1])
        rows.append(
            {
                "stage": s["name"],
                "min_margin_deg": round(float(mg.min()), 2),
                "min_margin_joint": j + 1,
                "dq_max_deg_s": round(float(np.abs(np.degrees(rec["dq"][m])).max()), 1),
            }
        )
    return rows


def configuration_metrics(
    rec: dict[str, Any],
    segments: list[dict[str, Any]],
    hold: np.ndarray,
    *,
    evaluator: Any = _UNSET,
) -> dict[str, Any]:
    """Score series (stride-decimated) + key-point / per-stage minima.

    Evaluation point follows the design: TCP before the bolt is held, bolt tip
    while held. Scores use the calibrated references in score_refs.json.
    """
    if evaluator is _UNSET:
        try:
            from assembly.manipulability import Evaluator  # noqa: PLC0415

            ev = Evaluator(ensure_model=False)
        except Exception as exc:  # noqa: BLE001
            return {"error": f"manipulability unavailable: {exc}"}
    elif evaluator is None:
        return {"error": "manipulability unavailable"}
    else:
        ev = evaluator

    q = rec["q"]
    t = np.asarray(rec["t_wall"], dtype=np.float64)
    if len(t) == 0:
        return {"error": "empty recording"}
    dt_all = np.diff(t)
    pos_dt_all = dt_all[dt_all > 0]
    if pos_dt_all.size > 0:
        med_dt_all = float(np.median(pos_dt_all))
        sample_hz = 1.0 / med_dt_all
        stride = max(1, min(int(round(sample_hz / SERIES_STRIDE_TARGET_HZ)), SCORE_STRIDE_MAX))
    else:
        stride = 1
    idx = np.arange(0, len(t), stride)
    scores = np.zeros(len(idx))
    subs_min = {k: math.inf for k in ("lin", "ang", "ins", "yaw", "iso", "margin")}
    for k, i in enumerate(idx):
        m = ev.evaluate(q[i], "tip" if hold[i] else "tcp")
        scores[k] = m.score
        for name in subs_min:
            subs_min[name] = min(subs_min[name], m.subs[name])
    t_s = t[idx] - t[0]

    eval_hz = 0.0
    if len(idx) > 1:
        dt_idx = np.diff(t[idx])
        pos_dt_idx = dt_idx[dt_idx > 0]
        if pos_dt_idx.size > 0:
            median_dt = float(np.median(pos_dt_idx))
            if median_dt > 0.0:
                eval_hz = round(1.0 / median_dt, 1)

    result: dict[str, Any] = {
        "stride": stride,
        "eval_hz": eval_hz,
        "score_min": round(float(scores.min()), 4),
        "score_median": round(float(np.median(scores)), 4),
        "score_at_min_t": round(float(t_s[int(np.argmin(scores))]), 3),
        "subs_min": {k: round(v, 4) for k, v in subs_min.items()},
        "series": {"t": t_s.round(4).tolist(), "score": scores.round(4).tolist()},
        "stages": [],
    }

    # per-stage minima + key points at stage boundaries
    for s in segments:
        m = (t >= s["t0"]) & (t < s["t1"])
        if not m.any():
            continue
        lo_i = int(np.argmax(m))
        hi_i = int(len(m) - np.argmax(m[::-1]))
        seg_mask = (idx >= lo_i) & (idx < hi_i)
        entry: dict[str, Any] = {"stage": s["name"]}
        stage_scores: list[float] = []
        if seg_mask.any():
            stage_scores.append(float(scores[seg_mask].min()))
        for tag, i in (("start_q", lo_i), ("end_q", hi_i - 1)):
            mm = ev.evaluate(q[i], "tip" if hold[i] else "tcp")
            entry[tag] = {"score": round(mm.score, 4), "subs": {k: round(v, 3) for k, v in mm.subs.items()}}
            stage_scores.append(float(mm.score))
        entry["score_min"] = round(min(stage_scores), 4)
        result["stages"].append(entry)

    # key points without events: score at first/last sample so summary is never empty
    if not segments:
        for tag, i in (("first", 0), ("last", len(t) - 1)):
            mm = ev.evaluate(q[i], "tip" if hold[i] else "tcp")
            result[tag] = {"score": round(mm.score, 4), "subs": {k: round(v, 3) for k, v in mm.subs.items()}}
    return result


def rotation90_metrics(
    rec: dict[str, Any],
    hold: np.ndarray,
    *,
    evaluator: Any = _UNSET,
) -> dict[str, Any] | None:
    """Score just before vs just after the ~90° bolt reorientation (same TCP pos).

    The tool x-axis points from tip toward TCP; while carrying it swings from
    horizontal to vertical. We detect the swing inside the held window and take
    the nearest samples before/after it for a same-position comparison.
    """
    if not hold.any() or "tcp_quat" not in rec:
        return None
    if evaluator is _UNSET:
        try:
            from assembly.manipulability import Evaluator  # noqa: PLC0415

            ev = Evaluator(ensure_model=False)
        except Exception:  # noqa: BLE001
            return None
    elif evaluator is None:
        return None
    else:
        ev = evaluator
    x_ax = _quat_x_axis(rec["tcp_quat"])
    down = x_ax[:, 2]  # cos(angle between tool x and world +z); vertical bolt -> |down| ≈ 1
    # rotation window: tool x tilts from ~horizontal (|down|<0.2) to vertical (|down|>0.95)
    held = np.where(hold)[0]
    tilted = held[np.abs(down[held]) > 0.95]
    if len(tilted) == 0:
        return None
    after = int(tilted[0])
    flat = held[(held < after) & (np.abs(down[held]) < 0.2)]
    if len(flat) == 0:
        return None
    before = int(flat[-1])
    pos_delta = float(np.linalg.norm(rec["tcp_pos"][after] - rec["tcp_pos"][before]))
    out: dict[str, Any] = {
        "t_before_s": round(float(rec["t_wall"][before] - rec["t_wall"][0]), 3),
        "t_after_s": round(float(rec["t_wall"][after] - rec["t_wall"][0]), 3),
        "tcp_pos_delta_m": round(pos_delta, 4),
    }
    for tag, i in (("before", before), ("after", after)):
        m = ev.evaluate(rec["q"][i], "tip")
        out[tag] = {
            "score": round(m.score, 4),
            "subs": {k: round(v, 3) for k, v in m.subs.items()},
            "f_ins": round(m.f_ins, 4),
            "kappa_lin": round(m.kappa_lin, 2) if math.isfinite(m.kappa_lin) else None,
            "kappa_ang": round(m.kappa_ang, 2) if math.isfinite(m.kappa_ang) else None,
            "min_margin_deg": round(m.margin_deg, 2),
            "nearest_limit_joint": int(m.nearest_limit_joint + 1),
        }
    return out


def insert_metrics(rec: dict[str, Any], segments: list[dict[str, Any]]) -> dict[str, Any] | None:
    """Task-specific metrics for the insert stage (z depth, lateral force, Fz tracking)."""
    ins_segs = [s for s in segments if s["name"] == "insert"]
    if not ins_segs:
        return None
    s = ins_segs[-1]
    t = rec["t_wall"]
    m = (t >= s["t0"]) & (t < s["t1"])
    if not m.any():
        return None
    z = rec["tcp_pos"][m, 2].astype(np.float64)
    out: dict[str, Any] = {
        "z_start_m": round(float(z[0]), 5),
        "z_min_m": round(float(z.min()), 5),
        "z_end_m": round(float(z[-1]), 5),
        "z_drop_mm": round(float((z[0] - z.min()) * 1e3), 2),
    }
    if "wrench_truth" in rec:
        w = rec["wrench_truth"][m].astype(np.float64)
        fxy = np.linalg.norm(w[:, :2], axis=1)
        out["fxy_p95_n"] = round(float(np.percentile(fxy, 95)), 2)
        out["fxy_max_n"] = round(float(fxy.max()), 2)
        out["fz_min_n"] = round(float(w[:, 2].min()), 2)
        out["fz_max_n"] = round(float(w[:, 2].max()), 2)
        out["fz_p95_abs_n"] = round(float(np.percentile(np.abs(w[:, 2]), 95)), 2)
    return out


def rdk_comparison_metrics(rec: dict[str, Any], rdk_path: str | Path | None = None) -> dict[str, Any] | None:
    """Compare bridge truth wrench against the sibling RDK estimate channel on overlapping wall time."""
    if "wrench_truth" not in rec or len(rec["t_wall"]) == 0:
        return None
    if rdk_path is None:
        src = Path(rec["path"])
        for suffix in ("_1khz.npz", "_sim.npz"):
            if src.name.endswith(suffix):
                cand = src.with_name(src.name[: -len(suffix)] + "_rdk.npz")
                if cand.is_file():
                    rdk_path = cand
                    break
    if rdk_path is None:
        return None
    rdk_p = Path(rdk_path).expanduser().resolve()
    if not rdk_p.is_file():
        return None
    with np.load(rdk_p, allow_pickle=False) as d:
        if "t_wall" not in d.files or "ext_wrench_in_world" not in d.files:
            return None
        tr = np.asarray(d["t_wall"], dtype=np.float64)
        wr = np.asarray(d["ext_wrench_in_world"], dtype=np.float64)
    ts = np.asarray(rec["t_wall"], dtype=np.float64)
    ws = np.asarray(rec["wrench_truth"], dtype=np.float64)
    ov = (tr >= ts[0]) & (tr <= ts[-1])
    if ov.sum() < 2:
        return {"rdk_path": str(rdk_p), "overlap_samples": int(ov.sum())}
    tr_ov, wr_ov = tr[ov], wr[ov]
    idx_hi = np.clip(np.searchsorted(ts, tr_ov), 0, len(ts) - 1)
    idx_lo = np.clip(idx_hi - 1, 0, len(ts) - 1)
    d_hi = np.abs(ts[idx_hi] - tr_ov)
    d_lo = np.abs(ts[idx_lo] - tr_ov)
    nearest = np.where(d_lo < d_hi, idx_lo, idx_hi)
    dt_pair = np.minimum(d_lo, d_hi)
    valid = dt_pair <= 0.05
    if valid.sum() < 2:
        return {"rdk_path": str(rdk_p), "overlap_samples": int(valid.sum())}
    tr_ok = tr_ov[valid]
    diff = wr_ov[valid, :3] - ws[nearest[valid], :3]
    err_norm = np.linalg.norm(diff, axis=1)
    return {
        "rdk_path": str(rdk_p),
        "rdk_samples": int(len(tr)),
        "overlap_samples": int(valid.sum()),
        "overlap_s": round(float(tr_ok[-1] - tr_ok[0]), 3),
        "fz_diff_median_n": round(float(np.median(diff[:, 2])), 3),
        "fz_diff_p95_abs_n": round(float(np.percentile(np.abs(diff[:, 2]), 95)), 3),
        "force_diff_norm_p95_n": round(float(np.percentile(err_norm, 95)), 3),
    }


# -------------------------------------------------------------------- output ---
def analyze_recording(
    path: str | Path,
    *,
    log_path: str | Path | None = None,
    rdk_path: str | Path | None = None,
) -> dict[str, Any]:
    rec = load_recording(path)
    if log_path is not None and not rec["events"]:
        rec["events"] = parse_assembly_log_events(log_path)
    segments = stage_segments(rec)
    hold = _hold_mask(rec, segments)
    ev: Any | None = None
    try:
        from assembly.manipulability import Evaluator  # noqa: PLC0415

        ev = Evaluator(ensure_model=False)
    except Exception as exc:  # noqa: BLE001
        logger.warning("analyze_recording: manipulability evaluator unavailable (%s)", exc)
        ev = None
    summary = {
        "path": rec["path"],
        "meta": {
            k: rec["meta"].get(k)
            for k in ("physics_hz", "command_wait_ms", "sample_hz", "max_seconds", "seed")
            if k in rec["meta"]
        },
        "sampling": sampling_metrics(rec),
        "stages": stage_metrics(rec, segments, hold),
        "joints": joint_metrics(rec, segments, evaluator=ev),
        "configuration": configuration_metrics(rec, segments, hold, evaluator=ev),
        "rotation90": rotation90_metrics(rec, hold, evaluator=ev),
        "insert": insert_metrics(rec, segments),
        "rdk_comparison": rdk_comparison_metrics(rec, rdk_path),
        "hold_fraction": round(float(hold.mean()), 4) if len(hold) else 0.0,
    }
    return _jsonable(summary)


def write_outputs(summary: dict[str, Any], out_dir: str | Path, rec_path: str | Path | None = None) -> None:
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    (out_dir / "summary.json").write_text(
        json.dumps(summary, indent=2, ensure_ascii=False) + "\n", encoding="utf-8"
    )
    (out_dir / "summary.md").write_text(format_report(summary), encoding="utf-8")
    if rec_path is not None:
        write_series(Path(rec_path), out_dir / "series.csv")


def write_series(rec_path: Path, csv_path: Path) -> None:
    rec = load_recording(rec_path)
    stride = max(1, min(int(round(1.0 / SERIES_STRIDE_TARGET_HZ * 1000.0)), SCORE_STRIDE_MAX))
    idx = np.arange(0, len(rec["t_wall"]), stride)
    with csv_path.open("w", newline="", encoding="utf-8") as fh:
        wcsv = csv.writer(fh)
        wcsv.writerow(["t_s", "tcp_x", "tcp_y", "tcp_z", "fz_n", "fxy_n", "gripper_width", "ncon"])
        tcp = rec["tcp_pos"][idx]
        wr = rec["wrench_truth"][idx] if "wrench_truth" in rec else np.zeros((len(idx), 6))
        gw = np.asarray(rec["gripper_width"]).reshape(-1)[idx] if "gripper_width" in rec else np.full(len(idx), np.nan)
        nc = np.asarray(rec["ncon_tool"]).reshape(-1)[idx] if "ncon_tool" in rec else np.full(len(idx), np.nan)
        t0 = rec["t_wall"][0]
        for i in range(len(idx)):
            wcsv.writerow(
                [
                    round(float(rec["t_wall"][idx[i]] - t0), 4),
                    *[round(float(v), 5) for v in tcp[i]],
                    round(float(wr[i, 2]), 3),
                    round(float(np.linalg.norm(wr[i, :2])), 3),
                    round(float(gw[i]), 4),
                    int(nc[i]) if np.isfinite(nc[i]) else "",
                ]
            )


def _table(rows: list[dict[str, Any]], columns: list[str], headers: list[str]) -> str:
    def cell(r: dict[str, Any], c: str) -> str:
        v = r.get(c)
        return "—" if v is None else (f"{v:.3f}" if isinstance(v, float) else str(v))

    lines = ["| " + " | ".join(headers) + " |", "|" + "---|" * len(headers)]
    lines += ["| " + " | ".join(cell(r, c) for c in columns) + " |" for r in rows]
    return "\n".join(lines)


def format_report(s: dict[str, Any]) -> str:
    lines = [f"# 采集分析 · {Path(s['path']).name}", ""]
    sm = s.get("sampling", {})
    lines += [
        "## 采样质量",
        "",
        f"- 样本 {sm.get('n')}，仿真跨度 {sm.get('sim_span_s')} s（仿真采样率 {sm.get('sim_rate_hz')} Hz，"
        f"达标 {sm.get('sim_rate_ok')}），墙钟跨度 {sm.get('wall_span_s')} s（墙钟率 {sm.get('wall_rate_hz')} Hz）",
        f"- dt_sim p50/p99/max ms：{sm.get('dt_sim_ms', {}).get('p50')}/"
        f"{sm.get('dt_sim_ms', {}).get('p99')}/{sm.get('dt_sim_ms', {}).get('max')}"
        f"（回跳 {sm.get('sim_backwards')}）；"
        f"dt_wall p50/p99/max ms：{sm.get('dt_wall_ms', {}).get('p50')}/"
        f"{sm.get('dt_wall_ms', {}).get('p99')}/{sm.get('dt_wall_ms', {}).get('max')}"
        f"（>2ms 间隙 {sm.get('wall_gaps_over_2ms')}）",
        "",
    ]
    if s.get("stages"):
        lines += ["## 阶段", "", _table(s["stages"], ["stage", "ok", "duration_s", "tcp_path_m", "tcp_max_speed_mps", "force_peak_n", "fz_min_n", "fz_max_n"], ["阶段", "成功", "时长(s)", "TCP路径(m)", "最大速度(m/s)", "合力峰值(N)", "Fz min(N)", "Fz max(N)"]), ""]
    if s.get("joints"):
        lines += ["## 关节", "", _table(s["joints"], ["stage", "min_margin_deg", "min_margin_joint", "dq_max_deg_s"], ["阶段", "最小限位余量(°)", "关节", "dq 峰值(°/s)"]), ""]
    cfg = s.get("configuration") or {}
    if "error" not in cfg:
        lines += [
            "## 构型评分",
            "",
            f"- 综合分 min / median：{cfg.get('score_min')} / {cfg.get('score_median')}"
            f"（min 出现在 {cfg.get('score_at_min_t')} s）",
            f"- 子指标全程最小：{cfg.get('subs_min')}",
            "",
        ]
        stage_rows = []
        for st in cfg.get("stages", []):
            stage_rows.append(
                {
                    "stage": st["stage"],
                    "start": (st.get("start_q") or {}).get("score"),
                    "end": (st.get("end_q") or {}).get("score"),
                    "min": st.get("score_min"),
                }
            )
        if stage_rows:
            lines += ["关键点评分：", "", _table(stage_rows, ["stage", "start", "end", "min"], ["阶段", "起点", "终点", "阶段最小"]), ""]
    r90 = s.get("rotation90")
    if r90:
        b, a = r90["before"], r90["after"]
        lines += [
            "## 90° 姿态变化前后（同一 TCP 位置）",
            "",
            f"- 前 t={r90['t_before_s']}s score={b['score']}；后 t={r90['t_after_s']}s score={a['score']}；"
            f"前后 TCP 位置差 {r90['tcp_pos_delta_m']} m",
            "",
            "| 指标 | 旋转前 | 旋转后 | Δ |",
            "|---|---|---|---|",
        ]
        for k in ("lin", "ang", "ins", "yaw", "iso", "margin"):
            bv = (b.get("subs") or {}).get(k)
            av = (a.get("subs") or {}).get(k)
            dv = f"{av - bv:+.3f}" if (bv is not None and av is not None) else "—"
            lines.append(f"| {k} | {bv} | {av} | {dv} |")
        lines.append("")
    ins = s.get("insert")
    if ins:
        lines += [
            "## 插入阶段细节",
            "",
            f"- z 起点/最低/终点：{ins.get('z_start_m')} / {ins.get('z_min_m')} / {ins.get('z_end_m')} m"
            f"（下沉 {ins.get('z_drop_mm')} mm）",
            f"- 侧向力 |Fxy| p95/max：{ins.get('fxy_p95_n')} / {ins.get('fxy_max_n')} N；"
            f"Fz min/max：{ins.get('fz_min_n')} / {ins.get('fz_max_n')} N",
            "",
        ]
    rdk = s.get("rdk_comparison")
    if rdk and rdk.get("overlap_samples", 0) >= 2:
        lines += [
            "## 桥接真值 vs RDK 估计",
            "",
            f"- 重叠样本 {rdk.get('overlap_samples')}（{rdk.get('overlap_s')} s），"
            f"ΔFz 中位 {rdk.get('fz_diff_median_n')} N / p95(|ΔFz|) {rdk.get('fz_diff_p95_abs_n')} N，"
            f"p95(||ΔF||) {rdk.get('force_diff_norm_p95_n')} N",
            "",
        ]
    return "\n".join(lines) + "\n"


# ------------------------------------------------------------------- compare ---
def compare_recordings(baseline: dict[str, Any], optimized: dict[str, Any]) -> str:
    def stage_map(s: dict[str, Any]) -> dict[str, dict[str, Any]]:
        return {r["stage"]: r for r in s.get("stages", [])}

    sb, so = stage_map(baseline), stage_map(optimized)
    names = [n for n in ("prepare", "grasp", "carry", "locate", "insert", "release") if n in sb or n in so]
    lines = ["# 优化前后对比", "", "## 阶段", ""]
    lines += ["| 阶段 | 基线时长(s) | 优化后(s) | 基线合力峰值(N) | 优化后(N) |", "|---|---|---|---|---|"]
    for n in names:
        lines.append(
            f"| {n} | {sb.get(n, {}).get('duration_s', '—')} | {so.get(n, {}).get('duration_s', '—')} "
            f"| {sb.get(n, {}).get('force_peak_n', '—')} | {so.get(n, {}).get('force_peak_n', '—')} |"
        )

    def cfg(s: dict[str, Any]) -> dict[str, Any]:
        return s.get("configuration") or {}

    cb, co = cfg(baseline), cfg(optimized)
    if "error" not in cb and "error" not in co:
        lines += ["", "## 构型评分", "", "| 指标 | 基线 | 优化后 |", "|---|---|---|"]
        for key, label in (
            ("score_min", "综合分最小"),
            ("score_median", "综合分中位"),
            ("hold_fraction", "持有占比"),
        ):
            vb = cb.get(key) if key in cb else baseline.get(key)
            vo = co.get(key) if key in co else optimized.get(key)
            lines.append(f"| {label} | {vb} | {vo} |")
        for k in ("lin", "ang", "ins", "yaw", "iso", "margin"):
            vb = (cb.get("subs_min") or {}).get(k)
            vo = (co.get("subs_min") or {}).get(k)
            lines.append(f"| {k} 最小 | {vb} | {vo} |")
    jb, jo = {r["stage"]: r for r in baseline.get("joints", [])}, {
        r["stage"]: r for r in optimized.get("joints", [])
    }
    if jb or jo:
        lines += ["", "## 关节限位余量", "", "| 阶段 | 基线(°)/关节 | 优化后(°)/关节 |", "|---|---|---|"]
        for n in names:
            b = jb.get(n)
            o = jo.get(n)
            lines.append(
                f"| {n} | {(str(b['min_margin_deg']) + '/' + str(b['min_margin_joint'])) if b else '—'} "
                f"| {(str(o['min_margin_deg']) + '/' + str(o['min_margin_joint'])) if o else '—'} |"
            )
    for tag, s in (("基线", baseline), ("优化后", optimized)):
        r90 = s.get("rotation90")
        if r90:
            lines += [
                "",
                f"## {tag} 90° 前后",
                "",
                f"- 前 {r90['before']['score']} → 后 {r90['after']['score']}"
                f"（TCP 位置差 {r90['tcp_pos_delta_m']} m）",
            ]
    return "\n".join(lines) + "\n"


# ---------------------------------------------------------------------- main ---
def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("recording", nargs="?", help="rec_<stamp>_1khz.npz / _sim.npz")
    ap.add_argument("--log", default=None, help="optional assembly_*.log for stage timestamps if not embedded")
    ap.add_argument("--rdk", default=None, help="optional rec_<stamp>_rdk.npz for truth-vs-RDK comparison")
    ap.add_argument("--out", default=None, help="output directory (default: out/<recording tag>)")
    ap.add_argument(
        "--compare",
        nargs=2,
        metavar=("BASELINE", "OPTIMIZED"),
        help="compare two summary.json files instead of analyzing a recording",
    )
    ap.add_argument("--json", default=None, help="extra JSON copy of the analysis/compare result")
    args = ap.parse_args()

    if args.compare:
        b = json.loads(Path(args.compare[0]).read_text(encoding="utf-8"))
        o = json.loads(Path(args.compare[1]).read_text(encoding="utf-8"))
        md = compare_recordings(b, o)
        out = Path(args.out) if args.out else ROOT / "out" / "compare"
        out.mkdir(parents=True, exist_ok=True)
        (out / "compare.md").write_text(md, encoding="utf-8")
        if args.json:
            jp = Path(args.json)
            jp.parent.mkdir(parents=True, exist_ok=True)
            jp.write_text(
                json.dumps({"baseline": b, "optimized": o}, indent=2, ensure_ascii=False), encoding="utf-8"
            )
        print(md)
        print(f"[ok] wrote {out / 'compare.md'}")
        return 0

    if not args.recording:
        ap.error("either a recording path or --compare is required")
    path = Path(args.recording).expanduser().resolve()
    summary = analyze_recording(path, log_path=args.log, rdk_path=args.rdk)
    out = Path(args.out) if args.out else ROOT / "out" / path.stem
    write_outputs(summary, out, path)
    if args.json:
        jp = Path(args.json)
        jp.parent.mkdir(parents=True, exist_ok=True)
        jp.write_text(json.dumps(summary, indent=2, ensure_ascii=False), encoding="utf-8")
    print(f"[ok] {path.name}: score min {summary['configuration'].get('score_min')} "
          f"(median {summary['configuration'].get('score_median')}), "
          f"{len(summary['stages'])} stages")
    print(f"[ok] wrote {out}/summary.json, summary.md, series.csv")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
