#!/usr/bin/env python3
"""Offline tests for scripts/analyze_recording.py (synthetic staged recording).

    cd starter_kit && python3 ../scripts/test_analyze_recording.py

Builds a synthetic bridge recording that contains a grasp stage, a held window
with a ~90° tool reorientation, and an insert stage — then checks the analysis
summary: stage segmentation, sampling stats, hold detection, per-stage force
peaks, joint margins, the configuration score series and the same-TCP-position
90° before/after comparison. Also exercises --compare on two summaries.
"""

from __future__ import annotations

import json
import math
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
for p in (ROOT, ROOT / "starter_kit"):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

from assembly import config as C  # noqa: E402
from assembly.manipulability import Evaluator  # noqa: E402


def rot_quat_wxyz(R: np.ndarray) -> np.ndarray:
    m = R
    tr = m[0, 0] + m[1, 1] + m[2, 2]
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        w, x, y, z = 0.25 * s, (m[2, 1] - m[1, 2]) / s, (m[0, 2] - m[2, 0]) / s, (m[1, 0] - m[0, 1]) / s
    elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = math.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2]) * 2
        w, x, y, z = (m[2, 1] - m[1, 2]) / s, 0.25 * s, (m[0, 1] + m[1, 0]) / s, (m[0, 2] + m[2, 0]) / s
    elif m[1, 1] > m[2, 2]:
        s = math.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2]) * 2
        w, x, y, z = (m[0, 2] - m[2, 0]) / s, (m[0, 1] + m[1, 0]) / s, 0.25 * s, (m[1, 2] + m[2, 1]) / s
    else:
        s = math.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1]) * 2
        w, x, y, z = (m[1, 0] - m[0, 1]) / s, (m[0, 2] + m[2, 0]) / s, (m[1, 2] + m[2, 1]) / s, 0.25 * s
    return np.array([w, x, y, z], dtype=np.float64)


def slerp_quat(a: np.ndarray, b: np.ndarray, u: float) -> np.ndarray:
    d = float(np.dot(a, b))
    if d < 0:
        b, d = -b, -d
    if d > 0.9995:
        q = a + u * (b - a)
    else:
        th = math.acos(min(1.0, d))
        q = (math.sin((1 - u) * th) * a + math.sin(u * th) * b) / math.sin(th)
    return q / np.linalg.norm(q)


def make_recording(path: Path, *, tilt_scale: float = 1.0) -> dict:
    """Synthetic staged run: idle -> grasp -> carry (with 90° swing) -> insert -> release."""
    ev = Evaluator(ensure_model=False)
    from assembly.geometry import rot_x  # noqa: PLC0415

    # key configurations via a crude analytic arm pose is overkill: instead take the
    # recorded home pose and superpose smooth joint drift; what matters for analysis
    # is the *data* shape (quaternion swing, stage events, forces), not reachability.
    rng = np.random.default_rng(3)
    n = 12_000
    fs = 1000.0
    t = np.arange(n) / fs

    q0 = np.zeros(7)
    q0[1] = math.radians(-40)
    q0[3] = math.radians(90)
    q0[5] = math.radians(40)
    q = q0[None, :] + 0.02 * np.sin(2 * np.pi * 0.2 * t[:, None]) + 1e-4 * rng.random((n, 7))
    q[:, 6] += 0.05 * t  # J7 drift: joint metrics should catch a shrinking margin
    dq = np.gradient(q, axis=0) * fs
    tau_cmd = 10.0 * np.sin(2 * np.pi * 0.5 * t)[:, None] * np.ones((1, 7))

    # stage events: grasp 2-3.5s, carry 3.5-6s (swing 4-5s), insert 6-8s, release 8-9s
    stages = [
        ("prepare", 0.0, 2.0),
        ("grasp", 2.0, 3.5),
        ("carry", 3.5, 6.0),
        ("insert", 6.0, 8.0),
        ("release", 8.0, 9.0),
    ]
    hold = (t >= 3.5) & (t < 8.0)

    # TCP pos: hover -> down to grasp -> lift to CARRY_Z (rotation happens while
    # holding near this fixed point) -> move over nut -> down. The carry segment
    # dwells at p_carry from 4.0 to 5.0 s so the 90-degree swing is at a fixed
    # TCP position; synthetic trajectories must keep this property for the
    # same-position before/after comparison.
    p_grasp = np.array([0.40, 0.28, 0.05])
    p_carry = np.array([0.42, 0.00, C.CARRY_Z])
    p_nut = np.array([0.45, -0.30, 0.10])
    tcp = np.zeros((n, 3))
    for i in range(n):
        if t[i] < 2.0:
            u = t[i] / 2.0
            tcp[i] = p_grasp + np.array([0, 0, 0.07]) * (1 - u)
        elif t[i] < 3.5:
            tcp[i] = p_grasp + np.array([0, 0, 0.07 * (t[i] - 2.0) / 1.5])
        elif t[i] < 4.0:
            u = (t[i] - 3.5) / 0.5
            tcp[i] = (1 - u) * (p_grasp + np.array([0, 0, 0.07])) + u * p_carry
        elif t[i] < 5.0:
            tcp[i] = p_carry  # dwell: rotation window 4.0-5.0 s at fixed TCP
        elif t[i] < 6.0:
            u = (t[i] - 5.0) / 1.0
            tcp[i] = (1 - u) * p_carry + u * p_nut
        elif t[i] < 8.0:
            u = (t[i] - 6.0) / 2.0
            tcp[i] = (1 - u) * p_carry + u * p_nut
        else:
            tcp[i] = p_nut + np.array([0, 0, 0.08 * (t[i] - 8.0)])

    # orientation: R_GRASP before swing, slerp to R_CARRY during 4.0-5.0 s
    R_g = C.R_GRASP
    R_c = rot_x(-math.pi / 2) @ C.R_GRASP
    qg, qc = rot_quat_wxyz(R_g), rot_quat_wxyz(R_c)
    quat = np.zeros((n, 4))
    for i in range(n):
        if t[i] < 4.0:
            quat[i] = qg
        elif t[i] < 5.0:
            quat[i] = slerp_quat(qg, qc, (t[i] - 4.0) / 1.0)
        else:
            quat[i] = qc

    wrench = np.zeros((n, 6))
    wrench[hold, 2] = -1.7  # bolt weight on the tool
    ins = (t >= 6.5) & (t < 7.5)
    wrench[ins, 2] += -6.0 * np.sin(np.pi * (t[ins] - 6.5))  # seating press
    wrench[ins, 0] = 2.5  # lateral search force
    bolt_pos = tcp - 0.06 * np.stack(
        (
            1 - 2 * (quat[:, 2] ** 2 + quat[:, 3] ** 2),
            2 * (quat[:, 1] * quat[:, 2] + quat[:, 0] * quat[:, 3]),
            2 * (quat[:, 1] * quat[:, 3] - quat[:, 0] * quat[:, 2]),
        ),
        axis=1,
    )
    bolt_pos[~hold] = np.array([0.40, 0.30, 0.01])
    gripper = np.where(hold[:, None], 0.0205, 0.10)

    events = []
    for name, t0, t1 in stages:
        events += [(t0, f"stage:{name}:start"), (t1, f"stage:{name}:done")]
    events.sort()
    ev_t = np.array([e[0] for e in events])
    ev_l = np.array([e[1] for e in events])

    meta = {
        "physics_hz": 2000,
        "sample_hz": 1000,
        "command_wait_ms": 100,
        "seed": 1,
    }
    np.savez_compressed(
        path,
        t_wall=t.astype(np.float64),
        t_sim=t.astype(np.float64),
        cycle=np.arange(n) * 2,
        q=q.astype(np.float32),
        dq=dq.astype(np.float32),
        tau_cmd=tau_cmd.astype(np.float32),
        qfrc_constraint=np.zeros((n, 7), dtype=np.float32),
        tcp_pos=tcp.astype(np.float32),
        tcp_quat=quat.astype(np.float32),
        wrench_truth=wrench.astype(np.float32),
        bolt_pos=bolt_pos.astype(np.float32),
        bolt_quat=np.tile(quat, (n, 1)).astype(np.float32) if False else quat.astype(np.float32),
        gripper_width=gripper.astype(np.float32),
        ncon_tool=np.where(hold[:, None] & ins[:, None], 4, 0).astype(np.float32) if False else np.where(hold, 2, 0).astype(np.float32).reshape(n, 1),
        f_contact_max=np.zeros(n, dtype=np.float32),
        event_t_wall=ev_t,
        event_t_sim=ev_t,
        event_cycle=(ev_t * 2000).astype(np.int64),
        event_label=ev_l,
        meta=json.dumps(meta),
    )
    return {"n": n, "stages": stages, "hold_fraction": float(hold.mean())}


def test_analyze(path: Path) -> dict:
    sys.path.insert(0, str(ROOT / "scripts"))
    import analyze_recording as ar  # noqa: PLC0415

    summary = ar.analyze_recording(path)

    # 1. sampling
    sm = summary["sampling"]
    assert sm["n"] == 12_000, sm
    assert abs(sm["wall_rate_hz"] - 1000.0) < 5.0, sm
    assert sm["wall_gaps_over_2ms"] == 0, sm

    # 2. stage segmentation
    names = [s["stage"] for s in summary["stages"]]
    assert names == ["prepare", "grasp", "carry", "insert", "release"], names
    dur = {s["stage"]: s["duration_s"] for s in summary["stages"]}
    assert abs(dur["grasp"] - 1.5) < 0.05, dur
    assert abs(dur["insert"] - 2.0) < 0.05, dur

    # 3. hold fraction matches synthetic definition
    assert abs(summary["hold_fraction"] - 4.5 / 12.0) < 0.01, summary["hold_fraction"]

    # 4. force peaks: insert has the 6 N press, grasp stage is light
    fp = {s["stage"]: s.get("force_peak_n") for s in summary["stages"]}
    assert fp["grasp"] < 2.0, fp
    assert fp["insert"] > 6.0, fp

    # 5. joints: J7 margin shrinks over time, every stage reports it
    jm = {r["stage"]: r for r in summary["joints"]}
    assert all("min_margin_joint" in r for r in jm.values()), jm
    m7 = [r["min_margin_deg"] for r in summary["joints"]]
    assert min(m7) < 175.0 * 0.9, m7  # drifted away from the symmetric home margin

    # 6. configuration series
    cfg = summary["configuration"]
    assert "error" not in cfg, cfg
    assert 0.0 <= cfg["score_min"] <= cfg["score_median"] <= 1.0, cfg
    assert len(cfg["series"]["score"]) == len(cfg["series"]["t"]) > 100, len(cfg["series"]["t"])
    assert any("start_q" in st for st in cfg["stages"]), cfg["stages"]

    # 7. 90° before/after at the same TCP position
    r90 = summary["rotation90"]
    assert r90 is not None, "rotation90 not detected"
    assert r90["tcp_pos_delta_m"] < 0.01, r90  # dwell window: swing at a fixed carry point
    assert 4.0 <= r90["t_before_s"] <= 4.2, r90
    assert 4.7 <= r90["t_after_s"] <= 5.0, r90
    for tag in ("before", "after"):
        assert 0.0 <= r90[tag]["score"] <= 1.0, r90[tag]

    # 8. outputs
    out = Path(tempfile.mkdtemp(prefix="analyze_"))
    ar.write_outputs(summary, out, path)
    assert (out / "summary.json").is_file() and (out / "summary.md").is_file()
    assert (out / "series.csv").read_text(encoding="utf-8").startswith("t_s,tcp_x")
    md = (out / "summary.md").read_text(encoding="utf-8")
    assert "90°" in md and "构型评分" in md, md[:200]

    # 9. --compare round trip
    b = json.loads((out / "summary.json").read_text(encoding="utf-8"))
    cmp_md = ar.compare_recordings(b, b)
    assert "优化前后对比" in cmp_md and "构型评分" in cmp_md
    return summary


def test_bridge_event_schema_and_log_fallback() -> None:
    """Real BridgeRecorder uses event_sample_index (not event_cycle) and supports --log fallback."""
    sys.path.insert(0, str(ROOT / "scripts"))
    import analyze_recording as ar  # noqa: PLC0415

    with tempfile.TemporaryDirectory(prefix="rec_schema_") as td:
        p_rec = Path(td) / "rec_bridge_1khz.npz"
        make_recording(p_rec)
        with np.load(p_rec, allow_pickle=False) as d:
            arrs = {k: d[k] for k in d.files if k != "event_cycle"}
            arrs["event_sample_index"] = (d["event_t_wall"] * 1000).astype(np.int64)
        np.savez_compressed(p_rec, **arrs)
        s = ar.analyze_recording(p_rec)
        assert [st["stage"] for st in s["stages"]] == ["prepare", "grasp", "carry", "insert", "release"]
        assert s["insert"] is not None and s["insert"]["fxy_max_n"] >= 2.0

        # Sibling _rdk.npz comparison
        p_rdk = Path(td) / "rec_bridge_rdk.npz"
        t_rdk = np.linspace(0.5, 11.5, 3000)
        wr_rdk = np.zeros((len(t_rdk), 6), dtype=np.float32)
        wr_rdk[:, 2] = 0.5
        np.savez_compressed(p_rdk, t_wall=t_rdk, ext_wrench_in_world=wr_rdk)
        s_rdk = ar.analyze_recording(p_rec)
        assert s_rdk["rdk_comparison"] is not None
        assert s_rdk["rdk_comparison"]["overlap_samples"] > 2000

        # --log fallback when npz has no embedded events
        p_noev = Path(td) / "rec_noev_1khz.npz"
        t0 = 1_700_000_000.0
        arrs2 = {k: v for k, v in arrs.items() if not k.startswith("event_")}
        arrs2["t_wall"] = arrs["t_wall"] + t0
        np.savez_compressed(p_noev, **arrs2)
        from datetime import datetime  # noqa: PLC0415

        def _fmt(ts: float) -> str:
            dt = datetime.fromtimestamp(ts)
            return dt.strftime("%Y-%m-%d %H:%M:%S") + f",{int(dt.microsecond / 1000):03d}"

        p_log = Path(td) / "assembly_test.log"
        p_log.write_text(
            f"{_fmt(t0 + 2.0)} INFO ===== stage grasp =====\n"
            f"{_fmt(t0 + 3.5)} INFO stage grasp done: {{'wall_s': 1.5}}\n"
            f"{_fmt(t0 + 6.0)} INFO ===== stage insert =====\n"
            f"{_fmt(t0 + 8.0)} INFO stage insert done: {{'wall_s': 2.0}}\n",
            encoding="utf-8",
        )
        s_log = ar.analyze_recording(p_noev, log_path=p_log)
        assert [st["stage"] for st in s_log["stages"]] == ["grasp", "insert"], s_log["stages"]


def test_zero_dt_and_malformed_stage_events() -> None:
    """Duplicate zero-dt timestamps and malformed 'stage:bad' labels must not crash analysis."""
    sys.path.insert(0, str(ROOT / "scripts"))
    import analyze_recording as ar  # noqa: PLC0415

    with tempfile.TemporaryDirectory(prefix="rec_edge_") as td:
        p_rec = Path(td) / "rec_edge_1khz.npz"
        make_recording(p_rec)
        with np.load(p_rec, allow_pickle=False) as d:
            arrs = {k: d[k] for k in d.files}
        # Inject duplicate timestamps inside the grasp and insert windows (dt_step == 0).
        t_dup = arrs["t_wall"].copy()
        t_dup[2500] = t_dup[2499]
        t_dup[2501] = t_dup[2499]
        t_dup[6500] = t_dup[6499]
        arrs["t_wall"] = t_dup
        # Inject malformed 'stage:bad' event label.
        arrs["event_t_wall"] = np.concatenate([arrs["event_t_wall"], np.array([2.5])])
        arrs["event_t_sim"] = np.concatenate([arrs["event_t_sim"], np.array([2.5])])
        arrs["event_cycle"] = np.concatenate([arrs["event_cycle"], np.array([5000], dtype=np.int64)])
        arrs["event_label"] = np.concatenate([arrs["event_label"], np.array(["stage:bad"])])
        np.savez_compressed(p_rec, **arrs)

        summary = ar.analyze_recording(p_rec)
        assert [st["stage"] for st in summary["stages"]] == ["prepare", "grasp", "carry", "insert", "release"]
        for st in summary["stages"]:
            spd = st.get("tcp_max_speed_mps")
            assert spd is not None and math.isfinite(spd), st
        for st in summary["configuration"]["stages"]:
            assert st["score_min"] <= st["start_q"]["score"] + 1e-6
            assert st["score_min"] <= st["end_q"]["score"] + 1e-6


def main() -> int:
    with tempfile.TemporaryDirectory(prefix="rec_") as td:
        path = Path(td) / "rec_test_1khz.npz"
        make_recording(path)
        summary = test_analyze(path)
        print(f"PASS test_analyze_recording (score min {summary['configuration']['score_min']}, "
              f"90° {summary['rotation90']['before']['score']} -> {summary['rotation90']['after']['score']})")
    test_bridge_event_schema_and_log_fallback()
    print("PASS test_bridge_event_schema_and_log_fallback")
    test_zero_dt_and_malformed_stage_events()
    print("PASS test_zero_dt_and_malformed_stage_events")
    # CLI smoke on the real smoke recording, if present
    real = ROOT / "starter_kit" / "logs"
    real_rec = sorted(real.glob("rec_*_1khz.npz"))
    if real_rec:
        with tempfile.TemporaryDirectory(prefix="rec_smoke_out_") as td_smoke:
            r = subprocess.run(
                [
                    str(ROOT / ".venv" / "bin" / "python"),
                    str(ROOT / "scripts" / "analyze_recording.py"),
                    str(real_rec[-1]),
                    "--out",
                    td_smoke,
                ],
                capture_output=True,
                text=True,
                timeout=120,
            )
            assert r.returncode == 0, r.stderr[-400:]
            print(f"PASS cli smoke on {real_rec[-1].name}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
