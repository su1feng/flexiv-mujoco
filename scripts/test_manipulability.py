#!/usr/bin/env python3
"""Offline tests for the Part 3 configuration scoring module.

    cd starter_kit && ../.venv/bin/python ../scripts/test_manipulability.py
"""

from __future__ import annotations

import glob
import json
import sys
import tempfile
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
SK = ROOT / "starter_kit"
for p in (SK, SK / "sim_bridges"):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

import mujoco  # noqa: E402

from assembly.manipulability import (  # noqa: E402
    DEFAULT_REFS_PATH,
    Evaluator,
    calibrate_refs,
    composite_score,
    default_model,
    load_refs,
)


def quat_angle_deg(a: np.ndarray, b: np.ndarray) -> float:
    dot = float(np.clip(abs(np.dot(a, b)), 0.0, 1.0))
    return float(np.degrees(2.0 * np.arccos(dot)))


def rot_from_quat(q: np.ndarray) -> np.ndarray:
    # MuJoCo/RDK quaternion layout is (w, x, y, z).
    w, x, y, z = q
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )


def test_fk_matches_rdk_when_recording_exists() -> None:
    """If a Part 3 RDK log is present, MJCF FK must match tcp_pose at recorded q."""
    logs = sorted(glob.glob(str(SK / "logs" / "rec_*_rdk.npz")))
    if not logs:
        print("  SKIP no rec_*_rdk.npz log (offline checkout)")
        return
    ev = Evaluator()
    with np.load(logs[-1], allow_pickle=False) as z:
        qs = z["q"][:20]
        poses = z["tcp_pose"][:20]
    assert len(qs) >= 2
    for q, pose in zip(qs, poses):
        pos, quat = ev.tcp_pose(q)
        assert np.linalg.norm(pos - pose[:3]) < 1e-3, np.linalg.norm(pos - pose[:3])
        assert quat_angle_deg(quat, pose[3:]) < 0.5, quat_angle_deg(quat, pose[3:])


def test_tip_point_uses_tool_x() -> None:
    """Bolt tip is 60 mm along -tool-x from the RDK TCP (not along z)."""
    ev = Evaluator()
    q = np.array([-0.0047, -0.6107, 0.0050, 1.5831, -0.0006, 0.6573, 0.0])
    tcp, quat = ev.tcp_pose(q)
    tip = ev.eval_point(q, "tip")
    expected = tcp + rot_from_quat(quat) @ np.array([-0.06, 0.0, 0.0])
    assert np.linalg.norm(tip - expected) < 1e-6, (tip, expected)
    assert abs(np.linalg.norm(tip - tcp) - 0.06) < 1e-6


def test_jacobian_matches_finite_difference() -> None:
    ev = Evaluator()
    rng = np.random.default_rng(7)
    q = ev.jnt_range[:, 0] + 0.35 * (ev.jnt_range[:, 1] - ev.jnt_range[:, 0])
    h = 1e-6
    m = ev.raw(q, "tip")
    for j in range(7):
        qp, qm = q.copy(), q.copy()
        qp[j] += h
        qm[j] -= h
        pp = ev.raw(qp, "tip").eval_pos
        pm = ev.raw(qm, "tip").eval_pos
        numeric = (pp - pm) / (2 * h)
        assert np.allclose(numeric, m.J_lin[:, j], rtol=2e-4, atol=2e-5), (
            j,
            numeric,
            m.J_lin[:, j],
        )

    # Angular Jacobian: dR/dq @ R^T is the skew-symmetric world angular velocity.
    for j in (0, 2, 4, 6):
        qp, qm = q.copy(), q.copy()
        qp[j] += h
        qm[j] -= h
        ev._set_q(qp)
        Rp = ev.data.site_xmat[ev.site_id].reshape(3, 3).copy()
        ev._set_q(qm)
        Rm = ev.data.site_xmat[ev.site_id].reshape(3, 3).copy()
        omega_skew = (Rp - Rm) / (2 * h) @ Rm.T
        omega = np.array(
            [omega_skew[2, 1], omega_skew[0, 2], omega_skew[1, 0]]
        )
        assert np.allclose(omega, m.J_ang[:, j], rtol=2e-4, atol=2e-5), (
            j,
            omega,
            m.J_ang[:, j],
        )


def test_directional_and_force_metrics() -> None:
    ev = Evaluator()
    q = np.array([0.1, -0.6, 0.05, 1.4, 0.2, 0.5, 0.1])
    m = ev.raw(q, "tip")
    e_z = np.array([0.0, 0.0, 1.0])
    assert abs(m.s_ins - np.linalg.norm(e_z @ m.J_lin)) < 1e-9
    assert abs(m.s_yaw - ev.L * np.linalg.norm(e_z @ m.J_ang)) < 1e-9
    # Force ellipsoid is the inverse of the velocity ellipsoid: f = 1/sqrt(u^T B^-1 u),
    # while the velocity capability in that direction is sqrt(u^T B u). Hence f <= v, with
    # equality only when u is an ellipsoid principal axis.
    Js = np.vstack((m.J_lin, ev.L * m.J_ang))
    B = Js @ Js.T + 1e-12 * np.eye(6)
    u = np.array([0.0, 0.0, 1.0, 0.0, 0.0, 0.0])
    dual = 1.0 / np.sqrt(float(u @ np.linalg.solve(B, u)))
    assert abs(m.f_ins - dual) < 1e-6, (m.f_ins, dual)
    assert m.f_ins <= m.s_ins + 1e-6, (m.f_ins, m.s_ins)


def test_joint_limit_margin() -> None:
    ev = Evaluator()
    q = np.zeros(7)
    q[6] = ev.jnt_range[6, 1]
    m = ev.evaluate(q, "tip")
    assert m.subs["margin"] == 0.0
    assert m.nearest_limit_joint == 6
    assert abs(m.joint_margin_deg[6]) < 1e-9
    q[6] = ev.jnt_range[6, 1] - np.radians(15.0)
    m = ev.evaluate(q, "tip")
    assert abs(m.subs["margin"] - 0.5) < 1e-6


def test_composite_properties() -> None:
    subs = {name: 0.5 for name in ("lin", "ang", "ins", "yaw", "iso", "margin")}
    assert abs(composite_score(subs) - 0.5) < 1e-12
    assert 0.0 <= composite_score(subs) <= 1.0
    higher = dict(subs)
    higher["ins"] = 0.8
    assert composite_score(higher) > composite_score(subs)
    zero = dict(subs)
    zero["yaw"] = 0.0
    assert composite_score(zero) == 0.0


def test_refs_file_and_calibration_reproducible() -> None:
    refs = load_refs()
    for key in ("s_lin", "s_ang", "s_ins", "s_yaw", "s_iso", "margin_deg"):
        assert refs["p95"][key] > 0.0, (key, refs["p95"][key])
        assert refs["percentiles"][key]["p50"] <= refs["p95"][key]
    ev = Evaluator()
    m = ev.evaluate(np.zeros(7), "tip")
    assert 0.0 <= m.score <= 1.0
    assert set(m.subs) == {"lin", "ang", "ins", "yaw", "iso", "margin"}

    model, _ = default_model()
    with tempfile.TemporaryDirectory() as tmp:
        a = calibrate_refs(samples=3000, seed=11, model=model, out_path=Path(tmp) / "a.json")
        b = calibrate_refs(samples=3000, seed=11, model=model, out_path=Path(tmp) / "b.json")
        assert a == b
        assert a["model"] == "custom" and a["model_sha256"] is None
        assert (Path(tmp) / "a.json").read_text() == (Path(tmp) / "b.json").read_text()


def test_validation_and_qposadr() -> None:
    ev = Evaluator()
    expected_qposadr = np.array([ev.model.jnt_qposadr[j] for j in ev.joint_ids], dtype=int)
    assert hasattr(ev, "qposadr")
    assert np.array_equal(ev.qposadr, expected_qposadr), (ev.qposadr, expected_qposadr)

    # Non-finite q must raise ValueError.
    for bad_val in (np.nan, np.inf, -np.inf):
        q_bad = np.zeros(7)
        q_bad[3] = bad_val
        raised = False
        try:
            ev.evaluate(q_bad, "tip")
        except ValueError:
            raised = True
        assert raised, f"expected ValueError for q with {bad_val}"

    # Missing / zero / non-finite p95 references in evaluate() must raise ValueError.
    base_p95 = dict(ev.refs["p95"])
    bad_refs_cases = [
        {"p95": {}},
        {"p95": {k: v for k, v in base_p95.items() if k != "s_lin"}},
        {"p95": {**base_p95, "s_ang": 0.0}},
        {"p95": {**base_p95, "s_ins": -0.5}},
        {"p95": {**base_p95, "s_yaw": float("nan")}},
    ]
    for bad_refs in bad_refs_cases:
        ev_bad = Evaluator(ev.model, refs=bad_refs)
        raised = False
        try:
            ev_bad.evaluate(np.zeros(7), "tip")
        except ValueError:
            raised = True
        assert raised, f"expected ValueError for refs={bad_refs}"


def main() -> int:
    tests = [
        test_fk_matches_rdk_when_recording_exists,
        test_tip_point_uses_tool_x,
        test_jacobian_matches_finite_difference,
        test_directional_and_force_metrics,
        test_joint_limit_margin,
        test_composite_properties,
        test_refs_file_and_calibration_reproducible,
        test_validation_and_qposadr,
    ]
    for t in tests:
        t()
        print(f"PASS {t.__name__}")
    print(f"PASS test_manipulability.py ({len(tests)} cases)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
