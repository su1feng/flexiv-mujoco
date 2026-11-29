#!/usr/bin/env python3
"""Offline tests for the Part 3 configuration candidate evaluator.

    cd starter_kit && ../.venv/bin/python ../scripts/test_evaluate_candidates.py
"""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
SK = ROOT / "starter_kit"
for _p in (SK, SK / "sim_bridges", ROOT / "scripts"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from assembly import config as C  # noqa: E402
from assembly.geometry import quat_to_mat  # noqa: E402
from assembly.manipulability import Evaluator  # noqa: E402
from evaluate_config_candidates import (  # noqa: E402
    REF_JNT_POS,
    build_keypoint_specs,
    evaluate_baseline_profile,
    evaluate_carry_dimension,
    evaluate_grasp_dimension,
    evaluate_hover_dimension,
    evaluate_nullspace_dimension,
    optimize_nullspace,
    rot_error_vec,
    run_evaluation,
    solve_ik,
    solve_ik_best,
    swivel_deg,
    weight_sensitivity_check,
)


def _within_limits(ev: Evaluator, q: np.ndarray, tol: float = 1e-6) -> bool:
    return bool(np.all(q >= ev.jnt_range[:, 0] - tol) and np.all(q <= ev.jnt_range[:, 1] + tol))


def test_ik_random_feasible() -> None:
    """FK on >= 5 random feasible q7 in workspace -> solve_ik must recover < 1 mm / 0.5 deg."""
    ev = Evaluator()
    rng = np.random.default_rng(42)
    lo, hi = ev.jnt_range[:, 0], ev.jnt_range[:, 1]
    ws_lo = np.asarray(C.WORKSPACE_MIN, dtype=np.float64)
    ws_hi = np.asarray(C.WORKSPACE_MAX, dtype=np.float64)

    # Sample feasible workspace configurations well inside joint limits.
    margin = np.radians(15.0)
    feasible_qs: list[np.ndarray] = []
    for _ in range(5000):
        q = (lo + margin) + rng.random(7) * ((hi - margin) - (lo + margin))
        pos, _ = ev.tcp_pose(q)
        if np.all(pos >= ws_lo) and np.all(pos <= ws_hi):
            feasible_qs.append(q)
        if len(feasible_qs) >= 8:
            break
    assert len(feasible_qs) >= 5, f"only found {len(feasible_qs)} workspace samples"

    for idx, q_true in enumerate(feasible_qs):
        tgt_pos, tgt_quat = ev.tcp_pose(q_true)
        tgt_R = quat_to_mat(tgt_quat)

        # 1. Direct solve_ik from a perturbed seed (+/- 0.35 rad per joint).
        q_pert = np.clip(q_true + rng.uniform(-0.35, 0.35, size=7), lo, hi)
        res = solve_ik(ev, tgt_pos, tgt_R, q_init=q_pert, q_ref=None, null_gain=0.0, max_iter=80)
        assert res.pos_err_mm < 1.0, (idx, res.pos_err_mm, res.ori_err_deg)
        assert res.ori_err_deg < 0.5, (idx, res.pos_err_mm, res.ori_err_deg)
        assert _within_limits(ev, res.q), (idx, res.q)

        # Cross-check FK directly via Evaluator.tcp_pose.
        chk_pos, chk_quat = ev.tcp_pose(res.q)
        pos_chk_mm = float(np.linalg.norm(chk_pos - tgt_pos)) * 1000.0
        ori_chk_deg = math.degrees(float(np.linalg.norm(rot_error_vec(tgt_R, quat_to_mat(chk_quat)))))
        assert pos_chk_mm < 1.0, (idx, pos_chk_mm)
        assert ori_chk_deg < 0.5, (idx, ori_chk_deg)

        # 2. Multi-start solve_ik_best without using q_true as seed.
        res_ms = solve_ik_best(ev, tgt_pos, tgt_R, q_init=REF_JNT_POS, q_ref=None, null_gain=0.0)
        assert res_ms.pos_err_mm < 1.0, (idx, "multistart", res_ms.pos_err_mm, res_ms.ori_err_deg)
        assert res_ms.ori_err_deg < 0.5, (idx, "multistart", res_ms.pos_err_mm, res_ms.ori_err_deg)
        assert _within_limits(ev, res_ms.q)


def test_ik_task_keypoints() -> None:
    """Baseline GRASP, LIFT_BEFORE_ROT, LIFT_AFTER_ROT, HOVER, CONTACT, SEATED converge < 1 mm / 0.5 deg."""
    ev = Evaluator()
    specs = build_keypoint_specs(
        tcp_grasp=C.TCP_GRASP,
        R_grasp=C.R_GRASP,
        R_carry=C.R_CARRY,
        carry_z=float(C.CARRY_Z),
        hover_z=float(C.HOVER_Z),
    )
    required = {"GRASP", "LIFT_BEFORE_ROT", "LIFT_AFTER_ROT", "HOVER", "CONTACT", "SEATED"}
    seen: set[str] = set()
    q_prev = REF_JNT_POS.copy()
    for spec in specs:
        res = solve_ik_best(ev, spec["pos"], spec["R"], q_init=q_prev, q_ref=REF_JNT_POS)
        assert res.pos_err_mm < 1.0, (spec["name"], res.pos_err_mm, res.ori_err_deg)
        assert res.ori_err_deg < 0.5, (spec["name"], res.pos_err_mm, res.ori_err_deg)
        assert _within_limits(ev, res.q), (spec["name"], res.q)
        q_prev = res.q.copy()
        seen.add(spec["name"])
    assert required.issubset(seen)


def test_nullspace_preserves_tcp() -> None:
    """optimize_nullspace on HOVER & SEATED keeps TCP locked, respects limits, and never lowers score."""
    ev = Evaluator()
    base = evaluate_baseline_profile(ev)
    nut_xy = np.asarray(C.NUT_NOMINAL_XY, dtype=np.float64)

    for kp_name, z_val in (("HOVER", float(C.HOVER_Z)), ("SEATED", float(C.Z_SEATED_EXPECTED))):
        tgt_pos = np.array([nut_xy[0], nut_xy[1], z_val])
        q_start = np.array(base["keypoints"][kp_name]["q_rad"], dtype=np.float64)
        res = optimize_nullspace(ev, q_start, tgt_pos, C.R_CARRY, point="tip", steps=40, step_size=0.08)

        assert res["pos_err_mm"] < 1.0, (kp_name, res["pos_err_mm"])
        assert res["ori_err_deg"] < 0.5, (kp_name, res["ori_err_deg"])
        assert res["score_opt"] >= res["score_start"] - 1e-9, (
            kp_name,
            res["score_start"],
            res["score_opt"],
        )
        assert _within_limits(ev, res["q_opt"]), (kp_name, res["q_opt"])

        # Verify FK independently and check swivel_deg returns a finite angle.
        chk_pos, chk_quat = ev.tcp_pose(res["q_opt"])
        pos_err_mm = float(np.linalg.norm(chk_pos - tgt_pos)) * 1000.0
        ori_err_deg = math.degrees(float(np.linalg.norm(rot_error_vec(C.R_CARRY, quat_to_mat(chk_quat)))))
        assert pos_err_mm < 1.0, (kp_name, pos_err_mm)
        assert ori_err_deg < 0.5, (kp_name, ori_err_deg)
        sw = swivel_deg(ev, res["q_opt"])
        assert math.isfinite(sw) and -180.0 <= sw <= 180.0


def test_candidate_evaluations_smoke() -> None:
    """Smoke-test all 4 dimension evaluators + weight sensitivity check + JSON serialization."""
    ev = Evaluator()
    base = evaluate_baseline_profile(ev)
    assert base["status"] == "OK"
    assert 0.0 <= base["mean_score"] <= 1.0
    assert 0.0 <= base["min_score"] <= 1.0

    grasp = evaluate_grasp_dimension(ev)
    assert any(c["is_baseline"] for c in grasp["grasp_combinations"])
    assert len(grasp["grasp_combinations"]) == 4
    assert len(grasp["hex_symmetry_yaws"]) == 6
    for c in grasp["grasp_combinations"]:
        assert 0.0 <= c["seated_score"] <= 1.0

    carry = evaluate_carry_dimension(ev)
    assert any(c["is_baseline"] for c in carry["candidates"])
    assert len(carry["candidates"]) == 7 * 4
    for c in carry["candidates"]:
        assert 0.0 <= c["min_score"] <= 1.0

    hover = evaluate_hover_dimension(ev)
    assert any(c["is_baseline"] for c in hover["candidates"])
    for c in hover["candidates"]:
        assert 0.0 <= c["hover_score"] <= 1.0

    nullsp = evaluate_nullspace_dimension(ev, base)
    assert any(c["is_baseline"] for c in nullsp["ref_jnt_candidates"])
    for kp, r in nullsp["per_keypoint_nullspace_opt"].items():
        assert 0.0 <= r["score_start"] <= 1.0, kp
        assert 0.0 <= r["score_opt"] <= 1.0, kp
        assert r["score_opt"] >= r["score_start"] - 1e-9, kp

    sens = weight_sensitivity_check(
        {
            "baseline": base["keypoints"]["SEATED"]["subs"],
            "opt_seated": nullsp["per_keypoint_nullspace_opt"]["SEATED"]["diag_opt"]["subs"],
        },
        delta=0.05,
    )
    assert sens["total_perturbations"] == 12
    assert set(sens["nominal_order"]) == {"baseline", "opt_seated"}

    # Ensure everything serializes cleanly to strict JSON (no NaN/Infinity).
    encoded = json.dumps(
        {
            "baseline": base,
            "grasp": grasp,
            "carry": carry,
            "hover": hover,
            "nullspace": nullsp,
            "sensitivity": sens,
        },
        allow_nan=False,
    )
    assert len(encoded) > 1000


def test_hover_sensitivity_basis_and_swivel() -> None:
    """--dimension hover aligns sensitivity baseline to HOVER, and swivel_deg is finite."""
    ev = Evaluator()
    sw = swivel_deg(ev, REF_JNT_POS)
    assert math.isfinite(sw) and -180.0 <= sw <= 180.0, sw

    hover_payload = run_evaluation("hover", ev=ev)
    ws = hover_payload["weight_sensitivity"]
    base_hover_score = hover_payload["baseline"]["keypoints"]["HOVER"]["score"]
    assert abs(ws["nominal_scores"]["baseline"] - base_hover_score) < 1e-5, (
        ws["nominal_scores"]["baseline"],
        base_hover_score,
    )

    # Unreachable pose should return explicit non-improved result rather than optimizing off-target.
    far_pos = np.array([5.0, 5.0, 5.0])
    res_bad = optimize_nullspace(ev, REF_JNT_POS, far_pos, C.R_CARRY, point="tip", steps=5)
    assert res_bad.get("ik_converged") is False and res_bad["delta_score"] == 0.0, res_bad


def main() -> int:
    tests = [
        test_ik_random_feasible,
        test_ik_task_keypoints,
        test_nullspace_preserves_tcp,
        test_candidate_evaluations_smoke,
        test_hover_sensitivity_basis_and_swivel,
    ]
    for t in tests:
        t()
        print(f"PASS {t.__name__}")
    print(f"PASS test_evaluate_candidates.py ({len(tests)} cases)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
