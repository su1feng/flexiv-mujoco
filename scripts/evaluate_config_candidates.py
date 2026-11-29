#!/usr/bin/env python3
"""Offline configuration analysis and optimization evaluator for Part 3 (§6.2).

Run from ``starter_kit/`` (consistent with other Part 3 scripts)::

    cd starter_kit && ../.venv/bin/python ../scripts/evaluate_config_candidates.py
    cd starter_kit && ../.venv/bin/python ../scripts/evaluate_config_candidates.py --dimension grasp
    cd starter_kit && ../.venv/bin/python ../scripts/evaluate_config_candidates.py --dimension carry --out-dir ../out/config_candidates

Mapping to ``drafts/part3_design.md`` §3 & §6.2:
- Baseline 7-keypoint profile (PREGRASP, GRASP, LIFT_BEFORE_ROT, LIFT_AFTER_ROT,
  HOVER, CONTACT, SEATED) solved sequentially from Flexiv's default ``refJntPos``.
- Pure 90° rotation before-vs-after comparison at fixed TCP ``[0.40, 0.28, CARRY_Z]``,
  15° intermediate steps, and ±30° yaw search sweep at CONTACT/SEATED.
- Dimension 1 (``grasp``): 4 physical grasp-pose × grasp-end × ±90° rotation
  combinations plus 60°-symmetric hex insertion yaw variants.
- Dimension 2 (``carry``): ``CARRY_Z`` height sweep (0.12..0.24 m) × rotation location
  (grasp XY / midpoint XY / nut XY / interpolated transit path).
- Dimension 3 (``hover``): ``HOVER_Z`` sweep around ``Z_CONTACT_EXPECTED + 0.035``.
- Dimension 4 (``nullspace``): 7-DoF redundancy optimization (swivel angle / elbow
  posture) at fixed TCP poses plus concrete ``refJntPos`` candidates for Flexiv
  ``MoveL`` / ``SetNullSpacePosture``.
- Combined optimized candidate vs. baseline across all 7 keypoints + ±30° yaw search,
  verified with a ±0.05 sub-metric weight sensitivity check (§3.3).
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
SK = ROOT / "starter_kit"
for _p in (SK, SK / "sim_bridges"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from assembly import config as C  # noqa: E402
from assembly.geometry import mat_to_quat, quat_to_mat, rot_x, rot_z  # noqa: E402
from assembly.manipulability import (  # noqa: E402
    DEFAULT_WEIGHTS,
    SUBMETRIC_NAMES,
    Evaluator,
    Metrics,
    composite_score,
)

# Flexiv Rizon4 default MoveL refJntPos (deg -> rad).
REF_JNT_POS = np.radians([0.0, -40.0, 0.0, 90.0, 0.0, 40.0, 0.0])

# Default IK failure acceptance thresholds (matching taskD spec: 2 mm / 2 deg).
DEFAULT_FAIL_POS_M = 2e-3
DEFAULT_FAIL_ORI_RAD = math.radians(2.0)

KEYPOINT_ORDER = (
    "PREGRASP",
    "GRASP",
    "LIFT_BEFORE_ROT",
    "LIFT_AFTER_ROT",
    "HOVER",
    "CONTACT",
    "SEATED",
)

# Extra deterministic IK restart seeds (radians) for multi-start fallback.
_MULTISTART_SEEDS_DEG: tuple[tuple[float, ...], ...] = (
    (0.0, -40.0, 0.0, 90.0, 0.0, 40.0, 0.0),
    (35.0, -35.0, 0.0, 95.0, 0.0, 45.0, 0.0),
    (-35.0, -35.0, 0.0, 95.0, 0.0, 45.0, 0.0),
    (35.0, -45.0, -30.0, 100.0, 25.0, 60.0, -45.0),
    (-35.0, -45.0, 30.0, 100.0, -25.0, 60.0, 45.0),
    (0.0, -50.0, 45.0, 105.0, -45.0, 80.0, 90.0),
    (0.0, -50.0, -45.0, 105.0, 45.0, 80.0, -90.0),
    (-40.0, -25.0, -40.0, 110.0, 60.0, 90.0, 0.0),
    (40.0, -25.0, 40.0, 110.0, -60.0, 90.0, 0.0),
    (0.0, -20.0, 0.0, 80.0, 90.0, 90.0, -90.0),
    (0.0, -20.0, 0.0, 80.0, -90.0, 90.0, 90.0),
)


@dataclass(frozen=True)
class IKResult:
    """Result of one damped least-squares IK solve."""

    q: np.ndarray
    pos_err_m: float
    ori_err_rad: float
    iters: int
    converged: bool

    @property
    def pos_err_mm(self) -> float:
        return self.pos_err_m * 1000.0

    @property
    def ori_err_deg(self) -> float:
        return math.degrees(self.ori_err_rad)


def _skew(v: np.ndarray) -> np.ndarray:
    x, y, z = float(v[0]), float(v[1]), float(v[2])
    return np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]], dtype=np.float64)


def rot_error_vec(target_R: np.ndarray, current_R: np.ndarray) -> np.ndarray:
    """Exact world-frame rotation vector mapping ``current_R`` to ``target_R``.

    Computed from ``R_err = target_R @ current_R.T`` via quaternion extraction so
    the axis remains well-defined and non-zero even at 180 degrees.
    """
    R_err = target_R @ current_R.T
    q = mat_to_quat(R_err)  # (w, x, y, z) with w >= 0
    v = q[1:]
    sin_half = float(np.linalg.norm(v))
    if sin_half < 1e-12:
        return np.zeros(3, dtype=np.float64)
    angle = 2.0 * math.atan2(sin_half, float(q[0]))
    return (angle / sin_half) * v


def tcp_state_and_jacobian(
    ev: Evaluator, q7: np.ndarray
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Return ``(tcp_pos, tcp_R, J_tcp_6x7)`` in world frame using RDK grav_tcp offset."""
    ev._set_q(q7)
    site = ev.site_id
    mat = ev.data.site_xmat[site].reshape(3, 3).copy()
    site_pos = ev.data.site_xpos[site].copy()
    tcp_pos = site_pos - ev.tcp_offset * mat[:, 2]
    mujoco.mj_jacSite(ev.model, ev.data, ev._jacp, ev._jacr, site)
    Jp = ev._jacp[:, ev.dofadr].copy()
    Jr = ev._jacr[:, ev.dofadr].copy()
    Jp = Jp - _skew(tcp_pos - site_pos) @ Jr
    return tcp_pos, mat, np.vstack((Jp, Jr))


def solve_ik(
    ev: Evaluator,
    target_pos: np.ndarray,
    target_R: np.ndarray,
    q_init: np.ndarray | None = None,
    *,
    q_ref: np.ndarray | None = None,
    null_gain: float = 0.05,
    max_iter: int = 80,
    pos_tol: float = 1e-4,
    ori_tol_rad: float = 1e-3,
    damping: float = 0.03,
) -> IKResult:
    """Self-contained damped least-squares IK solver (no scipy).

    Uses MuJoCo ``mj_jacSite`` with the 4 mm RDK ``grav_tcp`` offset correction,
    exact axis-angle orientation error, optional null-space posture bias toward
    ``q_ref``, and strict clamping to ``ev.jnt_range``.
    """
    tgt_p = np.asarray(target_pos, dtype=np.float64).reshape(3)
    tgt_R = np.asarray(target_R, dtype=np.float64).reshape(3, 3)
    lo = ev.jnt_range[:, 0]
    hi = ev.jnt_range[:, 1]
    q = np.clip(
        REF_JNT_POS.copy() if q_init is None else np.asarray(q_init, dtype=np.float64).copy(),
        lo,
        hi,
    )
    q_ref_arr = None if q_ref is None else np.asarray(q_ref, dtype=np.float64).reshape(7)
    eye6 = np.eye(6, dtype=np.float64)
    eye7 = np.eye(7, dtype=np.float64)
    max_step = 0.35

    pos_err = math.inf
    ori_err = math.inf
    iters = 0
    for it in range(1, max_iter + 1):
        iters = it
        cur_p, cur_R, J = tcp_state_and_jacobian(ev, q)
        ep = tgt_p - cur_p
        eo = rot_error_vec(tgt_R, cur_R)
        pos_err = float(np.linalg.norm(ep))
        ori_err = float(np.linalg.norm(eo))
        if pos_err <= pos_tol and ori_err <= ori_tol_rad:
            return IKResult(q=q.copy(), pos_err_m=pos_err, ori_err_rad=ori_err, iters=it - 1, converged=True)

        err6 = np.concatenate((ep, eo))
        # Adaptive damping: smaller once close so final convergence is sharp.
        lam = damping * (0.25 if (pos_err < 5e-3 and ori_err < 0.05) else 1.0)
        A = J @ J.T + (lam * lam) * eye6
        dq_task = J.T @ np.linalg.solve(A, err6)

        if q_ref_arr is not None and null_gain > 0.0:
            J_pinv = np.linalg.solve(A, J).T  # (7, 6)
            N = eye7 - J_pinv @ J
            dq_null = null_gain * (N @ (q_ref_arr - q))
            dq = dq_task + dq_null
        else:
            dq = dq_task

        step_norm = float(np.linalg.norm(dq))
        if step_norm > max_step:
            dq = dq * (max_step / step_norm)
        q = np.clip(q + dq, lo, hi)

    cur_p, cur_R, _ = tcp_state_and_jacobian(ev, q)
    pos_err = float(np.linalg.norm(tgt_p - cur_p))
    ori_err = float(np.linalg.norm(rot_error_vec(tgt_R, cur_R)))
    converged = pos_err <= pos_tol and ori_err <= ori_tol_rad
    return IKResult(q=q.copy(), pos_err_m=pos_err, ori_err_rad=ori_err, iters=iters, converged=converged)


def solve_ik_best(
    ev: Evaluator,
    target_pos: np.ndarray,
    target_R: np.ndarray,
    q_init: np.ndarray | None = None,
    *,
    q_ref: np.ndarray | None = None,
    null_gain: float = 0.05,
    max_iter: int = 80,
    pos_tol: float = 1e-4,
    ori_tol_rad: float = 1e-3,
    damping: float = 0.03,
    fail_pos_m: float = DEFAULT_FAIL_POS_M,
    fail_ori_rad: float = DEFAULT_FAIL_ORI_RAD,
) -> IKResult:
    """Try ``q_init`` first (preserving smooth branch continuity); multi-start on failure."""
    primary_seed = REF_JNT_POS if q_init is None else np.asarray(q_init, dtype=np.float64)
    best = solve_ik(
        ev,
        target_pos,
        target_R,
        primary_seed,
        q_ref=q_ref,
        null_gain=null_gain,
        max_iter=max_iter,
        pos_tol=pos_tol,
        ori_tol_rad=ori_tol_rad,
        damping=damping,
    )
    if best.pos_err_m <= pos_tol and best.ori_err_rad <= ori_tol_rad:
        return best

    def _err_key(r: IKResult) -> float:
        return r.pos_err_m / 1e-3 + r.ori_err_rad / math.radians(1.0)

    for seed_deg in _MULTISTART_SEEDS_DEG:
        cand = solve_ik(
            ev,
            target_pos,
            target_R,
            np.radians(seed_deg),
            q_ref=q_ref,
            null_gain=null_gain,
            max_iter=max_iter,
            pos_tol=pos_tol,
            ori_tol_rad=ori_tol_rad,
            damping=damping,
        )
        if _err_key(cand) < _err_key(best):
            best = cand
        if best.pos_err_m <= pos_tol and best.ori_err_rad <= ori_tol_rad:
            break

    ok = best.pos_err_m <= fail_pos_m and best.ori_err_rad <= fail_ori_rad
    return IKResult(
        q=best.q,
        pos_err_m=best.pos_err_m,
        ori_err_rad=best.ori_err_rad,
        iters=best.iters,
        converged=ok,
    )


def swivel_deg(ev: Evaluator, q7: np.ndarray) -> float:
    """Elbow swivel angle (deg) around shoulder(link2)-wrist(link6) axis.

    0 deg means the elbow (link4) lies in the vertical plane above the
    shoulder-wrist line; positive values swing the elbow to the left of the
    shoulder->wrist ray (right-hand rule about shoulder->wrist).
    """
    ev._set_q(q7)
    s_id = mujoco.mj_name2id(ev.model, mujoco.mjtObj.mjOBJ_BODY, "link2")
    e_id = mujoco.mj_name2id(ev.model, mujoco.mjtObj.mjOBJ_BODY, "link4")
    w_id = mujoco.mj_name2id(ev.model, mujoco.mjtObj.mjOBJ_BODY, "link6")
    if min(s_id, e_id, w_id) < 0:
        missing = [name for name, bid in (("link2", s_id), ("link4", e_id), ("link6", w_id)) if bid < 0]
        raise RuntimeError(f"model is missing required bodies for swivel_deg: {missing}")
    s_pos = ev.data.xpos[s_id].copy()
    e_pos = ev.data.xpos[e_id].copy()
    w_pos = ev.data.xpos[w_id].copy()

    sw = w_pos - s_pos
    sw_norm = float(np.linalg.norm(sw))
    if sw_norm < 1e-9:
        return 0.0
    u = sw / sw_norm

    se = e_pos - s_pos
    e_perp = se - float(np.dot(se, u)) * u
    e_norm = float(np.linalg.norm(e_perp))
    if e_norm < 1e-9:
        return 0.0
    e_hat = e_perp / e_norm

    ref_up = np.array([0.0, 0.0, 1.0]) if abs(float(u[2])) < 0.99 else np.array([1.0, 0.0, 0.0])
    r_perp = ref_up - float(np.dot(ref_up, u)) * u
    r_hat = r_perp / float(np.linalg.norm(r_perp))
    side_hat = np.cross(u, r_hat)
    return float(math.degrees(math.atan2(float(np.dot(e_hat, side_hat)), float(np.dot(e_hat, r_hat)))))


def eval_metrics(
    ev: Evaluator,
    q7: np.ndarray,
    point: str = "tip",
    *,
    tip_sign: int = -1,
    weights: dict[str, float] | None = None,
) -> Metrics:
    """Evaluate configuration at 'tcp' or bolt tip (supporting ``tip_sign`` = -1 or +1)."""
    if point == "tcp":
        return ev.evaluate(q7, "tcp", weights=weights)
    if point == "tip":
        if tip_sign == -1:
            return ev.evaluate(q7, "tip", weights=weights)
        tcp, quat = ev.tcp_pose(q7)
        R = quat_to_mat(quat)
        tip_world = tcp + float(tip_sign) * float(C.TIP_FROM_TCP) * R[:, 0]
        return ev.evaluate(q7, tip_world, weights=weights)
    raise ValueError(f"unsupported point mode: {point!r}")


def point_diagnostics(
    ev: Evaluator,
    q7: np.ndarray,
    point: str = "tip",
    *,
    tip_sign: int = -1,
    ik: IKResult | None = None,
    weights: dict[str, float] | None = None,
) -> dict[str, Any]:
    """Full metrics + directional manipulability + swivel angle diagnostic dictionary."""
    m = eval_metrics(ev, q7, point=point, tip_sign=tip_sign, weights=weights)
    e_x = np.array([1.0, 0.0, 0.0])
    e_y = np.array([0.0, 1.0, 0.0])
    e_z = np.array([0.0, 0.0, 1.0])
    diag: dict[str, Any] = {
        "point": point,
        "tip_sign": int(tip_sign),
        "score": round(float(m.score), 6),
        "subs": {k: round(float(m.subs[k]), 6) for k in SUBMETRIC_NAMES},
        "v_x": round(float(np.linalg.norm(e_x @ m.J_lin)), 6),
        "v_y": round(float(np.linalg.norm(e_y @ m.J_lin)), 6),
        "v_z": round(float(np.linalg.norm(e_z @ m.J_lin)), 6),
        "w_x": round(float(ev.L * np.linalg.norm(e_x @ m.J_ang)), 6),
        "w_z": round(float(ev.L * np.linalg.norm(e_z @ m.J_ang)), 6),
        "f_ins": round(float(m.f_ins), 6),
        "kappa_lin": round(float(m.kappa_lin), 4) if math.isfinite(m.kappa_lin) else None,
        "kappa_ang": round(float(m.kappa_ang), 4) if math.isfinite(m.kappa_ang) else None,
        "min_margin_deg": round(float(m.margin_deg), 3),
        "nearest_limit_joint": int(m.nearest_limit_joint) + 1,  # 1-indexed J1..J7
        "joint_margin_deg": [round(float(x), 2) for x in m.joint_margin_deg],
        "swivel_deg": round(swivel_deg(ev, q7), 3),
        "tcp_pos": [round(float(x), 5) for x in m.tcp_pos],
        "eval_pos": [round(float(x), 5) for x in m.eval_pos],
        "q_deg": [round(float(math.degrees(x)), 3) for x in q7],
        "q_rad": [round(float(x), 6) for x in q7],
    }
    if ik is not None:
        diag["ik_pos_err_mm"] = round(float(ik.pos_err_mm), 4)
        diag["ik_ori_err_deg"] = round(float(ik.ori_err_deg), 4)
        diag["ik_iters"] = int(ik.iters)
        diag["ik_ok"] = bool(ik.pos_err_m <= DEFAULT_FAIL_POS_M and ik.ori_err_rad <= DEFAULT_FAIL_ORI_RAD)
    return diag


def optimize_nullspace(
    ev: Evaluator,
    q_start: np.ndarray,
    target_pos: np.ndarray,
    target_R: np.ndarray,
    point: str = "tip",
    *,
    tip_sign: int = -1,
    steps: int = 40,
    step_size: float = 0.08,
    fd_eps: float = 1e-4,
    weights: dict[str, float] | None = None,
) -> dict[str, Any]:
    """Ascend configuration score along the 7-DoF null space while locking TCP pose.

    Uses null-space projection ``N = I - J_pinv @ J`` on central finite-difference
    gradients of ``score``, followed by 2-4 tight IK projection iterations at each
    step so TCP pose error stays below 0.2 mm / 0.1 deg.
    """
    tgt_p = np.asarray(target_pos, dtype=np.float64).reshape(3)
    tgt_R = np.asarray(target_R, dtype=np.float64).reshape(3, 3)
    lo = ev.jnt_range[:, 0]
    hi = ev.jnt_range[:, 1]
    eye6 = np.eye(6, dtype=np.float64)
    eye7 = np.eye(7, dtype=np.float64)

    # First project q_start tightly onto the exact TCP target.
    ik0 = solve_ik(
        ev,
        tgt_p,
        tgt_R,
        q_start,
        q_ref=None,
        null_gain=0.0,
        max_iter=20,
        pos_tol=2e-5,
        ori_tol_rad=2e-4,
        damping=0.015,
    )
    if not (ik0.converged or (ik0.pos_err_m <= DEFAULT_FAIL_POS_M and ik0.ori_err_rad <= DEFAULT_FAIL_ORI_RAD)):
        ik0 = solve_ik_best(
            ev,
            tgt_p,
            tgt_R,
            q_start,
            q_ref=None,
            null_gain=0.0,
            pos_tol=2e-5,
            ori_tol_rad=2e-4,
            damping=0.015,
        )
    q = ik0.q.copy()
    start_score = eval_metrics(ev, q, point=point, tip_sign=tip_sign, weights=weights).score
    best_q = q.copy()
    best_score = start_score
    best_ik = ik0
    if not (ik0.converged or (ik0.pos_err_m <= DEFAULT_FAIL_POS_M and ik0.ori_err_rad <= DEFAULT_FAIL_ORI_RAD)):
        diag0 = point_diagnostics(ev, ik0.q, point=point, tip_sign=tip_sign, ik=ik0, weights=weights)
        sw0 = swivel_deg(ev, ik0.q)
        return {
            "q_start": ik0.q,
            "q_opt": ik0.q.copy(),
            "score_start": float(start_score),
            "score_opt": float(start_score),
            "delta_score": 0.0,
            "pos_err_mm": float(ik0.pos_err_mm),
            "ori_err_deg": float(ik0.ori_err_deg),
            "swivel_start_deg": sw0,
            "swivel_opt_deg": sw0,
            "ik_opt": ik0,
            "ik_converged": False,
            "diag_start": diag0,
            "diag_opt": diag0,
        }

    for _ in range(steps):
        _, _, J = tcp_state_and_jacobian(ev, q)
        A = J @ J.T + (1e-3 ** 2) * eye6
        J_pinv = np.linalg.solve(A, J).T
        N = eye7 - J_pinv @ J

        # Central finite-difference gradient in joint space, projected onto N.
        grad = np.zeros(7, dtype=np.float64)
        for j in range(7):
            qp = q.copy()
            qm = q.copy()
            qp[j] = min(hi[j], q[j] + fd_eps)
            qm[j] = max(lo[j], q[j] - fd_eps)
            denom = qp[j] - qm[j]
            if denom > 1e-9:
                sp = eval_metrics(ev, qp, point=point, tip_sign=tip_sign, weights=weights).score
                sm = eval_metrics(ev, qm, point=point, tip_sign=tip_sign, weights=weights).score
                grad[j] = (sp - sm) / denom

        d = N @ grad
        d_norm = float(np.linalg.norm(d))
        if d_norm < 1e-8:
            break
        d_unit = d / d_norm

        improved = False
        for scale in (1.0, 0.5, 0.25, 0.1):
            q_cand = np.clip(q + (step_size * scale) * d_unit, lo, hi)
            ik_proj = solve_ik(
                ev,
                tgt_p,
                tgt_R,
                q_cand,
                q_ref=None,
                null_gain=0.0,
                max_iter=6,
                pos_tol=5e-5,
                ori_tol_rad=5e-4,
                damping=0.015,
            )
            if ik_proj.pos_err_m > 2e-4 or ik_proj.ori_err_rad > math.radians(0.1):
                continue
            sc = eval_metrics(ev, ik_proj.q, point=point, tip_sign=tip_sign, weights=weights).score
            if sc > best_score + 1e-7:
                q = ik_proj.q.copy()
                best_q = ik_proj.q.copy()
                best_score = sc
                best_ik = ik_proj
                improved = True
                break
        if not improved:
            break

    return {
        "q_start": ik0.q,
        "q_opt": best_q,
        "score_start": float(start_score),
        "score_opt": float(best_score),
        "delta_score": float(best_score - start_score),
        "pos_err_mm": float(best_ik.pos_err_mm),
        "ori_err_deg": float(best_ik.ori_err_deg),
        "swivel_start_deg": swivel_deg(ev, ik0.q),
        "swivel_opt_deg": swivel_deg(ev, best_q),
        "ik_opt": best_ik,
        "diag_start": point_diagnostics(ev, ik0.q, point=point, tip_sign=tip_sign, ik=ik0, weights=weights),
        "diag_opt": point_diagnostics(ev, best_q, point=point, tip_sign=tip_sign, ik=best_ik, weights=weights),
    }


def explore_nullspace_global(
    ev: Evaluator,
    q_start: np.ndarray,
    target_pos: np.ndarray,
    target_R: np.ndarray,
    point: str = "tip",
    *,
    tip_sign: int = -1,
    trace_steps: int = 35,
    trace_step_rad: float = 0.08,
    weights: dict[str, float] | None = None,
) -> dict[str, Any]:
    """Trace the 1-D self-motion manifold in both null directions, then polish peak."""
    tgt_p = np.asarray(target_pos, dtype=np.float64).reshape(3)
    tgt_R = np.asarray(target_R, dtype=np.float64).reshape(3, 3)
    lo = ev.jnt_range[:, 0]
    hi = ev.jnt_range[:, 1]

    ik0 = solve_ik(
        ev, tgt_p, tgt_R, q_start, q_ref=None, null_gain=0.0, max_iter=20, pos_tol=2e-5, ori_tol_rad=2e-4
    )
    samples: list[tuple[float, float, np.ndarray]] = []
    sc0 = eval_metrics(ev, ik0.q, point=point, tip_sign=tip_sign, weights=weights).score
    samples.append((swivel_deg(ev, ik0.q), sc0, ik0.q.copy()))

    for sign in (+1.0, -1.0):
        q = ik0.q.copy()
        prev_dir: np.ndarray | None = None
        for _ in range(trace_steps):
            _, _, J = tcp_state_and_jacobian(ev, q)
            _, _, Vt = np.linalg.svd(J, full_matrices=True)
            n = Vt[-1, :].copy()
            if prev_dir is None:
                n = sign * n
            elif float(np.dot(n, prev_dir)) < 0.0:
                n = -n
            prev_dir = n

            q_next = np.clip(q + trace_step_rad * n, lo, hi)
            ik_p = solve_ik(
                ev,
                tgt_p,
                tgt_R,
                q_next,
                q_ref=None,
                null_gain=0.0,
                max_iter=8,
                pos_tol=5e-5,
                ori_tol_rad=5e-4,
                damping=0.015,
            )
            if ik_p.pos_err_m > 2e-4 or ik_p.ori_err_rad > math.radians(0.1):
                break
            if float(np.linalg.norm(ik_p.q - q)) < 1e-3:
                break
            q = ik_p.q.copy()
            sc = eval_metrics(ev, q, point=point, tip_sign=tip_sign, weights=weights).score
            samples.append((swivel_deg(ev, q), sc, q.copy()))

    # Start local polish from the best point found along the manifold (and from q_start).
    best_sample = max(samples, key=lambda x: x[1])
    res_local = optimize_nullspace(ev, ik0.q, tgt_p, tgt_R, point=point, tip_sign=tip_sign, weights=weights)
    res_global = optimize_nullspace(
        ev, best_sample[2], tgt_p, tgt_R, point=point, tip_sign=tip_sign, weights=weights
    )
    winner = res_global if res_global["score_opt"] >= res_local["score_opt"] else res_local
    winner["score_start"] = float(sc0)
    winner["delta_score"] = float(winner["score_opt"] - sc0)
    winner["swivel_start_deg"] = swivel_deg(ev, ik0.q)
    winner["diag_start"] = point_diagnostics(ev, ik0.q, point=point, tip_sign=tip_sign, ik=ik0, weights=weights)
    winner["manifold_swivel_range_deg"] = [
        round(min(s[0] for s in samples), 2),
        round(max(s[0] for s in samples), 2),
    ]
    winner["manifold_sample_count"] = len(samples)
    return winner


# ---------------------------------------------------------------------------
# Task geometry builders (exact 4 grasp combinations + keypoints)
# ---------------------------------------------------------------------------

def make_grasp_variants() -> list[dict[str, Any]]:
    """Return all 4 physical grasp-orientation × grasp-end × ±90° rotation configs."""
    R_grasp_0 = C.R_GRASP.copy()
    R_grasp_180 = rot_z(math.pi) @ R_grasp_0

    variants = [
        {
            "name": "baseline_R0_negY_rotM90",
            "label": "Baseline: R_GRASP (x=-y), offset=+20mm (-y end, y=0.28), rot_x(-90°)",
            "is_baseline": True,
            "grasp_rot_deg_z": 0,
            "offset_along_neg_y_m": +float(C.GRASP_OFFSET),
            "rot_x_deg": -90,
            "R_grasp": R_grasp_0,
            "R_carry": rot_x(-math.pi / 2.0) @ R_grasp_0,
            "tcp_grasp": C.BOLT_CENTER + float(C.GRASP_OFFSET) * C.BOLT_AXIS_AT_GRASP,
            "tip_sign": -1,
        },
        {
            "name": "flip180_posY_rotP90",
            "label": "Flip 180° + opp end: rot_z(180°)@R_GRASP (x=+y), y=0.32, rot_x(+90°)",
            "is_baseline": False,
            "grasp_rot_deg_z": 180,
            "offset_along_neg_y_m": -float(C.GRASP_OFFSET),
            "rot_x_deg": +90,
            "R_grasp": R_grasp_180,
            "R_carry": rot_x(+math.pi / 2.0) @ R_grasp_180,
            "tcp_grasp": C.BOLT_CENTER - float(C.GRASP_OFFSET) * C.BOLT_AXIS_AT_GRASP,
            "tip_sign": -1,
        },
        {
            "name": "R0_posY_rotP90",
            "label": "Same rot + opp end: R_GRASP (x=-y), y=0.32, rot_x(+90°) [tip=+x]",
            "is_baseline": False,
            "grasp_rot_deg_z": 0,
            "offset_along_neg_y_m": -float(C.GRASP_OFFSET),
            "rot_x_deg": +90,
            "R_grasp": R_grasp_0,
            "R_carry": rot_x(+math.pi / 2.0) @ R_grasp_0,
            "tcp_grasp": C.BOLT_CENTER - float(C.GRASP_OFFSET) * C.BOLT_AXIS_AT_GRASP,
            "tip_sign": +1,
        },
        {
            "name": "flip180_negY_rotM90",
            "label": "Flip 180° + same end: rot_z(180°)@R_GRASP (x=+y), y=0.28, rot_x(-90°) [tip=+x]",
            "is_baseline": False,
            "grasp_rot_deg_z": 180,
            "offset_along_neg_y_m": +float(C.GRASP_OFFSET),
            "rot_x_deg": -90,
            "R_grasp": R_grasp_180,
            "R_carry": rot_x(-math.pi / 2.0) @ R_grasp_180,
            "tcp_grasp": C.BOLT_CENTER + float(C.GRASP_OFFSET) * C.BOLT_AXIS_AT_GRASP,
            "tip_sign": +1,
        },
    ]

    # Sanity check: every variant must point the bolt tip straight down [0, 0, -1] at R_carry.
    for v in variants:
        tip_dir = float(v["tip_sign"]) * v["R_carry"][:, 0]
        assert np.allclose(tip_dir, np.array([0.0, 0.0, -1.0]), atol=1e-9), (v["name"], tip_dir)
    return variants


def build_keypoint_specs(
    *,
    tcp_grasp: np.ndarray,
    R_grasp: np.ndarray,
    R_carry: np.ndarray,
    carry_z: float = float(C.CARRY_Z),
    hover_z: float = float(C.HOVER_Z),
    insert_yaw_deg: float = 0.0,
    rot_xy: np.ndarray | None = None,
) -> list[dict[str, Any]]:
    """Build the 7 task keypoint pose specifications."""
    g_xy = tcp_grasp[:2]
    r_xy = g_xy if rot_xy is None else np.asarray(rot_xy, dtype=np.float64).reshape(2)
    nut_xy = np.asarray(C.NUT_NOMINAL_XY, dtype=np.float64)
    R_insert = rot_z(math.radians(insert_yaw_deg)) @ R_carry

    return [
        {
            "name": "PREGRASP",
            "pos": np.array([g_xy[0], g_xy[1], float(C.PREGRASP_Z)]),
            "R": R_grasp,
            "point": "tcp",
        },
        {
            "name": "GRASP",
            "pos": np.array([g_xy[0], g_xy[1], float(tcp_grasp[2])]),
            "R": R_grasp,
            "point": "tcp",
        },
        {
            "name": "LIFT_BEFORE_ROT",
            "pos": np.array([r_xy[0], r_xy[1], float(carry_z)]),
            "R": R_grasp,
            "point": "tip",
        },
        {
            "name": "LIFT_AFTER_ROT",
            "pos": np.array([r_xy[0], r_xy[1], float(carry_z)]),
            "R": R_carry,
            "point": "tip",
        },
        {
            "name": "HOVER",
            "pos": np.array([nut_xy[0], nut_xy[1], float(hover_z)]),
            "R": R_insert,
            "point": "tip",
        },
        {
            "name": "CONTACT",
            "pos": np.array([nut_xy[0], nut_xy[1], float(C.Z_CONTACT_EXPECTED)]),
            "R": R_insert,
            "point": "tip",
        },
        {
            "name": "SEATED",
            "pos": np.array([nut_xy[0], nut_xy[1], float(C.Z_SEATED_EXPECTED)]),
            "R": R_insert,
            "point": "tip",
        },
    ]


def solve_keypoint_sequence(
    ev: Evaluator,
    specs: list[dict[str, Any]],
    *,
    tip_sign: int = -1,
    q_ref: np.ndarray | None = None,
    q_start: np.ndarray | None = None,
    null_gain: float = 0.05,
    weights: dict[str, float] | None = None,
) -> dict[str, Any]:
    """Solve all 7 keypoints sequentially (like MoveL with refJntPos) and summarize."""
    ref = REF_JNT_POS if q_ref is None else np.asarray(q_ref, dtype=np.float64)
    q_prev = ref.copy() if q_start is None else np.asarray(q_start, dtype=np.float64).copy()

    kp_results: dict[str, dict[str, Any]] = {}
    all_ok = True
    for spec in specs:
        ik = solve_ik_best(
            ev,
            spec["pos"],
            spec["R"],
            q_init=q_prev,
            q_ref=ref,
            null_gain=null_gain,
        )
        ok = ik.pos_err_m <= DEFAULT_FAIL_POS_M and ik.ori_err_rad <= DEFAULT_FAIL_ORI_RAD
        if not ok:
            all_ok = False
        else:
            q_prev = ik.q.copy()
        diag = point_diagnostics(
            ev, ik.q, point=spec["point"], tip_sign=tip_sign, ik=ik, weights=weights
        )
        diag["status"] = "OK" if ok else "FAILED"
        kp_results[spec["name"]] = diag

    scores = [kp_results[k]["score"] for k in KEYPOINT_ORDER if k in kp_results]
    insert_scores = [kp_results[k]["score"] for k in ("HOVER", "CONTACT", "SEATED") if k in kp_results]
    margins = [kp_results[k]["min_margin_deg"] for k in KEYPOINT_ORDER if k in kp_results]
    return {
        "status": "OK" if all_ok else "FAILED",
        "keypoints": kp_results,
        "mean_score": round(float(np.mean(scores)), 6) if scores else 0.0,
        "min_score": round(float(np.min(scores)), 6) if scores else 0.0,
        "insert_mean_score": round(float(np.mean(insert_scores)), 6) if insert_scores else 0.0,
        "seated_score": kp_results["SEATED"]["score"] if "SEATED" in kp_results else 0.0,
        "min_margin_deg": round(float(np.min(margins)), 3) if margins else 0.0,
    }


def evaluate_yaw_search_sweep(
    ev: Evaluator,
    base_pos: np.ndarray,
    base_R: np.ndarray,
    q_center: np.ndarray,
    *,
    tip_sign: int = -1,
    q_ref: np.ndarray | None = None,
    yaw_limit_deg: float = 30.0,
    step_deg: float = 5.0,
    null_gain: float = 0.05,
) -> dict[str, Any]:
    """Sweep ±yaw_limit_deg sequentially from ``q_center`` (simulating yaw search)."""
    ref = REF_JNT_POS if q_ref is None else np.asarray(q_ref, dtype=np.float64)
    n_half = int(round(yaw_limit_deg / step_deg))
    records: dict[int, dict[str, Any]] = {}

    # Center (0 deg)
    ik0 = solve_ik_best(ev, base_pos, base_R, q_init=q_center, q_ref=ref, null_gain=null_gain)
    records[0] = point_diagnostics(ev, ik0.q, point="tip", tip_sign=tip_sign, ik=ik0)
    records[0]["yaw_deg"] = 0.0

    for sign in (+1, -1):
        q_prev = ik0.q.copy()
        for k in range(1, n_half + 1):
            ang_deg = sign * k * step_deg
            R_tgt = rot_z(math.radians(ang_deg)) @ base_R
            ik = solve_ik_best(ev, base_pos, R_tgt, q_init=q_prev, q_ref=ref, null_gain=null_gain)
            if ik.pos_err_m <= DEFAULT_FAIL_POS_M and ik.ori_err_rad <= DEFAULT_FAIL_ORI_RAD:
                q_prev = ik.q.copy()
            d = point_diagnostics(ev, ik.q, point="tip", tip_sign=tip_sign, ik=ik)
            d["yaw_deg"] = float(ang_deg)
            records[int(round(ang_deg))] = d

    ordered = [records[a] for a in sorted(records)]
    worst = min(ordered, key=lambda r: r["score"])
    best = max(ordered, key=lambda r: r["score"])
    worst_margin = min(ordered, key=lambda r: r["min_margin_deg"])
    j7_vals = [r["q_deg"][6] for r in ordered]
    return {
        "center_score": records[0]["score"],
        "min_score": worst["score"],
        "min_score_yaw_deg": worst["yaw_deg"],
        "max_score": best["score"],
        "max_score_yaw_deg": best["yaw_deg"],
        "min_margin_deg": worst_margin["min_margin_deg"],
        "min_margin_yaw_deg": worst_margin["yaw_deg"],
        "min_margin_joint": worst_margin["nearest_limit_joint"],
        "j7_range_deg": [round(min(j7_vals), 2), round(max(j7_vals), 2)],
        "all_ok": all(r["ik_ok"] for r in ordered),
        "samples": ordered,
    }


# ---------------------------------------------------------------------------
# Required analysis & optimization dimensions
# ---------------------------------------------------------------------------

def evaluate_baseline_profile(ev: Evaluator) -> dict[str, Any]:
    """Baseline 7-keypoint profile + ±30° yaw search at CONTACT and SEATED."""
    specs = build_keypoint_specs(
        tcp_grasp=C.TCP_GRASP,
        R_grasp=C.R_GRASP,
        R_carry=C.R_CARRY,
        carry_z=float(C.CARRY_Z),
        hover_z=float(C.HOVER_Z),
    )
    seq = solve_keypoint_sequence(ev, specs, tip_sign=-1, q_ref=REF_JNT_POS)
    q_contact = np.array(seq["keypoints"]["CONTACT"]["q_rad"], dtype=np.float64)
    q_seated = np.array(seq["keypoints"]["SEATED"]["q_rad"], dtype=np.float64)
    nut_xy = C.NUT_NOMINAL_XY
    seq["yaw_sweep_contact"] = evaluate_yaw_search_sweep(
        ev,
        np.array([nut_xy[0], nut_xy[1], float(C.Z_CONTACT_EXPECTED)]),
        C.R_CARRY,
        q_contact,
        tip_sign=-1,
    )
    seq["yaw_sweep_seated"] = evaluate_yaw_search_sweep(
        ev,
        np.array([nut_xy[0], nut_xy[1], float(C.Z_SEATED_EXPECTED)]),
        C.R_CARRY,
        q_seated,
        tip_sign=-1,
    )
    return seq


def evaluate_rotation_90_analysis(ev: Evaluator, baseline: dict[str, Any]) -> dict[str, Any]:
    """Pure 90° rotation before-vs-after at fixed TCP [0.40, 0.28, CARRY_Z] + 15° steps."""
    pos = np.array([float(C.TCP_GRASP[0]), float(C.TCP_GRASP[1]), float(C.CARRY_Z)])
    q_prev = np.array(baseline["keypoints"]["LIFT_BEFORE_ROT"]["q_rad"], dtype=np.float64)

    steps: list[dict[str, Any]] = []
    for deg in range(0, 91, 15):
        R_step = rot_x(-math.radians(float(deg))) @ C.R_GRASP
        ik = solve_ik_best(ev, pos, R_step, q_init=q_prev, q_ref=REF_JNT_POS)
        if ik.pos_err_m <= DEFAULT_FAIL_POS_M and ik.ori_err_rad <= DEFAULT_FAIL_ORI_RAD:
            q_prev = ik.q.copy()
        d = point_diagnostics(ev, ik.q, point="tip", tip_sign=-1, ik=ik)
        d["rot_deg"] = deg
        steps.append(d)

    before = steps[0]
    after = steps[-1]
    sub_deltas = {
        k: round(after["subs"][k] - before["subs"][k], 6) for k in SUBMETRIC_NAMES
    }
    worst_step = min(steps, key=lambda s: s["score"])
    return {
        "fixed_tcp_pos": [round(float(x), 4) for x in pos],
        "before_0deg": before,
        "after_90deg": after,
        "delta_score": round(after["score"] - before["score"], 6),
        "sub_deltas": sub_deltas,
        "worst_intermediate_deg": worst_step["rot_deg"],
        "worst_intermediate_score": worst_step["score"],
        "steps_15deg": steps,
    }


def evaluate_grasp_dimension(ev: Evaluator, baseline: dict[str, Any] | None = None) -> dict[str, Any]:
    """Dimension 1: 4 physical grasp combinations + 60° hex insertion yaw variants."""
    grasp_candidates: list[dict[str, Any]] = []
    for var in make_grasp_variants():
        specs = build_keypoint_specs(
            tcp_grasp=var["tcp_grasp"],
            R_grasp=var["R_grasp"],
            R_carry=var["R_carry"],
            carry_z=float(C.CARRY_Z),
            hover_z=float(C.HOVER_Z),
        )
        seq = solve_keypoint_sequence(ev, specs, tip_sign=var["tip_sign"], q_ref=REF_JNT_POS)
        q_seated = np.array(seq["keypoints"]["SEATED"]["q_rad"], dtype=np.float64)
        nut_xy = C.NUT_NOMINAL_XY
        yaw_seated = evaluate_yaw_search_sweep(
            ev,
            np.array([nut_xy[0], nut_xy[1], float(C.Z_SEATED_EXPECTED)]),
            var["R_carry"],
            q_seated,
            tip_sign=var["tip_sign"],
        )
        grasp_candidates.append(
            {
                "name": var["name"],
                "label": var["label"],
                "dimension": "grasp",
                "is_baseline": var["is_baseline"],
                "grasp_rot_deg_z": var["grasp_rot_deg_z"],
                "offset_along_neg_y_m": var["offset_along_neg_y_m"],
                "rot_x_deg": var["rot_x_deg"],
                "tip_sign": var["tip_sign"],
                "tcp_grasp": [round(float(x), 4) for x in var["tcp_grasp"]],
                "status": seq["status"],
                "mean_score": seq["mean_score"],
                "min_score": seq["min_score"],
                "insert_mean_score": seq["insert_mean_score"],
                "seated_score": seq["seated_score"],
                "yaw_seated_min_score": yaw_seated["min_score"],
                "yaw_seated_min_margin_deg": yaw_seated["min_margin_deg"],
                "min_margin_deg": seq["min_margin_deg"],
                "keypoints": seq["keypoints"],
            }
        )

    # 60-degree hex symmetry insertion yaw variants around baseline R_CARRY.
    hex_yaw_candidates: list[dict[str, Any]] = []
    nut_xy = C.NUT_NOMINAL_XY
    q_lift_after = (
        np.array(baseline["keypoints"]["LIFT_AFTER_ROT"]["q_rad"], dtype=np.float64)
        if baseline is not None
        else REF_JNT_POS.copy()
    )
    for k in (-2, -1, 0, 1, 2, 3):
        yaw_deg = k * 60.0
        R_ins = rot_z(math.radians(yaw_deg)) @ C.R_CARRY
        q_prev = q_lift_after.copy()
        pts: dict[str, dict[str, Any]] = {}
        ok_all = True
        for name, z_val in (
            ("HOVER", float(C.HOVER_Z)),
            ("CONTACT", float(C.Z_CONTACT_EXPECTED)),
            ("SEATED", float(C.Z_SEATED_EXPECTED)),
        ):
            pos = np.array([nut_xy[0], nut_xy[1], z_val])
            ik = solve_ik_best(ev, pos, R_ins, q_init=q_prev, q_ref=REF_JNT_POS)
            ok = ik.pos_err_m <= DEFAULT_FAIL_POS_M and ik.ori_err_rad <= DEFAULT_FAIL_ORI_RAD
            if not ok:
                ok_all = False
            else:
                q_prev = ik.q.copy()
            d = point_diagnostics(ev, ik.q, point="tip", tip_sign=-1, ik=ik)
            d["status"] = "OK" if ok else "FAILED"
            pts[name] = d

        q_seated = np.array(pts["SEATED"]["q_rad"], dtype=np.float64)
        yaw_sweep = evaluate_yaw_search_sweep(
            ev,
            np.array([nut_xy[0], nut_xy[1], float(C.Z_SEATED_EXPECTED)]),
            R_ins,
            q_seated,
            tip_sign=-1,
        )
        hex_yaw_candidates.append(
            {
                "name": f"hex_yaw_{int(yaw_deg):+d}deg",
                "dimension": "grasp_hex_yaw",
                "is_baseline": k == 0,
                "insert_yaw_deg": yaw_deg,
                "status": "OK" if ok_all else "FAILED",
                "insert_mean_score": round(
                    float(np.mean([pts["HOVER"]["score"], pts["CONTACT"]["score"], pts["SEATED"]["score"]])), 6
                ),
                "seated_score": pts["SEATED"]["score"],
                "yaw_seated_min_score": yaw_sweep["min_score"],
                "yaw_seated_min_margin_deg": yaw_sweep["min_margin_deg"],
                "min_margin_deg": round(min(p["min_margin_deg"] for p in pts.values()), 3),
                "keypoints": pts,
            }
        )

    return {
        "grasp_combinations": grasp_candidates,
        "hex_symmetry_yaws": hex_yaw_candidates,
    }


def evaluate_carry_dimension(ev: Evaluator) -> dict[str, Any]:
    """Dimension 2: CARRY_Z sweep (0.12..0.24 m) × rotation location (start/mid/end)."""
    carry_zs = [0.12, 0.14, 0.16, 0.18, 0.20, 0.22, 0.24]
    g_xy = C.TCP_GRASP[:2]
    n_xy = np.asarray(C.NUT_NOMINAL_XY, dtype=np.float64)
    m_xy = 0.5 * (g_xy + n_xy)

    locations = (
        ("grasp_xy", lambda frac: g_xy),
        ("midpoint_xy", lambda frac: m_xy),
        ("nut_xy", lambda frac: n_xy),
        ("interp_transit", lambda frac: (1.0 - frac) * g_xy + frac * n_xy),
    )

    candidates: list[dict[str, Any]] = []
    for cz in carry_zs:
        for loc_name, xy_fn in locations:
            q_prev = REF_JNT_POS.copy()
            stages: dict[str, dict[str, Any]] = {}
            ok_all = True
            for stage_name, frac, deg in (("start_0deg", 0.0, 0.0), ("mid_45deg", 0.5, 45.0), ("end_90deg", 1.0, 90.0)):
                xy = xy_fn(frac)
                pos = np.array([float(xy[0]), float(xy[1]), float(cz)])
                R_tgt = rot_x(-math.radians(deg)) @ C.R_GRASP
                ik = solve_ik_best(ev, pos, R_tgt, q_init=q_prev, q_ref=REF_JNT_POS)
                ok = ik.pos_err_m <= DEFAULT_FAIL_POS_M and ik.ori_err_rad <= DEFAULT_FAIL_ORI_RAD
                if not ok:
                    ok_all = False
                else:
                    q_prev = ik.q.copy()
                d = point_diagnostics(ev, ik.q, point="tip", tip_sign=-1, ik=ik)
                d["status"] = "OK" if ok else "FAILED"
                stages[stage_name] = d

            stage_list = [stages["start_0deg"], stages["mid_45deg"], stages["end_90deg"]]
            worst = min(stage_list, key=lambda x: x["score"])
            is_base = abs(cz - float(C.CARRY_Z)) < 1e-6 and loc_name == "grasp_xy"
            candidates.append(
                {
                    "name": f"carry_z{int(round(cz * 100)):02d}_{loc_name}",
                    "dimension": "carry",
                    "is_baseline": is_base,
                    "carry_z_m": cz,
                    "location": loc_name,
                    "status": "OK" if ok_all else "FAILED",
                    "min_score": worst["score"],
                    "mean_score": round(float(np.mean([s["score"] for s in stage_list])), 6),
                    "start_score": stages["start_0deg"]["score"],
                    "mid_score": stages["mid_45deg"]["score"],
                    "end_score": stages["end_90deg"]["score"],
                    "min_margin_deg": round(min(s["min_margin_deg"] for s in stage_list), 3),
                    "worst_stage": min(stages.items(), key=lambda kv: kv[1]["score"])[0],
                    "end_subs": stages["end_90deg"]["subs"],
                    "min_subs": worst["subs"],
                    "worst_ik_pos_err_mm": max(s["ik_pos_err_mm"] for s in stage_list),
                    "worst_ik_ori_err_deg": max(s["ik_ori_err_deg"] for s in stage_list),
                    "worst_nearest_joint": min(stage_list, key=lambda x: x["min_margin_deg"])["nearest_limit_joint"],
                    "stages": stages,
                }
            )
    return {"candidates": candidates}


def evaluate_hover_dimension(ev: Evaluator, baseline: dict[str, Any] | None = None) -> dict[str, Any]:
    """Dimension 3: HOVER_Z sweep around Z_CONTACT_EXPECTED + 0.035."""
    offsets = [0.015, 0.025, 0.030, 0.035, 0.040, 0.045, 0.055, 0.065]
    nut_xy = np.asarray(C.NUT_NOMINAL_XY, dtype=np.float64)
    q_seed = (
        np.array(baseline["keypoints"]["LIFT_AFTER_ROT"]["q_rad"], dtype=np.float64)
        if baseline is not None
        else REF_JNT_POS.copy()
    )

    candidates: list[dict[str, Any]] = []
    for off in offsets:
        hz = float(C.Z_CONTACT_EXPECTED) + off
        hover_pos = np.array([nut_xy[0], nut_xy[1], hz])
        ik_h = solve_ik_best(ev, hover_pos, C.R_CARRY, q_init=q_seed, q_ref=REF_JNT_POS)
        ok_h = ik_h.pos_err_m <= DEFAULT_FAIL_POS_M and ik_h.ori_err_rad <= DEFAULT_FAIL_ORI_RAD
        diag_h = point_diagnostics(ev, ik_h.q, point="tip", tip_sign=-1, ik=ik_h)

        # Follow descent from this HOVER to CONTACT and SEATED to verify continuity.
        ik_c = solve_ik_best(
            ev,
            np.array([nut_xy[0], nut_xy[1], float(C.Z_CONTACT_EXPECTED)]),
            C.R_CARRY,
            q_init=ik_h.q,
            q_ref=REF_JNT_POS,
        )
        ik_s = solve_ik_best(
            ev,
            np.array([nut_xy[0], nut_xy[1], float(C.Z_SEATED_EXPECTED)]),
            C.R_CARRY,
            q_init=ik_c.q,
            q_ref=REF_JNT_POS,
        )
        diag_c = point_diagnostics(ev, ik_c.q, point="tip", tip_sign=-1, ik=ik_c)
        diag_s = point_diagnostics(ev, ik_s.q, point="tip", tip_sign=-1, ik=ik_s)
        ok_all = ok_h and diag_c["ik_ok"] and diag_s["ik_ok"]

        candidates.append(
            {
                "name": f"hover_off_{int(round(off * 1000)):02d}mm",
                "dimension": "hover",
                "is_baseline": abs(off - 0.035) < 1e-6,
                "hover_offset_m": off,
                "hover_z_m": round(hz, 4),
                "status": "OK" if ok_all else "FAILED",
                "hover_score": diag_h["score"],
                "contact_score": diag_c["score"],
                "seated_score": diag_s["score"],
                "insert_mean_score": round(
                    float(np.mean([diag_h["score"], diag_c["score"], diag_s["score"]])), 6
                ),
                "min_margin_deg": round(
                    min(diag_h["min_margin_deg"], diag_c["min_margin_deg"], diag_s["min_margin_deg"]), 3
                ),
                "hover_diag": diag_h,
                "contact_diag": diag_c,
                "seated_diag": diag_s,
            }
        )
    return {"candidates": candidates}


def evaluate_nullspace_dimension(ev: Evaluator, baseline: dict[str, Any]) -> dict[str, Any]:
    """Dimension 4: 7-DoF redundancy optimization + concrete refJntPos candidates."""
    nut_xy = np.asarray(C.NUT_NOMINAL_XY, dtype=np.float64)
    targets = {
        "LIFT_AFTER_ROT": (
            np.array([float(C.TCP_GRASP[0]), float(C.TCP_GRASP[1]), float(C.CARRY_Z)]),
            C.R_CARRY,
        ),
        "HOVER": (np.array([nut_xy[0], nut_xy[1], float(C.HOVER_Z)]), C.R_CARRY),
        "CONTACT": (np.array([nut_xy[0], nut_xy[1], float(C.Z_CONTACT_EXPECTED)]), C.R_CARRY),
        "SEATED": (np.array([nut_xy[0], nut_xy[1], float(C.Z_SEATED_EXPECTED)]), C.R_CARRY),
    }

    per_keypoint: dict[str, dict[str, Any]] = {}
    opt_qs: dict[str, np.ndarray] = {}
    for kp_name, (pos, R) in targets.items():
        q0 = np.array(baseline["keypoints"][kp_name]["q_rad"], dtype=np.float64)
        res = explore_nullspace_global(ev, q0, pos, R, point="tip", tip_sign=-1)
        opt_qs[kp_name] = res["q_opt"]
        per_keypoint[kp_name] = {
            "score_start": round(res["score_start"], 6),
            "score_opt": round(res["score_opt"], 6),
            "delta_score": round(res["delta_score"], 6),
            "pos_err_mm": round(res["pos_err_mm"], 4),
            "ori_err_deg": round(res["ori_err_deg"], 4),
            "swivel_start_deg": round(res["swivel_start_deg"], 2),
            "swivel_opt_deg": round(res["swivel_opt_deg"], 2),
            "manifold_swivel_range_deg": res["manifold_swivel_range_deg"],
            "diag_start": res["diag_start"],
            "diag_opt": res["diag_opt"],
        }

    # Concrete MoveL refJntPos / SetNullSpacePosture candidates tested across all 4 poses.
    ref_candidates_spec: list[tuple[str, bool, np.ndarray]] = [
        ("ref_baseline_home", True, REF_JNT_POS),
        ("ref_elbow_left_j3p35", False, np.radians([0.0, -40.0, 35.0, 95.0, -25.0, 65.0, 0.0])),
        ("ref_elbow_right_j3m35", False, np.radians([0.0, -40.0, -35.0, 95.0, 25.0, 65.0, 0.0])),
        ("ref_wrist_centered_j6p85", False, np.radians([-20.0, -35.0, -25.0, 95.0, 20.0, 85.0, 0.0])),
        ("ref_opt_hover_posture", False, opt_qs["HOVER"]),
        ("ref_opt_seated_posture", False, opt_qs["SEATED"]),
    ]

    ref_results: list[dict[str, Any]] = []
    for name, is_base, q_ref in ref_candidates_spec:
        # Use stronger null_gain=0.18 to represent MoveL refJntPos / SetNullSpacePosture tracking.
        specs = build_keypoint_specs(
            tcp_grasp=C.TCP_GRASP,
            R_grasp=C.R_GRASP,
            R_carry=C.R_CARRY,
            carry_z=float(C.CARRY_Z),
            hover_z=float(C.HOVER_Z),
        )
        seq = solve_keypoint_sequence(
            ev, specs, tip_sign=-1, q_ref=q_ref, q_start=REF_JNT_POS, null_gain=0.18
        )
        q_seated = np.array(seq["keypoints"]["SEATED"]["q_rad"], dtype=np.float64)
        yaw_s = evaluate_yaw_search_sweep(
            ev,
            np.array([nut_xy[0], nut_xy[1], float(C.Z_SEATED_EXPECTED)]),
            C.R_CARRY,
            q_seated,
            tip_sign=-1,
            q_ref=q_ref,
            null_gain=0.18,
        )
        ref_results.append(
            {
                "name": name,
                "dimension": "nullspace",
                "is_baseline": is_base,
                "ref_jnt_deg": [round(float(math.degrees(x)), 2) for x in q_ref],
                "status": seq["status"],
                "mean_score": seq["mean_score"],
                "min_score": seq["min_score"],
                "insert_mean_score": seq["insert_mean_score"],
                "seated_score": seq["seated_score"],
                "lift_after_rot_score": seq["keypoints"]["LIFT_AFTER_ROT"]["score"],
                "yaw_seated_min_score": yaw_s["min_score"],
                "yaw_seated_min_margin_deg": yaw_s["min_margin_deg"],
                "min_margin_deg": seq["min_margin_deg"],
                "keypoints": seq["keypoints"],
            }
        )

    return {
        "per_keypoint_nullspace_opt": per_keypoint,
        "ref_jnt_candidates": ref_results,
    }


# ---------------------------------------------------------------------------
# Ranking, combined optimized candidate, and ±0.05 weight sensitivity check
# ---------------------------------------------------------------------------

def biggest_sub_change(
    cand_subs: dict[str, float], base_subs: dict[str, float]
) -> tuple[str, float]:
    best_k = max(SUBMETRIC_NAMES, key=lambda k: abs(cand_subs[k] - base_subs[k]))
    return best_k, round(cand_subs[best_k] - base_subs[best_k], 6)


def build_unified_candidate_ranking(
    baseline: dict[str, Any],
    grasp_res: dict[str, Any] | None,
    carry_res: dict[str, Any] | None,
    hover_res: dict[str, Any] | None,
    null_res: dict[str, Any] | None,
) -> list[dict[str, Any]]:
    """Build a comparable table of non-baseline candidates vs. baseline at their target metric."""
    base_seated_score = baseline["keypoints"]["SEATED"]["score"]
    base_seated_subs = baseline["keypoints"]["SEATED"]["subs"]
    base_insert_mean = baseline["insert_mean_score"]
    base_lift_after = baseline["keypoints"]["LIFT_AFTER_ROT"]["score"]
    base_hover_score = baseline["keypoints"]["HOVER"]["score"]
    base_hover_subs = baseline["keypoints"]["HOVER"]["subs"]

    rows: list[dict[str, Any]] = []

    if grasp_res is not None:
        for c in grasp_res["grasp_combinations"]:
            if c["status"] != "OK":
                continue
            kp = c["keypoints"]["SEATED"]
            sub_k, sub_d = biggest_sub_change(kp["subs"], base_seated_subs)
            rows.append(
                {
                    "name": c["name"],
                    "dimension": "grasp",
                    "is_baseline": c["is_baseline"],
                    "metric_basis": "SEATED",
                    "score": kp["score"],
                    "baseline_score": base_seated_score,
                    "delta_score": round(kp["score"] - base_seated_score, 6),
                    "insert_mean_score": c["insert_mean_score"],
                    "delta_insert_mean": round(c["insert_mean_score"] - base_insert_mean, 6),
                    "subs": kp["subs"],
                    "biggest_sub": sub_k,
                    "biggest_sub_delta": sub_d,
                    "min_margin_deg": kp["min_margin_deg"],
                    "nearest_limit_joint": kp["nearest_limit_joint"],
                    "ik_pos_err_mm": kp["ik_pos_err_mm"],
                    "ik_ori_err_deg": kp["ik_ori_err_deg"],
                }
            )
        for c in grasp_res["hex_symmetry_yaws"]:
            if c["status"] != "OK":
                continue
            kp = c["keypoints"]["SEATED"]
            sub_k, sub_d = biggest_sub_change(kp["subs"], base_seated_subs)
            rows.append(
                {
                    "name": c["name"],
                    "dimension": "grasp_hex_yaw",
                    "is_baseline": c["is_baseline"],
                    "metric_basis": "SEATED",
                    "score": kp["score"],
                    "baseline_score": base_seated_score,
                    "delta_score": round(kp["score"] - base_seated_score, 6),
                    "insert_mean_score": c["insert_mean_score"],
                    "delta_insert_mean": round(c["insert_mean_score"] - base_insert_mean, 6),
                    "subs": kp["subs"],
                    "biggest_sub": sub_k,
                    "biggest_sub_delta": sub_d,
                    "min_margin_deg": kp["min_margin_deg"],
                    "nearest_limit_joint": kp["nearest_limit_joint"],
                    "ik_pos_err_mm": kp["ik_pos_err_mm"],
                    "ik_ori_err_deg": kp["ik_ori_err_deg"],
                }
            )

    if carry_res is not None:
        base_carry = next((c for c in carry_res["candidates"] if c["is_baseline"]), None)
        base_carry_min = base_carry["min_score"] if base_carry else base_lift_after
        base_carry_subs = base_carry["min_subs"] if base_carry else baseline["keypoints"]["LIFT_AFTER_ROT"]["subs"]
        for c in carry_res["candidates"]:
            if c["status"] != "OK":
                continue
            sub_k, sub_d = biggest_sub_change(c["min_subs"], base_carry_subs)
            rows.append(
                {
                    "name": c["name"],
                    "dimension": "carry",
                    "is_baseline": c["is_baseline"],
                    "metric_basis": "CARRY_MIN",
                    "score": c["min_score"],
                    "baseline_score": base_carry_min,
                    "delta_score": round(c["min_score"] - base_carry_min, 6),
                    "insert_mean_score": c["mean_score"],
                    "delta_insert_mean": round(c["mean_score"] - (base_carry["mean_score"] if base_carry else base_lift_after), 6),
                    "subs": c["min_subs"],
                    "biggest_sub": sub_k,
                    "biggest_sub_delta": sub_d,
                    "min_margin_deg": c["min_margin_deg"],
                    "nearest_limit_joint": c["worst_nearest_joint"],
                    "ik_pos_err_mm": c["worst_ik_pos_err_mm"],
                    "ik_ori_err_deg": c["worst_ik_ori_err_deg"],
                }
            )

    if hover_res is not None:
        for c in hover_res["candidates"]:
            if c["status"] != "OK":
                continue
            hd = c["hover_diag"]
            sub_k, sub_d = biggest_sub_change(hd["subs"], base_hover_subs)
            rows.append(
                {
                    "name": c["name"],
                    "dimension": "hover",
                    "is_baseline": c["is_baseline"],
                    "metric_basis": "HOVER",
                    "score": hd["score"],
                    "baseline_score": base_hover_score,
                    "delta_score": round(hd["score"] - base_hover_score, 6),
                    "insert_mean_score": c["insert_mean_score"],
                    "delta_insert_mean": round(c["insert_mean_score"] - base_insert_mean, 6),
                    "subs": hd["subs"],
                    "biggest_sub": sub_k,
                    "biggest_sub_delta": sub_d,
                    "min_margin_deg": hd["min_margin_deg"],
                    "nearest_limit_joint": hd["nearest_limit_joint"],
                    "ik_pos_err_mm": hd["ik_pos_err_mm"],
                    "ik_ori_err_deg": hd["ik_ori_err_deg"],
                }
            )

    if null_res is not None:
        for c in null_res["ref_jnt_candidates"]:
            if c["status"] != "OK":
                continue
            kp = c["keypoints"]["SEATED"]
            sub_k, sub_d = biggest_sub_change(kp["subs"], base_seated_subs)
            rows.append(
                {
                    "name": c["name"],
                    "dimension": "nullspace",
                    "is_baseline": c["is_baseline"],
                    "metric_basis": "SEATED",
                    "score": kp["score"],
                    "baseline_score": base_seated_score,
                    "delta_score": round(kp["score"] - base_seated_score, 6),
                    "insert_mean_score": c["insert_mean_score"],
                    "delta_insert_mean": round(c["insert_mean_score"] - base_insert_mean, 6),
                    "subs": kp["subs"],
                    "biggest_sub": sub_k,
                    "biggest_sub_delta": sub_d,
                    "min_margin_deg": kp["min_margin_deg"],
                    "nearest_limit_joint": kp["nearest_limit_joint"],
                    "ik_pos_err_mm": kp["ik_pos_err_mm"],
                    "ik_ori_err_deg": kp["ik_ori_err_deg"],
                }
            )

    rows.sort(key=lambda r: (r["delta_score"], r["score"]), reverse=True)
    return rows


def build_combined_optimized(
    ev: Evaluator,
    baseline: dict[str, Any],
    grasp_res: dict[str, Any],
    carry_res: dict[str, Any],
    hover_res: dict[str, Any],
    null_res: dict[str, Any],
) -> dict[str, Any]:
    """Assemble the best feasible combination across dimensions and compare vs. baseline."""
    nut_xy = np.asarray(C.NUT_NOMINAL_XY, dtype=np.float64)
    base_min_margin = baseline["min_margin_deg"]
    base_yaw_margin = baseline["yaw_sweep_seated"]["min_margin_deg"]

    # 1. Pick best feasible CARRY_Z >= 0.14 m (preserving table clearance for 80 mm bolt) and location.
    ok_carries = [c for c in carry_res["candidates"] if c["status"] == "OK" and c["carry_z_m"] >= 0.14]
    if not ok_carries:
        raise RuntimeError("no feasible carry candidates (status=='OK' and carry_z_m >= 0.14)")
    best_carry = max(ok_carries, key=lambda c: (c["min_score"], c["mean_score"]))

    # 2. Pick best feasible HOVER_Z >= Z_CONTACT_EXPECTED + 0.025 (clearance above nut top).
    ok_hovers = [c for c in hover_res["candidates"] if c["status"] == "OK" and c["hover_offset_m"] >= 0.025]
    if not ok_hovers:
        raise RuntimeError("no feasible hover candidates (status=='OK' and hover_offset_m >= 0.025)")
    best_hover = max(ok_hovers, key=lambda c: (c["hover_score"], c["insert_mean_score"]))

    def _eval_full_candidate(
        grasp_var: dict[str, Any],
        insert_yaw_deg: float,
        q_ref: np.ndarray,
        null_gain: float,
    ) -> dict[str, Any]:
        g_xy = grasp_var["tcp_grasp"][:2]
        m_xy = 0.5 * (g_xy + nut_xy)
        loc_xy_map = {
            "grasp_xy": g_xy,
            "midpoint_xy": m_xy,
            "nut_xy": nut_xy,
            "interp_transit": m_xy,
        }
        rot_xy = loc_xy_map[best_carry["location"]]
        R_ins = rot_z(math.radians(insert_yaw_deg)) @ grasp_var["R_carry"]
        specs = build_keypoint_specs(
            tcp_grasp=grasp_var["tcp_grasp"],
            R_grasp=grasp_var["R_grasp"],
            R_carry=grasp_var["R_carry"],
            carry_z=best_carry["carry_z_m"],
            hover_z=best_hover["hover_z_m"],
            insert_yaw_deg=insert_yaw_deg,
            rot_xy=rot_xy,
        )
        seq = solve_keypoint_sequence(
            ev,
            specs,
            tip_sign=grasp_var["tip_sign"],
            q_ref=q_ref,
            q_start=REF_JNT_POS,
            null_gain=null_gain,
        )
        q_c = np.array(seq["keypoints"]["CONTACT"]["q_rad"], dtype=np.float64)
        q_s = np.array(seq["keypoints"]["SEATED"]["q_rad"], dtype=np.float64)
        seq["yaw_sweep_contact"] = evaluate_yaw_search_sweep(
            ev,
            np.array([nut_xy[0], nut_xy[1], float(C.Z_CONTACT_EXPECTED)]),
            R_ins,
            q_c,
            tip_sign=grasp_var["tip_sign"],
            q_ref=q_ref,
            null_gain=null_gain,
        )
        seq["yaw_sweep_seated"] = evaluate_yaw_search_sweep(
            ev,
            np.array([nut_xy[0], nut_xy[1], float(C.Z_SEATED_EXPECTED)]),
            R_ins,
            q_s,
            tip_sign=grasp_var["tip_sign"],
            q_ref=q_ref,
            null_gain=null_gain,
        )
        feasible = (
            seq["status"] == "OK"
            and seq["yaw_sweep_contact"]["all_ok"]
            and seq["yaw_sweep_seated"]["all_ok"]
            and seq["min_margin_deg"] >= base_min_margin
            and seq["yaw_sweep_seated"]["min_margin_deg"] >= base_yaw_margin
        )
        # Joint objective balancing seated/insert score, +/-30 deg yaw worst-case, and full-path minimum.
        obj = (
            0.35 * seq["insert_mean_score"]
            + 0.35 * seq["yaw_sweep_seated"]["min_score"]
            + 0.15 * seq["mean_score"]
            + 0.15 * seq["min_score"]
        )
        return {
            "grasp_var": grasp_var,
            "insert_yaw_deg": insert_yaw_deg,
            "rot_xy": rot_xy,
            "q_ref": q_ref,
            "null_gain": null_gain,
            "seq": seq,
            "feasible": feasible,
            "obj": obj,
        }

    # 3. Search all feasible (grasp_variant, 60-deg hex yaw) end-to-end trajectories.
    grasp_vars = make_grasp_variants()
    trial_results: list[dict[str, Any]] = []
    for var in grasp_vars:
        for k in (-2, -1, 0, 1, 2, 3):
            trial_results.append(_eval_full_candidate(var, k * 60.0, REF_JNT_POS, 0.05))

    feasible_trials = [t for t in trial_results if t["feasible"]]
    pool = feasible_trials if feasible_trials else [t for t in trial_results if t["seq"]["status"] == "OK"]
    if not pool:
        raise RuntimeError("no feasible or status=='OK' end-to-end combined candidates")
    best_trial = max(pool, key=lambda t: t["obj"])

    # 4. Attempt null-space refJntPos refinement around the winning trajectory; keep only if strictly better.
    chosen_grasp = best_trial["grasp_var"]
    best_yaw_deg = best_trial["insert_yaw_deg"]
    R_insert_opt = rot_z(math.radians(best_yaw_deg)) @ chosen_grasp["R_carry"]
    q_seated_pre = np.array(best_trial["seq"]["keypoints"]["SEATED"]["q_rad"], dtype=np.float64)
    ns_seated = explore_nullspace_global(
        ev,
        q_seated_pre,
        np.array([nut_xy[0], nut_xy[1], float(C.Z_SEATED_EXPECTED)]),
        R_insert_opt,
        point="tip",
        tip_sign=chosen_grasp["tip_sign"],
    )
    refined_trial = _eval_full_candidate(chosen_grasp, best_yaw_deg, ns_seated["q_opt"], 0.18)
    use_custom_ref = refined_trial["feasible"] and refined_trial["obj"] > best_trial["obj"] + 1e-4
    winner = refined_trial if use_custom_ref else best_trial

    final_seq = winner["seq"]
    final_ref = winner["q_ref"]
    chosen_rot_xy = winner["rot_xy"]

    # Also record the best "nullspace-only (zero Cartesian path change)" variant for comparison.
    ok_ns_refs = [c for c in null_res["ref_jnt_candidates"] if c["status"] == "OK"]
    if not ok_ns_refs:
        raise RuntimeError("no status=='OK' nullspace ref_jnt candidates")
    best_ns_ref = max(
        ok_ns_refs,
        key=lambda c: (c["insert_mean_score"], c["seated_score"]),
    )

    # Keypoint-by-keypoint comparison table vs baseline.
    kp_compare: list[dict[str, Any]] = []
    for kp in KEYPOINT_ORDER:
        b = baseline["keypoints"][kp]
        o = final_seq["keypoints"][kp]
        sub_k, sub_d = biggest_sub_change(o["subs"], b["subs"])
        kp_compare.append(
            {
                "keypoint": kp,
                "baseline_score": b["score"],
                "optimized_score": o["score"],
                "delta_score": round(o["score"] - b["score"], 6),
                "baseline_margin_deg": b["min_margin_deg"],
                "optimized_margin_deg": o["min_margin_deg"],
                "baseline_swivel_deg": b["swivel_deg"],
                "optimized_swivel_deg": o["swivel_deg"],
                "biggest_sub": sub_k,
                "biggest_sub_delta": sub_d,
            }
        )

    return {
        "feasible": bool(winner["feasible"]),
        "config": {
            "grasp_variant": chosen_grasp["name"],
            "grasp_label": chosen_grasp["label"],
            "tip_sign": chosen_grasp["tip_sign"],
            "insert_yaw_deg": best_yaw_deg,
            "carry_z_m": best_carry["carry_z_m"],
            "rot_location": best_carry["location"],
            "rot_xy": [round(float(x), 4) for x in chosen_rot_xy],
            "hover_z_m": best_hover["hover_z_m"],
            "hover_offset_m": best_hover["hover_offset_m"],
            "use_custom_ref_jnt": use_custom_ref,
            "ref_jnt_deg": [round(float(math.degrees(x)), 2) for x in final_ref],
        },
        "profile": final_seq,
        "keypoint_comparison": kp_compare,
        "yaw_worst_case_comparison": {
            "contact_baseline_min": baseline["yaw_sweep_contact"]["min_score"],
            "contact_optimized_min": final_seq["yaw_sweep_contact"]["min_score"],
            "contact_delta": round(
                final_seq["yaw_sweep_contact"]["min_score"] - baseline["yaw_sweep_contact"]["min_score"], 6
            ),
            "seated_baseline_min": baseline["yaw_sweep_seated"]["min_score"],
            "seated_optimized_min": final_seq["yaw_sweep_seated"]["min_score"],
            "seated_delta": round(
                final_seq["yaw_sweep_seated"]["min_score"] - baseline["yaw_sweep_seated"]["min_score"], 6
            ),
            "seated_baseline_min_margin_deg": baseline["yaw_sweep_seated"]["min_margin_deg"],
            "seated_optimized_min_margin_deg": final_seq["yaw_sweep_seated"]["min_margin_deg"],
        },
        "nullspace_only_best_ref": {
            "name": best_ns_ref["name"],
            "ref_jnt_deg": best_ns_ref["ref_jnt_deg"],
            "insert_mean_score": best_ns_ref["insert_mean_score"],
            "seated_score": best_ns_ref["seated_score"],
            "yaw_seated_min_score": best_ns_ref["yaw_seated_min_score"],
        },
    }


def weight_sensitivity_check(
    named_subs: dict[str, dict[str, float]],
    *,
    delta: float = 0.05,
    base_weights: dict[str, float] | None = None,
) -> dict[str, Any]:
    """Perturb each weight by ±0.05 (part3_design.md §3.3) and check ranking stability."""
    w0 = dict(DEFAULT_WEIGHTS if base_weights is None else base_weights)

    def _rank(w: dict[str, float]) -> tuple[list[str], dict[str, float]]:
        scores = {name: round(composite_score(subs, w), 6) for name, subs in named_subs.items()}
        order = sorted(scores, key=lambda n: scores[n], reverse=True)
        return order, scores

    nominal_order, nominal_scores = _rank(w0)
    nominal_top = nominal_order[0] if nominal_order else None

    cases: list[dict[str, Any]] = []
    any_rank_flip = False
    top1_flips = 0
    baseline_vs_top_flips = 0
    for k in SUBMETRIC_NAMES:
        for sign in (+1.0, -1.0):
            w = dict(w0)
            w[k] = max(0.01, round(w[k] + sign * delta, 4))
            order, scores = _rank(w)
            flipped = order != nominal_order
            top1_changed = order[0] != nominal_top if order else False
            if flipped:
                any_rank_flip = True
            if top1_changed:
                top1_flips += 1
            if "baseline" in scores and nominal_top in scores and nominal_top != "baseline":
                if scores[nominal_top] < scores["baseline"]:
                    baseline_vs_top_flips += 1
            cases.append(
                {
                    "perturbation": f"{k}{sign:+.2f}",
                    "order": order,
                    "scores": scores,
                    "order_changed": flipped,
                    "top1_changed": top1_changed,
                }
            )

    return {
        "delta": delta,
        "nominal_weights": w0,
        "nominal_order": nominal_order,
        "nominal_scores": nominal_scores,
        "total_perturbations": len(cases),
        "any_order_flip": any_rank_flip,
        "top1_flip_count": top1_flips,
        "baseline_vs_top_flip_count": baseline_vs_top_flips,
        "cases": cases,
    }


# ---------------------------------------------------------------------------
# Formatting: stdout tables and Markdown report
# ---------------------------------------------------------------------------

def _fmt_subs(subs: dict[str, float]) -> str:
    return "/".join(f"{subs[k]:.2f}" for k in SUBMETRIC_NAMES)


def render_markdown_report(payload: dict[str, Any]) -> str:
    """Render a clean Markdown summary for ``candidates.md`` and Part 3 report."""
    lines: list[str] = []
    lines.append("# Part 3 Offline Configuration Analysis & Candidate Evaluation\n")
    lines.append(
        "Generated by `scripts/evaluate_config_candidates.py` using `assembly/manipulability.py` "
        "(MuJoCo `scene_torque_gn01.xml`, RDK `grav_tcp` 4 mm offset, calibrated `score_refs.json`).\n"
    )

    # 1. Baseline 7 keypoints
    base = payload["baseline"]
    lines.append("## 1. Baseline 7-Keypoint Profile\n")
    lines.append(
        "| Keypoint | Point | IK err (mm / °) | Score | lin/ang/ins/yaw/iso/mgn | "
        "v_x / v_y / v_z | w_x / w_z | f_ins | κ_lin / κ_ang | Margin (J#) | Swivel (°) |"
    )
    lines.append("| --- | --- | ---: | ---: | --- | --- | --- | ---: | --- | ---: | ---: |")
    for kp in KEYPOINT_ORDER:
        d = base["keypoints"][kp]
        kl = f"{d['kappa_lin']:.1f}" if d["kappa_lin"] is not None else "inf"
        ka = f"{d['kappa_ang']:.1f}" if d["kappa_ang"] is not None else "inf"
        lines.append(
            f"| {kp} | {d['point']} | {d['ik_pos_err_mm']:.3f} / {d['ik_ori_err_deg']:.3f} | "
            f"**{d['score']:.4f}** | `{_fmt_subs(d['subs'])}` | "
            f"{d['v_x']:.2f}/{d['v_y']:.2f}/{d['v_z']:.2f} | {d['w_x']:.3f}/{d['w_z']:.3f} | "
            f"{d['f_ins']:.3f} | {kl}/{ka} | {d['min_margin_deg']:.1f}° (J{d['nearest_limit_joint']}) | "
            f"{d['swivel_deg']:+.1f}° |"
        )
    lines.append(
        f"\n- Baseline summary: mean={base['mean_score']:.4f}, min={base['min_score']:.4f}, "
        f"insert_mean={base['insert_mean_score']:.4f}, min_margin={base['min_margin_deg']:.1f}°."
    )
    ys_c = base["yaw_sweep_contact"]
    ys_s = base["yaw_sweep_seated"]
    lines.append(
        f"- Baseline ±30° yaw search at CONTACT: center={ys_c['center_score']:.4f}, "
        f"min={ys_c['min_score']:.4f} (@ {ys_c['min_score_yaw_deg']:+.0f}°), "
        f"min_margin={ys_c['min_margin_deg']:.1f}° (J{ys_c['min_margin_joint']}), "
        f"J7 range={ys_c['j7_range_deg']}°."
    )
    lines.append(
        f"- Baseline ±30° yaw search at SEATED: center={ys_s['center_score']:.4f}, "
        f"min={ys_s['min_score']:.4f} (@ {ys_s['min_score_yaw_deg']:+.0f}°), "
        f"min_margin={ys_s['min_margin_deg']:.1f}° (J{ys_s['min_margin_joint']}), "
        f"J7 range={ys_s['j7_range_deg']}°.\n"
    )

    # 2. Pure 90-degree rotation
    rot90 = payload["rotation_90_analysis"]
    lines.append("## 2. Pure 90° Rotation Before vs. After (Fixed TCP)\n")
    lines.append(f"Fixed TCP = `{rot90['fixed_tcp_pos']}` m, rotating `rot_x(-θ) @ R_GRASP` from 0° to 90°:\n")
    lines.append("| Angle (°) | Score | lin/ang/ins/yaw/iso/mgn | w_x / w_z | f_ins | Margin (J#) | Swivel (°) |")
    lines.append("| ---: | ---: | --- | --- | ---: | ---: | ---: |")
    for st in rot90["steps_15deg"]:
        lines.append(
            f"| {st['rot_deg']:2d}° | {st['score']:.4f} | `{_fmt_subs(st['subs'])}` | "
            f"{st['w_x']:.3f}/{st['w_z']:.3f} | {st['f_ins']:.3f} | "
            f"{st['min_margin_deg']:.1f}° (J{st['nearest_limit_joint']}) | {st['swivel_deg']:+.1f}° |"
        )
    lines.append(
        f"\n- Δscore (0° → 90°): `{rot90['delta_score']:+.4f}` "
        f"(worst intermediate: {rot90['worst_intermediate_score']:.4f} at {rot90['worst_intermediate_deg']}°); "
        f"sub-metric deltas: `{rot90['sub_deltas']}`.\n"
    )

    # 3. Dimension 1: Grasp
    if "grasp" in payload["dimensions"]:
        gr = payload["dimensions"]["grasp"]
        lines.append("## 3. Dimension 1: Grasp Pose × Grasp End × ±90° Rotation & 60° Hex Symmetry\n")
        lines.append(
            "| Candidate | Status | Tip Sign | Mean | Insert Mean | SEATED | ±30° Yaw Min | Min Margin |"
        )
        lines.append("| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |")
        for c in gr["grasp_combinations"]:
            tag = " *(base)*" if c["is_baseline"] else ""
            lines.append(
                f"| `{c['name']}`{tag} | {c['status']} | {c['tip_sign']:+d} | "
                f"{c['mean_score']:.4f} | {c['insert_mean_score']:.4f} | {c['seated_score']:.4f} | "
                f"{c['yaw_seated_min_score']:.4f} | {c['min_margin_deg']:.1f}° |"
            )
        lines.append("\n### 60°-Symmetric Hex Insertion Yaw Variants (around baseline `R_CARRY`)\n")
        lines.append("| Candidate | Status | Insert Mean | SEATED | ±30° Yaw Min | Min Margin (Yaw Sweep) |")
        lines.append("| --- | --- | ---: | ---: | ---: | ---: |")
        for c in gr["hex_symmetry_yaws"]:
            tag = " *(base)*" if c["is_baseline"] else ""
            lines.append(
                f"| `{c['name']}`{tag} | {c['status']} | {c['insert_mean_score']:.4f} | "
                f"{c['seated_score']:.4f} | {c['yaw_seated_min_score']:.4f} | "
                f"{c['yaw_seated_min_margin_deg']:.1f}° |"
            )
        lines.append("")

    # 4. Dimension 2: Carry
    if "carry" in payload["dimensions"]:
        cr = payload["dimensions"]["carry"]["candidates"]
        lines.append("## 4. Dimension 2: Carry Height (`CARRY_Z`) × Rotation Location\n")
        lines.append(
            "| Candidate | Status | CARRY_Z | Location | Start 0° | Mid 45° | End 90° | **Min** | Min Margin |"
        )
        lines.append("| --- | --- | ---: | --- | ---: | ---: | ---: | ---: | ---: |")
        for c in sorted(cr, key=lambda x: x["min_score"], reverse=True)[:12]:
            tag = " *(base)*" if c["is_baseline"] else ""
            lines.append(
                f"| `{c['name']}`{tag} | {c['status']} | {c['carry_z_m']:.2f} | {c['location']} | "
                f"{c['start_score']:.4f} | {c['mid_score']:.4f} | {c['end_score']:.4f} | "
                f"**{c['min_score']:.4f}** | {c['min_margin_deg']:.1f}° |"
            )
        lines.append("")

    # 5. Dimension 3: Hover
    if "hover" in payload["dimensions"]:
        hr = payload["dimensions"]["hover"]["candidates"]
        lines.append("## 5. Dimension 3: Insertion Start Height (`HOVER_Z`)\n")
        lines.append("| Candidate | Status | Offset (mm) | HOVER_Z | HOVER | CONTACT | SEATED | Insert Mean | Min Margin |")
        lines.append("| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |")
        for c in hr:
            tag = " *(base)*" if c["is_baseline"] else ""
            lines.append(
                f"| `{c['name']}`{tag} | {c['status']} | +{int(round(c['hover_offset_m']*1000))} | "
                f"{c['hover_z_m']:.4f} | {c['hover_score']:.4f} | {c['contact_score']:.4f} | "
                f"{c['seated_score']:.4f} | {c['insert_mean_score']:.4f} | {c['min_margin_deg']:.1f}° |"
            )
        lines.append("")

    # 6. Dimension 4: Nullspace
    if "nullspace" in payload["dimensions"]:
        nr = payload["dimensions"]["nullspace"]
        lines.append("## 6. Dimension 4: 7-DoF Redundancy / Null-Space Optimization\n")
        lines.append("### Fixed-TCP Null-Space Peak Score (Self-Motion Manifold)\n")
        lines.append("| Keypoint | Start Score | Opt Score | Δscore | TCP err (mm / °) | Swivel Start → Opt | Manifold Range |")
        lines.append("| --- | ---: | ---: | ---: | ---: | ---: | --- |")
        for kp, r in nr["per_keypoint_nullspace_opt"].items():
            lines.append(
                f"| {kp} | {r['score_start']:.4f} | **{r['score_opt']:.4f}** | `{r['delta_score']:+.4f}` | "
                f"{r['pos_err_mm']:.3f} / {r['ori_err_deg']:.3f} | "
                f"{r['swivel_start_deg']:+.1f}° → {r['swivel_opt_deg']:+.1f}° | "
                f"{r['manifold_swivel_range_deg']}° |"
            )
        lines.append("\n### Concrete `refJntPos` Candidates (MoveL / SetNullSpacePosture)\n")
        lines.append("| Candidate | Status | Insert Mean | SEATED | ±30° Yaw Min | Min Margin | `refJntPos` (deg) |")
        lines.append("| --- | --- | ---: | ---: | ---: | ---: | --- |")
        for c in nr["ref_jnt_candidates"]:
            tag = " *(base)*" if c["is_baseline"] else ""
            lines.append(
                f"| `{c['name']}`{tag} | {c['status']} | {c['insert_mean_score']:.4f} | "
                f"{c['seated_score']:.4f} | {c['yaw_seated_min_score']:.4f} | "
                f"{c['min_margin_deg']:.1f}° | `{c['ref_jnt_deg']}` |"
            )
        lines.append("")

    # 7. Top 5 vs Baseline
    lines.append("## 7. Top 5 Candidates vs. Baseline\n")
    lines.append("| Rank | Candidate | Dim | Basis | Score | Δscore | Biggest Sub-Metric Δ | Margin (J#) |")
    lines.append("| ---: | --- | --- | --- | ---: | ---: | --- | ---: |")
    for idx, r in enumerate(payload["top5_vs_baseline"], 1):
        lines.append(
            f"| {idx} | `{r['name']}` | {r['dimension']} | {r['metric_basis']} | "
            f"**{r['score']:.4f}** | `{r['delta_score']:+.4f}` | "
            f"`{r['biggest_sub']} {r['biggest_sub_delta']:+.4f}` | "
            f"{r['min_margin_deg']:.1f}° (J{r['nearest_limit_joint']}) |"
        )
    lines.append("")

    # 8. Combined Optimized vs Baseline
    if "combined_optimized" in payload:
        comb = payload["combined_optimized"]
        cfg = comb["config"]
        lines.append("## 8. Combined Optimized Candidate vs. Baseline\n")
        lines.append(
            f"- Grasp: `{cfg['grasp_variant']}` (tip_sign={cfg['tip_sign']:+d})\n"
            f"- Insertion hex yaw: `{cfg['insert_yaw_deg']:+.0f}°`\n"
            f"- Carry height / rotation XY: `CARRY_Z = {cfg['carry_z_m']:.2f} m` at `{cfg['rot_location']}` (`{cfg['rot_xy']}`)\n"
            f"- Hover height: `HOVER_Z = {cfg['hover_z_m']:.4f} m` (`+{int(round(cfg['hover_offset_m']*1000))} mm`)\n"
            f"- Custom `refJntPos`: `{cfg['use_custom_ref_jnt']}` (`{cfg['ref_jnt_deg']}` deg)\n"
        )
        lines.append("| Keypoint | Baseline | Optimized | Δscore | Margin Base → Opt | Swivel Base → Opt | Biggest Sub Δ |")
        lines.append("| --- | ---: | ---: | ---: | ---: | ---: | --- |")
        for row in comb["keypoint_comparison"]:
            lines.append(
                f"| {row['keypoint']} | {row['baseline_score']:.4f} | **{row['optimized_score']:.4f}** | "
                f"`{row['delta_score']:+.4f}` | "
                f"{row['baseline_margin_deg']:.1f}° → {row['optimized_margin_deg']:.1f}° | "
                f"{row['baseline_swivel_deg']:+.1f}° → {row['optimized_swivel_deg']:+.1f}° | "
                f"`{row['biggest_sub']} {row['biggest_sub_delta']:+.4f}` |"
            )
        yw = comb["yaw_worst_case_comparison"]
        lines.append(
            f"\n- ±30° Yaw Search Worst-Case at CONTACT: "
            f"`{yw['contact_baseline_min']:.4f}` → **`{yw['contact_optimized_min']:.4f}`** (`{yw['contact_delta']:+.4f}`)"
        )
        lines.append(
            f"- ±30° Yaw Search Worst-Case at SEATED: "
            f"`{yw['seated_baseline_min']:.4f}` → **`{yw['seated_optimized_min']:.4f}`** (`{yw['seated_delta']:+.4f}`), "
            f"min margin `{yw['seated_baseline_min_margin_deg']:.1f}°` → `{yw['seated_optimized_min_margin_deg']:.1f}°`.\n"
        )

    # 9. Sensitivity check
    if "weight_sensitivity" in payload:
        ws = payload["weight_sensitivity"]
        lines.append("## 9. Weight Sensitivity Check (±0.05 per Sub-Metric, §3.3)\n")
        lines.append(
            f"- Nominal ranking: `{ws['nominal_order']}` (scores: `{ws['nominal_scores']}`)\n"
            f"- Across `{ws['total_perturbations']}` single-weight ±0.05 perturbations: "
            f"`top1_flip_count = {ws['top1_flip_count']}`, "
            f"`baseline_vs_top_flip_count = {ws['baseline_vs_top_flip_count']}`, "
            f"`any_order_flip = {ws['any_order_flip']}`.\n"
        )

    return "\n".join(lines) + "\n"


def print_stdout_summary(payload: dict[str, Any]) -> None:
    """Print clean tabular summaries to stdout."""
    base = payload["baseline"]
    print("=" * 108)
    print("BASELINE 7-KEYPOINT PROFILE (sequential IK from Flexiv refJntPos)")
    print("=" * 108)
    print(
        f"{'Keypoint':16s} {'Pt':3s} {'IK(mm/deg)':13s} {'Score':7s} "
        f"{'lin/ang/ins/yaw/iso/mgn':29s} {'f_ins':6s} {'Margin(J#)':12s} {'Swivel':7s}"
    )
    for kp in KEYPOINT_ORDER:
        d = base["keypoints"][kp]
        print(
            f"{kp:16s} {d['point']:3s} {d['ik_pos_err_mm']:5.2f}/{d['ik_ori_err_deg']:5.2f}  "
            f"{d['score']:7.4f} {_fmt_subs(d['subs']):29s} {d['f_ins']:6.3f} "
            f"{d['min_margin_deg']:5.1f} (J{d['nearest_limit_joint']})   {d['swivel_deg']:+6.1f}"
        )

    rot90 = payload["rotation_90_analysis"]
    print("\n" + "=" * 108)
    print(f"PURE 90-DEG ROTATION AT FIXED TCP {rot90['fixed_tcp_pos']}")
    print("=" * 108)
    print(
        f"  0 deg: score={rot90['before_0deg']['score']:.4f} subs={_fmt_subs(rot90['before_0deg']['subs'])} "
        f"margin={rot90['before_0deg']['min_margin_deg']:.1f} (J{rot90['before_0deg']['nearest_limit_joint']})"
    )
    print(
        f" 90 deg: score={rot90['after_90deg']['score']:.4f} subs={_fmt_subs(rot90['after_90deg']['subs'])} "
        f"margin={rot90['after_90deg']['min_margin_deg']:.1f} (J{rot90['after_90deg']['nearest_limit_joint']})"
    )
    print(
        f"  delta={rot90['delta_score']:+.4f} | worst intermediate: "
        f"{rot90['worst_intermediate_score']:.4f} @ {rot90['worst_intermediate_deg']} deg"
    )

    print("\n" + "=" * 108)
    print("TOP 5 CANDIDATES VS BASELINE (sorted by delta_score)")
    print("=" * 108)
    print(
        f"{'Rank':4s} {'Candidate':30s} {'Dim':13s} {'Basis':9s} {'Score':7s} "
        f"{'Delta':8s} {'Biggest Sub Delta':20s} {'Margin(J#)':11s}"
    )
    for i, r in enumerate(payload["top5_vs_baseline"], 1):
        print(
            f"{i:<4d} {r['name']:30s} {r['dimension']:13s} {r['metric_basis']:9s} "
            f"{r['score']:7.4f} {r['delta_score']:+8.4f} "
            f"{r['biggest_sub']:>6s} {r['biggest_sub_delta']:+8.4f}      "
            f"{r['min_margin_deg']:5.1f} (J{r['nearest_limit_joint']})"
        )

    if "combined_optimized" in payload:
        comb = payload["combined_optimized"]
        print("\n" + "=" * 108)
        print("COMBINED OPTIMIZED VS BASELINE")
        print("=" * 108)
        print(f"  Config: {comb['config']}")
        for row in comb["keypoint_comparison"]:
            print(
                f"  {row['keypoint']:16s}: {row['baseline_score']:.4f} -> {row['optimized_score']:.4f} "
                f"({row['delta_score']:+.4f}) | margin {row['baseline_margin_deg']:5.1f} -> "
                f"{row['optimized_margin_deg']:5.1f} deg | biggest: {row['biggest_sub']} {row['biggest_sub_delta']:+.4f}"
            )
        yw = comb["yaw_worst_case_comparison"]
        print(
            f"  +/-30 deg yaw worst-case: CONTACT {yw['contact_baseline_min']:.4f} -> "
            f"{yw['contact_optimized_min']:.4f} ({yw['contact_delta']:+.4f}) | "
            f"SEATED {yw['seated_baseline_min']:.4f} -> {yw['seated_optimized_min']:.4f} ({yw['seated_delta']:+.4f})"
        )

    if "weight_sensitivity" in payload:
        ws = payload["weight_sensitivity"]
        print("\n" + "=" * 108)
        print("WEIGHT SENSITIVITY CHECK (+/-0.05 per sub-metric)")
        print("=" * 108)
        print(f"  Nominal order: {ws['nominal_order']}")
        print(f"  Nominal scores: {ws['nominal_scores']}")
        print(
            f"  Perturbations={ws['total_perturbations']}, top1_flips={ws['top1_flip_count']}, "
            f"baseline_vs_top_flips={ws['baseline_vs_top_flip_count']}, any_order_flip={ws['any_order_flip']}"
        )


def run_evaluation(
    dimension: str = "all",
    *,
    ev: Evaluator | None = None,
) -> dict[str, Any]:
    """Run requested evaluation dimension(s) and return full JSON-serializable payload."""
    if ev is None:
        ev = Evaluator()

    baseline = evaluate_baseline_profile(ev)
    rot90 = evaluate_rotation_90_analysis(ev, baseline)

    dims: dict[str, Any] = {}
    grasp_res = carry_res = hover_res = null_res = None

    if dimension in ("all", "grasp"):
        grasp_res = evaluate_grasp_dimension(ev, baseline)
        dims["grasp"] = grasp_res
    if dimension in ("all", "carry"):
        carry_res = evaluate_carry_dimension(ev)
        dims["carry"] = carry_res
    if dimension in ("all", "hover"):
        hover_res = evaluate_hover_dimension(ev, baseline)
        dims["hover"] = hover_res
    if dimension in ("all", "nullspace"):
        null_res = evaluate_nullspace_dimension(ev, baseline)
        dims["nullspace"] = null_res

    ranking = build_unified_candidate_ranking(baseline, grasp_res, carry_res, hover_res, null_res)
    non_base_top5 = [r for r in ranking if not r["is_baseline"]][:5]

    payload: dict[str, Any] = {
        "dimension": dimension,
        "weights": dict(DEFAULT_WEIGHTS),
        "baseline": baseline,
        "rotation_90_analysis": rot90,
        "dimensions": dims,
        "ranking": ranking,
        "top5_vs_baseline": non_base_top5,
    }

    if dimension == "all" and grasp_res and carry_res and hover_res and null_res:
        comb = build_combined_optimized(ev, baseline, grasp_res, carry_res, hover_res, null_res)
        payload["combined_optimized"] = comb

        # Weight sensitivity check on SEATED sub-metrics: baseline vs combined vs top SEATED candidates.
        sens_pool: dict[str, dict[str, float]] = {
            "baseline": baseline["keypoints"]["SEATED"]["subs"],
            "combined_optimized": comb["profile"]["keypoints"]["SEATED"]["subs"],
        }
        for r in non_base_top5:
            if r["metric_basis"] == "SEATED" and r["name"] not in sens_pool:
                sens_pool[r["name"]] = r["subs"]
            if len(sens_pool) >= 5:
                break
        payload["weight_sensitivity"] = weight_sensitivity_check(sens_pool, delta=0.05)
    else:
        # Still run weight sensitivity on baseline vs top candidate(s) within the selected dimension.
        if dimension == "carry" and carry_res is not None:
            base_carry = next((c for c in carry_res["candidates"] if c["is_baseline"]), None)
            base_subs = (
                base_carry["min_subs"]
                if base_carry is not None
                else baseline["keypoints"]["LIFT_AFTER_ROT"]["subs"]
            )
        elif dimension == "hover":
            base_subs = baseline["keypoints"]["HOVER"]["subs"]
        else:
            base_subs = baseline["keypoints"]["SEATED"]["subs"]
        sens_pool = {"baseline": base_subs}
        for r in non_base_top5[:3]:
            sens_pool[r["name"]] = r["subs"]
        payload["weight_sensitivity"] = weight_sensitivity_check(sens_pool, delta=0.05)

    return payload


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Offline configuration analysis & candidate evaluator for Part 3."
    )
    parser.add_argument(
        "--dimension",
        choices=("all", "grasp", "carry", "hover", "nullspace"),
        default="all",
        help="Dimension to evaluate (default: all).",
    )
    parser.add_argument(
        "--out-dir",
        type=Path,
        default=ROOT / "out" / "config_candidates",
        help="Output directory for candidates.json and candidates.md.",
    )
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    payload = run_evaluation(args.dimension)
    print_stdout_summary(payload)

    out_dir = args.out_dir if args.out_dir.is_absolute() else (Path.cwd() / args.out_dir).resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    json_path = out_dir / "candidates.json"
    md_path = out_dir / "candidates.md"
    json_path.write_text(json.dumps(payload, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    md_path.write_text(render_markdown_report(payload), encoding="utf-8")
    print(f"\nWrote {json_path}")
    print(f"Wrote {md_path}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
