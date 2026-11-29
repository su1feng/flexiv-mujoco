#!/usr/bin/env python3
"""Configuration scoring for the Part 3 assembly task.

The metrics are built from the robot Jacobian, following the usual manipulability /
dexterity practice (Yoshikawa 1985; Salisbury & Craig 1982; Klein & Blaho 1987;
Angeles et al. 1992; TRAC-IK's Manip1/2/3 modes). They are deliberately *task-shaped*:
linear/angular capability is evaluated at the bolt tip once the bolt is held, and two extra
directional terms describe the two things this insertion actually needs — motion along the
hole axis (z) and rotation about it (yaw).

This is an engineering composite, not a vendor-standard score. Its sub-metrics have a
one-to-one semantic mapping to Flexiv's ``configOptObj`` /
``SetNullSpaceObjectives`` triplet: easier translation, easier rotation, closer to a
reference posture (hard-constrained here as joint-limit margin).
"""

from __future__ import annotations

import hashlib
import json
import math
import os
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from assembly import config as C  # noqa: E402

JOINT_NAMES = tuple(f"joint{i}" for i in range(1, 8))
TCP_SITE = "tcp"
TCP_OFFSET_M = 0.004
CHARACTERISTIC_LENGTH_M = float(C.TIP_FROM_TCP)
LIMIT_MARGIN_REF_DEG = 30.0
EPS = 1e-12

SUBMETRIC_NAMES = ("lin", "ang", "ins", "yaw", "iso", "margin")
DEFAULT_WEIGHTS = {
    "lin": 0.15,
    "ang": 0.15,
    "ins": 0.20,
    "yaw": 0.20,
    "iso": 0.10,
    "margin": 0.20,
}
DEFAULT_SCENE_PATH = ROOT / "models" / "generated" / "scene_torque_gn01.xml"
DEFAULT_REFS_PATH = Path(__file__).with_name("score_refs.json")


@dataclass(frozen=True)
class RawMetrics:
    """Un-normalized quantities; calibration uses these to derive reference values."""

    s_lin: float
    s_ang: float
    s_ins: float
    s_yaw: float
    s_iso: float
    margin_deg: float
    smin_lin: float
    smin_ang: float
    kappa_lin: float
    kappa_ang: float
    w_lin: float
    w_ang: float
    f_ins: float
    J_lin: np.ndarray
    J_ang: np.ndarray
    tcp_pos: np.ndarray
    tcp_quat: np.ndarray
    eval_pos: np.ndarray


@dataclass(frozen=True)
class Metrics(RawMetrics):
    """Normalized sub-metrics, composite score and diagnostics."""

    score: float
    subs: dict[str, float]
    q: np.ndarray
    joint_margin_deg: np.ndarray
    nearest_limit_joint: int
    point: str


def model_file_hash(path: Path) -> str:
    """Hash the scene plus its generated robot include (both define the kinematics)."""
    h = hashlib.sha256()
    for p in (path, *sorted(path.parent.glob("flexiv_rizon4_torque*.xml"))):
        if p.is_file():
            h.update(p.read_bytes())
    return h.hexdigest()


def default_model(ensure: bool = True) -> tuple[mujoco.MjModel, Path]:
    """Load the generated task scene; rebuild it once if missing."""
    path = DEFAULT_SCENE_PATH
    if not path.is_file() and ensure:
        hex_example = ROOT / "hex_example"
        if str(hex_example) not in sys.path:
            sys.path.insert(0, str(hex_example))
        from build_scene import build_scene  # noqa: PLC0415

        _, path = build_scene()
    if not path.is_file():
        raise FileNotFoundError(f"MJCF scene not found: {path}")
    return mujoco.MjModel.from_xml_path(str(path)), path


def load_refs(path: str | Path | None = None) -> dict[str, Any]:
    path = Path(path) if path is not None else DEFAULT_REFS_PATH
    if not path.is_file():
        raise FileNotFoundError(
            f"score references not found: {path}; run scripts/calibrate_score_refs.py"
        )
    return json.loads(path.read_text(encoding="utf-8"))


def composite_score(subs: dict[str, float], weights: dict[str, float] | None = None) -> float:
    """Weighted geometric mean; any zero capability makes the whole score zero."""
    w = dict(DEFAULT_WEIGHTS if weights is None else weights)
    vals = [float(subs[name]) for name in SUBMETRIC_NAMES]
    if any(v <= 0.0 for v in vals):
        return 0.0
    total = sum(w[name] for name in SUBMETRIC_NAMES)
    if total <= 0.0:
        raise ValueError("weights must sum to a positive number")
    exponent = sum(w[name] / total * math.log(vals[i]) for i, name in enumerate(SUBMETRIC_NAMES))
    return float(np.clip(math.exp(exponent), 0.0, 1.0))


def _skew(v: np.ndarray) -> np.ndarray:
    x, y, z = v
    return np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]], dtype=np.float64)


class Evaluator:
    """Reusable MJCF kinematics + Jacobian evaluator for one 7-DoF arm."""

    def __init__(
        self,
        model: mujoco.MjModel | None = None,
        *,
        refs: dict[str, Any] | None = None,
        refs_path: str | Path | None = None,
        ensure_model: bool = True,
    ) -> None:
        if model is None:
            model, _ = default_model(ensure=ensure_model)
        self.model = model
        self.data = mujoco.MjData(model)
        self.joint_ids = np.array(
            [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, n) for n in JOINT_NAMES],
            dtype=int,
        )
        if np.any(self.joint_ids < 0):
            raise RuntimeError("model is missing joint1..joint7")
        self.qposadr = np.array([model.jnt_qposadr[j] for j in self.joint_ids], dtype=int)
        self.dofadr = np.array([model.jnt_dofadr[j] for j in self.joint_ids], dtype=int)
        self.jnt_range = np.array([model.jnt_range[j] for j in self.joint_ids], dtype=np.float64)
        self.site_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, TCP_SITE)
        if self.site_id < 0:
            raise RuntimeError("model is missing the tcp site")
        self.refs = refs if refs is not None else load_refs(refs_path)
        self.weights = dict(self.refs.get("weights", DEFAULT_WEIGHTS))
        self.L = float(self.refs.get("characteristic_length_m", CHARACTERISTIC_LENGTH_M))
        self.tcp_offset = float(self.refs.get("tcp_offset_m", TCP_OFFSET_M))
        self._jacp = np.zeros((3, model.nv))
        self._jacr = np.zeros((3, model.nv))
        self._quat = np.zeros(4)

    # -- kinematics -----------------------------------------------------------------------
    def _set_q(self, q7: np.ndarray) -> None:
        q = np.asarray(q7, dtype=np.float64).reshape(-1)
        if q.size != 7:
            raise ValueError(f"expected 7 joint values, got {q.size}")
        if not np.all(np.isfinite(q)):
            raise ValueError("joint values must be finite")
        self.data.qpos[:] = self.model.qpos0
        self.data.qvel[:] = 0.0
        self.data.qpos[self.qposadr] = q
        mujoco.mj_forward(self.model, self.data)

    def tcp_pose(self, q7: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """RDK grav_tcp convention: MJCF site moved back 4 mm along tool z."""
        self._set_q(q7)
        mat = self.data.site_xmat[self.site_id].reshape(3, 3)
        pos = self.data.site_xpos[self.site_id] - self.tcp_offset * mat[:, 2]
        mujoco.mju_mat2Quat(self._quat, mat.ravel())
        return pos.copy(), self._quat.copy()

    def eval_point(self, q7: np.ndarray, point: str | np.ndarray = "tcp") -> np.ndarray:
        self._set_q(q7)
        mat = self.data.site_xmat[self.site_id].reshape(3, 3)
        tcp = self.data.site_xpos[self.site_id] - self.tcp_offset * mat[:, 2]
        if isinstance(point, str):
            key = point.strip().lower()
            if key in ("tcp", "grasp", "tool"):
                return tcp
            if key in ("tip", "bolt_tip", "held_bolt_tip"):
                return tcp - float(C.TIP_FROM_TCP) * mat[:, 0]
            raise ValueError(f"unknown evaluation point {point!r}")
        p = np.asarray(point, dtype=np.float64).reshape(-1)
        if p.size != 3:
            raise ValueError("point must be a 3-vector or 'tcp'/'tip'")
        return p

    # -- scoring --------------------------------------------------------------------------
    def raw(self, q7: np.ndarray, point: str | np.ndarray = "tip") -> RawMetrics:
        """Compute un-normalized quantities; no reference file is needed."""
        self._set_q(q7)
        site = self.site_id
        mat = self.data.site_xmat[site].reshape(3, 3)
        site_pos = self.data.site_xpos[site]
        tcp = site_pos - self.tcp_offset * mat[:, 2]
        mujoco.mju_mat2Quat(self._quat, mat.ravel())

        if isinstance(point, str):
            key = point.strip().lower()
            if key in ("tcp", "grasp", "tool"):
                eval_pos = tcp
                point_name = "tcp"
            elif key in ("tip", "bolt_tip", "held_bolt_tip"):
                eval_pos = tcp - float(C.TIP_FROM_TCP) * mat[:, 0]
                point_name = "tip"
            else:
                raise ValueError(f"unknown evaluation point {point!r}")
        else:
            arr = np.asarray(point, dtype=np.float64).reshape(-1)
            if arr.size != 3:
                raise ValueError("point must be a 3-vector or 'tcp'/'tip'")
            eval_pos = arr
            point_name = "custom"

        mujoco.mj_jacSite(self.model, self.data, self._jacp, self._jacr, site)
        Jp = self._jacp[:, self.dofadr].copy()
        Jr = self._jacr[:, self.dofadr].copy()
        r = eval_pos - site_pos
        Jp = Jp - _skew(r) @ Jr
        Jl, Ja = Jp, Jr

        sl = np.linalg.svd(Jl, compute_uv=False)
        sa = np.linalg.svd(self.L * Ja, compute_uv=False)
        smin_lin, smin_ang = float(sl[-1]), float(sa[-1])
        smax_lin, smax_ang = float(sl[0]), float(sa[0])
        kappa_lin = smax_lin / smin_lin if smin_lin > EPS else math.inf
        kappa_ang = smax_ang / smin_ang if smin_ang > EPS else math.inf
        iso_lin = 1.0 / kappa_lin if math.isfinite(kappa_lin) else 0.0
        iso_ang = 1.0 / kappa_ang if math.isfinite(kappa_ang) else 0.0

        e_z = np.array([0.0, 0.0, 1.0])
        ins = float(np.linalg.norm(e_z @ Jl))
        yaw = self.L * float(np.linalg.norm(e_z @ Ja))
        Js = np.vstack((Jl, self.L * Ja))
        B = Js @ Js.T + EPS * np.eye(6)
        u = np.array([0.0, 0.0, 1.0, 0.0, 0.0, 0.0])
        f_ins = float(1.0 / math.sqrt(max(float(u @ np.linalg.solve(B, u)), EPS)))

        q = np.asarray(q7, dtype=np.float64).reshape(-1)
        margins = np.array(
            [min(q[i] - self.jnt_range[i, 0], self.jnt_range[i, 1] - q[i]) for i in range(7)]
        )
        margins_deg = np.degrees(margins)
        nearest = int(np.argmin(margins_deg))
        return RawMetrics(
            s_lin=smin_lin,
            s_ang=self.L * smin_ang,
            s_ins=ins,
            s_yaw=yaw,
            s_iso=float(min(iso_lin, iso_ang)),
            margin_deg=float(margins_deg[nearest]),
            smin_lin=smin_lin,
            smin_ang=self.L * smin_ang,
            kappa_lin=float(kappa_lin),
            kappa_ang=float(kappa_ang),
            w_lin=float(np.prod(sl)),
            w_ang=float(np.prod(sa)),
            f_ins=f_ins,
            J_lin=Jl.copy(),
            J_ang=Ja.copy(),
            tcp_pos=tcp.copy(),
            tcp_quat=self._quat.copy(),
            eval_pos=eval_pos.copy(),
        )

    def evaluate(
        self, q7: np.ndarray, point: str | np.ndarray = "tip", *, weights: dict[str, float] | None = None
    ) -> Metrics:
        """Score one configuration; sub-metrics normalized by calibrated p95 references."""
        raw = self.raw(q7, point)
        p95 = self.refs.get("p95")
        if not isinstance(p95, dict):
            raise ValueError("refs['p95'] must be a dict of positive finite references")
        p95_vals: dict[str, float] = {}
        for key in ("s_lin", "s_ang", "s_ins", "s_yaw", "s_iso"):
            if key not in p95:
                raise ValueError(f"missing required p95 reference key: {key!r}")
            try:
                val = float(p95[key])
            except (TypeError, ValueError) as exc:
                raise ValueError(f"invalid p95 reference {key!r}={p95[key]!r}") from exc
            if not math.isfinite(val) or val <= 0.0:
                raise ValueError(f"invalid p95 reference {key!r}={val!r}; must be finite and > 0")
            p95_vals[key] = val
        subs = {
            "lin": float(np.clip(raw.s_lin / p95_vals["s_lin"], 0.0, 1.0)),
            "ang": float(np.clip(raw.s_ang / p95_vals["s_ang"], 0.0, 1.0)),
            "ins": float(np.clip(raw.s_ins / p95_vals["s_ins"], 0.0, 1.0)),
            "yaw": float(np.clip(raw.s_yaw / p95_vals["s_yaw"], 0.0, 1.0)),
            "iso": float(np.clip(raw.s_iso / p95_vals["s_iso"], 0.0, 1.0)),
            "margin": float(np.clip(raw.margin_deg / LIMIT_MARGIN_REF_DEG, 0.0, 1.0)),
        }
        q = np.asarray(q7, dtype=np.float64).reshape(-1)
        margins = np.array(
            [min(q[i] - self.jnt_range[i, 0], self.jnt_range[i, 1] - q[i]) for i in range(7)]
        )
        margins_deg = np.degrees(margins)
        point_name = point if isinstance(point, str) else "custom"
        return Metrics(
            **raw.__dict__,
            score=composite_score(subs, weights or self.weights),
            subs=subs,
            q=q.copy(),
            joint_margin_deg=margins_deg,
            nearest_limit_joint=int(np.argmin(margins_deg)),
            point=point_name,
        )


def evaluate(
    model: mujoco.MjModel,
    q7: np.ndarray,
    point: str | np.ndarray = "tip",
    *,
    refs: dict[str, Any] | None = None,
) -> Metrics:
    """Functional convenience wrapper around :class:`Evaluator`."""
    return Evaluator(model, refs=refs).evaluate(q7, point)


def _percentiles(values: list[float]) -> dict[str, float]:
    v = np.asarray(values, dtype=np.float64)
    if v.size == 0:
        return {"p50": 0.0, "p95": 0.0, "p99": 0.0}
    return {
        "p50": float(np.percentile(v, 50)),
        "p95": float(np.percentile(v, 95)),
        "p99": float(np.percentile(v, 99)),
    }


def calibrate_refs(
    *,
    samples: int = 200_000,
    seed: int = 1,
    model: mujoco.MjModel | None = None,
    out_path: str | Path | None = None,
) -> dict[str, Any]:
    """Sample joint limits, keep TCP poses in the task workspace, store p50/p95/p99."""
    if model is None:
        model, model_path = default_model()
        model_label = os.path.relpath(model_path, ROOT)
        model_hash: str | None = model_file_hash(model_path)
    else:
        model_label = "custom"
        model_hash = None
    ev = Evaluator(model, refs={"p95": {}, "weights": DEFAULT_WEIGHTS})
    rng = np.random.default_rng(seed)
    lo, hi = ev.jnt_range[:, 0], ev.jnt_range[:, 1]
    workspace_lo = np.asarray(C.WORKSPACE_MIN, dtype=np.float64)
    workspace_hi = np.asarray(C.WORKSPACE_MAX, dtype=np.float64)
    names = ("s_lin", "s_ang", "s_ins", "s_yaw", "s_iso", "margin_deg")
    vals: dict[str, list[float]] = {name: [] for name in names}
    for _ in range(int(samples)):
        q = lo + rng.random(7) * (hi - lo)
        tcp, _ = ev.tcp_pose(q)
        if np.any(tcp < workspace_lo) or np.any(tcp > workspace_hi):
            continue
        m = ev.raw(q, "tip")
        vals["s_lin"].append(m.s_lin)
        vals["s_ang"].append(m.s_ang)
        vals["s_ins"].append(m.s_ins)
        vals["s_yaw"].append(m.s_yaw)
        vals["s_iso"].append(m.s_iso)
        vals["margin_deg"].append(m.margin_deg)
    if len(vals["s_lin"]) < 100:
        raise RuntimeError(f"only {len(vals['s_lin'])} workspace samples; increase --samples")
    refs = {
        "source": "scripts/calibrate_score_refs.py",
        "seed": int(seed),
        "samples": int(samples),
        "retained": len(vals["s_lin"]),
        "model": model_label,
        "model_sha256": model_hash,
        "tcp_offset_m": ev.tcp_offset,
        "characteristic_length_m": ev.L,
        "workspace_min": workspace_lo.tolist(),
        "workspace_max": workspace_hi.tolist(),
        "point": "bolt tip while holding the bolt",
        "weights": dict(DEFAULT_WEIGHTS),
        "percentiles": {name: _percentiles(vals[name]) for name in names},
        "p95": {name: _percentiles(vals[name])["p95"] for name in names},
    }
    if out_path is not None:
        path = Path(out_path)
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(refs, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    return refs
