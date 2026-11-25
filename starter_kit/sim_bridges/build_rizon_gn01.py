#!/usr/bin/env python3

"""Attach the Flexiv GN01 (Grav) gripper to a Menagerie Rizon4 torque MJCF.

Uses official Grav meshes from flexivrobotics/flexiv_description (Apache-2.0)
and the GN01 MJCF derived from grav_macro.xacro (see models/mjcf/grav_gn01.xml).

Example::

  python3 sim_bridges/build_rizon_gn01.py \\
    --arm models/generated/flexiv_rizon4_torque.xml \\
    --out models/generated/flexiv_rizon4_torque_gn01.xml
"""

from __future__ import annotations

import argparse
import math
import os
from pathlib import Path

import mujoco

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_GRAV_XML = ROOT / "models" / "mjcf" / "grav_gn01.xml"
DEFAULT_GRAV_MESHDIR = (
    ROOT / "models" / "third_party" / "flexiv_description" / "meshes" / "Grav"
)
DEFAULT_ARM = ROOT / "models" / "generated" / "flexiv_rizon4_torque.xml"
DEFAULT_OUT = ROOT / "models" / "generated" / "flexiv_rizon4_torque_gn01.xml"

# link7 -> flange / grav_base_link (flexiv_description default kinematics)
DEFAULT_FLANGE_XYZ = (0.0, 0.0, 0.081)
DEFAULT_FLANGE_RPY = (0.0, 0.0, -math.pi)


def _quat_from_rpy(r: float, p: float, y: float) -> list[float]:
    cr, sr = math.cos(r / 2), math.sin(r / 2)
    cp, sp = math.cos(p / 2), math.sin(p / 2)
    cy, sy = math.cos(y / 2), math.sin(y / 2)
    return [
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    ]


def _absolutize_meshes(spec: mujoco.MjSpec, base_dir: str) -> None:
    md = spec.meshdir or ""
    root = md if os.path.isabs(md) else os.path.join(base_dir, md)
    for mesh in spec.meshes:
        if mesh.file and not os.path.isabs(mesh.file):
            mesh.file = os.path.abspath(os.path.join(root, mesh.file))
    spec.meshdir = ""


def build(
    arm_xml: Path,
    out_path: Path,
    *,
    grav_xml: Path = DEFAULT_GRAV_XML,
    grav_meshdir: Path = DEFAULT_GRAV_MESHDIR,
    parent_body: str = "link7",
    flange_xyz=DEFAULT_FLANGE_XYZ,
    flange_rpy=DEFAULT_FLANGE_RPY,
) -> Path:
    if not grav_meshdir.is_dir():
        raise FileNotFoundError(
            f"Grav meshes not found at {grav_meshdir}. "
            "Clone flexiv_description/meshes/Grav into "
            "models/third_party/flexiv_description/meshes/Grav."
        )

    tmpl = grav_xml.read_text(encoding="utf-8").replace(
        "__GRAV_MESHDIR__", str(grav_meshdir.resolve())
    )
    spec_grip = mujoco.MjSpec.from_string(tmpl)
    spec_arm = mujoco.MjSpec.from_file(str(arm_xml))

    _absolutize_meshes(spec_grip, "")
    _absolutize_meshes(spec_arm, os.path.dirname(os.path.abspath(str(arm_xml))))

    parent = spec_arm.body(parent_body)
    if parent is None:
        raise ValueError(f"parent body {parent_body!r} not found in {arm_xml}")

    frame = parent.add_frame()
    frame.pos = list(flange_xyz)
    frame.quat = _quat_from_rpy(*flange_rpy)
    frame.attach_body(spec_grip.body("grav_base_link"), "", "")

    spec_arm.compile()
    xml = spec_arm.to_xml()
    xml = "\n".join(ln for ln in xml.splitlines() if ln.strip() != "<default/>")

    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(xml, encoding="utf-8")
    mujoco.MjModel.from_xml_path(str(out_path))  # validate export
    return out_path


def main() -> None:
    parser = argparse.ArgumentParser(description="Build Rizon4 + Grav GN01 combined MJCF")
    parser.add_argument("--arm", type=Path, default=DEFAULT_ARM)
    parser.add_argument("--grav-xml", type=Path, default=DEFAULT_GRAV_XML)
    parser.add_argument("--grav-meshdir", type=Path, default=DEFAULT_GRAV_MESHDIR)
    parser.add_argument("--out", type=Path, default=DEFAULT_OUT)
    parser.add_argument("--parent-body", default="link7")
    args = parser.parse_args()

    out = build(
        args.arm,
        args.out,
        grav_xml=args.grav_xml,
        grav_meshdir=args.grav_meshdir,
        parent_body=args.parent_body,
    )
    print(f"wrote {out}")


if __name__ == "__main__":
    main()
