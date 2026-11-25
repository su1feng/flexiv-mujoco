#!/usr/bin/env python3

"""Build the hex-bolt workcell MuJoCo scene (Rizon4 + Grav + table).

Takes the hand-authored workcell MJCF (``models/mjcf/scene_table.xml``), patches
the Menagerie Rizon4 arm for torque control, attaches the Grav GN01 gripper, and
writes generated XML under ``models/generated/``.
"""

from __future__ import annotations

import math
import random
import re
import sys
from pathlib import Path

import mujoco

ROOT = Path(__file__).resolve().parents[1]
SIM_BRIDGES = ROOT / "sim_bridges"
if str(SIM_BRIDGES) not in sys.path:
    sys.path.insert(0, str(SIM_BRIDGES))

from build_rizon_gn01 import build as attach_grav  # noqa: E402
from rizon_mujoco_bridge import (  # noqa: E402
    DEFAULT_GRAV_MESHDIR,
    DEFAULT_ROBOT_XML,
    DEFAULT_SCENE,
    patch_rizon4_xml,
)

WORKCELL_MESHES = ("hex_bolt.stl", "hex_nut.stl")
GEN_DIR = ROOT / "models" / "generated"
DEFAULT_OUT_SCENE = GEN_DIR / "scene_torque_gn01.xml"
DEFAULT_OUT_ROBOT = GEN_DIR / "flexiv_rizon4_torque.xml"
DEFAULT_OUT_ROBOT_GN01 = GEN_DIR / "flexiv_rizon4_torque_gn01.xml"

# Nominal hex_nut pose on the workpiece (from scene_table.xml).
NUT_NOMINAL_LOCAL_XYZ = (0.0, 0.0, 0.025)
NUT_XY_RADIUS_M = 0.002  # 2 mm disk radius around the nominal nut pose


def _sample_disk(radius_m: float, rng: random.Random) -> tuple[float, float]:
    """Uniform sample inside a disk of the given radius."""
    r = radius_m * math.sqrt(rng.random())
    theta = rng.uniform(0.0, 2.0 * math.pi)
    return r * math.cos(theta), r * math.sin(theta)


def randomize_nut_pose(scene_xml: str, *, rng: random.Random | None = None) -> str:
    """Jitter ``hex_nut`` XY within ``NUT_XY_RADIUS_M`` and set a random Rz.

    Only the ``<body name="hex_nut">`` pose is rewritten. Child geoms
    (``nut_visual``, ``nut_col_0``…``nut_col_5``) are in the nut body frame, so
    they translate/rotate with the body automatically — no per-geom update.
    """
    rng = rng or random.Random()
    dx, dy = _sample_disk(NUT_XY_RADIUS_M, rng)
    x = NUT_NOMINAL_LOCAL_XYZ[0] + dx
    y = NUT_NOMINAL_LOCAL_XYZ[1] + dy
    z = NUT_NOMINAL_LOCAL_XYZ[2]
    rz = rng.uniform(0.0, 2.0 * math.pi)

    pattern = re.compile(
        r'<body\s+name="hex_nut"[^>]*>',
        flags=re.M,
    )
    replacement = (
        f'<body name="hex_nut" pos="{x:.6f} {y:.6f} {z:.6f}" '
        f'euler="0 0 {rz:.6f}">'
    )
    new_xml, n = pattern.subn(replacement, scene_xml, count=1)
    if n != 1:
        raise RuntimeError('Failed to locate <body name="hex_nut" ...> for randomization')
    return new_xml


def build_scene(
    scene_path: Path = DEFAULT_SCENE,
    *,
    robot_xml_path: Path = DEFAULT_ROBOT_XML,
    timestep: float = 0.001,
    with_gripper: bool = True,
    out_scene: Path | None = None,
    randomize_nut: bool = True,
    seed: int | None = None,
) -> tuple[mujoco.MjModel, Path]:
    """Assemble the hex workcell and return ``(MjModel, generated_scene_path)``."""
    scene_path = scene_path.resolve()
    robot_xml_path = robot_xml_path.resolve()
    if not scene_path.is_file():
        raise FileNotFoundError(f"Scene not found: {scene_path}")
    if not robot_xml_path.is_file():
        raise FileNotFoundError(f"Rizon4 MJCF not found: {robot_xml_path}")

    GEN_DIR.mkdir(parents=True, exist_ok=True)

    # 1) Torque-actuated Rizon4
    patched = patch_rizon4_xml(
        robot_xml_path.read_text(encoding="utf-8"),
        robot_xml_path.parent / "assets",
        timestep,
    )
    gen_robot = DEFAULT_OUT_ROBOT
    gen_robot.write_text(patched, encoding="utf-8")

    # 2) Optional Grav on flange
    robot_for_scene = gen_robot
    if with_gripper:
        robot_for_scene = attach_grav(
            gen_robot,
            DEFAULT_OUT_ROBOT_GN01,
            grav_meshdir=DEFAULT_GRAV_MESHDIR,
        )

    # 3) Workcell scene: swap include + absolutize STL paths
    scene_xml = scene_path.read_text(encoding="utf-8")
    scene_xml = scene_xml.replace(
        'file="flexiv_rizon4.xml"', f'file="{robot_for_scene.resolve()}"'
    )
    models_dir = ROOT / "models"
    for mesh_name in WORKCELL_MESHES:
        mesh_path = models_dir / mesh_name
        if mesh_path.is_file():
            scene_xml = scene_xml.replace(
                f'file="{mesh_name}"', f'file="{mesh_path.resolve()}"'
            )

    # 4) Randomize nut XY (≤2 mm) and Rz on the workpiece
    if randomize_nut:
        scene_xml = randomize_nut_pose(scene_xml, rng=random.Random(seed))

    # Inactive weld so the bridge can attach hex_bolt to the gripper at runtime.
    if with_gripper and "<weld name=\"grasp_hex_bolt\"" not in scene_xml:
        scene_xml = scene_xml.replace(
            "</worldbody>",
            "</worldbody>\n  <equality>\n"
            '    <weld name="grasp_hex_bolt" body1="grav_base_link" '
            'body2="hex_bolt" active="false" '
            'solref="0.001 1" solimp="0.99 0.999 0.001"/>\n'
            "  </equality>",
            1,
        )

    if out_scene is None:
        out_scene = (
            DEFAULT_OUT_SCENE if with_gripper else GEN_DIR / "scene_torque.xml"
        )
    out_scene = out_scene.resolve()
    out_scene.write_text(scene_xml, encoding="utf-8")

    model = mujoco.MjModel.from_xml_path(str(out_scene))
    return model, out_scene


if __name__ == "__main__":
    _, path = build_scene()
    print(f"wrote {path}")
