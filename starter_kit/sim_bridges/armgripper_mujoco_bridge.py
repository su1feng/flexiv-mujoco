#!/usr/bin/env python3

"""Grav (Flexiv-GN01) MuJoCo bridge on top of RizonMujocoBridge.

Elements Studio's flexivsimplugin has no targetWidth field. Gripper commands
arrive as digital_outputs, matching the official Isaac Sim bridge:

  DOUT[0] high  -> targetWidth = 0.10 m (open)
  DOUT[1] high  -> targetWidth = 0.00 m (close)

Optional analog packing (custom GPIO / plan):

  DOUT[2] high  -> DOUT[3:11] is an 8-bit width: n/255 * 0.10 m

Local GN01-style API (same units as Flexiv-GN01.xml):

  bridge.set_gripper_target(width_m, vel_mps)

The finger then slews toward targetWidth at targetVel (default 0.06 m/s).

Grasp (kinematic weld, applied on the next physics step)::

  bridge.attach_to_gripper("hex_bolt")
  bridge.detach_from_gripper("hex_bolt")  # or detach_from_gripper() for all

Run as the external simulator with Grav mounted:

  python grav_mujoco_bridge.py [robot_sn]
"""

from __future__ import annotations

import argparse
import math
import threading
from pathlib import Path

import mujoco
import numpy as np

from rizon_mujoco_bridge import (
    DEFAULT_SCENE,
    GRIPPER_CLOSED_WIDTH,
    GRIPPER_OPEN_WIDTH,
    GRIPPER_WIDTH_MAX,
    GRIPPER_WIDTH_MIN,
    RizonMujocoBridge,
    width_to_gripper_ctrl,
)
from bridge_recorder import BOLT_BODY, RECORDING, BridgeRecorder, tool_body_ids

# Flexiv-GN01Cfg.xml defaults
GN01_DEFAULT_VEL = 0.06
GN01_MAX_VEL = 0.2
GN01_MIN_VEL = 0.001
GN01_WIDTH_TOLERANCE = 0.002


def packed_width_from_dout(dout_list) -> float | None:
    """Decode optional 8-bit analog width from DOUT[3:11] when DOUT[2] is high."""
    if len(dout_list) < 11 or not dout_list[2]:
        return None
    n = 0
    for i, bit in enumerate(dout_list[3:11]):
        if bit:
            n |= 1 << i
    return GRIPPER_WIDTH_MIN + (n / 255.0) * (GRIPPER_WIDTH_MAX - GRIPPER_WIDTH_MIN)


class GravMujocoBridge(RizonMujocoBridge):
    """Rizon4 + Grav GN01. Maps Studio DOUT / local targetWidth into MuJoCo."""

    def __init__(
        self,
        robot_sn: str = "Rizon4-Vqby2L",
        scene_path: Path = DEFAULT_SCENE,
        physics_hz: int = 2000,
        headless: bool = False,
        local_control: bool = False,
        gripper_vel: float = GN01_DEFAULT_VEL,
        initial_width: float = GRIPPER_OPEN_WIDTH,
        model: "mujoco.MjModel | None" = None,
        command_wait_ms: int = 100,
    ) -> None:
        super().__init__(
            robot_sn=robot_sn,
            scene_path=scene_path,
            physics_hz=physics_hz,
            headless=headless,
            local_control=local_control,
            with_gripper=True,
            model=model,
            command_wait_ms=command_wait_ms,
        )
        self.logger.info(
            "Grav GN01: Studio DOUT[0]=open / DOUT[1]=close; "
            "optional DOUT[2]+DOUT[3:11]=packed targetWidth"
        )
        self.gripper_vel = float(np.clip(gripper_vel, GN01_MIN_VEL, GN01_MAX_VEL))
        self.gripper_target_width = float(
            np.clip(initial_width, GRIPPER_WIDTH_MIN, GRIPPER_WIDTH_MAX)
        )
        self.gripper_width_cmd = self.gripper_target_width
        self.gripper_width_des = self.gripper_width_cmd
        self._last_studio_width = None
        self._last_dout0 = False
        self._last_dout1 = False
        self._last_dout_log: tuple | None = None
        self._gripper_body = "grav_base_link"
        self._attached: set[str] = set()
        self._grasp_lock = threading.Lock()
        self._grasp_ops: list[tuple[str, str]] = []
        self.tool_body_ids = tool_body_ids(self.model)
        self.bolt_body_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, BOLT_BODY)
        # Synchronous physics-step capture avoids cross-thread MjData races and
        # flexivsimplugin WaitForRobotCommands GIL stalls.
        self.recorder = BridgeRecorder(physics_hz, max_seconds=300.0, logger=self.logger)

    def attach_to_gripper(self, body_name: str = "hex_bolt") -> None:
        """Weld ``body_name`` to the gripper (thread-safe; applied on next physics step).

        Pickable geoms use contype bit1 so they still collide with nut/table while
        attached, but not with gripper collision geoms (conaffinity bit0 only).
        """
        with self._grasp_lock:
            self._grasp_ops.append(("attach", body_name))

    def detach_from_gripper(self, body_name: str | None = None) -> None:
        """Release a welded body, or all attached bodies if ``body_name`` is None."""
        with self._grasp_lock:
            if body_name is None:
                for name in list(self._attached):
                    self._grasp_ops.append(("detach", name))
            else:
                self._grasp_ops.append(("detach", body_name))

    def reset_free_body(self, body_name: str = "hex_bolt") -> None:
        """Put a free-floating body back to its pose in the MJCF (thread-safe).

        Applied on the next physics step, like attach/detach, so the IPC thread never
        touches ``data``. A welded body is released first: the weld would otherwise
        drag the robot to the reset pose.

        The body is validated here, on the caller's thread, so that a bad name fails
        the IPC request instead of the physics loop.
        """
        import mujoco

        self._free_joint_adr(body_name)
        with self._grasp_lock:
            self._grasp_ops.append(("reset", body_name))

    @property
    def attached_bodies(self) -> tuple[str, ...]:
        return tuple(sorted(self._attached))

    @property
    def free_body_pos(self) -> dict[str, list[float]]:
        """World positions of the free bodies, read on the caller's (IPC) thread.

        Only ``xpos`` is read, which ``mj_step`` overwrites as a whole; a torn read
        would at worst cost one sample, and the caller compares against a tolerance.
        """
        import mujoco

        positions = {}
        for j in range(self.model.njnt):
            if int(self.model.jnt_type[j]) != int(mujoco.mjtJoint.mjJNT_FREE):
                continue
            name = mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_JOINT, j)
            body_id = int(self.model.jnt_bodyid[j])
            positions[name or f"joint{j}"] = [float(v) for v in self.data.xpos[body_id]]
        return positions

    def step_once(self) -> None:
        self._flush_grasp_ops()
        super().step_once()
        if self.recorder.state == RECORDING:
            self.recorder.record_step(self)

    def mark_event(self, label: str) -> dict:
        """Attach a stage marker to the current recording (no-op when not recording)."""
        if self.recorder.state != RECORDING:
            return {"marked": False}
        self.recorder.mark(label, cycle=int(self.servo_cycle), t_sim=float(self.data.time))
        return {"marked": True}

    def bridge_info(self) -> dict:
        return {
            "physics_hz": int(self.physics_hz),
            "physics_period_s": float(self.physics_period),
            "command_wait_ms": int(self.command_wait_ms),
        }

    def start_recording(self, out_path: str, meta: dict | None = None) -> dict:
        info = self.recorder.start(out_path, meta)
        info["bridge"] = self.bridge_info()
        return info

    def stop_recording(self) -> dict:
        info = self.recorder.stop()
        info["bridge"] = self.bridge_info()
        return info

    def record_status(self) -> dict:
        info = self.recorder.status()
        info["bridge"] = self.bridge_info()
        return info

    def _flush_grasp_ops(self) -> None:
        with self._grasp_lock:
            ops = self._grasp_ops
            self._grasp_ops = []
        for op, name in ops:
            try:
                if op == "attach":
                    self._do_attach(name)
                elif op == "reset":
                    self._do_reset(name)
                else:
                    self._do_detach(name)
            except Exception as exc:
                # One bad op must not take the physics loop down with it.
                self.logger.error(f"grasp op {op} {name!r} failed: {exc}")

    def _weld_eq_id(self, body_name: str) -> int:
        import mujoco

        body_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, body_name)
        grip_id = mujoco.mj_name2id(
            self.model, mujoco.mjtObj.mjOBJ_BODY, self._gripper_body
        )
        if body_id < 0:
            raise RuntimeError(f"Body '{body_name}' not in the MuJoCo model")
        if grip_id < 0:
            raise RuntimeError(f"Gripper body '{self._gripper_body}' not in the model")
        for i in range(self.model.neq):
            if int(self.model.eq_type[i]) != int(mujoco.mjtEq.mjEQ_WELD):
                continue
            pair = {int(self.model.eq_obj1id[i]), int(self.model.eq_obj2id[i])}
            if pair == {body_id, grip_id}:
                return i
        raise RuntimeError(
            f"No weld equality between '{self._gripper_body}' and '{body_name}'. "
            "Rebuild the scene with the gripper (grasp_hex_bolt weld)."
        )

    def _capture_weld_relpose(self, eq_id: int) -> None:
        import mujoco

        b1 = int(self.model.eq_obj1id[eq_id])
        b2 = int(self.model.eq_obj2id[eq_id])
        pos1 = np.array(self.data.xpos[b1], dtype=np.float64)
        pos2 = np.array(self.data.xpos[b2], dtype=np.float64)
        mat1 = np.array(self.data.xmat[b1], dtype=np.float64).reshape(3, 3)
        mat2 = np.array(self.data.xmat[b2], dtype=np.float64).reshape(3, 3)
        relpos = mat1.T @ (pos2 - pos1)
        relquat = np.zeros(4)
        mujoco.mju_mat2Quat(relquat, (mat1.T @ mat2).ravel())
        # weld eq_data: [0:3 unused, 3:6 relpos, 6:10 relquat wxyz, 10 torquescale]
        self.model.eq_data[eq_id, 0:3] = 0.0
        self.model.eq_data[eq_id, 3:6] = relpos
        self.model.eq_data[eq_id, 6:10] = relquat
        self.model.eq_data[eq_id, 10] = 1.0

    def _zero_body_velocity(self, body_name: str) -> None:
        import mujoco

        body_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, body_name)
        jnt_adr = int(self.model.body_jntadr[body_id])
        jnt_num = int(self.model.body_jntnum[body_id])
        ndof_by_type = {0: 6, 1: 3, 2: 1, 3: 1}  # free / ball / slide / hinge
        for j in range(jnt_adr, jnt_adr + jnt_num):
            dof = int(self.model.jnt_dofadr[j])
            ndof = ndof_by_type.get(int(self.model.jnt_type[j]), 1)
            self.data.qvel[dof : dof + ndof] = 0.0

    def _do_attach(self, body_name: str) -> None:
        if body_name in self._attached:
            return
        eq_id = self._weld_eq_id(body_name)
        self._capture_weld_relpose(eq_id)
        self._zero_body_velocity(body_name)
        # Keep bolt↔nut/table contacts (contype bitmasks); only gripper is filtered.
        self.data.eq_active[eq_id] = True
        self._attached.add(body_name)
        self.logger.info(f"Attached '{body_name}' to gripper ({self._gripper_body})")

    def _do_detach(self, body_name: str) -> None:
        if body_name not in self._attached:
            return
        eq_id = self._weld_eq_id(body_name)
        self.data.eq_active[eq_id] = False
        self._attached.discard(body_name)
        self.logger.info(f"Detached '{body_name}' from gripper")

    def _free_joint_adr(self, body_name: str) -> tuple[int, int, int]:
        """(qpos address, dof address, nq) of ``body_name``'s single free joint."""
        import mujoco

        body_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, body_name)
        if body_id < 0:
            raise RuntimeError(f"Body '{body_name}' not in the MuJoCo model")
        jnt_adr = int(self.model.body_jntadr[body_id])
        jnt_num = int(self.model.body_jntnum[body_id])
        if jnt_num != 1 or int(self.model.jnt_type[jnt_adr]) != int(mujoco.mjtJoint.mjJNT_FREE):
            raise RuntimeError(f"Body '{body_name}' has no single free joint; cannot reset")
        return int(self.model.jnt_qposadr[jnt_adr]), int(self.model.jnt_dofadr[jnt_adr]), 7

    def _do_reset(self, body_name: str) -> None:
        self._do_detach(body_name)
        qpos_adr, dof_adr, nq = self._free_joint_adr(body_name)
        self.data.qpos[qpos_adr : qpos_adr + 7] = self.model.qpos0[qpos_adr : qpos_adr + 7]
        self.data.qvel[dof_adr : dof_adr + 6] = 0.0
        self.logger.info(f"Reset '{body_name}' to its MJCF pose")

    def set_gripper_target(self, width_m: float, vel_mps: float | None = None) -> None:
        """GN01-style command: targetWidth [m] and optional targetVel [m/s]."""
        self.gripper_target_width = float(
            np.clip(width_m, GRIPPER_WIDTH_MIN, GRIPPER_WIDTH_MAX)
        )
        if vel_mps is not None:
            self.gripper_vel = float(np.clip(vel_mps, GN01_MIN_VEL, GN01_MAX_VEL))

    def set_gripper_width(self, width_m: float) -> None:
        self.set_gripper_target(width_m)

    @property
    def gripper_moving(self) -> bool:
        return abs(self.gripper_width_cmd - self.gripper_target_width) > GN01_WIDTH_TOLERANCE

    @property
    def gripper_reached_width(self) -> bool:
        return not self.gripper_moving

    def _update_gripper_from_digital_outputs(self, dout_list) -> None:
        # Log when Studio DOUT bits change (helps debug RDK SetDigitalOutputs).
        snap = tuple(bool(b) for b in dout_list[:12])
        if snap != self._last_dout_log:
            self.logger.info(f"Studio digital_outputs[0:12]={list(snap)}")
            self._last_dout_log = snap

        packed = packed_width_from_dout(dout_list)
        if packed is not None:
            if self._last_studio_width is None or abs(packed - self._last_studio_width) > 1e-4:
                self.logger.info(f"Studio packed targetWidth={packed:.4f} m")
                self._last_studio_width = packed
            self.set_gripper_target(packed)
            self._last_dout0 = bool(dout_list[0]) if dout_list else False
            self._last_dout1 = bool(dout_list[1]) if len(dout_list) > 1 else False
            return
        if not dout_list:
            return

        # Rising-edge: latched DOUT stays high after SetDigitalOutputs; level
        # triggers would ignore a second open/close and block the other bit
        # while DOUT[0] remains True.
        dout0 = bool(dout_list[0])
        dout1 = bool(dout_list[1]) if len(dout_list) > 1 else False
        rise0 = dout0 and not self._last_dout0
        rise1 = dout1 and not self._last_dout1
        self._last_dout0 = dout0
        self._last_dout1 = dout1

        if rise0:
            self.logger.info("Studio DOUT[0] rising: open Grav (targetWidth=0.10)")
            self._last_studio_width = GRIPPER_OPEN_WIDTH
            self.set_gripper_target(GRIPPER_OPEN_WIDTH)
        elif rise1:
            self.logger.info("Studio DOUT[1] rising: close Grav (targetWidth=0.00)")
            self._last_studio_width = GRIPPER_CLOSED_WIDTH
            self.set_gripper_target(GRIPPER_CLOSED_WIDTH)

    def _apply_gripper_command(self) -> None:
        if self.gripper_act_id is None:
            return
        max_step = self.gripper_vel * self.physics_period
        err = self.gripper_target_width - self.gripper_width_cmd
        if abs(err) <= max_step:
            self.gripper_width_cmd = self.gripper_target_width
        else:
            self.gripper_width_cmd += math.copysign(max_step, err)
        self.gripper_width_des = self.gripper_width_cmd
        self.data.ctrl[self.gripper_act_id] = width_to_gripper_ctrl(self.gripper_width_cmd)


def main() -> None:
    parser = argparse.ArgumentParser(
        description="MuJoCo Rizon4 + Grav GN01 bridge to Flexiv Elements Studio"
    )
    parser.add_argument("robot_sn", nargs="?", default="Rizon4-Vqby2L")
    parser.add_argument("--scene", type=Path, default=DEFAULT_SCENE)
    parser.add_argument("--physics-hz", type=int, default=2000)
    parser.add_argument("--headless", action="store_true")
    parser.add_argument(
        "--local-control",
        action="store_true",
        help="Drive the arm with local PD instead of Studio torques",
    )
    parser.add_argument(
        "--gripper-vel",
        type=float,
        default=GN01_DEFAULT_VEL,
        help="GN01 targetVel [m/s], default 0.06",
    )
    parser.add_argument(
        "--demo-width",
        action="store_true",
        help="Ignore Studio DOUT and sweep gripper width locally",
    )
    args = parser.parse_args()

    bridge = GravMujocoBridge(
        robot_sn=args.robot_sn,
        scene_path=args.scene,
        physics_hz=args.physics_hz,
        headless=args.headless,
        local_control=args.local_control,
        gripper_vel=args.gripper_vel,
    )

    if args.demo_width:
        def on_step(b: GravMujocoBridge) -> None:
            phase = 0.5 * (1.0 + math.sin(2.0 * math.pi * 0.15 * b.time))
            b.set_gripper_target(
                GRIPPER_CLOSED_WIDTH
                + phase * (GRIPPER_OPEN_WIDTH - GRIPPER_CLOSED_WIDTH)
            )

        bridge.logger.info("Local Grav width sweep 0-0.10 m. Ctrl+C to stop.")
        bridge.run(on_step=on_step)
        return

    bridge.logger.info(
        "Waiting for Elements Studio. Use GN01 open/close (DOUT) or packed width. Ctrl+C to stop."
    )
    bridge.run()


if __name__ == "__main__":
    main()
