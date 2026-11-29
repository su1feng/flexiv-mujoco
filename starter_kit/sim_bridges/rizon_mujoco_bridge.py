#!/usr/bin/env python3

"""MuJoCo Rizon4 external simulator for Flexiv Elements Studio.

Loads the official DeepMind Menagerie Rizon4 MJCF, converts joint actuation
to torque motors, and closes the loop with flexivsimplugin:

  MuJoCo (q, dq) --SendRobotStates--> Elements Studio
  Elements Studio (target_drives) --WaitForRobotCommands--> MuJoCo motors

Run (Elements Studio already using the External physics engine):

  python3 rizon_mujoco_bridge.py [robot_sn]

Then in Elements Studio toggle Connect off/on so the plugin can handshake.
The serial number must match the simulated robot (spaces removed; without the
``[SIM]`` UI prefix).
"""

from __future__ import annotations

import argparse
import re
import time
from pathlib import Path

import flexivsimplugin
import mujoco
import mujoco.viewer
import numpy as np
import spdlog

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_MODEL_DIR = ROOT / "models" / "third_party" / "mujoco_menagerie" / "flexiv_rizon4"
DEFAULT_ROBOT_XML = DEFAULT_MODEL_DIR / "flexiv_rizon4.xml"
# Custom workcell scene lives outside third_party (do not edit upstream scene.xml).
DEFAULT_SCENE = ROOT / "models" / "mjcf" / "scene_table.xml"
DEFAULT_GRAV_MESHDIR = (
    ROOT / "models" / "third_party" / "flexiv_description" / "meshes" / "Grav"
)

GRIPPER_ACTUATOR = "gn01_width"
GRIPPER_WIDTH_SCALE = 9.404
GRIPPER_WIDTH_OFFSET = -0.155
GRIPPER_WIDTH_MIN = 0.0
GRIPPER_WIDTH_MAX = 0.10
GRIPPER_OPEN_WIDTH = 0.10
GRIPPER_CLOSED_WIDTH = 0.0

# Joint posture that matches TaskConfig.home Cartesian pose.
HOME_Q = (
    -0.004728305,
    -0.610718184,
    0.004995168,
    1.583119717,
    -0.000616035,
    0.657295153,
    0.0,
)
INIT_Q = np.array(HOME_Q, dtype=np.float64)
JOINT_NAMES = [f"joint{i}" for i in range(1, 8)]
JOINT_DOF = 7

# PD used only while Elements Studio is disconnected (Menagerie gains)
HOLD_KP = np.array([289.0, 673.0, 224.0, 373.0, 237.0, 232.0, 186.0])
HOLD_KV = np.array([61.0, 143.0, 36.0, 59.0, 13.0, 12.0, 9.9])
RESET_HOLD_S = 0.25

# Motor torque limits [Nm] match Menagerie / URDF actuatorfrcrange
MOTOR_ACTUATORS = """
  <actuator>
    <motor name="joint1" joint="joint1" ctrlrange="-123 123" forcerange="-123 123"/>
    <motor name="joint2" joint="joint2" ctrlrange="-123 123" forcerange="-123 123"/>
    <motor name="joint3" joint="joint3" ctrlrange="-64 64" forcerange="-64 64"/>
    <motor name="joint4" joint="joint4" ctrlrange="-64 64" forcerange="-64 64"/>
    <motor name="joint5" joint="joint5" ctrlrange="-39 39" forcerange="-39 39"/>
    <motor name="joint6" joint="joint6" ctrlrange="-39 39" forcerange="-39 39"/>
    <motor name="joint7" joint="joint7" ctrlrange="-39 39" forcerange="-39 39"/>
  </actuator>
"""

HOME_Q_STR = " ".join(f"{value:.6g}" for value in HOME_Q)
HOME_KEYFRAME = f"""
  <keyframe>
    <key name="home" qpos="{HOME_Q_STR}" ctrl="0 0 0 0 0 0 0"/>
  </keyframe>
"""


def normalize_robot_sn(robot_sn: str) -> str:
    sn = robot_sn.strip().replace(" ", "")
    if sn.startswith("[SIM]"):
        sn = sn[len("[SIM]") :]
    return sn


def patch_rizon4_xml(xml: str, assets_dir: Path, timestep: float) -> str:
    """Make the Menagerie model torque-actuated and suitable for ES closed-loop."""
    xml = xml.replace('meshdir="assets"', f'meshdir="{assets_dir}"')
    xml = xml.replace(" gravcomp=\"1\"", "")
    xml = re.sub(
        r"<option\b[^/]*/>",
        f'<option integrator="implicitfast" timestep="{timestep}"/>',
        xml,
        count=1,
    )
    xml = re.sub(r"<actuator>.*?</actuator>", MOTOR_ACTUATORS, xml, count=1, flags=re.S)
    xml = re.sub(r"<keyframe>.*?</keyframe>", HOME_KEYFRAME, xml, count=1, flags=re.S)
    return xml


def load_torque_scene(
    scene_path: Path,
    timestep: float,
    *,
    with_gripper: bool = False,
    robot_xml_path: Path | None = None,
) -> mujoco.MjModel:
    scene_path = scene_path.resolve()
    robot_xml_path = (robot_xml_path or DEFAULT_ROBOT_XML).resolve()
    if not robot_xml_path.is_file():
        raise FileNotFoundError(f"Rizon4 MJCF not found: {robot_xml_path}")

    patched_robot = patch_rizon4_xml(
        robot_xml_path.read_text(encoding="utf-8"),
        robot_xml_path.parent / "assets",
        timestep,
    )
    gen_dir = ROOT / "models" / "generated"
    gen_dir.mkdir(parents=True, exist_ok=True)
    gen_robot = gen_dir / "flexiv_rizon4_torque.xml"
    gen_robot.write_text(patched_robot, encoding="utf-8")

    robot_for_scene = gen_robot
    if with_gripper:
        from build_rizon_gn01 import build

        gen_robot_gn01 = gen_dir / "flexiv_rizon4_torque_gn01.xml"
        build(gen_robot, gen_robot_gn01, grav_meshdir=DEFAULT_GRAV_MESHDIR)
        robot_for_scene = gen_robot_gn01

    scene_xml = scene_path.read_text(encoding="utf-8")
    scene_xml = scene_xml.replace('file="flexiv_rizon4.xml"', f'file="{robot_for_scene}"')
    # Resolve workcell meshes that live under models/ (e.g. hex_bolt.stl).
    models_dir = ROOT / "models"
    for mesh_name in ("hex_bolt.stl", "hex_nut.stl"):
        mesh_path = models_dir / mesh_name
        if mesh_path.is_file():
            scene_xml = scene_xml.replace(
                f'file="{mesh_name}"', f'file="{mesh_path.resolve()}"'
            )
    gen_scene = gen_dir / ("scene_torque_gn01.xml" if with_gripper else "scene_torque.xml")
    gen_scene.write_text(scene_xml, encoding="utf-8")
    return mujoco.MjModel.from_xml_path(str(gen_scene))


def actuator_id(model: mujoco.MjModel, name: str) -> int:
    act_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, name)
    if act_id < 0:
        raise RuntimeError(f"Actuator {name} missing from MJCF")
    return act_id


def width_to_gripper_ctrl(width_m: float) -> float:
    width_m = float(np.clip(width_m, GRIPPER_WIDTH_MIN, GRIPPER_WIDTH_MAX))
    return GRIPPER_WIDTH_SCALE * width_m + GRIPPER_WIDTH_OFFSET


def gripper_ctrl_to_width(ctrl: float) -> float:
    return (ctrl - GRIPPER_WIDTH_OFFSET) / GRIPPER_WIDTH_SCALE


def joint_dofadr(model: mujoco.MjModel) -> np.ndarray:
    adr = []
    for name in JOINT_NAMES:
        jnt_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
        if jnt_id < 0:
            raise RuntimeError(f"Joint {name} missing from MJCF")
        adr.append(int(model.jnt_dofadr[jnt_id]))
    return np.array(adr, dtype=int)


class RizonMujocoBridge:
    def __init__(
        self,
        robot_sn: str = "Rizon4-Vqby2L",
        scene_path: Path = DEFAULT_SCENE,
        physics_hz: int = 2000,
        headless: bool = False,
        local_control: bool = False,
        with_gripper: bool = False,
        model: mujoco.MjModel | None = None,
        command_wait_ms: int = 100,
    ) -> None:
        self.logger = spdlog.ConsoleLogger("RizonMujoco")
        self.robot_sn = normalize_robot_sn(robot_sn)
        self.physics_hz = physics_hz
        self.physics_period = 1.0 / physics_hz
        self.headless = headless
        self.local_control = local_control
        self.with_gripper = with_gripper
        self.render_hz = 60
        self.sync_every = max(1, int(round(physics_hz / self.render_hz)))

        if model is not None:
            self.model = model
            self.logger.info(f"Using prebuilt MuJoCo model ({scene_path})")
        else:
            label = "Rizon4+Grav" if with_gripper else "Rizon4"
            self.logger.info(f"Loading Menagerie {label} from {scene_path}")
            self.model = load_torque_scene(
                scene_path, self.physics_period, with_gripper=with_gripper
            )
        self.data = mujoco.MjData(self.model)
        self.dofadr = joint_dofadr(self.model)
        self.arm_act_ids = np.array(
            [actuator_id(self.model, name) for name in JOINT_NAMES], dtype=int
        )
        self.gripper_act_id = (
            actuator_id(self.model, GRIPPER_ACTUATOR) if with_gripper else None
        )
        self.jnt_range = np.array(
            [
                self.model.jnt_range[
                    mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, name)
                ]
                for name in JOINT_NAMES
            ],
            dtype=np.float64,
        )

        self.data.qpos[self.dofadr] = INIT_Q
        self.data.qvel[self.dofadr] = 0.0
        mujoco.mj_forward(self.model, self.data)

        tcp_site = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SITE, "tcp")
        self.tcp_site_id = tcp_site if tcp_site >= 0 else None
        self.tcp_body_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, "link7")

        self.user_node = flexivsimplugin.UserNode(self.robot_sn)
        self.servo_cycle = 0
        self._last_data_time = float(self.data.time)
        self.last_connected = False
        self.q_des = INIT_Q.copy()
        self.dq_des = np.zeros(JOINT_DOF, dtype=np.float64)
        self._reset_hold_cycles = 0
        self.gripper_width_des = GRIPPER_OPEN_WIDTH if with_gripper else None
        self.command_wait_ms = int(command_wait_ms)
        if self.command_wait_ms <= 0:
            raise ValueError(f"command_wait_ms must be > 0, got {self.command_wait_ms}")
        self._studio_command = np.zeros(JOINT_DOF, dtype=np.float64)
        self._studio_command_wall: float | None = None
        self._studio_command_repeat_count = 0
        self._studio_command_is_local = True

        mode = "local PD" if local_control else "Elements Studio torques"
        gripper_note = " + GN01 gripper" if with_gripper else ""
        self.logger.info(
            f"UserNode serial={self.robot_sn}  physics={physics_hz} Hz  "
            f"nu={self.model.nu}  nq={self.model.nq}  control={mode}{gripper_note}"
        )

    @property
    def q(self) -> np.ndarray:
        return np.array(self.data.qpos[self.dofadr], dtype=np.float64)

    @property
    def dq(self) -> np.ndarray:
        return np.array(self.data.qvel[self.dofadr], dtype=np.float64)

    @property
    def time(self) -> float:
        return self.servo_cycle * self.physics_period

    def set_joint_target(self, q, dq=None) -> None:
        """Set joint-space PD target used by local_control (and hold-when-disconnected)."""
        q = np.asarray(q, dtype=np.float64).reshape(-1)[:JOINT_DOF]
        self.q_des = np.clip(q, self.jnt_range[:, 0], self.jnt_range[:, 1])
        if dq is None:
            self.dq_des[:] = 0.0
        else:
            self.dq_des = np.asarray(dq, dtype=np.float64).reshape(-1)[:JOINT_DOF]

    @property
    def tcp_pose(self) -> tuple[np.ndarray, np.ndarray]:
        """TCP (or link7) pose: position [m] and quaternion [w, x, y, z]."""
        if self.tcp_site_id is not None:
            pos = np.array(self.data.site_xpos[self.tcp_site_id], dtype=np.float64)
            mat = np.array(self.data.site_xmat[self.tcp_site_id], dtype=np.float64)
        else:
            pos = np.array(self.data.xpos[self.tcp_body_id], dtype=np.float64)
            mat = np.array(self.data.xmat[self.tcp_body_id], dtype=np.float64)
        quat = np.zeros(4)
        mujoco.mju_mat2Quat(quat, mat)
        return pos, quat

    def _tcp_jacobian(self) -> np.ndarray:
        jacp = np.zeros((3, self.model.nv))
        jacr = np.zeros((3, self.model.nv))
        if self.tcp_site_id is not None:
            mujoco.mj_jacSite(self.model, self.data, jacp, jacr, self.tcp_site_id)
        else:
            mujoco.mj_jacBody(self.model, self.data, jacp, jacr, self.tcp_body_id)
        return np.vstack((jacp[:, self.dofadr], jacr[:, self.dofadr]))

    def set_tcp_target(self, pos, quat=None, *, damping: float = 1e-3) -> None:
        """Local Cartesian command: damped-least-squares IK to a TCP pose, then joint PD.

        This does NOT call RDK. Studio primitives / cartesianMotionForce go through
        Elements Studio; use rdk_cartesian_demo.py for that path.
        """
        pos = np.asarray(pos, dtype=np.float64).reshape(3)
        cur_pos, cur_quat = self.tcp_pose
        err_p = pos - cur_pos
        if quat is None:
            err_r = np.zeros(3)
        else:
            quat = np.asarray(quat, dtype=np.float64).reshape(4)
            quat = quat / (np.linalg.norm(quat) + 1e-12)
            q_err = np.zeros(4)
            mujoco.mju_negQuat(q_err, cur_quat)
            mujoco.mju_mulQuat(q_err, quat, q_err.copy())
            err_r = np.zeros(3)
            mujoco.mju_quat2Vel(err_r, q_err, 1.0)
        err = np.concatenate((err_p, err_r))
        jac = self._tcp_jacobian()
        jjt = jac @ jac.T
        dq = jac.T @ np.linalg.solve(jjt + damping * np.eye(6), err)
        self.set_joint_target(self.q + dq)

    def set_gripper_width(self, width_m: float) -> None:
        """Set target finger opening width [m] in [0, 0.10]. Requires with_gripper=True."""
        if not self.with_gripper:
            raise RuntimeError("Gripper not loaded; construct bridge with with_gripper=True")
        self.gripper_width_des = float(
            np.clip(width_m, GRIPPER_WIDTH_MIN, GRIPPER_WIDTH_MAX)
        )

    @property
    def gripper_width(self) -> float | None:
        if not self.with_gripper or self.gripper_act_id is None:
            return None
        return gripper_ctrl_to_width(float(self.data.ctrl[self.gripper_act_id]))

    def _read_state(self) -> tuple[list[float], list[float]]:
        q = self.data.qpos[self.dofadr].tolist()
        dq = self.data.qvel[self.dofadr].tolist()
        return q, dq

    def _tracking_torques(self) -> np.ndarray:
        q = self.data.qpos[self.dofadr]
        dq = self.data.qvel[self.dofadr]
        bias = np.array(self.data.qfrc_bias[self.dofadr], dtype=np.float64)
        return bias + HOLD_KP * (self.q_des - q) + HOLD_KV * (self.dq_des - dq)

    def _apply_torques(self, torques) -> None:
        tau = np.asarray(torques, dtype=np.float64).reshape(-1)[:JOINT_DOF]
        for i, act_id in enumerate(self.arm_act_ids):
            lo, hi = self.model.actuator_ctrlrange[act_id]
            self.data.ctrl[act_id] = np.clip(tau[i], lo, hi)
        self._apply_gripper_command()

    def _observe_command(self, torques, *, is_local: bool = False) -> None:
        """Cache Studio commands and record their freshness."""
        now = time.time()
        tau = np.asarray(torques, dtype=np.float64).reshape(-1)[:JOINT_DOF]
        if (
            not is_local
            and self._studio_command_wall is not None
            and np.array_equal(tau, self._studio_command)
        ):
            self._studio_command_repeat_count += 1
            return
        self._studio_command = tau.copy()
        self._studio_command_wall = now
        self._studio_command_repeat_count = 0
        self._studio_command_is_local = is_local

    def _apply_gripper_command(self) -> None:
        if not self.with_gripper or self.gripper_act_id is None:
            return
        self.data.ctrl[self.gripper_act_id] = width_to_gripper_ctrl(self.gripper_width_des)

    def _detect_viewer_reset(self) -> bool:
        current_time = float(self.data.time)
        if current_time < self._last_data_time:
            self.logger.info("MuJoCo reset detected; restoring home hold target")
            self.data.qpos[self.dofadr] = INIT_Q
            self.data.qvel[self.dofadr] = 0.0
            self.q_des = INIT_Q.copy()
            self.dq_des[:] = 0.0
            mujoco.mj_forward(self.model, self.data)
            self._apply_torques(self._tracking_torques())
            self._reset_hold_cycles = max(1, int(round(RESET_HOLD_S * self.physics_hz)))
            self.last_connected = False
            self._last_data_time = current_time
            return True
        self._last_data_time = current_time
        return False

    def _update_gripper_from_digital_outputs(self, dout_list) -> None:
        if not self.with_gripper:
            return
        if not dout_list:
            return
        if dout_list[0]:
            self.gripper_width_des = GRIPPER_OPEN_WIDTH
        elif len(dout_list) > 1 and dout_list[1]:
            self.gripper_width_des = GRIPPER_CLOSED_WIDTH

    def step_once(self) -> None:
        reset_detected = self._detect_viewer_reset()
        q, dq = self._read_state()
        states = flexivsimplugin.SimRobotStates(self.servo_cycle, q, dq)
        if not self.user_node.SendRobotStates(states):
            self.logger.error("SendRobotStates() failed")

        connected = self.user_node.connected()
        if connected and not self.last_connected:
            self.logger.info(f"Connected to Elements Studio [{self.robot_sn}]")
        elif self.last_connected and not connected:
            self.logger.error(f"Disconnected from [{self.robot_sn}]")
            self.q_des = np.array(q, dtype=np.float64)
            self.dq_des[:] = 0.0
        elif self.servo_cycle == 0 and not connected:
            self.logger.warn("Waiting for Elements Studio; holding home with PD")

        if reset_detected or self._reset_hold_cycles > 0:
            if connected:
                self.user_node.WaitForRobotCommands(0)
                self._update_gripper_from_digital_outputs(
                    list(self.user_node.robot_commands().digital_outputs)
                )
            tau = self._tracking_torques()
            self._apply_torques(tau)
            self._observe_command(tau, is_local=True)
            self._reset_hold_cycles = max(0, self._reset_hold_cycles - 1)
        elif self.local_control:
            if connected:
                self.user_node.WaitForRobotCommands(100)
                self._update_gripper_from_digital_outputs(
                    list(self.user_node.robot_commands().digital_outputs)
                )
            tau = self._tracking_torques()
            self._apply_torques(tau)
            self._observe_command(tau, is_local=True)
        elif connected:
            if self.user_node.WaitForRobotCommands(self.command_wait_ms):
                self._update_gripper_from_digital_outputs(
                    list(self.user_node.robot_commands().digital_outputs)
                )
                tau = self.user_node.robot_commands().target_drives
                self._apply_torques(tau)
                self._observe_command(tau)
            else:
                self.logger.warn("WaitForRobotCommands() timeout, holding pose")
                self.q_des = np.array(q, dtype=np.float64)
                self.dq_des[:] = 0.0
                tau = self._tracking_torques()
                self._apply_torques(tau)
                self._observe_command(tau, is_local=True)
        else:
            tau = self._tracking_torques()
            self._apply_torques(tau)
            self._observe_command(tau, is_local=True)

        self.last_connected = connected
        mujoco.mj_step(self.model, self.data)
        self._last_data_time = float(self.data.time)
        self.servo_cycle += 1

    def _sleep_to_realtime(self, next_tick: float) -> float:
        now = time.perf_counter()
        next_tick += self.physics_period
        if next_tick < now - 1.0:
            return now
        remaining = next_tick - now
        if remaining > 0:
            time.sleep(remaining)
        return next_tick

    def run(self, on_step=None) -> None:
        """Spin the physics loop. Optional on_step(bridge) runs once per cycle."""
        self.logger.info("Starting physics loop (Ctrl+C to stop)")
        next_tick = time.perf_counter()

        if self.headless:
            try:
                while True:
                    if on_step is not None:
                        on_step(self)
                    self.step_once()
                    next_tick = self._sleep_to_realtime(next_tick)
            except KeyboardInterrupt:
                self.logger.info("Stopped")
            return

        with mujoco.viewer.launch_passive(self.model, self.data) as viewer:
            try:
                while viewer.is_running():
                    if on_step is not None:
                        on_step(self)
                    self.step_once()
                    if self.servo_cycle % self.sync_every == 0:
                        viewer.sync()
                    next_tick = self._sleep_to_realtime(next_tick)
            except KeyboardInterrupt:
                self.logger.info("Stopped")


def main() -> None:
    parser = argparse.ArgumentParser(
        description="MuJoCo Rizon4 bridge to Flexiv Elements Studio via flexivsimplugin"
    )
    parser.add_argument(
        "robot_sn",
        nargs="?",
        default="Rizon4-Vqby2L",
        help="Simulated robot SN in Elements Studio, e.g. Rizon4-xxxxxx",
    )
    parser.add_argument(
        "--scene",
        type=Path,
        default=DEFAULT_SCENE,
        help="Path to Menagerie scene.xml",
    )
    parser.add_argument("--physics-hz", type=int, default=2000, help="Physics rate [Hz]")
    parser.add_argument(
        "--headless", action="store_true", help="Run without the MuJoCo viewer"
    )
    parser.add_argument(
        "--with-gripper",
        action="store_true",
        help="Attach Flexiv Grav (GN01) gripper at the flange",
    )
    args = parser.parse_args()

    bridge = RizonMujocoBridge(
        robot_sn=args.robot_sn,
        scene_path=args.scene,
        physics_hz=args.physics_hz,
        headless=args.headless,
        with_gripper=args.with_gripper,
    )
    bridge.run()


if __name__ == "__main__":
    main()
