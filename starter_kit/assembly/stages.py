from __future__ import annotations

import logging
import math

import numpy as np

from . import config as C
from . import recovery
from .geometry import mat_to_quat, rot_z, yaw_about_world_z
from .session import Session, StageError

log = logging.getLogger("assembly")

# Release weight check, in newtons of |fz_loaded - fz_unloaded|: below the first value the
# bolt is still hanging on the gripper. The other bounds are in config.py.
STILL_LOADED_DELTA_N = 0.5
CONTACT_CONFIRM_HITS = 3


def prepare(s: Session) -> dict:
    s.set_gripper(C.GRIPPER_MAX_WIDTH)
    s.move_l([C.TCP_GRASP[0], C.TCP_GRASP[1], C.PREGRASP_Z], C.R_GRASP, vel=0.15)
    return {"pregrasp_z": C.PREGRASP_Z}


def grasp(s: Session) -> dict:
    s.move_l(C.TCP_GRASP, C.R_GRASP, vel=0.03)
    snap = s.snap()
    error = snap.pos - C.TCP_GRASP
    log.info("grasp pose error [mm] = %s", [round(float(v) * 1e3, 2) for v in error])
    if np.linalg.norm(error) > 0.003:
        raise StageError("grasp pose error %.1f mm too large" % (np.linalg.norm(error) * 1e3))
    s.set_gripper(C.GRIPPER_GRIP_WIDTH)
    s.attach_bolt()
    s.wait_sim(0.5)
    return {"grasp_error_mm": [round(float(v) * 1e3, 3) for v in error]}


def carry(s: Session) -> dict:
    snap = s.snap()
    s.move_l([snap.pos[0], snap.pos[1], C.CARRY_Z], C.R_GRASP, vel=0.05)
    snap = s.snap()
    s.move_l(snap.pos, C.R_CARRY, vel=0.05)
    s.move_l([C.NUT_NOMINAL_XY[0], C.NUT_NOMINAL_XY[1], C.HOVER_Z], C.R_CARRY, vel=0.1)
    s.require_bolt()
    reading = _stable_fz(s)
    log.info("loaded fz at hover = %.4f N, std %.4f N, waited %.1f s", reading["mean"], reading["std"], reading["wait_s"])
    return {
        "hover_z": C.HOVER_Z,
        "fz_loaded": float("%.4f" % reading["mean"]),
        "fz_loaded_std": float("%.4f" % reading["std"]),
    }


def _probe(s: Session, start_xy: np.ndarray, direction: np.ndarray) -> np.ndarray:
    s.move_l([start_xy[0], start_xy[1], C.PROBE_CLEAR_Z], C.R_CARRY, vel=0.1)
    s.move_l([start_xy[0], start_xy[1], C.PROBE_Z], C.R_CARRY, vel=0.03)
    s.measure_baseline()
    hold = s.snap()
    start = hold.pos[:2].copy()
    contact = None
    hits = 0
    s.begin_cart(False, (0.1, 0.1, 0.1), C.PROBE_K_SCALE, label="probe")
    try:
        for snap, _ in s.cycles(C.PROBE_TIMEOUT_SIM):
            if np.linalg.norm(snap.pos[:2] - start) > C.PROBE_MAX_TRAVEL:
                raise StageError("probe found no contact within %.0f mm" % (C.PROBE_MAX_TRAVEL * 1e3))
            push = -float((snap.wrench[:2] - s.base[:2]) @ direction)
            hits = hits + 1 if push > C.PROBE_PUSH_N else 0
            if hits >= CONTACT_CONFIRM_HITS:
                contact = snap.pos.copy()
                break
            target = [
                snap.pos[0] + direction[0] * C.PROBE_CARROT,
                snap.pos[1] + direction[1] * C.PROBE_CARROT,
                hold.pos[2],
            ]
            s.send(target, hold.quat, max_lin=C.PROBE_VEL)
    finally:
        s.end_cart()
    s.move_l([contact[0], contact[1], C.PROBE_CLEAR_Z], C.R_CARRY, vel=0.03)
    return contact


def locate_nut(s: Session) -> dict:
    center = C.NUT_NOMINAL_XY.copy()
    half_widths = []
    for axis in (0, 1):
        contacts = {}
        for sign in (1, -1):
            start = center.copy()
            start[axis] += sign * C.PROBE_START_OFFSET
            direction = np.zeros(2)
            direction[axis] = -sign
            contact = _probe(s, start, direction)
            contacts[sign] = float(contact[axis])
            log.info("probe axis=%d side=%+d contact=%.4f", axis, sign, contacts[sign])
        center[axis] = 0.5 * (contacts[1] + contacts[-1])
        half = 0.5 * (contacts[1] - contacts[-1])
        half_widths.append(half)
        if not (C.PROBE_H_RANGE[0] <= half <= C.PROBE_H_RANGE[1]):
            raise StageError("probe half-width %.1f mm outside expected range" % (half * 1e3))
    offset = center - C.NUT_NOMINAL_XY
    log.info("nut center = %s (offset from nominal [mm] = %s)", center.round(5), (offset * 1e3).round(2))
    if np.linalg.norm(offset) > 0.004:
        raise StageError("nut center offset %.1f mm exceeds the 4 mm limit" % (np.linalg.norm(offset) * 1e3))
    return {
        "center": [float(v) for v in center],
        "offset_mm": [round(float(v) * 1e3, 3) for v in offset],
        "half_widths_mm": [round(v * 1e3, 3) for v in half_widths],
    }


def _descend_to_contact(s: Session, xy, quat) -> tuple[float, bool]:
    hits = 0
    for snap, elapsed in s.cycles(C.DESCENT_TIMEOUT_SIM):
        z = float(snap.pos[2])
        s.send([xy[0], xy[1], z], quat, s.press_wrench(C.SEARCH_PRESS_N), max_lin=0.05)
        if elapsed < C.DESCENT_WARMUP_SIM_S:
            continue
        if z < C.Z_CONTACT_EXPECTED - C.CONTACT_Z_TOLERANCE:
            log.info("bolt dropped through without contact at z=%.4f", z)
            return z, True
        fz = float(snap.wrench[2] - s.base[2])
        slowed = snap.vel[2] > -0.5 * C.DESCENT_VEL
        hits = hits + 1 if (fz > C.CONTACT_N and slowed) else 0
        if hits >= CONTACT_CONFIRM_HITS:
            if abs(z - C.Z_CONTACT_EXPECTED) > C.CONTACT_Z_TOLERANCE:
                raise StageError(
                    "contact at z=%.4f, expected %.4f" % (z, C.Z_CONTACT_EXPECTED)
                )
            log.info("nut top contact z=%.4f fz=%.2f", z, fz)
            return z, False
    raise StageError("descent ended without contact")


def _yaw_search(s: Session, center: np.ndarray, z_contact: float) -> tuple[float, np.ndarray]:
    direction = 1.0
    reversals = 0
    for snap, elapsed in s.cycles(C.SEARCH_TIMEOUT_SIM):
        psi = yaw_about_world_z(snap.rot, C.R_CARRY)
        if direction > 0 and psi >= C.SEARCH_YAW_LIMIT:
            direction, reversals = -1.0, reversals + 1
        elif direction < 0 and psi <= -C.SEARCH_YAW_LIMIT:
            direction, reversals = 1.0, reversals + 1
        if reversals >= C.SEARCH_MAX_REVERSALS:
            raise StageError("yaw search exhausted without finding the hole")
        phase = 2.0 * math.pi * psi / C.SEARCH_DITHER_YAW_PERIOD + reversals * 2.1
        xy = center + C.SEARCH_DITHER_RADIUS * np.array([math.cos(phase), math.sin(phase)])
        quat = mat_to_quat(rot_z(psi + direction * C.SEARCH_YAW_CARROT) @ C.R_CARRY)
        s.send(
            [xy[0], xy[1], snap.pos[2]],
            quat,
            s.press_wrench(C.SEARCH_PRESS_N),
            max_lin=0.01,
            max_ang=C.SEARCH_YAW_RATE,
        )
        if snap.pos[2] < z_contact - C.DROP_DETECT_M:
            log.info("hole found: yaw=%.2f deg z=%.4f", math.degrees(psi), snap.pos[2])
            return psi, xy
    raise StageError("yaw search ended")


def _seat(s: Session, z_contact: float, psi: float) -> dict:
    s.robot.SetCartesianImpedance(
        [float(k) * f for k, f in zip(s.robot.info().K_x_nom, C.SEAT_K_SCALE)]
    )
    monitor = recovery.StallMonitor()
    level = 0
    actions = []
    for snap, elapsed in s.cycles(C.JAM_TOTAL_TIMEOUT_S):
        z = float(snap.pos[2])
        depth = z_contact - z
        deep_enough = depth >= C.SEAT_DEPTH_M
        height_ok = abs(z - C.Z_SEATED_EXPECTED) <= C.SEAT_Z_TOLERANCE
        quiet_for = monitor.update(elapsed, z)

        if deep_enough and height_ok and quiet_for >= C.SEAT_STILL_SIM_S:
            fz = float(snap.wrench[2] - s.base[2])
            log.info("seated: depth=%.2f mm z=%.4f fz=%.2f N", depth * 1e3, z, fz)
            return {
                "depth_mm": round(depth * 1e3, 3),
                "z": round(z, 5),
                "fz": round(fz, 3),
                "wiggled": any(action.startswith("wiggle") for action in actions),
                "recovery_level": level,
                "recovery_actions": actions,
            }

        if deep_enough and not height_ok and quiet_for >= C.SEAT_STILL_SIM_S:
            raise StageError(
                "seated %.1f mm below the expected height (z=%.4f depth=%.2f mm)"
                % ((C.Z_SEATED_EXPECTED - z) * 1e3, z, depth * 1e3)
            )

        if quiet_for >= C.JAM_WINDOW_S:
            if level >= len(recovery.LEVEL_NAMES):
                raise StageError("jammed at depth %.2f mm after %s" % (depth * 1e3, actions))
            name = recovery.LEVEL_NAMES[level]
            log.warning("insertion stalled at depth %.2f mm z=%.4f, trying %s", depth * 1e3, z, name)
            sign = recovery.next_reenter_sign(s) if name == "reenter" else 1.0
            # The deepest z of the window, not this one sample: a noise peak must not
            # turn into a false "progress" as soon as the noise swings back.
            z_stall = min(z, monitor.z_deepest)
            step = recovery.make_level(level, snap, z_stall, z_contact, psi, sign)
            progressed = recovery.run_level(s, step, snap, z_stall)
            if progressed:
                actions.append(name + "+progress")
            else:
                actions.append(name)
            monitor.reset(elapsed)
            if not progressed:
                level += 1
            continue

        s.send(snap.pos, snap.quat, s.press_wrench(C.SEAT_PRESS_N), max_lin=0.02, max_ang=0.2)
    raise StageError("seat ended")


def insert(s: Session, center: np.ndarray) -> dict:
    s.require_bolt()
    quat = mat_to_quat(C.R_CARRY)
    s.move_l([center[0], center[1], C.HOVER_Z], C.R_CARRY, vel=0.1)
    s.measure_baseline()
    s.begin_cart(True, (0.1, 0.1, C.DESCENT_VEL), C.SEARCH_K_SCALE, label="insert")
    z_contact, direct = _descend_to_contact(s, center, quat)
    if direct:
        z_contact = C.Z_CONTACT_EXPECTED
        psi = 0.0
    else:
        psi, _ = _yaw_search(s, center, z_contact)
    result = _seat(s, z_contact, psi)
    result.update({"z_contact": round(z_contact, 5), "yaw_deg": round(math.degrees(psi), 3), "direct": direct})
    return result


def _stable_fz(s: Session) -> dict:
    """Read the world-z wrench only after its 1.5 s window has become quiet.

    A force-control -> primitive transition can leave a large moving wrench transient. Both
    loaded and unloaded readings use the same settle/hold/std rule so the weight step is not
    taken while the estimator is still oscillating.
    """
    samples = []
    for snap, elapsed in s.sim_loop(C.WEIGHT_MAX_WAIT_S):
        samples.append((elapsed, float(snap.wrench[2]), float(np.linalg.norm(snap.vel[:3]))))
        if elapsed < C.WEIGHT_SETTLE_MIN_S:
            continue
        window = [(fz, vel) for sample_time, fz, vel in samples if sample_time >= elapsed - C.RELEASE_HOLD_S]
        fz_window = [value for value, _ in window]
        std = float(np.std(fz_window))
        if std <= C.WEIGHT_STD_MAX_N:
            return {
                "mean": float(np.mean(fz_window)),
                "std": std,
                "wait_s": float(elapsed),
                "tcp_vel_std": float(np.std([vel for _, vel in window])),
            }
    tail = samples[-max(1, int(C.RELEASE_HOLD_S / C.LOOP_DT)):]
    mean = float(np.mean([value for _, value, _ in tail])) if tail else 0.0
    std = float(np.std([value for _, value, _ in tail])) if tail else 0.0
    wait_s = float(tail[-1][0]) if tail else C.WEIGHT_MAX_WAIT_S
    raise StageError(
        "wrench reading did not stabilize in %.1f s: mean=%.4f N, std=%.4f N, tcp_vel_std=%.4f m/s"
        % (wait_s, mean, std, float(np.std([vel for _, _, vel in tail])) if tail else 0.0)
    )


def _weight_check(s: Session, fz_loaded: float | None, fz_loaded_std: float | None = None) -> dict:
    """Decide from the wrench step whether the bolt stayed in the nut.

    The bolt is not part of the tool model, so while it hangs on the gripper it changes the
    world-z wrench by about BOLT_WEIGHT_N. Both readings are taken after the wrench is quiet;
    the 2026-11-29 diagnostics show a near-constant +1.74 N unloaded bias, independent of
    pose, yaw, and gripper width.

    The bounds are one-sided. The bolt can only add weight, so the lower bound stays tight.
    Same-state diagnostics give steps of 1.6678 to 1.7495 N, so both bounds stay tied to the
    bolt weight and there is no need to allow an unsettled reading offset.
    """
    skipped = {"fz_loaded": None, "fz_unloaded": None, "delta_n": None, "weight_ok": None}
    if not C.VERIFY_WEIGHT_ENABLED:
        log.warning("release weight check skipped: VERIFY_WEIGHT_ENABLED is off")
        return skipped
    if fz_loaded is None:
        log.warning("release weight check skipped: no loaded wrench was passed in")
        return skipped
    reading = _stable_fz(s)
    fz_unloaded = reading["mean"]
    delta = float(fz_loaded) - fz_unloaded
    weight = abs(delta)
    numbers = (
        "fz_loaded=%.4f N (std %s), fz_unloaded=%.4f N (std %.4f), delta=%+.4f N, "
        "wait=%.1f s, tcp_vel_std=%.4f m/s"
        % (
            float(fz_loaded),
            "n/a" if fz_loaded_std is None else "%.4f" % float(fz_loaded_std),
            reading["mean"], reading["std"], delta, reading["wait_s"], reading["tcp_vel_std"],
        )
    )
    log.info("release weight check: %s", numbers)
    if weight < STILL_LOADED_DELTA_N:
        raise StageError("bolt still on the gripper after release (%s)" % numbers)
    if weight > C.RELEASE_STEP_MAX_N:
        raise StageError(
            "wrench step cannot come from the bolt alone (%s, above %.1f N)" % (numbers, C.RELEASE_STEP_MAX_N)
        )
    low = C.BOLT_WEIGHT_N - C.BOLT_WEIGHT_TOL_N
    if weight < low:
        raise StageError("release not confirmed: wrench step below %.2f N (%s)" % (low, numbers))
    return {
        "fz_loaded": float("%.4f" % fz_loaded),
        "fz_unloaded": float("%.4f" % fz_unloaded),
        "delta_n": float("%.4f" % delta),
        "weight_ok": True,
        "fz_unloaded_std": float("%.4f" % reading["std"]),
    }


def release(s: Session, fz_loaded: float | None = None, fz_loaded_std: float | None = None) -> dict:
    """Let go of the seated bolt and leave.

    The order is fixed: the weld has to be gone before the gripper opens, or the fingers
    drag the bolt out of the nut, and nothing in the simulator would complain about it.
    """
    s.end_cart()
    s.detach_bolt()
    s.wait_sim(0.5)
    if C.BOLT_BODY in s.sim.attached_bodies():
        raise StageError("bolt weld still active after detach")
    s.set_gripper(C.GRIPPER_MAX_WIDTH)
    snap = s.snap()
    if C.RELEASE_LATERAL_RETREAT:
        s.move_l([snap.pos[0], snap.pos[1] + C.RETREAT_DISTANCE, snap.pos[2]], C.R_CARRY, vel=0.05)
        snap = s.snap()
        exit_path = "lateral"
    else:
        exit_path = "straight_up"
    s.move_l([snap.pos[0], snap.pos[1], snap.pos[2] + C.RELEASE_EXIT_M], C.R_CARRY, vel=0.05)
    return {"exit_path": exit_path, **_weight_check(s, fz_loaded, fz_loaded_std)}


def rehover(s: Session) -> dict:
    s.move_l([C.NUT_NOMINAL_XY[0], C.NUT_NOMINAL_XY[1], C.HOVER_Z], C.R_CARRY, vel=0.1)
    return {"hover_z": C.HOVER_Z}
