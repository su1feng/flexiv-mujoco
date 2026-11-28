#!/usr/bin/env python3
import argparse
import time

import flexivrdk

TOOL_NAME = "grav_tcp"
FREE_XY = (0.45, 0.0)
HOVER_Z = 0.04
PRESS_N = 3.0
CONTACT_N = 1.0
WARMUP_S = 2.0
ABORT_N = 15.0
DESCENT_VEL = 0.01
SETTLE_S = 3.0
BASELINE_S = 2.0
CONTACT_TIMEOUT_S = 90.0
HOLD_AFTER_CONTACT_S = 1.5
RETREAT_M = 0.05
TOOL_DOWN_EULER_DEG = [0.0, 180.0, 0.0]
LOOP_DT = 0.02


def fmt(values, digits=4):
    return [round(float(v), digits) for v in values]


def mean_wrench(robot, duration_s):
    samples = []
    end = time.time() + duration_s
    while time.time() < end:
        samples.append(list(robot.states().ext_wrench_in_world))
        time.sleep(0.005)
    mean = [sum(col) / len(samples) for col in zip(*samples)]
    spread = [max(col) - min(col) for col in zip(*samples)]
    return mean, spread


def move_l(robot, xyz, euler_deg, vel=0.1, timeout_s=30.0):
    target = flexivrdk.Coord(list(xyz), list(euler_deg), ["WORLD", "WORLD_ORIGIN"])
    robot.ExecutePrimitive(
        "MoveL",
        {
            "target": target,
            "vel": vel,
            "zoneRadius": "Z0",
            "targetTolerLevel": 3,
            "acc": 1.5,
            "angVel": 150.0,
            "jerk": 50,
            "enableFixRefJntPos": False,
            "refJntPos": flexivrdk.JPos([0, -40, 0, 90, 0, 40, 0]),
            "configOptObj": [0, 0, 0.5],
            "enableSixAxisJntCtrl": False,
            "enableNullspaceTraj": False,
        },
    )
    end = time.time() + timeout_s
    while time.time() < end:
        time.sleep(0.1)
        if robot.primitive_states().get("reachedTarget"):
            return True
    return False


def send_hold(robot, wrench, seconds):
    end = time.time() + seconds
    while time.time() < end:
        pose = list(robot.states().tcp_pose)
        robot.SendCartesianMotionForce(pose, wrench)
        time.sleep(LOOP_DT)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("robot_sn")
    args = parser.parse_args()

    robot = flexivrdk.Robot(args.robot_sn)
    if robot.fault():
        assert robot.ClearFault(), "ClearFault failed"
    robot.Enable()
    while not robot.operational():
        time.sleep(0.5)

    robot.SwitchMode(flexivrdk.Mode.IDLE)
    tool = flexivrdk.Tool(robot)
    assert tool.exist(TOOL_NAME), "run probe.py first to create the tool"
    tool.Switch(TOOL_NAME)
    print("tool:", tool.name())

    robot.SwitchMode(flexivrdk.Mode.NRT_PRIMITIVE_EXECUTION)
    reached = move_l(robot, [FREE_XY[0], FREE_XY[1], HOVER_Z], TOOL_DOWN_EULER_DEG)
    print("MoveL to hover reached:", reached)
    assert reached, "MoveL timed out"

    time.sleep(SETTLE_S)
    base_mean, base_spread = mean_wrench(robot, BASELINE_S)
    base_fz = base_mean[2]
    print("hover wrench mean:", fmt(base_mean, 3))
    print("hover wrench peak-to-peak:", fmt(base_spread, 3))

    hover_pose = list(robot.states().tcp_pose)
    print("hover tcp_pose:", fmt(hover_pose))

    robot.SwitchMode(flexivrdk.Mode.NRT_CARTESIAN_MOTION_FORCE)
    robot.SetForceControlFrame(flexivrdk.CoordType.WORLD)
    robot.SetForceControlAxis(
        [False, False, True, False, False, False], [0.1, 0.1, DESCENT_VEL]
    )

    wrench_cmd = [0.0, 0.0, base_fz + PRESS_N, 0.0, 0.0, 0.0]
    start = time.time()
    last_log = 0.0
    hits = 0
    contact_z = None
    contact_fz = None
    hold_until = None
    try:
        while time.time() - start < CONTACT_TIMEOUT_S:
            states = robot.states()
            z = states.tcp_pose[2]
            vz = states.tcp_vel[2]
            fz = states.ext_wrench_in_world[2] - base_fz
            pose = list(hover_pose)
            pose[2] = z
            robot.SendCartesianMotionForce(pose, wrench_cmd)

            now = time.time() - start
            if now - last_log >= 0.25:
                print("t=%5.2f z=%.4f vz=%+.4f fz=%+.2f" % (now, z, vz, fz))
                last_log = now
            if abs(fz) > ABORT_N:
                print("ABORT: |fz| exceeded", ABORT_N)
                break
            if contact_z is None:
                hits = hits + 1 if (now > WARMUP_S and fz > CONTACT_N and vz > -0.5 * DESCENT_VEL) else 0
                if hits >= 3:
                    contact_z = z
                    hold_until = time.time() + HOLD_AFTER_CONTACT_S
                    print("CONTACT onset z=%.4f fz=%+.2f vz=%+.4f" % (z, fz, vz))
            elif time.time() > hold_until:
                contact_fz = fz
                break
            time.sleep(LOOP_DT)

        print("contact z:", contact_z, "settled fz:", contact_fz)

        send_hold(robot, [0.0, 0.0, base_fz, 0.0, 0.0, 0.0], 0.5)
        robot.SetForceControlAxis([False] * 6, [0.1, 0.1, 0.1])
        retreat = list(robot.states().tcp_pose)
        send_hold(robot, [0.0] * 6, 0.3)
        retreat[2] += RETREAT_M
        end = time.time() + 4.0
        while time.time() < end:
            robot.SendCartesianMotionForce(retreat, [0.0] * 6, [0.0] * 6, 0.05, 0.5)
            time.sleep(LOOP_DT)
    finally:
        try:
            robot.SwitchMode(flexivrdk.Mode.IDLE)
        except Exception as exc:
            print("SwitchMode(IDLE) failed:", exc)
    print("done")


if __name__ == "__main__":
    main()
