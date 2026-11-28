#!/usr/bin/env python3
import argparse
import math
import time

import flexivrdk

TOOL_NAME = "grav_tcp"
TCP_Z = 0.196


def fmt(values, digits=4):
    return [round(float(v), digits) for v in values]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("robot_sn")
    args = parser.parse_args()

    robot = flexivrdk.Robot(args.robot_sn)
    if robot.fault():
        print("fault present, clearing")
        assert robot.ClearFault(), "ClearFault failed"
    robot.Enable()
    while not robot.operational():
        time.sleep(0.5)
    print("operational:", robot.operational(), "mode:", robot.mode())

    info = robot.info()
    print("model:", info.model_name, "DoF:", info.DoF, "has_FT_sensor:", info.has_FT_sensor)

    robot.SwitchMode(flexivrdk.Mode.IDLE)
    tool = flexivrdk.Tool(robot)
    print("tools:", tool.list(), "| current:", tool.name())

    if not tool.exist(TOOL_NAME):
        params = flexivrdk.ToolParams()
        params.mass = 1.3
        params.CoM = [0.0, 0.0, 0.057]
        params.inertia = [3e-3, 3e-3, 1e-3, 0.0, 0.0, 0.0]
        params.tcp_location = [0.0, 0.0, TCP_Z, 1.0, 0.0, 0.0, 0.0]
        tool.Add(TOOL_NAME, params)
        print("added tool", TOOL_NAME)
    tool.Switch(TOOL_NAME)
    print("current tool:", tool.name())

    states = robot.states()
    tcp = list(states.tcp_pose)
    flange = list(states.flange_pose)
    gap = math.dist(tcp[:3], flange[:3])
    print("q (deg):", fmt([math.degrees(v) for v in states.q], 2))
    print("tcp_pose:", fmt(tcp))
    print("flange_pose:", fmt(flange))
    print("tcp-flange distance: %.4f (expect %.3f)" % (gap, TCP_Z))
    print("ext_wrench_in_world:", fmt(states.ext_wrench_in_world, 3))
    print("ext_wrench_in_tcp:", fmt(states.ext_wrench_in_tcp, 3))
    print("ft_sensor_raw:", fmt(states.ft_sensor_raw, 3))

    samples = []
    for _ in range(200):
        samples.append(list(robot.states().ext_wrench_in_world))
        time.sleep(0.005)
    mean = [sum(col) / len(samples) for col in zip(*samples)]
    spread = [max(col) - min(col) for col in zip(*samples)]
    print("static wrench mean:", fmt(mean, 3))
    print("static wrench peak-to-peak:", fmt(spread, 3))


if __name__ == "__main__":
    main()
