# 技术报告

## Part 1 环境搭建与连通性验证

### 1.1 环境

| 项 | 值 |
| --- | --- |
| 系统 | WSL2 Ubuntu 22.04, Python 3.10.12 |
| 虚拟环境 | `.venv` |
| MuJoCo | 3.17.0 |
| flexivrdk | 1.9.3 |
| flexivsimplugin | 1.3.0 |
| Elements Studio | v3.11.2, 物理引擎切换为 External |
| 机器人 | Rizon 4 + GN01 夹爪, 仿真序列号 `Rizon4-1fNpx0` |

启动顺序与踩坑记录见 `SETUP_NOTES.md`。

### 1.2 连通性验证 (`check_env.py --move`)

```
INFO [1/4] bridge IPC reachable; attached bodies = []
[info] [flexiv::rdk::Robot] Connected to the robot
[info] [flexiv::rdk::Robot] Validated license: RDK-Professional
INFO [2/4] RDK connected + robot enabled
INFO [3/4] joint q  = [-0.0, -0.709, -0.0, 1.577, 0.002, 0.695, -0.0]
INFO       tcp_pose = [0.684, -0.113, 0.316, -0.01, 0.001, 1.0, 0.001]
INFO       states live (q changed over 0.5 s): False
[info] Control mode switched to [NRT_PRIMITIVE_EXECUTION]
INFO [4/4] MoveL reached; TCP dz = 0.050 m
INFO PASSED
```

- 四步全部通过: 桥接 IPC 可达、RDK 连接并使能、状态可读、MoveL 到位 (TCP 抬升 0.050 m)。
- `states live: False` 是因为检查窗口 (0.5 s) 内机械臂静止、`q` 没有变化, 不是状态没有刷新。MoveL 之后 TCP 位移 0.050 m 已证明状态在更新。
- 笔记里记录了 `flexivrdk.__version__` 显示 1.9.2, 是包内写死的版本号, 以 pip 版本 1.9.3 为准。

### 1.3 螺母位姿随机化验证

桥接每次启动会重新生成 `models/generated/scene_torque_gn01.xml`, `hex_nut` 的 `pos`/`euler` 由 `--seed` 决定。位置相对标称点 (0.45, -0.30, 0.045) m。

| seed | dx (mm) | dy (mm) | 半径 (mm) | Rz (deg) | Rz mod 60 (deg) |
| --- | --- | --- | --- | --- | --- |
| 1 | 0.421 | -0.600 | 0.733 | -85.04 | 34.96 |
| 2 | 1.851 | -0.630 | 1.955 | 20.36 | 20.36 |
| 3 | -0.938 | -0.268 | 0.976 | 133.18 | 13.18 |

- 以上三组由实际启动桥接后读取生成的场景文件得到, 与离线用 `build_scene` 预测的值一致。
- 位置偏移半径均不超过 2 mm, Rz 各不相同, 同一 seed 结果可复现。
- 对 60° 取模后各不相同, 所以插入前必须按实际孔向对齐。
- seed 只改写 `<body name="hex_nut">` 的位姿 (`build_scene.randomize_nut_pose`)。螺母是 `workpiece` 底座块的子 body, 机械臂、夹爪、螺柱、桌子和底座块都不受 seed 影响。

### 1.4 对环境的理解

#### 整体思路

这套环境把机器人拆成"大脑"和"身体"两个独立程序:

- **Elements Studio 是大脑**: 接收任务指令, 规划轨迹, 运行控制器, 每个控制周期算出各关节该施加的力矩。
- **MuJoCo 是身体**: 模拟机械臂在物理世界里的运动, 只负责把收到的力矩加到关节上并推进物理, 不懂 MoveL、不做规划。
- **Sim Plugin 是两者之间的通道**: MuJoCo 把关节状态送给 Studio, Studio 把关节力矩送回 MuJoCo。

任务程序通过 RDK 对 Studio 下指令, 不直接接触 MuJoCo。对 Studio 和任务程序来说, 它们以为自己在控制一台真机, 这就是题目里说的"RDK 会把仿真机器人当作真实机器人控制"。

#### 模块职责

| 模块 | 职责 |
| --- | --- |
| 任务进程 (待实现) | 通过 RDK 下发运动指令、读取状态与力、用 DOUT 控制夹爪, 通过 IPC 固定/释放螺柱 |
| Flexiv RDK (`flexivrdk.Robot`) | 任务进程与 Studio 之间的客户端接口 |
| Elements Studio | 控制器: 运动规划、各控制模式、安全检查, 把指令换算成目标关节力矩 |
| `FlexivSimulation` (External) | Studio 内仅负责通信的外壳, 不跑物理 |
| flexivsimplugin (`UserNode`) | 桥接与 Studio 之间的通道: 发送 `SimRobotStates`, 接收 `robot_commands()` |
| MuJoCo 桥接 (`rizon_mujoco_bridge.py` / `armgripper_mujoco_bridge.py`) | 物理世界: 2000 Hz 步进 MuJoCo, 与 Studio 交换状态和力矩, 解码夹爪 DOUT, 执行 weld |
| `bridge_ipc.py` + `sim_comm.py` | 桥接进程与任务进程之间的 Unix socket IPC (JSON), 命令为 `attach` / `detach` / `status` |
| `build_scene.py` | 拼装场景、把 Rizon 4 的执行器改为力矩电机、按 seed 随机化螺母位姿 |

#### 数据流向

```
任务进程 ──RDK 指令 (MoveL / 力控 / SetDigitalOutputs)──▶ Elements Studio
任务进程 ◀──RDK 状态 (TCP 位姿 / 法兰六维力 / 关节角)──── Elements Studio

Elements Studio ──关节力矩 target_drives──▶ 插件 UserNode ──▶ MuJoCo 桥接
Elements Studio ◀──关节角 q / 角速度 dq───── 插件 UserNode ◀── MuJoCo 桥接

任务进程 ──IPC: attach / detach / status──▶ MuJoCo 桥接 (weld 约束)
```

- **指令方向**: 任务进程下发的是高层指令 (如 MoveL)。Studio 在内部把它变成每个关节的力矩, 传给插件的是力矩, 不是原始指令。
- **反馈方向**: 数据是双向的。Studio 的控制器是闭环的, 必须拿到 MuJoCo 上报的 `q`、`dq` 才能算出下一刻的力矩。
- **任务进程也读状态**: 通过 RDK 从 Studio 读回 TCP 位姿和法兰六维力。螺柱与螺母的接触力经法兰传到这个六维力, Part 2 的力控搜索和入孔判定都用它。
- **桥接每个物理步的流程**: 读 `q`, `dq` → `SendRobotStates` → `WaitForRobotCommands` → 把 `target_drives` 裁剪到电机力矩范围后写入 `data.ctrl` → `mj_step`。控制律在 Studio 里, MuJoCo 只是被控对象。
- **夹爪**: 开合走 RDK 数字输出, 由桥接解码成目标开度。`GravMujocoBridge` 覆盖了基类的解码, 按 DOUT 上升沿触发 (DOUT[0] 张开 100 mm, DOUT[1] 闭合 0 mm, DOUT[2] 有效时 DOUT[3:11] 为 8 位开度), 再次闭合前要先把该位拉低。
- **weld 与 IPC**: 手指闭合不会真正夹住螺柱, 抓取靠 MuJoCo 的 weld 等式约束: 记录螺柱与夹爪的相对位姿后激活约束。weld 只能在 MuJoCo 所在的桥接进程里操作, 任务进程是另一个进程, 所以通过 IPC 请求桥接执行。顺序为闭合 → 等手指到位 → `attach`; 结束时先 `detach` 再张开。

#### Sim Plugin 如何把 MuJoCo 与 Elements Studio 连起来

1. 在 Studio 中把物理引擎设为 External, 含义是 Studio 不自己仿真, 等待外部程序接入。
2. 桥接用与仿真机器人相同的序列号创建 `flexivsimplugin.UserNode(robot_sn)`。序列号相当于门牌号, 必须是完整的 `Rizon4-xxxxxx` 并与 Studio 里的仿真机器人一致。
3. 握手成功后 (`user_node.connected()` 为真), 桥接每步用 `SendRobotStates` 上报 `q`, `dq`, 用 `WaitForRobotCommands` 取回 `target_drives`。
4. 若握手失败, 在 Studio 里把 Connect 关闭再打开。RDK 连不上则多半是没有启用远程 RDK 接口 (Studio 日志里有 `did not enable external interface`)。

#### 桥接对异常的内置处理

- 未连接 Studio 或断开: 用 Menagerie 增益的关节 PD 加重力补偿 (`qfrc_bias`) 保持当前位姿。
- `WaitForRobotCommands` 超时 (100 ms): 记录警告, 以当前 `q` 为目标保持位姿。
- 在 MuJoCo 窗口里按 Reset (仿真时间回退): 恢复 home 位姿并保持 0.25 s。
- 力矩被裁剪到电机额定范围 (关节 1–2: 123 Nm, 3–4: 64 Nm, 5–7: 39 Nm)。

这些行为在 Part 2 的异常处理设计中需要考虑, 例如 Studio 断连时桥接会保持位姿而不是失控。
