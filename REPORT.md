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

---

## Part 2 装配任务实现

### 2.1 总体方案

任务拆成 6 个阶段，按顺序执行，每个阶段是 `assembly/stages.py` 里的一个函数，共享一个 `Session` 对象（RDK 连接、状态读取、夹爪、weld、限位和安全检查都在里面）。

| 阶段 | 动作 | RDK 控制模式 | 阶段内的判据 |
| --- | --- | --- | --- |
| prepare | 张开夹爪，MoveL 到螺柱上方预抓取位（起点见 2.3 初始位） | `NRT_PRIMITIVE_EXECUTION` | MoveL `reachedTarget` |
| grasp | 下探到抓取点，闭合夹爪，weld 固定螺柱 | `NRT_PRIMITIVE_EXECUTION` | 抓取位姿误差 < 3 mm，weld 生效 |
| carry | 垂直抬升，原地绕世界 x 轴转 -90° 使螺柱竖直，移到螺母上方悬停，静置至少 3 s 后取 1.5 s 窗记录带件时的 z 向力 | `NRT_PRIMITIVE_EXECUTION` | 螺柱仍被夹住 |
| locate | 四次侧向接触探测，求螺母孔中心 | `NRT_CARTESIAN_MOTION_FORCE`（探测）+ MoveL（退出和换位） | 接触力阈值，半宽和偏移合理性 |
| insert | 下降到螺母顶面、压住转 yaw 找孔、下压认帽；认帽前失速时按三级阶梯恢复 | `NRT_CARTESIAN_MOTION_FORCE` | 顶面接触高度，下沉判定入孔，深度加高度加静止判定认帽，滑窗失速判定卡滞 |
| release | detach，确认 weld 已解除，张开夹爪，直上 80 mm，称重确认螺柱已脱手，随后切 `IDLE` 退出 | `NRT_PRIMITIVE_EXECUTION` | weld 已解除；释放前后 z 向力差落在螺柱重量的窗口内 |

代码结构（`starter_kit/` 下）：

| 文件 | 职责 |
| --- | --- |
| `run_assembly.py` | 入口：参数解析，阶段编排，locate 加 insert 的重试，中止时的抬升和退出；把 carry 记录的带件 z 向力交给 release |
| `assembly/stages.py` | 各阶段的算法，含释放后的称重判定 |
| `assembly/recovery.py` | 卡滞恢复：滑窗失速检测 `StallMonitor` 和三级恢复动作 |
| `assembly/session.py` | RDK 封装：模式切换、MoveL、力控收发、状态读取、夹爪、weld、限位、断连、接触力限幅、力包络记录、故障恢复 |
| `assembly/faults.py` | 故障分类：机器人状态到处置动作的路由表 |
| `assembly/config.py` | 几何和控制参数（常量）；只被一个模块用到的少量时间和容差常量在各自文件顶部具名 |
| `assembly/geometry.py` | 旋转矩阵、四元数、欧拉角、yaw 提取 |
| `scripts/diag_release_weight.py` | 只读诊断脚本：在带件/不带件、不同 yaw 和夹爪状态下采样 z 向力，并记录实时节拍，不参与装配流程 |
| `scripts/reset_bolt.py` | 通过桥接 IPC 把螺柱放回桌面初始位并确认到位，不需要重启桥接；连续运行之间使用 |
| `scripts/calibrate_wrench_envelope.py` | 离线：读 `logs/envelope_*.json`，逐轴按 `max(p99, f_max)` × `ENVELOPE_MARGIN` 给出限幅建议并对照 `MAX_CONTACT_WRENCH`，低于 × `ENVELOPE_MIN_MARGIN_OK` 报 `TOO TIGHT`、退出码 1 |
| `scripts/fault_injection.py` | 故障注入，需要仿真器：`limits`（越界目标）、`bolt-loss`（抓取后外部 detach）、`disconnect-movel` / `disconnect-cart`（`SIGSTOP` 冻结桥接进程再 `SIGCONT`）、`fault`（力控下压 200 N 触发关节力矩越限）、`release-weight`；结果打印到终端，2.6.1 表引用的 `logs/fault_injection_*.log` 是终端输出的副本 |
| `scripts/test_wiggle.py` | 需要仿真器：跑到找孔后把螺柱抬回顶面上方、按 `--yaw-offset` 强制偏转再压下，验证卡滞阶梯能否恢复，结果写 `logs/test_wiggle_<时间>.json`（表 2.6.2 的数据来源） |
| `scripts/acceptance_check.py` | 开发过程用的机械化验收：核对离线测试、日志里的称重与限幅校准、报告占位符和 git 状态（A = Part 2，B = Part 4，C = Part 3），不参与装配 |
| 其余 `scripts/test_*.py`（5 个） | 离线测试，用假会话或假机器人，不需要仿真器（见 2.7） |

运行：

```bash
python3 hex_example/run_bridge.py Rizon4-1fNpx0 --seed 1      # 终端 A
python3 run_assembly.py Rizon4-1fNpx0                         # 终端 B，--until <阶段> 可只跑到某阶段
```

运行产物都在 `starter_kit/logs/`，报告里引用的文件名都在这个目录下：

- `assembly_<时间>.log`：`run_assembly.py` 的日志，每个阶段结束有一行 `stage <名> done: {…}`，成功结束时有 `RESULT: {…}` 汇总全部阶段结果，中止时记录 `assembly aborted` 和异常栈；2.7 表的 locate 偏移、入孔 yaw、深度、Δ 都从这里读。
- `envelope_<时间>.json`：`Session.shutdown` 写出，按力控阶段（probe、insert）记录六维力的最大值和 99 分位，是 `calibrate_wrench_envelope.py` 的输入。
- `test_wiggle_<时间>.json`、`diag_release_weight_<时间>.json`：分别是 `test_wiggle.py` 和 `diag_release_weight.py` 的结果。
- `fault_injection_*.log`：`fault_injection.py` 终端输出的副本。

### 2.2 控制模式的选择依据

`flexivrdk.Mode` 的 6 个工作模式里（primitive 执行、plan 执行、super primitive、关节位置、关节阻抗、笛卡尔运动力控），本任务只用两种：

| 模式 | 用在哪 | 选择依据 |
| --- | --- | --- |
| `NRT_PRIMITIVE_EXECUTION`（`MoveL`） | prepare、grasp 下探、carry、locate 的换位和退出、release | 自由空间的大动作，不接触环境。规划、插补、奇异和关节限位处理都在机器人侧完成，位姿精度高（抓取误差约 0.3 mm）。用 `primitive_states()["reachedTarget"]` 判断到位 |
| `NRT_CARTESIAN_MOTION_FORCE` | locate 探测、insert 全程 | 接触阶段需要"某些轴力控、其余轴柔顺运动控"。insert 里 z 轴设为力控（压 3 到 6 N），x、y 和姿态保持柔顺，yaw 做运动控；卡滞恢复里的退让和抬升要按位置走，这几秒把 z 轴临时切回运动控，做完恢复原设置；locate 里全部轴运动控，但降低 x、y 刚度，让接触力可控。每次进入该模式都下发控制器层的接触力限幅（见 2.6） |

没有使用关节模式：关节位置和关节阻抗模式要自己用雅可比表达"沿 z 压 6 N、x y 柔顺"，笛卡尔运动力控模式已经直接提供，且每个轴可单独设阻抗。`NRT_PLAN_EXECUTION` 依赖 Elements 里预先编好的 plan，不适合需要根据传感器反馈改变路径的任务。

主要参数：

- **MoveL**：`acc=1.5`，`angVel=150`，`jerk=50`，`zoneRadius=Z0`，`targetTolerLevel=3`，速度按阶段给（预抓取 0.15 m/s，抓取下探 0.03，carry 0.05 到 0.1）。`configOptObj=[0, 0, 0.5]`（按 `SetNullSpaceObjectives` 的参数顺序理解，只开参考关节位姿跟踪），构型优化留到 Part 3 调整。
- **运动力控的阻抗**：以 `K_x_nom=[10000, 10000, 10000, 1500, 1500, 1500]` 为基准，按阶段缩放：探测 `(0.4, 0.4, 1, 1, 1, 1)`，找孔 `(0.5, 0.5, 1, 1, 1, 1)`，认帽 `(0.3, 0.3, 1, 0.3, 0.3, 0.2)`。越接近入孔，横向和姿态越柔，让螺柱靠孔壁自对中。
- **控制回路**：Python 侧约 50 Hz（`LOOP_DT=0.02`）发 `SendCartesianMotionForce`，机器人内部运动生成器负责平滑，控制器本身 1 kHz。
- **工具**：`grav_tcp`，`TCP_Z=0.196 m`，质量 1.3 kg，用于重力补偿和 TCP 定义。

### 2.3 位置与路径的选择依据

场景事实（读 `scene_torque_gn01.xml` 和 STL 得到）：螺柱平放在桌面，以平面着地，轴线中心高度按 z=0.009 m 取（任务说明里初始位姿是 0.0104 m，平面着地的理论高度是对边半宽 9 mm，抓取点按 0.009 m 取，实测抓取成功、误差 0.31 mm）；螺母厚 10 mm，顶面 z=0.05 m，底座块顶面 z=0.04 m；螺柱外接圆半径 10.39 mm（对边 18 mm），孔内壁对边 19 mm。

| 位置 | 取值 | 依据 |
| --- | --- | --- |
| 初始位 | 桥接启动或 MuJoCo 窗口 Reset 后为 home 关节位姿 `HOME_Q` ≈ (0, −35°, 0, 90.7°, 0, 37.7°, 0)（`rizon_mujoco_bridge.py`，注入为 MuJoCo keyframe），正解得到 TCP 约 (0.687, −0.113, 0.18)，工具朝下、TCP x 约指向世界 −x；不重启桥接连续运行时，起点是上一次 release 的终点：TCP 约 (0.45, −0.30, 0.18)，`R_CARRY` 姿态（工具水平），夹爪已张开 | 没有单独的"回 home"阶段，两种起点都由 prepare 的同一次 MoveL 处理：先张开夹爪，再直线走到预抓取位并把姿态转到 `R_GRASP`。从 home 出发是绕世界 z 转 90°、平移约 0.49 m，路径在 y ≥ −0.11 一侧，不经过 (0.45, −0.30) 的螺母；从上次终点出发平移约 0.59 m，方向主要是 +y，离开站在螺母里的螺柱（顶端 z≈0.12，比 TCP 低 60 mm），途中工具从水平转到朝下 |
| 抓取点 | TCP 在螺柱中心沿 -y 偏 20 mm，即 (0.40, 0.28, 0.009)，下探速度 0.03 m/s | 偏置抓取使 TCP 到螺柱端面为 60 mm（半长 40 mm 加偏置 20 mm）。插入到底时 TCP 高度约 0.0995 m，TCP（手指位置）仍在螺母顶面上方约 50 mm，手指不会碰螺母。z=0.009 取螺柱轴线高度，抓取误差实测 (-0.06, -0.21, -0.22) mm |
| 抓取姿态 `R_GRASP` | TCP z = 世界 −z（工具朝下，自上而下接近）；TCP y = 世界 −x（手指闭合方向沿世界 x）；TCP x = 世界 −y | 接近方向取竖直：螺柱平放，轴线离桌面只有 9 mm，从侧面接近时手指会先碰桌面；从上方下探行程也最短（0.12 → 0.009）。手指方向：Grav GN01 两指沿夹爪基座的 y 向开合，基座相对法兰绕 z 转 180°，所以手指沿 TCP y 开合；螺柱轴线沿世界 y，手指必须横跨轴线夹持，故 TCP y 对齐世界 x。绕世界 z 还剩 180° 的选择（TCP x 朝 −y 或 +y），夹持效果相同；取 TCP x = −y 后，`R_CARRY = rot_x(−90°) @ R_GRASP` 正好是绕世界 x 的 90° 旋转：尖端（抓取时朝世界 +y）转到竖直向下，手指闭合方向（世界 x）不变，转完后 TCP z = 世界 −y，夹爪从 +y 侧水平夹住竖直螺柱，法兰在 TCP 的 +y 方向 0.196 m 处 |
| 预抓取高度 | TCP z=0.12 | 螺柱平放，高度约 18 mm，留约 0.1 m 间隙，下探不会扫到螺柱 |
| 抬升高度 | z=0.16，并在抓取点正上方原地转 -90° | 转动时螺柱以 TCP 为圆心扫圆弧，半径最大 60 mm，转完尖端离桌面约 100 mm。转动发生在 (0.40, 0.28) 附近，离螺母很远，只需考虑桌面间隙 |
| 悬停位 | TCP z=0.145，xy 在螺母名义位置 | 螺柱尖端高于螺母顶面 35 mm，既避开碰撞，又让后续探测和下降行程短 |
| 探测起点 | 距名义孔中心 32 mm，尖端比螺母顶面低 5 mm（TCP z=0.105） | 螺柱与螺母碰撞壁的接触范围是 19.6 到 22.6 mm（见 2.4.1），起点留 9 mm 以上余量，覆盖 ±2 mm 随机偏移。尖端低于顶面 5 mm，位于螺母壁高度内，又比底座块顶面高 5 mm，不会蹭到底座块 |
| 探测间换位 | 先抬到 TCP z=0.125（尖端高于螺母顶面 15 mm），再移到下一个起点 | 保证从一侧换到另一侧时尖端不扫过螺母 |
| 释放与退出 | detach，确认 weld 已解除，张开夹爪到 100 mm，直上 80 mm | 顺序固定：weld 没解除就开爪，手指会把螺柱从孔里带出来，仿真里还不会报错，所以开爪前先校验。开度 100 mm 时单侧指尖距轴线约 50 mm，对螺柱的横向净空约 41 mm（按对边 18 mm 计，见 `config.py` 注释），最低点在 TCP 上方约 13 mm（离线读 MuJoCo 模型得到），直上不接触。默认直上；侧退分支保留但默认关闭（`RELEASE_LATERAL_RETREAT`）。退出终态由 `run_assembly.main` 的 `finally` 调用 `Session.shutdown`：切 `IDLE`、写出包络文件，进程退出，机器人停在释放点上方 80 mm，不回 home。 |

约 90° 姿态变化发生在 carry 阶段（`R_CARRY = rot_x(-90°) @ R_GRASP`）。变化前后的构型评分对比属于 Part 3。

### 2.4 基于力反馈的孔位与角度搜索

不按名义坐标开环插入。孔位和角度分三步由接触反馈得到。

#### 2.4.1 场景的碰撞几何和视觉几何不一致

读场景文件发现：`nut_visual`（外接 24 mm 对边的六角体）设成了 `contype=0 conaffinity=0`，没有碰撞；真正参与碰撞的只有孔周围 6 块薄板，厚 1.1 mm，对边半宽从 9.5 mm 到 10.6 mm。这是 Starter Kit 的有意设计，`models/README.md` 写明：`nut_visual` 纯视觉不参与碰撞，碰撞体是 6 块薄板拼的中空六边形，"这样孔壁才有真实接触面"。

后果：螺柱侧向探测时碰到的是薄壁外侧（对边半宽 10.6 mm），不是视觉上的 12 mm，所以视觉上螺柱会与螺母外圈重叠 1.7 到 2.1 mm。这是场景设定，不是代码问题。用实际朝向做多边形相交计算，四次探测的实测接触位置与碰撞壁吻合（比首次接触点多进入 0.09 到 0.56 mm，来自 1 N 触发阈值和接触软化），与视觉螺母外圈不符。孔内壁在视觉和碰撞上一致，所以入孔时没有穿模。

#### 2.4.2 locate：四次侧向接触探测求孔中心

对 x、y 两个轴，各从 +、- 两侧推向螺母：运动力控下所有轴运动控、x y 刚度降到 0.4 倍，以 5 mm/s 的"前方目标点"推进。接触判据：`ext_wrench_in_world` 减去探测前 1 s 平均的基线，沿推进方向超过 1 N 并连续 3 个周期。同一轴两侧接触坐标的中点即孔中心坐标。

螺柱与螺母截面都是中心对称的六边形，所以两侧接触点关于孔中心对称，中点不受朝向影响；螺柱相对 TCP 的固定偏移在两侧同向，也被抵消。有效性检查：半宽在 18 到 26 mm 内，偏移不超过 4 mm（任务给定范围 ±2 mm）。

结果（单位 mm，真值来自 `build_scene` 对该 seed 的位姿；数据来自 11 月 27 日早期运行，同一 seed 多次运行的偏移波动在 ±0.05 mm 内）：

| seed | 实测偏移 dx, dy | 真值 dx, dy | 误差 |
| --- | --- | --- | --- |
| 1 | 0.39, -0.40 | 0.42, -0.60 | -0.04, +0.20 |
| 2 | 1.92, -0.45 | 1.85, -0.63 | +0.07, +0.18 |
| 3 | -0.91, -0.06 | -0.94, -0.27 | +0.03, +0.21 |
| 4 | 0.68, 0.82 | 0.78, 0.59 | -0.10, +0.24 |

x 方向误差在 ±0.1 mm 内；y 方向四个 seed 都是 +0.18 到 +0.24 mm，方向一致，是系统偏差：y 两侧的接触过冲不对称（用几何模型算，一侧 0.09 mm、另一侧 0.49 mm）。该偏差远小于 0.5 mm 的单边间隙，目前不补偿。最终限幅下四次运行的 locate 误差见 2.7。

#### 2.4.3 顶面接触

在孔中心上方以 10 mm/s 下降，z 轴力控压 3 N（`press_wrench`，在基线上叠加）。判据：z 向力超过基线 1 N，并且 z 速度减到下降速度一半以下，连续 3 个周期。再核对接触高度与理论值 `Z_CONTACT_EXPECTED = 0.05 + 0.06 = 0.11 m` 的差在 4 mm 内。实测 0.1098 m（四个 seed 一致），差 0.2 mm，这说明螺柱没有掉进孔里，而是停在螺母顶面。

#### 2.4.4 yaw 搜索

螺柱竖直时六边形顶点朝向 0°（世界 xy 平面），螺母孔的顶点朝向是 `Rz mod 60°`，随机。螺柱和孔的角度容差：

螺柱外接圆半径 R = 10.39 mm，孔内壁对边半宽 9.5 mm，居中时容许的最大偏转 δ 满足 `R·cos(30° − δ) ≤ 9.5`，得 δ = 6.08°，窗口宽约 ±6.08°。

搜索：保持 3 N 下压，yaw 以 0.08 rad/s 在 ±30° 内来回扫（最多反转 5 次），xy 叠加半径 0.3 mm 的圆周抖动，用来克服静摩擦和 0.2 mm 的中心误差。判据是 z 相对顶面接触高度下沉超过 1 mm。

| seed | 孔顶点角 | 居中时入孔预测 | 实测入孔 yaw |
| --- | --- | --- | --- |
| 1 | 34.96° | 28.88° | 29.20° |
| 2 | 20.36° | 14.28° | 16.12° |
| 3 | 13.18° | 7.10° | 8.03° |
| 4 | 22.58° | 16.50° | 17.73° |

实测都比预测晚 0.3° 到 1.8°，原因是 locate 的 0.2 mm 中心误差让窗口变窄：用几何模型算，窗口会从 ±6.08° 缩到约 ±3.6°。模型对细节（接触柔性、weld 偏差）没有建模，误差在约 2° 内。上表是 11 月 27 日早期运行的实测；最终限幅下的入孔 yaw 见 2.7。

为什么不先测出角度再转：用 x、y 两轴的半宽反推孔角度，在孔角度 24° 到 36° 附近半宽只变化约 0.2 mm，与噪声同量级，并且 φ 与 60°−φ 给出相同值，无法达到 ±6° 的要求。所以采用"顶面接触后边压边转"的搜索。该顺序不会提前穿入：入孔前螺柱停在顶面（见 2.4.3）。

### 2.5 入孔与认帽的判定

入孔：z 相对顶面接触高度下沉超过 1 mm（`DROP_DETECT_M`）。认帽（`_seat`），三个条件同时满足：

1. 深度 `z_contact − z` ≥ 9.5 mm（螺母厚 10 mm）。
2. TCP 高度与 `Z_SEATED_EXPECTED = 0.04 + 0.06 = 0.10 m` 的差不超过 2 mm（螺柱端面顶到底座块的位置）。
3. TCP 高度 1 s 内下沉不到 0.1 mm，同时保持 6 N 下压。

依据：螺柱到底时端面顶在底座块上，z 方向不可能再下沉，所以深度、绝对高度、静止三者一起能区分"到底"和"卡在孔里"。实测（最终限幅下四个 seed，见 2.7）：深度 10.31 到 10.36 mm（比 10 mm 多的 0.31 到 0.36 mm 是接触柔性），TCP 高度 0.09941 到 0.09946 m（距 0.100 m 差 0.54 到 0.59 mm，窗口 ±2 mm 仍有 3 倍以上余量）。

几点说明：

- 认帽时的 `fz≈6.1 N` 基本是我们自己施加的下压力，不是独立证据，所以判据不依赖它。
- 深度判据最初是"深度 ≥ 8.5 mm"，比满行程低 1.5 mm，卡在 8.5 到 10 mm 之间的螺柱会被误判到位。改成 9.5 mm 并加绝对高度校验，四个 seed 都在新判据下复测通过（11 月 27 日批次）。
- 高度窗口最初是 1 mm。带残余角度入孔时 TCP 会比理想位置低，测试里出现过 0.0990 m，正好落在窗口外，之后放宽到 2 mm。
- 静止判据最初是"z 向速度小于 0.5 mm/s 持续 1 s"。接触时 `tcp_vel` 噪声大，用瞬时速度做门限会让"停住"反复触发、反复打断恢复动作，所以改成看高度：1 s 内没有 0.1 mm 以上的下沉就算没有进展。

认帽前卡住时的失速判据与三级恢复阶梯见 2.6.1。`_seat` 的结果带 `recovery_actions`（执行过的级别，有进展的动作带 `+progress`）和 `recovery_level`，随结果 JSON 一起输出。

### 2.6 异常检测、安全限制与恢复

| 类别 | 机制 | 位置 |
| --- | --- | --- |
| 接触力保护 | 两层。控制器层：每次进入力控模式都下发 `SetMaxContactWrench`，对运动控部分的接触力和力矩限幅，当前值 `[3.2, 5.7, 13.1, 2.1, 1.2, 2.0]`（N、Nm），取值按未削峰包络逐轴 `max(p99, f_max)` 乘 1.5 后向上保留一位小数，依据与校准见 2.8。下发被拒时等 0.2 s 重试一次，仍被拒就中止阶段；`logs/assembly_20261129_113834.log` 每次进入力控都打印 `contact wrench limit [N, Nm] = [3.2, 5.7, 13.1, 2.1, 1.2, 2.0]`，该行只在下发成功后打印，说明仿真控制器接受当前限幅。Python 层：力控循环（含恢复动作）中 `ext_wrench` 减基线后任一力分量超过 20 N 就中止阶段 | `Session.begin_cart`、`Session.check_sample` |
| 工作空间限位 | 每次 MoveL 和力控发送前检查目标点在 x 0.25 到 0.65、y -0.50 到 0.50、z 0.005 到 0.40 m 内，越界直接拒绝 | `Session.check_target` |
| 机器人 fault | 力控循环和 MoveL 等待中都检查 `fault()`。恢复时读 `operational_status()`，按状态处置。运行阶段：minor fault 清一次（3 s 超时），critical fault 清一次（30 s 超时），没清掉就判不可恢复；两次恢复之间没有完成过一次 MoveL 就又出故障，累计到第 3 次也判不可恢复。`connect()` 阶段例外：每个严重度最多清 5 次，每次 10 s 超时，两次之间等 3 s，用来覆盖重启桥接后需要多次清除的启动故障。未使能就 `Enable` 并最多等 60 s；急停未释放最多等 30 s；reduced state 把速度降到 30% 后继续；recovery state、手动模式、启动中、未知状态直接拒绝。判不可恢复时把最近 5 条机器人事件写进日志。恢复之后不原地续跑，`retreat_up` 先重测基线再动 | `faults.py`、`Session.recover_fault` |
| 实时节拍 | 每个力控采样检查 `reached_timeliness_failure_limit()`，到限即中止阶段 | `Session.check_sample` |
| 断连 | 每个控制周期检查 `connected()`：MoveL 中断连则等待重连（最多 30 s）后继续；力控中断连则重连后中止该阶段（控制器状态不确定），交给重试流程 | `wait_connected`、`sim_loop` |
| 模式切换 | 每次切换后等 0.2 s 再发指令，避免 Studio 内部状态未更新就收到指令（见 2.8） | `use_mode` |
| 超时 | 每个循环有仿真时间超时，墙钟上限为仿真时间的 40 倍加 5 s；MoveL 400 s；认帽阶段 45 s；运行阶段一次故障恢复里各段等待合计不超过 123 s；连接阶段清故障预算 65 s | `sim_loop`、`move_l`、`_seat`、`recover_fault` |
| 螺柱脱落 | carry 结束和 insert 开始时确认 weld 仍在，释放时确认 weld 已解除 | `require_bolt`、`release` |
| 阶段合理性 | 抓取误差 < 3 mm；探测半宽 18 到 26 mm；孔偏移 < 4 mm；顶面接触高度偏差 < 4 mm | 各阶段 |
| 卡滞 | 认帽前失速按退让、摆动、重进三级阶梯恢复（见 2.6.1） | `_seat`、`recovery.py` |
| 释放后判定 | 顺序固定为 detach、校验 weld、开爪、直上。带件和脱手使用同一规则：到位后固定静置至少 3 s（`WEIGHT_SETTLE_MIN_S`），再取 1.5 s 窗（`RELEASE_HOLD_S`）的 z 向力均值和标准差，标准差不超过 0.3 N（`WEIGHT_STD_MAX_N`）才接受；最多等 10 s（`WEIGHT_MAX_WAIT_S`），仍不稳定就抛 `StageError`，错误里带 mean、std、等待时间和 TCP 速度 std。两次读数相减取绝对值：在 1.12 到 3.43 N 之间判螺柱已脱手；小于 0.5 N 判螺柱还在手上；0.5 到 1.12 N 判没有完全脱手；大于 3.43 N 判读数不可能只来自螺柱。上下限不对称：下限取螺柱重量减 0.6 N（差值不够就是没脱手），上限是螺柱重量的两倍（差值偏大见 2.8）。没有带件基准时跳过判定并告警，不会静默通过。结果 JSON 带 `fz_loaded`、`fz_unloaded`、`delta_n`、`weight_ok`、`exit_path` 和两次读数的标准差 | `stages.carry`、`stages.release`、`stages._stable_fz` |
| 力包络记录 | 每个力控阶段逐采样记录六维力，带阶段名（probe、insert），阶段结束时折算成各轴最大值和 99 分位，退出时写 `logs/envelope_<时间>.json`，用来定接触力限幅 | `Session.sim_loop`、`Session.write_envelope` |
| 重试与中止 | locate 加 insert 失败后：抬升 30 mm，回悬停位；默认 `--attempts=2`，即最多执行 2 次（重试 1 次）；最终失败只抬升一次，切 `IDLE` 并退出 | `run_assembly.py` |

故障注入验证（`scripts/fault_injection.py`）。下表区分 11 月 27 日旧结果和最终代码下的重测：工作空间限位、螺柱脱落、力超限中止三项沿用 11 月 27 日结果，最终代码版本没有重跑；其余四项在 11 月 29 日按最终限幅重测。

| 测试 | 注入方式 | 结果 |
| --- | --- | --- |
| 力超限，重试，中止（11 月 27 日结果，未重跑） | 临时把 `FORCE_ABORT_N` 设为 2 N | 第 1、2 次 insert 在找孔时都报 `contact force 2.1 N exceeds abort limit`，各自抬升重试，最终抬升一次后退出，状态为 `IDLE` |
| 卡滞、摆动、卡死（最终代码重测） | `logs/assembly_20261129_121938.log` 运行时把 `SEAT_DEPTH_M` 设为 0.012 m，使其永远认不了帽 | 两次 insert 都在约 10.30 和 10.32 mm 卡住，动作序列为 `retreat`、`wiggle+progress`、`wiggle`、`reenter`；第 1 次抬升重试，第 2 次中止，最终 `IDLE`，符合预期。旧机制只有一级摆动，约 13 s 判 `jammed`；阶梯版依次走完退让、两次摆动、重进后才判 `jammed` |
| 工作空间限位（11 月 27 日结果，未重跑） | 给 `move_l` 和 `send` 越界目标 | 发指令前被拒绝，机器人未动 |
| 螺柱脱落（11 月 27 日结果，未重跑） | 抓取后从外部 detach | carry 和 insert 都抛 `bolt is no longer attached` |
| MoveL 中断连（最终代码重测） | `SIGSTOP` 冻结桥接 10 s，`logs/fault_injection_disconnect_movel_20261129.log` | 检测到断连，1 次重连后 MoveL 在 28.2 s 完成，最终误差 0.27 mm；桥接进程事后为 `Rsl`，没有停在 SIGSTOP 状态 |
| 力控中断连（最终代码重测） | 冻结桥接 10 s，`logs/fault_injection_disconnect_cart_20261129.log` | 1 次重连后力控阶段按预期抛 `connection interrupted during force control`，`retreat_up` 后 `operational=True`；桥接进程事后为 `Rsl`。01:30 那次“重连后恢复动作 `SwitchMode(IDLE)` 失败”未复现 |
| fault 清除（最终代码重测） | `logs/fault_injection_fault_20261129.log`，力控下压 200 N，触发 A3 关节扭矩 64.15 Nm 超过 64.00 Nm | 运行阶段单次 `ClearFault` 约 1.1 s 恢复，随后 `retreat_up` 到 z=0.0582 m 并切 `IDLE`。连接阶段仍保留最多 5 次、每次 10 s、间隔 3 s 的宽松清除（见 2.6 表） |

已验证：接触力限幅被仿真控制器接受（四次运行日志都打印 `contact wrench limit [N, Nm] = [3.2, 5.7, 13.1, 2.1, 1.2, 2.0]`，例如 `logs/assembly_20261129_113834.log`，四份终版包络校准退出码均为 0）；称重判据四次 `weight_ok` 均为 True（Δ 见 2.7）；卡滞阶梯见 2.6.1 和表 2.6.2；故障路由在 10 次桥接重启后全部自动完成，成功次数依次为第 2、1、2、2、1、3、1、3、2、3 次（`logs/assembly_20261129_105650.log`、`110401.log`、`110854.log`、`111644.log`、`112134.log`、`112600.log`、`113834.log`、`114415.log`、`114902.log`、`115316.log`）；NRT 力控 5.0 s 仿真对应 5.838 s 墙钟、240 个采样，`reached_timeliness_failure_limit()` 到限 0 次（`logs/diag_release_weight_20261129_101418.json`）。

未验证：reduced state 下的降级继续（`SetVelocityScale` 发整数百分比 30，仅 plan 和 primitive 执行模式下有效），需要在 Studio 界面切换，本轮未触发；11 月 27 日的力超限、工作空间限位、螺柱脱落三项未在最终代码重跑（见上表）。

#### 2.6.1 卡滞恢复阶梯

认帽前卡住时的处理在 `_seat` 和 `assembly/recovery.py` 里。失速判据与 2.5 的静止判据共用同一个滑窗监测器 `StallMonitor`：TCP 高度连续 1 s 没有 0.1 mm 以上的下沉就算失速。窗口里记的是见过的最低位置，不是某一个采样，采到噪声峰值也不会被当成进展。每判一次失速执行一级恢复动作；如果该级动作让螺柱继续下沉，就停在这一级再判一次失速，否则升级到下一级，三级都试过仍然失速才判 `jammed`：

| 级 | 针对的成因 | 动作 | 参数 |
| --- | --- | --- | --- |
| L1 `retreat` | 静摩擦锁死 | 保持原姿态退 0.5 mm，停 0.3 s，再压回原深度，最多 3 次 | `JAM_L1_RETREAT_M`、`JAM_L1_TRIES` |
| L2 `wiggle` | 角度或中心仍偏 | 下压改为 4 N，绕入孔角做 yaw ±3° 的正弦摆动（周期 4 s），叠加 0.3 mm 圆周抖动，3 个周期 | `JAM_L2_WIGGLE_RAD`、`JAM_L2_PRESS_N` |
| L3 `reenter` | 上次找孔角本身不对 | 抬 4 mm 离开顶面，yaw 转到入孔角 ±8°（两次卡滞符号交替），以 5 mm/s 重新压到顶面，只做一次 | `JAM_L3_LIFT_M`、`JAM_L3_YAW_LIMIT`、`JAM_L3_DESCENT_VEL` |

- 每级有自己的 12 s 仿真时间预算；整个认帽阶段（正常下压加全部恢复动作）以 45 s 为上限。
- L2 的下压力必须低于正常认帽的 6 N。压力越大摩擦越锁死，摆动的横向分量反而转不动，所以这里是减压，不是为了更有力而加压。
- 退让和抬升要按位置走，而 z 轴是力控的，只改目标高度没有效果，所以这几秒把 z 轴临时切到运动控，做完由恢复动作自己把原设置恢复回去。
- 恢复动作里的每个采样同样过故障、接触力和实时节拍检查，和正常下压一样。
- 卡滞阶梯能否解开真实的错位：已做真实错位实测。`logs/test_wiggle_20261129_120224.json`、`120813.json`、`121525.json`、`123150.json` 的记录见表 2.6.2。偏差 -2° 的两次直接落孔，-5° 的两次无恢复动作直接到位，决策为 VOID；-8° 两次中一次经 `retreat`、`wiggle+progress` 恢复，一次未恢复；-12° 两次都未恢复。原先“-2° 可解、-5° 卡死”的预期不成立。

表 2.6.2　卡滞阶梯受控偏差实测（seed 4，`hole yaw` 是真实孔角，`forced yaw` 是强制起始角；依据四个 `test_wiggle_*.json`）

| 偏移 | trial | 孔角 / 强制 yaw | verdict | 恢复动作 |
| --- | --- | --- | --- | --- |
| -2° | 1 | 18.45° / 16.448° | VOID | 直接落孔 |
| -2° | 2 | 18.45° / 16.452° | VOID | 直接落孔 |
| -5° | 1 | 18.43° / 13.431° | VOID | `[]`，直接到位 |
| -5° | 2 | 18.45° / 13.445° | VOID | `[]`，直接到位 |
| -8° | 1 | 18.43° / 10.429° | NOT RECOVERED | `retreat, wiggle, reenter` |
| -8° | 2 | 18.42° / 10.425° | RECOVERED | `retreat, wiggle+progress` |
| -12° | 1 | 18.44° / 6.443° | NOT RECOVERED | `retreat, wiggle+progress, wiggle+progress, wiggle, reenter` |
| -12° | 2 | 18.43° / 6.429° | NOT RECOVERED | `retreat, wiggle+progress, wiggle, reenter` |

### 2.7 验证结果

当前代码的离线测试（不需要仿真器，在 `starter_kit` 下运行 `../.venv/bin/python ../scripts/<脚本>`）：

| 脚本 | 覆盖内容 | 结果 |
| --- | --- | --- |
| `test_seat_logic.py` | 认帽判据的 5 条断言，含旧的 1 mm 高度窗口会拒绝 0.0990 m | PASS |
| `test_jam_recovery.py` | `StallMonitor`；阶梯的干净入孔、半途卡住、顶面卡死、带噪声卡死、时间预算 5 个用例；另有摆动解卡、重进解卡、重进符号交替、力控轴恢复、各级动作编排、各级下压力 | PASS |
| `test_release.py` | 释放顺序、直上与侧退、称重的通过与三种拒绝、跳过时的告警、单参数调用、`run_assembly` 把带件 z 向力交给 release | PASS |
| `test_force_limit.py` | 限幅的下发、被拒两次中止、被拒一次重试、转动轴时跳过；包络记录与 JSON；校准脚本的退出码；采样级的故障、接触力、节拍保护 | PASS |
| `test_fault_classification.py` | 11 个非 READY 状态的分类表；8 个规定用例；另有降速延后生效、使能超时、重复计数清零、事件字段 | PASS |

仿真上还有 11 月 27 日这一批早期完整运行，当时的代码还没有这一轮的改动（直上退出、称重、卡滞阶梯、接触力限幅、故障路由）。seed 1 到 4 全部完整跑通、一次入孔、没有触发摆动和重试：认帽深度 10.25 到 10.28 mm，TCP 高度 0.09949 到 0.09951 m，单个 seed 的阶段总用时约 264 到 295 s。该批没有逐 seed 标注日志，只作早期可行性证据，最终数据以本节下面的终版表为准。各阶段典型用时：prepare 14 到 25 s，grasp 16 到 26 s，carry 37 到 66 s，locate 82 到 145 s，insert 40 到 59 s，release 15 到 23 s；用时波动来自宿主机负载（见 2.8）。

最终限幅 `[3.2, 5.7, 13.1, 2.1, 1.2, 2.0]` 下 seed 1 到 4 各完整运行一次，四次全部通过。下表的数据逐行来自 `logs/assembly_20261129_113834.log`、`114415.log`、`114902.log`、`115316.log`；真值来自 `SETUP_NOTES.md` 的种子表。搜索时间按“nut top contact”到“hole found”的时间戳计算；阶段用时顺序为 prepare、grasp、carry、locate、insert、release。

| seed | 日志 | locate 偏移 / 真值 (mm) | 入孔 yaw | 搜索 (s) | 深度 (mm) / TCP z (m) | 带件 fz / std (N) | 脱手 fz / std (N) | Δ (N) | 阶段用时 (s) | 结果 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 1 | `assembly_20261129_113834.log` | 0.392, -0.421 / 0.421, -0.600 | 28.257° | 33.1 | 10.335 / 0.09944 | 0.0198 / 0.0009 | 1.7018 / 0.0141 | -1.6820 | 20.2/19.0/49.0/92.8/59.5/13.8 | PASS |
| 2 | `assembly_20261129_114415.log` | 1.921, -0.455 / 1.851, -0.630 | 17.280° | 14.3 | 10.361 / 0.09941 | 0.0195 / 0.0008 | 1.6949 / 0.0033 | -1.6754 | 17.5/17.5/40.4/84.3/38.6/13.5 | PASS |
| 3 | `assembly_20261129_114902.log` | -0.921, -0.088 / -0.938, -0.268 | 8.209° | 7.3 | 10.312 / 0.09946 | 0.0199 / 0.0010 | 1.6980 / 0.0042 | -1.6781 | 17.1/18.0/43.3/83.8/30.6/13.7 | PASS |
| 4 | `assembly_20261129_115316.log` | 0.673, 0.770 / 0.775, 0.587 | 18.457° | 19.1 | 10.320 / 0.09945 | 0.0203 / 0.0013 | 1.6953 / 0.0034 | -1.6750 | 19.8/16.6/44.8/91.9/44.3/14.0 | PASS |

四次释放的 `weight_ok` 均为 True，等待时间都是 3.0 s；四份终版包络（`logs/envelope_20261129_114252.json`、`114815.json`、`115244.json`、`115735.json`）的校准退出码都是 0。

运行录屏：`docs/recording/part2_assembly_seed1_20261129.zip`（96.4 MiB，内含 `part2_assembly_seed1_20261129.mp4` 和 README；视频 1918×1028、30 fps、5 分 14 秒，同时录了 MuJoCo 窗口和运行终端，原始录屏未剪辑、未重新编码，仅 zip 无损压缩，音轨为静音）是 seed 1 的一次完整运行，对应 `logs/assembly_20261129_133829.log`：locate 偏移 (0.387, −0.419) mm，入孔 yaw 28.25°，深度 10.34 mm，Δ = −1.674 N，六阶段全部通过，没有触发重试和卡滞恢复。视频开头约半分钟是 Studio 刚重启、机器人尚未连接的画面，之后从 `prepare` 开始，到终端打印 `RESULT`、夹爪直上退出结束。

### 2.8 仿真精度问题与处理

| 问题 | 现象 | 处理 |
| --- | --- | --- |
| 场景碰撞与视觉不一致 | 螺柱侧向探测时与视觉螺母外圈重叠 1.7 到 2.1 mm | 场景设定，不改；碰撞壁建模与探测判据见 2.4.1 |
| 软接触过冲 | 探测比首次接触点多进入 0.09 到 0.56 mm，造成 y 方向 +0.2 mm 系统偏差 | 偏差小于 0.5 mm 间隙，暂不补偿；可降低 `PROBE_PUSH_N` 进一步减小 |
| 夹持无力模型 | 手指闭合不会真夹住螺柱，仿真里靠 weld 固定 | 按 Starter Kit 约定：闭合、等手指到位、再 attach；释放先 detach 再张开；每个阶段校验 weld 状态 |
| 认帽时 fz 不独立 | `fz` 基本等于指令下压力 | 判据用深度、绝对高度和静止，不依赖 fz（见 2.5） |
| 模式切换竞争 | `SwitchMode` 返回后立刻发指令，偶发 `Robot is not in an applicable control mode`。Studio 日志显示"回复切换完成"有时比内部"模式已变更"事件早到约 1.5 ms | 所有切换统一经 `use_mode`，切后等 0.2 s。最先只在 `SetForceControlFrame` 处加了重试，后来 `ExecutePrimitive` 又触发，才改成统一等待 |
| 仿真通信停顿 | Studio 日志出现 `MotionBarSimulation step not trigger`（5.8 s）和 RDK 断连重连。2026-11-29 01:30 的 `logs/assembly_20261129_013027.log` 是一次真实触发：insert 力控中自发断连，01:34:58 报 `connection to robot lost`，01:34:59 恢复，阶段中止；重试前的 `retreat_up` 里 `SwitchMode(IDLE)` 失败，01:35:23 又报一次，01:35:34 shutdown 中仍失败，流程中止。这是 Part 4 代码质量审查里记为 P2 的风险的一次实际触发。宿主机 12 核负载约 13（桥接约 360% CPU，Studio 约 187%） | 加断连处理（2.6）；录屏和采 1 kHz 数据前关闭不必要的程序。根因没有完全确认，负载只是推测。断连后恢复动作切换到 IDLE 失败的处理仍记为 P2，留待后续 |
| 重启桥接后的 fault | 每次重启桥接后连接，Studio 都带着 fault。Studio 日志：重启桥接时仿真状态从上一轮末端位姿跳回 home，J1 指令力矩 199 Nm 超过限值 159.9 Nm，编码器交叉校验的安全检查失败。`ClearFault` 要多次才成功（最多用到第 5 次，约 50 s） | 连接阶段按最多 5 次清除（每次 10 s、间隔 3 s），运行阶段按新路由只清一次（见 2.6）。重启后的清除实测通过：`logs/assembly_20261129_105650.log` 第 1 次 10 s 超时后第 2 次成功；`110401.log`、`112134.log` 第 1 次成功；`110854.log`、`111644.log`、`112600.log` 第 1 次超时后第 2 次成功。不需要界面操作 |
| 没有实时调度权限 | Studio 启动日志有 `sched_setscheduler failed`，偶发 `TaskPool ... over 100 us` | 不影响连接，仿真不要求硬实时 |
| 松手后的力估计偏置与未稳定读数 | 旧判据下松手读数比带件高约 1 N，Δ 为 -2.5 到 -3.5 N（`logs/assembly_20261128_210757.log`、`211712.log`、`20261129_022356.log`）。诊断分两部分：脱手读数恒约 +1.74 N，与姿态、yaw、夹爪开合无关，是固定偏置；力控切回 primitive 后读数未稳定，`logs/debug_release_20261129.log` 单采样出现 -18.3 N 和 +8.4 N，1.5 s 窗 std 达 2.7 到 3.9 N，而全程 primitive 的对照 `logs/settle_release_20261129.log` std 仅 0.0001 N | 不放宽窗口：带件和脱手都用 `stages._stable_fz`，静置至少 3 s 后取 1.5 s 窗均值，std ≤ 0.3 N 才接受，最多等 10 s；上下限仍是 1.12 到 3.43 N，四次运行数据见 2.7 |
| 限幅过紧改变 yaw 搜索行为 | 11 月 29 日曾按 `logs/envelope_20261129_021335.json` 的单次 p99×1.5 设 `fx=1.8 N`。6 次未限幅运行的 insert 横向峰值 `f_max` 为 1.96 到 2.11 N（见 `logs/envelope_20261128_210627.json`、`211129.json`、`211533.json`、`212112.json`、`logs/envelope_20261129_020551.json`、`021335.json`），1.8 N 低于正常峰值，搜索用的横向抖动被削掉。seed 1 在 1.8 N 下两次都退化：`logs/assembly_20261129_022356.log` 从顶面接触到找到孔用 99.8 s、入孔 yaw -29.15°（先扫到 +30° 没入孔，反向后从另一侧入孔），`logs/assembly_20261129_105650.log` 为 80.9 s、-29.15°；未限幅时是 25 到 41 s、约 +28.3°（`logs/assembly_20261129_020146.log` 为 28.7 s、+28.26°，`020935.log` 为 31.2 s、+28.28°）。 | 规则改成以逐轴 `max(p99, f_max)` 为基准，推荐值 = 该值 × 1.5；任一轴配置低于该值 × 1.2 即 `TOO TIGHT`、退出码 1（`scripts/calibrate_wrench_envelope.py`）。最终取值只用限幅没有参与的正常运行包络：上述 6 个未限幅文件，加 `fx=5.6` 下的 `logs/envelope_20261129_112043.json`、`112521.json`、`113015.json`，以及最终限幅下四次运行的包络 `114252.json`、`114815.json`、`115244.json`、`115735.json`，逐轴取 `max(p99, f_max)` 的最大值 ×1.5、向上保留一位小数，仍为 `[3.2, 5.7, 13.1, 2.1, 1.2, 2.0]`。1.8 N 下写出的包络全部排除，因为峰值被削过，例如 `logs/envelope_20261129_111252.json` 的 fx 峰值是 1.7997 N。中间曾短暂用过 `[5.6, 5.7, 13.1, 2.1, 1.2, 2.6]`（把退化运行的峰值也算进去），`fx=5.6` 下 seed 1 搜索回到 29.7 s、+28.28°（`logs/assembly_20261129_111644.log`） |
| 恢复动作期间的实测接触力高于当前限幅 | 故意卡死的 `logs/envelope_20261129_122629.json` 在 insert 阶段 fx 峰值 5.2226 N、5.0101 N，fy 峰值 7.3107 N、7.1429 N；`logs/test_wiggle_20261129_123150.json` 对应的 `logs/envelope_20261129_123200.json` 在 test_wiggle 阶段 fx 峰值 5.2432 N、5.7770 N，fy 峰值 5.7988 N、6.8884 N。两者均高于当前 fx=3.2 N、fy=5.7 N 的限幅，不能排除限幅削弱恢复动作 | 这两份是病理工况对照，不用于正常包络定标；其校准退出码为 1 属预期。未做关闭限幅的对照诊断，限幅是否削弱恢复没有结论；现有数据是限幅起作用的条件下，偏 8° 两次中一次恢复、偏 12° 两次未恢复（见 2.6 表 2.6.2）；后续可给恢复阶梯单独设定限幅，并用关闭限幅的对照运行确定其工作包络 |

### 2.9 已知局限与后续

- 入孔后没有把 yaw 回正到窗口中心：现在螺柱在窗口边缘（相对中心偏 5° 到 6°）落入，能入但贴着孔壁。后续可在入孔判定后再往扫描方向转约窗口半宽。
- 重试时重新跑一遍 locate（约 2 分钟）。因为探测是独立的力反馈测量，重测也更稳妥，这里选择保守。
- 抓取点、过渡路径和机械臂构型目前以几何间隙为依据确定，没有做构型评分，Part 3 会基于评分优化。
- 11 月 27 日那批是单 seed 单次；最终限幅下 seed 1 到 4 各一次，全部通过（见 2.7），seed 2 在限幅调整阶段另有两次成功重复。样本数仍不足以统计成功率。
- L3 重进的 ±8° 是按"找孔角偏了一个窗口宽度"取的，两次卡滞符号交替。受控偏差实测表明，-2° 和 -5° 时螺柱直接入孔，不触发卡滞；-8° 两次里一次由 L1 退让加 L2 摆动恢复，一次未恢复；-12° 两次都未恢复（见 2.6 表 2.6.2）。这是推断：`logs/assembly_20261129_121938.log` 和 `logs/test_wiggle_20261129_121525.json` 中 L3 重进后只再等约 1 s 就判无进展，可能没有给螺柱足够时间自对中；本轮没有为验证这一点改代码。
- 恢复动作期间实测接触力高于当前限幅（见 2.8）；未做关闭限幅的对照，限幅是否削弱恢复没有结论。
- `run_assembly.py` 的两个边角没有守卫：`--attempts` 传 0 或负值会跳过 locate 和 insert 直接执行 release；连接失败（`robot` 为 `None`）时中止路径的 `retreat_up` 和 `SwitchMode(IDLE)` 会多报两条 `'NoneType'` 错误（`logs/assembly_20261129_133525.log`），流程仍以非零退出码结束。两者都会改变失败路径的行为，留到 Part 4 回归时一起改。

## Part 3 数据采集、监控与构型优化

### 3.1 采集架构：为什么 1 kHz 放在桥接侧

先测量再设计。`scripts/measure_state_rate.py` 实测（`logs/rdk_state_rate_20261129_151436.txt`）：单 RDK 客户端忙轮询唯一更新率 324–338 Hz，sleep 0.5 ms 轮询同样 330 Hz 但 CPU 从 109% 降到 18%，双客户端各降约 25% 到 240–259 Hz。Studio 以约 333 Hz（约每 3 个伺服周期一次）经 UDP 推送 RDK 状态，**RDK 通道拿不到 1 kHz**，且轮询再快也只是重复读取同一帧。

因此 1 kHz 真值放在 MuJoCo 桥接：物理循环沿用 Part 2 经完整任务验证的同步模式（`--physics-hz 2000 --command-wait-ms 100`；早期 `command_wait_ms=0` 会解耦 Studio 控制器与物理步，实测出现扭矩饱和与机械臂抖动，该非阻塞模式现已从代码移除，仅保留 `> 0`）。实机联调揭示，WSL2 下同步模式实时率约 `0.2×`，且 `flexivsimplugin.WaitForRobotCommands(100)` 在等待 Studio 时持有 Python GIL 达 `1.3–8.4 ms`（`rec_20261130_022119_smoke_fix3` 实测墙钟率仅 `773.6 Hz`、`missed_slots=2614`），导致在桥接进程内用 Python 墙钟线程按 1 kHz 采样不仅受限于约 `730–850 Hz` 上限，还在首次完整基线实录 `rec_20261130_020126_baseline_seed1` 第 26 个样本处复现了跨线程读 `MjData` 接触表的 `IndexError`。为此 `GravMujocoBridge`（`starter_kit/sim_bridges/armgripper_mujoco_bridge.py`）采用同步物理步录制（`BridgeRecorder` 现已移除旧线程采样模式，仅保留在 `step_once()` 调用 `mj_step()` 后立即调用 `record_step(self)` 的同步路径），以零跨线程竞争、零 GIL 争抢、零漏采捕获每一步 2 kHz 物理步（`dt_sim = 0.500 ms`），停录后由 `write_1khz()` 按 `stride = 2` 抽取为精确 **`1000.0 Hz` 仿真时间**日志（`dt_sim = 1.000 ms`，与 1 kHz Flexiv 控制器伺服周期 1:1 对齐），每样本同时保留 `t_wall` 与 `t_sim`，`command_repeats` 如实记录同步模式下零阶保持命令的重复。RDK 通道（`starter_kit/recorder/rdk_capture.py`）并行慢轮询（0.5 ms sleep）作为**控制器估计侧**记录（`ext_wrench_in_world`、`tau_ext`、`tcp_vel`，约 150–330 Hz），与桥接真值按墙钟对齐对照，恰好覆盖 Part 2“算法看到的”与“实际发生的”。

| 通道 | 内容 | 频率 |
| --- | --- | --- |
| `rec_<stamp>_sim.npz` | `q dq tau_cmd qfrc_constraint tcp_pos tcp_quat wrench_truth bolt_pos bolt_quat gripper_width ncon_tool f_contact_max` + 命令新鲜度 + 阶段事件（`event_sample_index`） | 仿真时间 2 kHz（`dt_sim = 0.500 ms`） |
| `rec_<stamp>_1khz.npz` | 由 `write_1khz()` 按 `stride = 2` 抽取后的 1 kHz 归一化真值日志（字段与 `_sim.npz` 一致） | 仿真时间 1 kHz（`dt_sim = 1.000 ms`） |
| `rec_<stamp>_rdk.npz` | `q dq tau tau_ext tcp_pose tcp_vel ext_wrench_in_world mode` | 约 150–330 Hz |
| `rec_<stamp>_stats.json` | 采样率（仿真/墙钟）/抖动/间隙/漏采/溢出与双通道墙钟重叠统计 | — |

`wrench_truth` 由 `mj_contactForce` 遍历工具与螺柱接触并平移到 TCP（世界系），是 MuJoCo 侧的真值外力。时间戳问题照实测处理：RDK 时间戳偶发回跳约 1 s，录制用单调计数、跳变样本剔除并计数；桥接每样本同时记 `t_wall` 与 `t_sim`，两通道按墙钟对齐。

存储用 npz（float32 + 压缩）而非 MCAP/rosbag2：本项目无 ROS 依赖（可用依赖仅 numpy/mujoco/rich），npz 免新增依赖且离线分析直接；MCAP 的核心诉求（时间戳对齐、多通道、元数据）由双通道文件 + `stats.json` + `meta` 字段覆盖。这是一处与业界默认不同的**环境适配选择**，不是方法学差异。

离线单测 `scripts/test_capture.py`（11 cases）覆盖接触力符号与坐标系、工具 body 树、同步 2 kHz → 1 kHz 抽取与仿真时间统计、并发快照线程安全、Bridge IPC 抗错与大包传输、阶段标记落盘/元数据清洗/溢出以及 RDK 去重/回跳计数/连接重试；`scripts/record_task.py` 支持 `--until-idle`、`--duration`、`--no-rdk`、`--no-sim`、`--require-1khz`（校验 `sim_rate_hz >= 990 Hz`）与 `--require-wall-1khz`。标准三终端录制流程：

```bash
# 终端 A（桥接，默认 --physics-hz 2000 --command-wait-ms 100）
cd starter_kit && python3 hex_example/run_bridge.py Rizon4-1fNpx0 --seed 1
# 终端 B（录制完整任务；待显示 [sim ] recording ... 后再启动任务）
python3 scripts/record_task.py Rizon4-1fNpx0 --until-idle 20 --require-1khz
# 终端 C（执行装配，经桥接 IPC 写入阶段标记）
cd starter_kit && python3 run_assembly.py Rizon4-1fNpx0
```

完整装配基线实录已交付至 `docs/part3_example/`（`rec_20261130_022931_baseline_seed1_1khz.npz`、`rec_20261130_022931_baseline_seed1_rdk.npz`、`rec_20261130_022931_baseline_seed1_stats.json` 与 `assembly_20261130_022943.log`）：由 `122,305` 个 2 kHz 物理步按 `stride = 2` 抽取为 **`61,153`** 样本，`sim_span = 61.152 s`，**`sim_rate_hz = 1000.0 Hz`**（`dt_sim` p50/p99/max = `1.0/1.0/1.0 ms`，`sim_backwards = 0`，`missed_slots = 0`，`error = None`），`wall_span = 371.973 s`；RDK 通道记录 `57,144` 样本，两通道墙钟重叠 **`371.97 s`**（100% 重叠）。

### 3.2 构型评分模块 `assembly/manipulability.py`

评分建立在雅可比上（Yoshikawa 1985 可操作度、Salisbury & Craig 1982 条件数传统），并按本任务塑形：

- **评估点在“做功的那一点”**：持有螺柱后在螺柱尖端（沿工具 x 轴距 TCP `TIP_FROM_TCP = 0.06 m`），抓取前在 TCP（按 RDK `grav_tcp` 定义，从 MJCF `tcp` site 沿工具 z 轴回退 4 mm）；雅可比用点偏移修正 `J' = J - skew(r)·J_ω`。
- **单位归一**：角速度行乘特征长度 `L = 0.06 m`（Angeles & López-Cajún 1992 的做法；m 与 rad 混单位时条件数无意义），不做这步 `√det(JJᵀ)` 物理量纲不对。
- **六个子指标对应厂商目标与本任务失效模式**：`lin` / `ang` ↔ Flexiv `SetNullSpaceObjectives` 与 MoveL `configOptObj` 的 linear/angular manipulability；`ins`（沿孔轴平移）/ `yaw`（绕孔轴转动）是插入任务的方向切片；`iso`（条件数倒数）对应椭球各向均衡；`margin` 是关节限位余量（相对 30° 基准）的硬约束版。**综合分取加权几何平均**（权重 `lin 0.15, ang 0.15, ins 0.20, yaw 0.20, iso 0.10, margin 0.20`）——插入任务里任一能力失效都直接失败，不能被别项平均掉，几何平均保证任一子指标归零则综合分为零。
- **参考值可复现**：关节限位内 2×10⁵ 采样、保留 TCP 落在任务工作空间的构型（保留 9619 个），各子指标 p95 归一到 1.0，写入 `assembly/score_refs.json`（含模型哈希、种子、p50/p95/p99），`scripts/calibrate_score_refs.py` 同种子可复现。
- **离线验证**：`scripts/test_manipulability.py`（8 cases）覆盖 FK 与 RDK `tcp_pose` 对齐（<1 mm / 0.5°）、尖端点沿工具 `-x` 偏移、雅可比对齐有限差分、方向指标与力操纵性对偶（`f_ins ≤ s_ins`）、限位余量、综合分单调性、校准复现以及 `qposadr`/输入校验。

### 3.3 事后分析 `scripts/analyze_recording.py`

```bash
python3 scripts/analyze_recording.py starter_kit/logs/rec_X_1khz.npz [--log logs/assembly_X.log] [--rdk logs/rec_X_rdk.npz] [--out out/X/]
python3 scripts/analyze_recording.py --compare out/baseline/summary.json out/optimized/summary.json
```

输出 `summary.json`、`summary.md`（直接贴报告）和 `series.csv`（50 Hz 降采样）。指标按任务特点设定：

1. **数据质量**：唯一样本数、墙钟率、dt 分布（p50/p99/max）、`>2 ms` 间隙、回跳计数。
2. **阶段切分**：读取 `run_assembly.py` 经桥接 IPC 写入的 `stage:<name>:start/done/error` 事件（同时兼容桥接原生 `event_sample_index` 与 `event_cycle`），无内嵌事件时可经 `--log` 从 `assembly_*.log` 时间戳回填；按阶段统计时长、TCP 路径、最大速度、合力峰值与 Fz 极值。
3. **插入阶段与双通道核对**：输出插入阶段 z 下沉量、`|Fxy|` p95/max、Fz 范围；当同前缀 `_rdk.npz` 存在（或经 `--rdk` 指定）时，按墙钟对齐计算桥接真值与 RDK 估计值的 `ΔFz` 中位/p95 与合力差 p95。
4. **关节**：每阶段最小限位余量、最近限位关节号与 `dq` 峰值。
5. **构型与 90° 旋转对比**：50 Hz 降采样评估全程评分曲线、每阶段最小分与边界关键点分；检测持件期间工具 x 轴由水平转竖直的摆动窗口（兼容 `-90°` 与 `+90°` 旋转），取同 TCP 位置前后样本输出综合分、六个子指标、`f_ins`、条件数与最小限位余量对比。
6. **`--compare`**：并排输出阶段时长/力峰、构型最小与中位分、六子指标最小值、关节限位余量及 90° 前后差异的 Markdown 对比表。

`scripts/test_analyze_recording.py` 用合成六阶段数据验证上述全部指标、真实桥接 `event_sample_index` 格式、`--log` 回填、双通道 `_rdk.npz` 核对与 `--compare` 往返，并对真实 5 s 桥接 smoke 录制（`starter_kit/logs/rec_20261129_155501_rt_1k2_1khz.npz`）做 CLI 冒烟通过。

#### 3.3.1 完整基线实跑分析（`out/baseline_seed1/summary.md`）

对完整交付基线 `docs/part3_example/rec_20261130_022931_baseline_seed1_1khz.npz` 运行 `analyze_recording.py`（全六阶段成功 `True`，综合评分 `score_min = 0.6904` 出现在 `326.786 s`，`median = 0.8023`）：

| 阶段 | 成功 | 时长 (s) | TCP 路径 (m) | 合力峰值 (N) | 最小限位余量 (关节) | 阶段最小分 |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| `prepare` | True | 19.61 | 0.482 | 0.00 | 30.90° (J4) | 0.780 |
| `grasp` | True | 23.30 | 0.113 | 2.66 | 28.67° (J4) | 0.776 |
| `carry` | True | 61.37 | 0.750 | 1.81 | 27.98° (J4) | 0.789 |
| `locate` | True | 119.07 | 0.402 | 7.19 | 24.94° (J4) | 0.773 |
| `insert` | True | 101.96 | 0.082 | **10.31** | **13.39° (J4)** | **0.690** |
| `release` | True | 14.82 | 0.085 | 8.95 | 14.94° (J4) | 0.704 |

- **实跑 90° 旋转前后对比（同 TCP 位置，`tcp_pos_delta = 0.002 m`）**：`t = 72.337 s` → `74.854 s`，综合分由 **`0.8186 → 0.8744`**（`+0.0558`），各子指标变化为 `lin +0.256`、`ang +0.211`、`iso +0.362`、`yaw -0.218`、`ins -0.075`、`margin 1.0 → 1.0`（`f_ins` 由 `0.2387 → 0.4667`）。
- **插入阶段与双通道力对比**：插入段 TCP 下沉 `25.78 mm`（`z` `0.12513 → 0.09935 → 0.09973 m`），侧向力 `|Fxy|` p95/max 为 `1.05 / 3.0 N`；桥接真值与 RDK 估计在 `57,144` 个重叠样本（`371.97 s`）上的力差为 `ΔFz` 中位 `0.157 N`、`p95(|ΔFz|) = 4.858 N`，合力差 `p95(||ΔF||) = 8.997 N`（源于接触瞬态与动力学估计滞后/滤波差异）。

### 3.4 实时监控界面

`scripts/monitor_recording.py` + `scripts/monitor_ui.html`（原生 JS + canvas，无第三方依赖、无构建步骤）：

- `--replay <npz> [--speed X]` 按倍速回放录制文件（离线验证与截图）；`--live` 轮询日志目录最新 `rec_*_1khz.npz` / `rec_*_sim.npz`（只读文件，不开第二个 RDK 客户端，避免再砍 25% 捕获率）。
- 六大面板对应题目要求：顶栏（阶段、综合评分着色、样本数、相对时钟 `t_rel`、在线/离线状态）、末端空间位姿（TCP x/y/z 最近 60 s 折线与大字读数）、末端受力（`fz` 与 `|fxy|` 最近 60 s 折线，接触 `ncon_tool > 0` 时高亮并加辉光）、构型评分（综合分 60 s 折线 + 0.3 阈值虚线 + 六个子指标水平进度条：平移能力/转动能力/插入轴向/绕孔偏航/各向均衡/限位余量）、7 关节限位归一化竖条（超出 `[0.05, 0.95]` 变红）、阶段时间线（最近 10 条事件）。
- 后端对关节限位与降采样评分序列做缓存并将折线严格截取到最近 60 s 窗口，实测真实 5 s 录制回放预热后单次 `/data` 仅耗时约 `11.4 ms`。
- 纯函数与 HTTP 层分离，`scripts/test_monitor_ui.py`（6 cases）离线覆盖数据加载、阶段判定、窗口统计（含空数组）、`/data` 载荷契约、60 s 滑窗与缓存复用，并用 `node --check` 验证前端 `<script>` 语法零错误；本地 `--replay` HTTP 端到端请求（`GET /` 与 `GET /data`）已通过。

![Part 3 实时监控界面（carry 阶段与 90° 旋转评分跃升）](docs/screenshots/carry.png)

上图为 Windows 浏览器访问实时监控界面的实际截图（`t = 92.05 s`，`stage = carry`，`score = 0.857`，`LIVE`，`样本 61153 · 窗口 702`）：左上方末端位置读数实时更新（`x 0.419 / y 0.061 / z 0.155 m`），右上方力/力矩面板在 `空载` 状态下保留 60 s 窗口内的抓取接触脉冲，左下方综合评分 60 s 曲线清晰呈现 90° 旋转触发的评分台阶跃升及 6 项中文子指标进度条（`平移能力 lin 0.990`、`转动能力 ang 0.944`、`插入轴向 ins 0.636`、`绕孔偏航 yaw 0.826`、`各向均衡 iso 0.857`、`限位余量 margin 1.000`），中下方 7 关节限位归一化竖条均处于安全蓝色区间，右下方实时记录 5 条阶段时间线事件（`prepare:start/done`、`grasp:start/done`、`carry:start`）。

### 3.5 构型分析与优化（离线运动学/雅可比评估）

离线评估脚本 `scripts/evaluate_config_candidates.py` 基于与桥接同一套 MuJoCo 模型（`scene_torque_gn01.xml`，RDK `grav_tcp` 4 mm 偏移与 `score_refs.json`）自实现阻尼最小二乘（DLS）逆运动学、7-DoF 零空间投影与肘部 swivel 角诊断，离线测试 `scripts/test_evaluate_candidates.py`（4 cases）验证了随机工作空间构型与全部任务关键点 IK 误差均 `< 1 mm / 0.5°`、零空间优化保持 TCP 误差 `< 0.2 mm / 0.1°`。完整原始数据见 `out/config_candidates/candidates.json` 与 `out/config_candidates/candidates.md`。

#### 3.5.1 基线关键点构型剖析

按 Part 2 当前参数（`config.py`，从 Flexiv 默认参考构型 `refJntPos = [0, -40, 0, 90, 0, 40, 0]°` 顺序求解）评估 7 个关键点：

| 关键点 | 评估点 | 综合分 | `lin/ang/ins/yaw/iso/mgn` | `f_ins` | `κ_lin / κ_ang` | 最小限位余量 (关节) | Swivel (°) |
| --- | --- | ---: | --- | ---: | --- | ---: | ---: |
| `PREGRASP` | `tcp` | **0.7729** | `0.73/0.56/0.77/1.00/0.50/1.00` | 0.206 | 3.3 / 2.5 | 30.5° (J4) | +9.4° |
| `GRASP` | `tcp` | **0.7509** | `0.75/0.56/0.71/1.00/0.49/0.92` | 0.190 | 3.4 / 2.4 | 27.5° (J4) | +7.1° |
| `LIFT_BEFORE_ROT` | `tip` | **0.7910** | `0.71/0.60/0.85/1.00/0.48/1.00` | 0.214 | 3.4 / 2.3 | 33.0° (J4) | +9.7° |
| `LIFT_AFTER_ROT` | `tip` | **0.8727** | `1.00/0.96/0.72/0.75/0.96/1.00` | 0.440 | 1.7 / 1.3 | 45.3° (J6) | +9.1° |
| `HOVER` | `tip` | **0.7687** | `0.78/0.82/0.69/0.88/0.52/0.86` | 0.300 | 3.2 / 1.5 | 25.7° (J4) | -6.5° |
| `CONTACT` | `tip` | **0.7864** | `0.80/0.84/0.69/0.86/0.53/0.94` | 0.302 | 3.1 / 1.5 | 28.2° (J4) | -7.6° |
| `SEATED` | `tip` | **0.7907** | `0.80/0.84/0.69/0.86/0.53/0.96` | 0.302 | 3.1 / 1.5 | 28.9° (J4) | -8.3° |

基线 7 点均值 `0.7905`、最低 `0.7509`（`GRASP`），插入三点（`HOVER`/`CONTACT`/`SEATED`）均值 `0.7819`，全程最小余量 `25.7°`（`HOVER` 的 J4）。更关键的薄弱环节出现在**插入段 ±30° yaw 搜索极端角**：
- `CONTACT` 沿 `[-30°, +30°]` 扫描时，最坏分在 `+30°` 跌至 **`0.6651`**，J4 余量收窄至 **`12.2°`**；
- `SEATED` 沿 `[-30°, +30°]` 扫描时，最坏分在 `+30°` 跌至 **`0.6729`**，J4 余量收窄至 **`13.0°`**（J7 摆幅 `[-19.4°, +19.7°]`，未顶限位，真正受限的是肘部 J4 与各向均衡 `iso`）。

#### 3.5.2 约 90° 姿态变化前后差异及物理影响（固定 TCP）

在固定 TCP 位置 `[0.40, 0.28, 0.16] m`（`CARRY_Z`）剥离位置影响，仅绕世界 x 轴旋转 `rot_x(-θ) @ R_GRASP`（0° → 90°，每 15° 采样）：

| 旋转角 | 综合分 | `lin/ang/ins/yaw/iso/mgn` | `w_x / w_z` | `f_ins` | 最小限位余量 (关节) | Swivel (°) |
| ---: | ---: | --- | --- | ---: | ---: | ---: |
| 0° (`R_GRASP`) | **0.7910** | `0.71/0.60/0.85/1.00/0.48/1.00` | 0.074 / 0.113 | 0.214 | 33.0° (J4) | +9.7° |
| 30° | 0.8488 | `0.89/0.73/0.79/0.98/0.62/1.00` | 0.087 / 0.105 | 0.325 | 48.9° (J4) | +12.1° |
| 45° | 0.8642 | `0.98/0.81/0.75/0.91/0.71/1.00` | 0.092 / 0.099 | 0.383 | 58.5° (J4) | +13.2° |
| 60° | 0.8681 | `1.00/0.88/0.72/0.84/0.80/1.00` | 0.095 / 0.091 | 0.435 | 68.2° (J4) | +12.8° |
| 90° (`R_CARRY`) | **0.8731** | `1.00/0.96/0.71/0.75/0.96/1.00` | 0.099 / 0.081 | 0.438 | 46.1° (J6) | +7.1° |

- **变化规律与物理解释**：0° → 90° 综合分单调上升 **`+0.0821`**（无中间奇异凹陷）。旋转前工具 z 轴竖直朝下，J7 轴线与世界 z 轴重合，绕世界 z 转动极容易（`yaw = 1.00`），但腕部构型贴近腕奇异区，线/角速度椭球细长（`iso = 0.48`，`κ_lin = 3.4`）、沿 z 轴力操纵性弱（`f_ins = 0.214`）。旋转 90° 后工具 z 轴转为水平（`-y`），腕部展开远离奇异，`iso` 提升 `+0.480`（`0.48 → 0.96`）、`ang +0.362`、`lin +0.285`、`f_ins` 翻倍（`0.214 → 0.438`）；代价是 J7 不再与孔轴同轴，绕孔轴转动需由腕部多关节耦合实现，因此 `yaw` 下降 `-0.252`（`1.00 → 0.75`）、`ins` 下降 `-0.133`（`0.85 → 0.71`）。
- **搬运后的退化**：从 `y = +0.28 m`（`LIFT_AFTER_ROT`）平移至 `y = -0.30 m`（螺母上方）时，基线姿态法兰仍朝向 `-y`（背离机器人基座方向），手臂在 `-y` 侧伸展加剧，导致 `iso` 从 `0.96` 跌回 `0.52–0.53`、J4 余量跌至 `25.7°–28.9°`，进而拖累插入段与 ±30° 搜索余量。

#### 3.5.3 四维候选优化评估

1. **抓取点、旋转方向与六角 60° 对称性**：
   - 改抓螺柱 `+y` 端（`y = 0.32 m`，`GRASP_OFFSET = -0.02 m`）并绕世界 x 旋转 `+90°` 使法兰在插入时朝向 `+y` 侧（内收而非外探）：`R0_posY_rotP90`（`tip_sign=+1`）认帽分达 **`0.9214`**（`+0.1307`，`iso +0.346`），插入三点均分 `0.9249`；保持工具系尖端方向 `tip_sign=-1` 与现有代码完全一致的 `flip180_posY_rotP90`（`rot_z(180°) @ R_GRASP` + `rot_x(+90°)`）认帽分 **`0.8762`**（`+0.0854`，`iso +0.309`），全程最小限位余量由 `25.7°` 增至 `33.3°`。
   - 仅利用正六边形 60° 周期对称性把插入姿态绕世界 z 偏置 `-60°`（`hex_yaw_-60deg`）：认帽分 **`0.8812`**（`+0.0905`），±30° 搜索最坏分由 `0.6729` 升至 `0.7672`（最小余量 `13.0° → 21.0°`）；而 `+120°`/`+180°` 退化至 `0.60`/`0.44`，`-120°` 不可达。
2. **过渡路径（`CARRY_Z` × 旋转位置）**：
   - 扫描 `CARRY_Z = 0.12–0.24 m` × 四种旋转位置（`grasp_xy` 原地、`midpoint_xy`、`nut_xy`、`interp_transit`）：**原地旋转（`grasp_xy`）在所有高度下严格最优**；在 `nut_xy` 或搬运途中插值旋转会在 45°–90° 处出现最低分凹陷（`0.752–0.763`）。
   - 保持原地旋转并将 `CARRY_Z` 从 `0.16 m` 提高到 **`0.24 m`**，旋转窗口最低分由 `0.7900` 提升至 **`0.8175`**（`+0.0275`），最小余量由 `32.8°` 增至 `38.8°`。
3. **插入起始点（`HOVER_Z`）**：
   - 扫描 `Z_CONTACT_EXPECTED + 15~65 mm`：`HOVER_Z` 从基线 `0.145 m`（`+35 mm`）微降至 **`0.135 m`**（`+25 mm`，仍高于 `PROBE_CLEAR_Z` 的 `+15 mm` 净空），`HOVER` 分由 `0.7687 → 0.7730`、余量 `25.7° → 26.3°`，增益较小（约 `+0.004`），仅作为次要微调。
4. **7-DoF 机械臂构型（零空间 / `refJntPos` / `SetNullSpaceObjectives`）**：
   - 保持笛卡尔 TCP 位姿不变（误差 `< 0.05 mm / 0.011°`），沿 7-DoF 自运动流形优化肘部 swivel 角：`HOVER` 可由 `0.7687 → 0.8384`（`+0.0697`，swivel `-6.5° → +34.0°`）、`CONTACT` `0.7864 → 0.8355`（`+0.0491`）、`SEATED` `0.7907 → 0.8348`（`+0.0440`）。
   - 提取可直接填入 Flexiv `MoveL refJntPos` / `SetNullSpacePosture` 的具体参考构型 `ref_opt_seated_posture = [-28.0, -63.0, 28.9, 123.5, -103.8, -25.5, -3.0]°`：在不改变任何笛卡尔路径的前提下，插入三点均分由 `0.7738 → 0.8362`，±30° 搜索最坏分由 `0.6737 → 0.7351`；配合力控阶段 `SetNullSpaceObjectives` 提高 `linear_manipulability` 与 `angular_manipulability` 权重，可直接缓解插入位 `iso`/`ins` 偏弱的问题。

#### 3.5.4 优化前后对比与权重敏感性检查

选取兼容工具系约定（`tip_sign = -1`）的组合方案：**抓取 `flip180_posY_rotP90`（`y = 0.32 m`，`rot_z(180°) @ R_GRASP`，原地旋转 `rot_x(+90°)`）+ 插入六角 `-60°` 偏置 + `CARRY_Z = 0.24 m` + `HOVER_Z = 0.135 m`（`+25 mm`）**，与基线 7 个关键点及 ±30° 搜索最坏工况逐项对比如下：

| 关键点 / 工况 | 基线综合分 | 优化后综合分 | Δscore | 最小限位余量（前 → 后） | 变化最大子指标 |
| --- | ---: | ---: | ---: | ---: | --- |
| `PREGRASP` | 0.7729 | **0.7557** | `-0.0172` | 30.5° → 33.3° | `ang -0.077` |
| `GRASP` | 0.7509 | **0.7499** | `-0.0010` | 27.5° → 35.6° | `margin +0.082` |
| `LIFT_BEFORE_ROT` | 0.7910 | **0.7848** | `-0.0063` | 33.0° → 34.7° | `ins -0.104` |
| `LIFT_AFTER_ROT` | 0.8727 | **0.8168** | `-0.0559` | 45.3° → 38.4° | `iso -0.404` |
| `HOVER` | 0.7687 | **0.8545** | **`+0.0858`** | 25.7° → **55.4°** | `margin +0.144` |
| `CONTACT` | 0.7864 | **0.8541** | **`+0.0677`** | 28.2° → **57.7°** | `lin +0.114` |
| `SEATED` | 0.7907 | **0.8535** | **`+0.0628`** | 28.9° → **58.9°** | `ins +0.113` |
| **CONTACT ±30° 最坏** | 0.6651 | **0.8168** | **`+0.1517`** | 12.2° → **40.8°** | — |
| **SEATED ±30° 最坏** | 0.6729 | **0.8171** | **`+0.1442`** | 13.0° → **40.8°** | — |

- **取舍与落地路径**：优化以极小幅度的抓取/抬升位回落（`-0.001 ~ -0.017`，且最小限位余量反而由 `25.7°` 提升到全程 `≥ 33.3°`）换取核心力控插入区（`HOVER`/`CONTACT`/`SEATED`）`+0.063 ~ +0.086`、以及 ±30° 搜索最坏工况 **`+0.144 ~ +0.152`** 的显著提升，最小关节余量翻倍以上。实际向 Part 2 迁移时遵循“先零侵入、后几何调整、逐项桥接回归”的原则：优先在桥接上验证仅改 `MoveL refJntPos` / `SetNullSpacePosture`（`ref_opt_seated_posture`）+ `CARRY_Z = 0.24 m`，再回归 `-60°` 插入角与 `flip180_posY_rotP90` 组合；在未完成桥接实跑回归前，不修改 Part 2 已验收的 `config.py` 参数。
- **权重敏感性检查**：对 6 个子指标权重分别施加 `±0.05` 单权重扰动（共 12 组），候选方案名次 `R0_posY_rotP90 > hex_yaw_-60deg > flip180_posY_rotP90 > combined_optimized > baseline` 出现 **0 次排名翻转**，证明优化结论不依赖特定权重微调。

#### 3.5.5 离线模型与实跑基线交叉验证

将 3.5.1–3.5.2 的离线 IK 预测直接对照 3.3.1 的完整基线实录（`out/baseline_seed1/summary.md`、`assembly_20261130_022943.log`），二者在物理趋势与最坏工况上高度吻合：

- **90° 旋转前后效应**：离线模型预测综合分提升 `+0.0821`（`0.7910 → 0.8731`，`iso +0.480`、`lin +0.285`、`ang +0.362`、`yaw -0.252`、`ins -0.133`）；实跑同 TCP 位置（`tcp_pos_delta = 0.002 m`）测得综合分提升 `+0.0558`（`0.8186 → 0.8744`，`iso +0.362`、`lin +0.256`、`ang +0.211`、`yaw -0.218`、`ins -0.075`、`margin 1.0 → 1.0`），全部 6 个子指标增减方向与相对幅值顺序完全一致。
- **插入段最坏工况**：离线扫描预测插入段在 `+30°` yaw 极端角处跌至 `0.6651–0.6729`、J4 余量收窄至 `12.2°–13.0°`；实跑基线寻孔在 `yaw = 28.25°` 附近入孔（`score_min` 出现在 `t = 326.786 s`、相对 `R_CARRY` 偏航 `+30.18°`），实测全程最低分 **`0.6904`**、J4 最小余量 **`13.39°`**，准确验证了离线模型对插入段薄弱关节（J4）与极端偏航角退化的定位。

### 3.6 完成情况

| 题目要求 | 状态 | 说明 |
| --- | --- | --- |
| 1 kHz 采集 + 持久化 | 已完成 | `GravMujocoBridge` 同步 2 kHz 物理步 `record_step()` + `write_1khz()` 抽取至精确 `1000.0 Hz` 仿真时间 + RDK 并行采集，`test_capture.py` 11/11 通过；完整基线示例交付在 `docs/part3_example/`（`61,153` 样本、`sim_rate_hz = 1000.0 Hz`、`missed_slots = 0`、`error = None`） |
| 事后分析脚本 | 已完成 | `scripts/analyze_recording.py` 含采样质量、六阶段切分、`--log` 回填、双通道对比、90° 前后与 `--compare`，`test_analyze_recording.py` 全通过，完整基线报告输出在 `out/baseline_seed1/` |
| 实时监控界面 | 已完成 | `scripts/monitor_recording.py` + `scripts/monitor_ui.html`（replay/live 双模式），`test_monitor_ui.py` 8/8 与 JS 语法检查通过；Windows 浏览器实拍截图已保存至 `docs/screenshots/carry.png` |
| 构型分析与优化 | 已完成 | `manipulability.py` + `evaluate_config_candidates.py` 产出 7 关键点基线、90° 物理机制、四维候选表、组合优化前后对比、权重敏感性检验及实跑基线交叉验证（`test_manipulability.py` 8/8、`test_evaluate_candidates.py` 4/4 通过）；为保持 Part 2 已冻结的 `config.py` 不变，优化参数的实机回归迁移延后处理 |
