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
