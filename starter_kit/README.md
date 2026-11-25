# Starter Kit

本目录是笔试题的仿真环境：场景、桥接、夹爪接口、环境自检脚本。任务逻辑不在其中。

## 目录内容

| 目录 / 文件 | 作用 |
| --- | --- |
| `models/mjcf/scene_table.xml` | 工作台场景：桌面、底座、六角螺柱、六角螺母 |
| `models/mjcf/grav_gn01.xml` | Flexiv GN01 夹爪 MJCF |
| `models/hex_bolt.stl` / `models/hex_nut.stl` | 六角螺柱 / 六角螺母数模 |
| `models/third_party/...` | Rizon 4 MJCF（DeepMind Menagerie）与 Grav 网格 |
| `sim_bridges/rizon_mujoco_bridge.py` | MuJoCo 与 Elements Studio 的桥接，按力矩闭环 |
| `sim_bridges/armgripper_mujoco_bridge.py` | 夹爪 weld 控制：`attach_to_gripper()` / `detach_from_gripper()` |
| `sim_bridges/bridge_ipc.py` | 桥接进程与任务进程之间的 Unix socket 通信 |
| `sim_bridges/build_rizon_gn01.py` | 把 GN01 夹爪装到 Rizon 4 法兰 |
| `hex_example/build_scene.py` | 装配工作台场景、对 Rizon 4 做力矩化改造、随机化螺母位姿 |
| `hex_example/run_bridge.py` | 启动桥接进程，与 Elements Studio 握手 |
| `sim_comm.py` | 任务侧通信客户端 `SimBridgeClient`，用于把螺柱固定到夹爪 |
| `check_env.py` | 环境自检，验证桥接与 RDK 连接 |
| `requirements.txt` | 依赖 |

## 关于 `[robot_sn]`

命令和代码里的 `[robot_sn]` 是仿真机械臂序列号，格式 `Rizon4-xxxxxx`，在 Elements Studio 中查看仿真机械臂即可得到。

## 使用

**1. 安装依赖**

```bash
pip install -r requirements.txt
```

**2. 启动桥接（终端 A）**

```bash
python3 hex_example/run_bridge.py [robot_sn]
```

Elements Studio 侧怎么接外部物理引擎、怎么握手，见 [flexivsimplugin](https://github.com/flexivrobotics/flexiv_sim_plugin) 的 README。

**3. 环境自检（终端 B）**

```bash
python3 check_env.py [robot_sn]
python3 check_env.py [robot_sn] --move   # 额外验证能发运动指令
```

输出 `PASSED — 环境已就绪` 即通过。

## 螺母位姿随机化

`build_scene.randomize_nut_pose` 在标称位姿附近随机：

- **XY 位置**：±2mm（`NUT_XY_RADIUS_M = 0.002`）
- **Rz**：绕孔轴随机，六角朝向随机

启动时 `run_bridge.py --seed <N>` 按种子生效，换种子就换一组位姿。

要运行中重新随机，得自己扩展 `bridge_ipc.py` 的指令集。

## 夹爪

夹爪开合与螺柱固定分开控制。

### 开合：RDK 数字输出

GN01 开合走 RDK 的 `SetDigitalOutputs`，桥接层按下表解码成目标开度，手指以 0.06 m/s 运动到位。

| 信号 | 含义 |
| --- | --- |
| `DOUT[0]` 上升沿 | 张开，目标开度 100mm |
| `DOUT[1]` 上升沿 | 闭合，目标开度 0mm |
| `DOUT[2]` 有效时 | `DOUT[3:11]` 为 8 位开度值，n/255 × 100mm |

上升沿触发，再次闭合前要先把该位拉低。

```python
robot.SetDigitalOutputs({0: False, 1: True})   # 闭合
robot.SetDigitalOutputs({0: True, 1: False})   # 张开
```

### 固定：weld 约束（仅仿真）

手指闭合不会真的夹住螺柱，仿真里靠摩擦抓取不可靠。抓取靠 weld 等式约束：记下螺柱与夹爪的相对位姿后激活约束，螺柱就跟随法兰运动。

```python
from sim_comm import SimBridgeClient

sim = SimBridgeClient("[robot_sn]")     # 与 run_bridge.py 用同一个序列号
sim.attach_to_gripper("hex_bolt")        # 固定
sim.detach_from_gripper("hex_bolt")      # 解除
print(sim.attached_bodies())             # 当前被固定的物体
```

顺序：闭合夹爪 → 等手指到位 → `attach`。任务结束先 `detach` 再张开，否则 weld 约束一直生效。

螺柱与螺母的接触力经法兰传到 `robot.states()` 的六维力。夹持界面没有力模型，仿真里不会打滑或掉件。
