# 环境搭建笔记 (Part 1)

## 环境

| 项 | 值 |
| --- | --- |
| 系统 | WSL2 Ubuntu 22.04, Python 3.10.12 |
| 虚拟环境 | `~/flexiv-mujoco/.venv` (pip 通过 get-pip.py 安装, 镜像: 清华 TUNA) |
| MuJoCo | 3.17.0 |
| flexivrdk | 1.9.3 (`flexivrdk.__version__` 显示 1.9.2, 是包内写死的版本号, pip 版本为准) |
| flexivsimplugin | 1.3.0 |
| Elements Studio | v3.11.2, 解压在 `FlexivElementsStudio/`, 已切到 External 物理引擎 |
| 机器人 | Rizon 4, 仿真序列号 `Rizon4-1fNpx0` (Studio 随机生成, 每次新建仿真机器人会变) |

`flexiv_description` 未单独克隆: Starter Kit 的 `models/third_party/flexiv_description/meshes/Grav` 已带夹爪网格, 桥接代码引用的就是这份。

## 每次启动的顺序

1. 终端 0: `bash ~/flexiv-mujoco/run_studio.sh` (Studio, 经 WSLg 显示)
2. Studio 中: Settings -> Remote Mode -> Ethernet -> 启用 RDK (Standard); 机器人切到自动/远程模式 (只需首次)
3. 终端 A (桥接):
   ```bash
   source ~/flexiv-mujoco/.venv/bin/activate
   cd ~/flexiv-mujoco/starter_kit
   python3 hex_example/run_bridge.py Rizon4-1fNpx0 --seed 1
   ```
   若 Studio 没握手成功, 在 Studio 里把 Connect 关闭再打开一次。
4. 终端 B (自检): `python3 check_env.py Rizon4-1fNpx0 --move`, 输出 `PASSED` 即可。

## 踩过的坑

- 序列号必须是完整的 `Rizon4-xxxxxx`, 写成 `Rizon4` 会报 `Format of the provided robot serial number is invalid`。
- 序列号在界面上没有明显标签, 可从 Studio 日志 `FlexivElementsStudio/log/` 里找: 搜 `SN for simulator`, 或 DDK topic 名 `Rizon4_xxxxxx`。
- 报 `Failed to connect to [Rizon4-...]`: 不是网卡问题 (换 whitelist 无效), 是 Studio 里没启用 RDK 远程模式 (日志有 `did not enable external interface`)。
- Studio 启动日志有 `sched_setscheduler failed`, 是没有 sudo 实时调度权限, 不影响连接; 若 1kHz 控制抖动明显再处理。
- 用官方 `setup_FlexivElements.sh` 会把 sudo 密码明文写进 `run_FlexivElements.sh`, 所以改用自己的 `run_studio.sh`。
- WSL 里 pip 下载 GitHub / PyPI 较慢, 走本机 Clash 代理 (127.0.0.1:7897), pip 已配置清华镜像。

## 数据流与模块职责 (写报告用)

```
Task process (你的装配代码)
   | RDK (flexivrdk.Robot): 运动指令 / 读状态 / DOUT 控夹爪
   v
Elements Studio  (RobotControlApp: 运动控制/规划/安全, 1kHz; FlexivSimulation external: 仅做通信壳)
   ^ target_drives (关节力矩)             | SimRobotStates (q, dq)
   | flexivsimplugin (UserNode)           v
MuJoCo bridge (run_bridge.py / rizon_mujoco_bridge.py, 物理 2000Hz)
   | Unix socket IPC (bridge_ipc.py): attach/detach 螺柱 weld
   v
Task process 通过 sim_comm.SimBridgeClient 固定/释放螺柱
```

- `hex_example/build_scene.py`: 拼装场景, 给 Rizon4 做力矩化改造, 按种子随机化螺母位姿。
- `rizon_mujoco_bridge.py`: 每个物理步把 MuJoCo 的 q/dq 发给 Studio, 收 Studio 算出的关节力矩写进 motor。控制律在 Studio 里, MuJoCo 只做被控对象。
- `armgripper_mujoco_bridge.py`: GN01 夹爪; 开合由 RDK 的 DOUT 上升沿解码, 螺柱固定由 weld 约束。
- `check_env.py`: 验证 IPC、RDK 连接、状态读取、MoveL。

## 螺母随机化验证 (seed 0..7, 用 build_scene 生成, 基座系相对名义点 (0.45, -0.30, 0.045))

| seed | dx (mm) | dy (mm) | 半径 (mm) | Rz (deg) | Rz mod 60 |
| --- | --- | --- | --- | --- | --- |
| 0 | 0.092 | -1.836 | 1.838 | 151.41 | 31.41 |
| 1 | 0.421 | -0.600 | 0.733 | -85.04 | 34.96 |
| 2 | 1.851 | -0.630 | 1.955 | 20.36 | 20.36 |
| 3 | -0.938 | -0.268 | 0.976 | 133.18 | 13.18 |
| 4 | 0.775 | 0.587 | 0.972 | 142.58 | 22.58 |
| 5 | -0.081 | -1.576 | 1.578 | -73.73 | 46.27 |
| 6 | 0.778 | -1.602 | 1.781 | 174.61 | 54.61 |
| 7 | 0.664 | 0.924 | 1.138 | -125.66 | 54.34 |

- 半径均 <= 2 mm, Rz 在 0..360 度内变化; 同一种子 (seed 1 重复生成) 结果完全一致, 可复现。
- Rz 对 60 度取模后各不相同, 插入前必须按实际孔向对齐。
