from __future__ import annotations

import math

import numpy as np

from .geometry import rot_x

# 工具
TOOL_NAME = "grav_tcp"  # 工具名
TCP_Z = 0.196  # TCP 到法兰的距离 (m)
TOOL_MASS = 1.3  # 质量 (kg)
TOOL_COM = [0.0, 0.0, 0.057]  # 质心 (m)
TOOL_INERTIA = [3e-3, 3e-3, 1e-3, 0.0, 0.0, 0.0]  # 惯量 (kg*m^2)

# 夹爪与螺柱
GRIPPER_MAX_WIDTH = 0.10  # 最大张开宽度 (m)
GRIPPER_GRIP_WIDTH = 0.0205  # 抓取闭合宽度 (m)
GRIPPER_VEL = 0.06  # 开合速度 (m/s)
BOLT_BODY = "hex_bolt"  # 场景中螺柱 body 名

# 抓取几何
BOLT_CENTER = np.array([0.40, 0.30, 0.009])  # 螺柱中心名义位置 (m)
BOLT_HALF_LEN = 0.04  # 螺柱半长 (m)
GRASP_OFFSET = 0.02  # 抓取点偏离中心的距离 (m)
BOLT_AXIS_AT_GRASP = np.array([0.0, -1.0, 0.0])  # 抓取时螺柱轴线方向
TCP_GRASP = BOLT_CENTER + GRASP_OFFSET * BOLT_AXIS_AT_GRASP  # 抓取点 (m)
TIP_FROM_TCP = BOLT_HALF_LEN + GRASP_OFFSET  # 螺柱尖端到 TCP 的距离 (m)

# 螺母几何
NUT_NOMINAL_XY = np.array([0.45, -0.30])  # 孔中心名义 xy (m)
NUT_TOP_Z = 0.05  # 螺母顶面高度 (m)
BLOCK_TOP_Z = 0.04  # 底座块顶面高度 (m)
Z_CONTACT_EXPECTED = NUT_TOP_Z + TIP_FROM_TCP  # 碰到顶面时 TCP 高度
Z_SEATED_EXPECTED = BLOCK_TOP_Z + TIP_FROM_TCP  # 插到底时 TCP 高度

# 姿态
R_GRASP = np.array([[0.0, -1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, -1.0]])  # 抓取姿态
R_CARRY = rot_x(-math.pi / 2.0) @ R_GRASP  # 搬运与插入姿态 (螺柱竖直)

# 路径高度 (TCP z, m)
PREGRASP_Z = 0.12  # 预抓取高度
CARRY_Z = 0.16  # 抬升后转姿态的高度
HOVER_Z = Z_CONTACT_EXPECTED + 0.035  # 螺母上方悬停高度
PROBE_Z = NUT_TOP_Z - 0.005 + TIP_FROM_TCP  # 侧向探测高度
PROBE_CLEAR_Z = Z_CONTACT_EXPECTED + 0.015  # 探测间换位高度

# 通用循环与保护
LOOP_DT = 0.02  # 力控循环周期 (s)
WALL_PER_SIM_CAP = 40.0  # 墙钟时间与仿真时间的最大倍数
FORCE_ABORT_N = 20.0  # 接触力中止阈值 (N)
SETTLE_SIM_S = 1.5  # 测基线前的稳定时间 (s)
BASELINE_SIM_S = 1.0  # 基线平均窗口 (s)

# locate: 侧向接触探测
PROBE_START_OFFSET = 0.032  # 探测起点距孔中心 (m)
PROBE_CARROT = 0.003  # 目标点领先当前位置的距离 (m)
PROBE_VEL = 0.005  # 最大推进速度 (m/s)
PROBE_PUSH_N = 1.0  # 判定接触的推力 (N)
PROBE_MAX_TRAVEL = 0.022  # 最大行程 (m)
PROBE_K_SCALE = (0.4, 0.4, 1.0, 1.0, 1.0, 1.0)  # 刚度缩放
PROBE_TIMEOUT_SIM = 30.0  # 超时 (仿真 s)
PROBE_H_RANGE = (0.018, 0.026)  # 半宽合理范围 (m)

# insert: 下降到顶面
DESCENT_VEL = 0.01  # 下降速度 (m/s)
DESCENT_WARMUP_SIM_S = 2.0  # 起步后忽略接触判定的时间 (s)
DESCENT_TIMEOUT_SIM = 40.0  # 超时 (仿真 s)
CONTACT_N = 1.0  # 顶面接触力阈值 (N)
CONTACT_Z_TOLERANCE = 0.004  # 接触高度允许偏差 (m)

# insert: yaw 搜索找孔
SEARCH_PRESS_N = 3.0  # 下压力 (N)
SEARCH_K_SCALE = (0.5, 0.5, 1.0, 1.0, 1.0, 1.0)  # 刚度缩放
SEARCH_YAW_LIMIT = math.radians(30.0)  # 搜索范围 ±
SEARCH_YAW_RATE = 0.08  # 最大角速度 (rad/s)
SEARCH_YAW_CARROT = math.radians(2.0)  # 目标 yaw 领先量
SEARCH_DITHER_RADIUS = 0.0003  # xy 抖动半径 (m)
SEARCH_DITHER_YAW_PERIOD = math.radians(10.0)  # 抖动转一圈对应的 yaw
SEARCH_MAX_REVERSALS = 5  # 最多反转次数
SEARCH_TIMEOUT_SIM = 200.0  # 超时 (仿真 s)
DROP_DETECT_M = 0.001  # 判定入孔的下沉量 (m)

# insert: 下压认帽
SEAT_PRESS_N = 6.0  # 下压力 (N)
SEAT_K_SCALE = (0.3, 0.3, 1.0, 0.3, 0.3, 0.2)  # 刚度缩放
SEAT_DEPTH_M = 0.0095  # 认帽最小深度 (m)
SEAT_Z_TOLERANCE = 0.002  # TCP 高度允许偏差 (m),带残余角度入孔会多沉约 0.5 mm
SEAT_STILL_SIM_S = 1.0  # TCP 高度不变多久算静止 (s), 与失速判据共用 JAM_WINDOW_S

# 恢复与安全限制
# locate 加 insert 的重试次数不在这里: 见 run_assembly.py --attempts
WORKSPACE_MIN = np.array([0.25, -0.50, 0.005])  # 工作空间下限 (m)
WORKSPACE_MAX = np.array([0.65, 0.50, 0.40])  # 工作空间上限 (m)
RECONNECT_WAIT_S = 30.0  # 等待重连的最长时间 (s)
MODE_SETTLE_S = 0.2  # 切换模式后的等待时间 (s)
RETREAT_DISTANCE = 0.08  # release 后侧向退出距离 (m), 仅 RELEASE_LATERAL_RETREAT=True 时使用

# ===========================================================================
# A. 卡滞恢复阶梯 (stages._seat + assembly/recovery.py)
#
# 失速判据改为"滑窗内 z 下沉量"，不再用瞬时速度: 接触时 tcp_vel 噪声大,
# 用瞬时量做门限会让"停住"反复触发、反复打断恢复动作。
# 恢复动作按侵入程度递增，每级有独立预算，失败才升级，最后一级失败即判卡死。
# ===========================================================================
JAM_WINDOW_S = 1.0  # 失速检测滑窗 (仿真 s)
JAM_PROGRESS_M = 0.0001  # 窗口内小于该下沉量视为没有进展 (m)

JAM_L1_RETREAT_M = 0.0005  # L1: 原姿态微退再进, 破静摩擦 (m)
JAM_L1_TRIES = 3  # L1 最多尝试次数

JAM_L2_WIGGLE_RAD = math.radians(3.0)  # L2: 绕孔轴摆动幅度
JAM_L2_WIGGLE_PERIOD_S = 4.0  # L2: 摆动周期 (s)
JAM_L2_WIGGLE_CYCLES = 3  # L2: 摆动周期数上限
JAM_L2_PRESS_N = 4.0  # L2: 摆动的下压力, 必须 < SEAT_PRESS_N, 压力越大摩擦越锁死

JAM_L3_LIFT_M = 0.004  # L3: 抬离顶面高度 (m)
JAM_L3_YAW_LIMIT = math.radians(8.0)  # L3: 重进时相对上次 yaw 的最大偏移
JAM_L3_DESCENT_VEL = 0.005  # L3: 重进下降速度 (m/s)

JAM_LEVEL_TIMEOUT_S = 12.0  # 单级仿真时间预算 (s)
JAM_TOTAL_TIMEOUT_S = 45.0  # 认帽阶段总预算 (仿真 s): 正常下压加全部恢复动作

# ===========================================================================
# B. 接触力分层限制 (session.begin_cart)
#
# 控制器层用 SetMaxContactWrench。RDK 语义是"控制器调节输出使接触力/力矩保持在
# 设定值以下"(限幅), 不是超限触发中止, 所以设在工作包络之上不会影响 yaw 搜索。
# 取值 = 保险没有参与的正常运行中各轴 max(p99, f_max) 的最大值 * ENVELOPE_MARGIN,
# 再向上保留 1 位小数。排除所有 1.8 N 旧限幅下的 envelope, 因为横向峰值被削过,
# 例如 20261129_111252 的 fx 峰值正好停在 1.8 N。聚合 6 个未限幅基线、5.6 N 下
# 3 次运行和最终限幅下 4 次运行的包络后为 [3.2, 5.7, 13.1, 2.1, 1.2, 2.0]。
# 注意: 任一转动轴启用 moment control 时该限幅无法启用 (本任务只用 z 轴力控)。
# ===========================================================================
MAX_CONTACT_WRENCH = [3.2, 5.7, 13.1, 2.1, 1.2, 2.0]  # [fx, fy, fz, mx, my, mz] N / Nm
ENVELOPE_MARGIN = 1.5  # 取值 = max(p99, f_max) × 该倍率
ENVELOPE_MIN_MARGIN_OK = 1.2  # 低于该倍率视为配置过紧, 校准脚本报错

# ===========================================================================
# C. 故障分类与恢复 (session.recover_fault)
#
# 依据 OperationalStatus 与 event_log() 分类, 不再"一律 ClearFault 重试到成功"。
# 未识别状态默认按不可自动恢复处理。
# ===========================================================================
CLEAR_FAULT_TIMEOUT_MINOR_S = 3  # 次要故障单次清除超时 (s)
CLEAR_FAULT_TIMEOUT_CRITICAL_S = 30  # 严重故障单次清除超时 (s)
CLEAR_FAULT_CONNECT_ATTEMPTS = 5  # connect() 阶段最多清除次数, 覆盖重启桥接后的多次超时
CLEAR_FAULT_CONNECT_TIMEOUT_S = 10  # connect() 阶段每次清除的超时 (s)
CLEAR_FAULT_CONNECT_RETRY_GAP_S = 3  # connect() 阶段两次清除之间的间隔 (s)
CLEAR_FAULT_MAX_REPEAT = 2  # 同一阶段内同类故障重复出现上限, 超过即放弃
ESTOP_WAIT_S = 30.0  # 等待急停释放的最长时间 (s)
REDUCED_VELOCITY_SCALE = 0.3  # 进入 reduced state 后继续执行时的速度缩放
ENABLE_WAIT_S = 60.0  # Enable 后等待 operational 的最长时间 (s)
EVENT_LOG_TAIL = 5  # 恢复失败时写入日志的最近事件条数

# ===========================================================================
# D. 释放与退出 + 终态判定 (stages.release)
#
# 顺序: detach -> 校验 weld 已解除 -> 开爪 -> 直上退出 -> 称重确认螺柱已脱手。
# 直上的依据: 开度 100 mm 时单侧指尖距轴线约 50 mm, 对螺柱的横向净空
# (0.10-0.018)/2 = 41 mm, 不接触;
# 侧退会在螺母顶面上方横扫, 开度未到位时会把侧向力加在刚认帽的螺柱上。
# ===========================================================================
RELEASE_LATERAL_RETREAT = False  # True 时回到"先侧退 RETREAT_DISTANCE 再上抬"
RELEASE_EXIT_M = 0.08  # 直上退出距离 (m)
RELEASE_HOLD_S = 1.5  # 退出后静止称重的时间 (s)
WEIGHT_SETTLE_MIN_S = 3.0  # 称重前固定静置的最短仿真时间 (s)
WEIGHT_MAX_WAIT_S = 10.0  # 等待力读数稳定的总仿真时间上限 (s)
WEIGHT_STD_MAX_N = 0.3  # 称重窗口 fz 标准差上限 (N), 覆盖安静状态实测最大值
BOLT_MASS_KG = 0.175  # 螺柱质量, 从 MuJoCo model.body_mass 读取, 不要手算
BOLT_WEIGHT_N = BOLT_MASS_KG * 9.81  # 螺柱重量 (N), 约 1.7
# 称重判据的上下限不对称。螺柱只会增加重量, 差值不够就是没有完全脱手, 所以下限取紧;
# 差值偏大不可能是螺柱造成的, 只能是力估计的偏置。旧判据下松手退出实测差值 1.58 到 2.62 N
# (seed 1 到 3), 原来的上限 W+TOL 把其中两次成功的释放判成了失败, 所以上限放宽到两倍螺柱重量;
# 稳定窗修正后终版 |Δfz| 为 1.675 到 1.682 N (seed 1 到 4)。
BOLT_WEIGHT_TOL_N = 0.6  # 称重判据下限容差 (N): |Δfz| 至少要达到 W-TOL
RELEASE_STEP_MAX_N = 2.0 * BOLT_WEIGHT_N  # 称重判据上限 (N): |Δfz| 超过两倍螺柱重量就不是螺柱造成的
VERIFY_WEIGHT_ENABLED = True  # 默认开启称重判定
