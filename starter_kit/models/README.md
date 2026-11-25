# models

笔试题仿真环境的数模与场景文件。

```
models/
  mjcf/
    scene_table.xml     工作台：桌面、底座、六角螺柱、六角螺母
    grav_gn01.xml       Flexiv GN01 夹爪
    flexiv_rizon4.xml   Rizon 4 入口，加载时被替换为生成版本
  hex_bolt.stl          六角螺柱
  hex_nut.stl           六角螺母
  third_party/          上游仓库，不要改
    mujoco_menagerie/flexiv_rizon4/
    flexiv_description/meshes/Grav/
  generated/            运行时生成，可删
```

## 数模

两个网格轴向 +Z，几何居中在原点，场景用 `euler` 摆到需要的朝向。

| 文件 | 尺寸 |
| --- | --- |
| `hex_bolt.stl` | 对边 18mm，长 80mm，正六边形截面 |
| `hex_nut.stl` | 外对边 24mm，内孔对边 19mm，厚 10mm |

螺柱与螺母内孔单边间隙 0.5mm，60° 周期对称，插入前要对齐角度。

## 场景布局

`scene_table.xml` 里：

- 桌面 1m×1m，台面在 z=0；机器人基座位于世界原点，即桌面 -X 侧边缘中点，朝向 +X。
- `hex_bolt` 是自由体，绕 X 转 90° 后横放在桌面上（长轴沿 Y），可被抓取。
- `workpiece` 底座固定在桌面上，`hex_nut` 是它的子 body，孔轴竖直朝上。

碰撞分组用位掩码控制：

| 对象 | contype | conaffinity | 效果 |
| --- | --- | --- | --- |
| 地面、桌面、底座、螺母碰撞体 | 1 | 3 | 与夹爪、螺柱都碰 |
| 夹爪指尖 | 1 | 1 | 只与场景碰 |
| `bolt` | 2 | 2 | 与场景碰，不与夹爪碰 |
| `nut_visual` | 0 | 0 | 纯视觉，不参与碰撞 |

螺柱不与夹爪做接触，抓取由 weld 约束完成，不依赖摩擦参数。

螺母碰撞体是 6 块薄板 box 拼的中空六边形（内切对边 19mm），视觉才用 STL 网格，这样孔壁才有真实接触面。

## 螺母随机化

`hex_example/build_scene.py` 的 `randomize_nut_pose()` 只改写 `<body name="hex_nut">` 的 `pos` 与 `euler`：XY 在标称位姿 ±2mm 圆盘内随机，Rz 随机决定六角朝向。`nut_visual` 和 `nut_col_*` 都在这个 body 的坐标系下，会自动跟随。

## generated

启动时由 `hex_example/build_scene.py` 写出，也可以手动生成：

```bash
python3 hex_example/build_scene.py
```

| 文件 | 内容 |
| --- | --- |
| `flexiv_rizon4_torque.xml` | Rizon 4 改为力矩控制，步长 1ms |
| `flexiv_rizon4_torque_gn01.xml` | 上一步基础上装 GN01 夹爪 |
| `scene_torque_gn01.xml` | 最终场景，含 `grasp_hex_bolt` weld 约束（默认未激活） |

## 上游来源

| 路径 | 来源 |
| --- | --- |
| `third_party/mujoco_menagerie` | [google-deepmind/mujoco_menagerie](https://github.com/google-deepmind/mujoco_menagerie)（`flexiv_rizon4`） |
| `third_party/flexiv_description` | [flexivrobotics/flexiv_description](https://github.com/flexivrobotics/flexiv_description)（`meshes/Grav`） |
