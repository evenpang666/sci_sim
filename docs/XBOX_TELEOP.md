# Xbox EEF 遥操作与资产诊断

Sci-Sim 提供 `sci-sim xbox`（`sci-sim teleop` 的别名）用于在现有任务场景中手动检查机械臂末端、仪器碰撞和操作点。

## 安装和检测

在仿真环境中额外安装 SDL/pygame 输入依赖：

```bash
uv pip install --python .venv/bin/python -e '.[sim,planning,teleop]'
.venv/bin/python -m sci_sim xbox --probe
```

`--probe` 不加载 SAPIEN，只列出 SDL 检测到的手柄、轴、按键和 Hat。不同 Linux 驱动可能把 D-pad 报告为 Hat 或 Axes；运行时优先使用 Hat。

## 启动

```bash
.venv/bin/python -m sci_sim xbox \
  --task thermal_cycler \
  --robot ur7e \
  --layout single \
  --arm left \
  --frame station \
  --collision-policy report \
  --record outputs/teleop/thermal_42
```

默认启动在暂停状态。A 键按边沿循环切换：

```text
暂停 → 普通控制 → 精细控制 → 暂停
```

精细控制的平移和旋转速度为普通控制的 0.1 倍。启动阶段会校准摇杆中心，默认进入死区为 0.05、退出死区为 0.04，可覆盖约 0.02 的静止漂移。

夹爪不是二值跳变：LB 按住时持续向闭合方向运动，RB 按住时持续向张开方向运动，
松开后保持当前开合位置；同时按下 LB 和 RB 时保持不动。普通模式下完整行程约需
1 秒，精细模式下夹爪速度降为普通模式的 0.1 倍。

## 按键

| 控件 | 功能 |
|---|---|
| Left Stick X/Y | 在当前坐标系中平移 EEF X/Y |
| LT / RT | EEF 下降 / 上升 |
| Right Stick X/Y | Yaw / Pitch |
| D-pad Left / Right | Roll |
| X / Y | 选择左臂 / 右臂 |
| LB / RB | 按住后让当前夹爪逐步闭合 / 张开，松开后保持当前位置 |
| A | 暂停、普通、精细状态循环 |
| B | 回到上一个标记点 |
| Back | 保存标记点 |
| Start | 将目标重新对齐到当前实际 EEF |
| Right Stick Click（RS）或键盘 C | 循环切换视图 |
| Esc 或 Back+Start | 紧急暂停 |

RS 或 C 按键按以下顺序循环：

```text
贴图 → 碰撞体积 → 贴图+碰撞体积 → 贴图
```

碰撞层显示当前 SAPIEN/PhysX 实际加载的碰撞形状；机器人碰撞体使用半透明蓝色，
场景资产使用半透明橙色，运动中的 link 会跟随真实物理姿态更新。该切换不改变物理
碰撞、任务状态或 EEF 控制目标。Guide 键不使用。关闭 SAPIEN viewer 或按 Ctrl-C
结束会话。

## 记录和碰撞策略

`--collision-policy report` 是默认值：碰撞不会退出会话，但会在终端报告，并在传入 `--record` 时写入 `collisions.jsonl`。明显碰撞可以用 `stop` 自动暂停；`ignore` 只关闭碰撞报告。

记录目录包含：

```text
session.json
waypoints.json
collisions.jsonl
```

当前不保存连续摇杆轨迹，也不自动导出 LeRobot 数据。碰撞事件包含碰撞对象对、接触数量、冲量/力近似、当前 EEF 状态和任务状态，适合资产诊断。

任务状态机仍然运行并显示 `phase`、成功、失败和失败原因，但交互式 Xbox 会话不会因为任务失败自动结束。`demo`、`collect` 和其他现有命令仍保留 benchmark 的原有终止行为。
