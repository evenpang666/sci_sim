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

## 按键

| 控件 | 功能 |
|---|---|
| Left Stick X/Y | 在当前坐标系中平移 EEF X/Y |
| LT / RT | EEF 下降 / 上升 |
| Right Stick X/Y | Yaw / Pitch |
| D-pad Left / Right | Roll |
| X / Y | 选择左臂 / 右臂 |
| LB / RB | 当前夹爪闭合 / 打开 |
| A | 暂停、普通、精细状态循环 |
| B | 回到上一个标记点 |
| Back | 保存标记点 |
| Start | 将目标重新对齐到当前实际 EEF |
| Esc 或 Back+Start | 紧急暂停 |

Guide 键不使用。关闭 SAPIEN viewer 或按 Ctrl-C 结束会话。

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
