# LubanCat-4 验证证据（2026-12-16）

**导向槽更新说明：** 本页表格及根目录 JSON 是加浅槽前的历史基线。当前证据使用 [guided_nest/summary.json](guided_nest/summary.json)，限制见 [浅槽测试座报告](../../../../../../../docs/LUBANCAT4_TEST_NEST.md)。31 例探索性落板仍有失败，未作为可靠自动归中验收。

**本地工程评审结论：SHIP WITH NOTES。精确 V1R2 外观验收：NO-SHIP。完整机器人专家执行：未执行。**

这里的通过只覆盖所列范围。官方旧 STEP 与底面 DXF 的版本一致性、器件实装和 CAD 衍生资产再分发许可仍未确认；不能将当前模型称为已精确匹配 V1R2 的最终资产。

| 范围 | 本次结果 | 证据与限制 |
| --- | --- | --- |
| 视觉加载、尺度、资源闭包 | PCB 85 × 56 × 1.6 mm；三份 GLB 264,269 三角面，整套加载任务 275,219（不含机器人/桌子）；双面各 4096²。 | [运行报告](runtime_report.json)，[Blender 报告](blender_report.json)；非逐器件 V1R2 外观验收。 |
| 静置 | 源托盘和独立工作台各先稳定 1 秒，再测量 10 秒；本次记录最大漂移与转角为 0，通过 ≤1 mm、≤1° 目标。 | 真实动态板卡、独立碰撞与实际支撑接触。测试台为原创开口支撑环；不是机器人转移验证。 |
| 板卡抓取释放 | 接触探针实际抬升 24.778 mm 后放回并释放。 | [局部动作报告](contact_report.json)；3 × 2 × 1.4 mm 理想运动学夹持垫，摩擦估计，未验证 UR7e 夹爪可达性。 |
| 供电与 USB 插拔 | 两者均完成实际夹持、插入、释放、重新夹持与拔出；释放后各 10 秒/2400 次物理采样全部保持真实接触和就位。最大漂移分别 0.0870 / 0.0882 mm。 | 接触判定排除正间隙推测接触；不模拟弹片、锁止、电接触或柔性线缆。 |
| 错误端口 | USB 插头插入供电口，`wrong_port=True`，两种正确连接事实均为 False；释放后 10 秒全部保持就位，漂移 0.0884 mm。 | [错误端口报告](wrong_port_report.json)；随后实际拔出。 |
| MR | 真实接触区域按压与释放均通过。 | 固定接触代理，不模拟键程、弹簧或电路。 |
| 主机 Start | 实际接触产生按下/释放事实 `[true, false]`，MR 全程为 False，峰值约 0.263 N。 | [独立报告](host_report.json)及完整接触报告；临时以弹性驱动的动态实验指尖替换一根诊断指尖，原事实测量和阈值不变，不证明 UR7e 可达性。 |
| 分流 | 通过/失败设备结果 × 两个真实托盘的四组合全部符合预期。 | 先诊断初始放置，再测量实际支撑与区域事实；并未执行机器人搬运。 |
| 独立状态与旧任务回归 | 16 组状态、7 组薄接入、四故障元数据往返、七环境重置/短时保持通过。 | [回归报告](regression_report.json)；旧 FPGA 100 步最大对象位移约 1.0003 mm，其余旧任务各 5 步。 |

纯状态检查另存 [state_report.json](state_report.json)。最终报告按当前代码、资产契约和种子重新生成；契约中的验证状态属于元信息，碰撞与物理参数未因检查结果而放宽。构建脚本重建后会恢复待验证状态，必须重新获取相应证据。

本地构建并把 wheel 安装到隔离目录后，逐项检查运行资产及哈希闭包；安装副本中的 GLB、`.blend`、契约、来源清单和纹理与工作树一致。[打包报告](package_report.json)记录仓库外启动的 reset 冒烟检查。本次 LubanCat-4 路径没有官方 STEP、原始 ZIP 或 `.blend1`；wheel 仍包含既有离心机资源中的三份受 Git 跟踪 `.blend1`，未在本任务中删除。

已人工查看 SAPIEN [板卡](../previews/sapien_board.png)、[主机画面](../previews/sapien_host.png)和[碰撞叠加](../previews/sapien_collision_overlay.png)。主机说明文字与独立升级键可读，线缆避开屏幕；这些初始画面没有注入成功结果。另有[纯碰撞](../previews/sapien_collision_proxy.png)、[全站](../previews/sapien_station.png)与[俯视](../previews/sapien_station_top.png)。Blender 正反面、侧面与细节图位于 `../previews/`。

运行环境、种子与 SHA-256 见 [summary.json](summary.json)。接触报告在运行时捕获契约、碰撞、GLB 与来源清单哈希；归档前再次检查一致。每 10 个物理步采样的位姿轨迹及按阶段接触力/穿透保留在 [contact_trajectories/](contact_trajectories/)。接触力是理想运动学驱动和求解器的诊断数值，未验证实物插拔力或安全载荷。

从仓库根目录复跑：

```bash
PYTHONPATH=src .venv/bin/python scripts/validate_rockchip_runtime.py --output .agents/validation/rockchip-runtime-final --render
PYTHONPATH=src .venv/bin/python scripts/validate_rockchip_contacts.py --seed 42 --output .agents/validation/rockchip-contacts-final
PYTHONPATH=src .venv/bin/python scripts/validate_rockchip_contacts.py --seed 42 --action usb --socket power --output .agents/validation/rockchip-wrong-port-final
PYTHONPATH=src .venv/bin/python scripts/validate_rockchip_regression.py --output .agents/validation/rockchip-regression
```

尚未完成：修订版精确外观确认、实物质量/惯性/摩擦测量、UR7e 实际夹爪与完整遥操作流程、专家策略及自动采集。烧录、识别、启动、重启、LED 与主机反馈均为明确的仿真代理。
