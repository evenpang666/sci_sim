# Sci-Sim 首个适配后端

这是对已有工程的接入指南，不是通用场景解释器。调用前设置项目根目录，并查看它自己的 README 与运行环境。此技能包不包含上游机器人/仪器网格或仿真依赖。

## 现有能力

- 任务：mix_transfer、thermal_cycler、centrifuge、slide_cleaning、spin_coating、fpga_test。
- 机器人：ur7e、ur5e、franka、xarm6；当前均为双臂、Robotiq 2F-85。
- 相机：frontcam、sidecam、left_wristcam、right_wristcam；默认 640×480、20 Hz。
- 规划：RRTConnect/IK/密集碰撞检查/TOPP，实际执行验证接触与任务状态。默认 UR7e 有完整回合验证记录，其他型号不能据此声称已有完整任务验证。
- 专家使用仿真位姿和接触真值，不是 vision-only policy。
- 布局随机化是有限 XY 抖动，不等同任意实验空间布局优化。

## 生成可调用命令

```bash
python <skill>/scripts/sim_skill.py scisim-commands --task fpga_test --robot ur7e --root datasets/fpga-new --episodes 10 --attempts 100 --python <sim-python>
```

返回 render/demo/collect 的 argv 数组；harness 按顺序在 Sci-Sim 根目录执行并检查退出码。命令只使用内置任务和几何，**不接收也不应用通用 scene.json**。不要将它用于伪装新设备已生效。`scisim-commands` 不执行命令、不下载资产、不创建数据。

安装依据仓库 `scripts/setup_linux.sh` 和 `README.md`。准备机器人资产；前三个任务使用 AtomBridge 时需要用户合法可用的本地资产：

```bash
<sim-python> -m sci_sim prepare-assets
<sim-python> -m sci_sim import-instruments --source <atombridge-root>
```

另外三个任务使用程序化仪器。命令生成器据任务选择 instruments。运行采集时设置 `SCI_SIM_DATA_PYTHON=<data-python>`。检查 Vulkan 和实际渲染设备，CUDA 可用不代表 Vulkan 可用。完整动作演示退出 0 后再启动正式采集；采集退出 2 表示未达目标，保留成功数据和所有尝试记录。

数据回读：

```bash
<data-python> scripts/validate_demo_dataset.py --root datasets/fpga-new --repo-id local/experiment
```

现有验证脚本是抽样检查，不声称每像素全量验证；通用导出器针对自己的 trace 数据另做全量回读。现有 depth 诊断见 scripts/validate_dataset.py 与 scripts/check_dataset.py，诊断数据不能混入成功示范。

## 添加新任务/机器人时的代码地图

| 需求 | 现有入口 | 必须共同检查 |
|---|---|---|
| 机器人与夹爪 | config.py / robots.py / assets.py | joint order、TCP、驱动、home、安装姿态、夹爪闭环 |
| 资产与布局 | scene.py / instruments.py / 各任务资产模块 | 动态碰撞、局部交互点、开口、门盖扫掠体 |
| 任务状态 | task_state.py / 各仪器状态模块 / env.py | 观测事实、互锁、失败、终止条件 |
| 动作策略 | planning.py / collision.py | 真实跟踪、持物碰撞、双臂互碰和失败记录 |
| 数据 | data.py / collect.py / dataset_client.py | 控制器实际 schema、相机、phase、单位与时序 |

这些是当前硬编码耦合点，不是只注册一个名字就完成适配。若要不同臂型混用、单臂、更多手臂或不同夹爪，应实现新的 backend/adapter 或成套改造相应代码，保持旧任务回归。不要更改用户已有不相关工作。

`dataset_worker.py` 使用本地私有 pickle 管道，**不是公共 harness RPC**，不能暴露给网络或不可信调用方；跨 harness 使用 JSON CLI 和本地 trace 文件。
