# FPGA 芯片载板测试

任务名：`fpga_test`；环境：`SciSim-FPGATest-v0`。默认 UR7e + Robotiq 2F-85，左臂搬运芯片载板，右臂插接头并操作测试座按钮。单桌有四路 RGB-D；`--layout lab` 自动加入第六桌，总计十二臂、二十四路相机。

## 资料与建模范围

流程参考 [Digilent Basys 3 官方参考手册](https://digilent.com/reference/_media/basys3:basys3_rm.pdf)（rev. C，2016-04-08）第 1、2 节：开发板供电、上电后经 JTAG 配置、配置成功后的 DONE 指示。手册支持 USB 或外部供电，外部电源范围为 4.5–5.5 V；模型主机以 5 V 表示。实际 Basys 3 的 FPGA 固定在板上，USB-JTAG 也可与供电共用一根线。

这里是**通用 FPGA 载板测试工位**：将“放置芯片”实现为搬运带固定 FPGA 封装的 70 × 50 mm 载板，插入机械测试座；另设电源和 JTAG 两个竖直插拔接头，以提供两个独立的机器人插线动作。它不是 Basys 3 的精确复刻，不表示能用夹爪直接插拔 BGA 芯片。测试座、接头尺寸、夹取面、控制按钮和连线方式均为仿真设计假设，不是厂家 CAD 或实物接线指导。

配置按钮代表主机发起配置，测试按钮代表主机运行功能测试。默认配置 1 s、功能测试 `LabConfig.run_seconds`（默认 2 s）；这些时间仅用于操作任务。模型不解析 bitstream、不执行 HDL、不模拟电压、电流、引脚信号、ESD 或电气故障。PASS 表示操作协议代理完成，不代表真实芯片功能合格。

## 操作流程与判定

| 操作 | 阶段 | 判定 |
|---|---|---|
| 从左侧托架夹取载板并放入测试座 | `seat_fpga` | 位置、正反方向、支撑接触和释放均满足要求 |
| 插入橙色电源接头 | `connect_power` | 指定接头插入指定座孔并释放 |
| 插入蓝色 JTAG 接头 | `connect_jtag` | 指定接头插入指定座孔并释放 |
| 按橙色电源按钮 | `power_on` → `configure_fpga` | 三个物件均就位、稳定且未被夹持，PWR 灯亮 |
| 按蓝色配置按钮 | `programming_fpga` | 连续维持连接，配置代理结束后 DONE 灯亮 |
| 按绿色测试按钮 | `start_fpga_test` → `testing_fpga` | 已配置，连接持续有效，计时完成后 PASS 灯亮 |
| 再按电源按钮关电 | `power_off` → `complete` | 测试已通过，关电后稳定保持 0.3 s |

三颗按钮均由指尖实际接触触发，采用接触上升沿；持续按住电源按钮只切换一次，提前按住配置/测试按钮不会排队自动执行。可在断电时调整连接；上电操作前要求所有接头和载板就位。物件就位条件为平面误差小于 5 mm、高度误差小于 4 mm、方向矩阵的 X/Z 对角元素大于 0.985，并与测试座发生支撑接触、未被夹持。仅悬停、反向摆放、靠近插座不算插入。

通电时拔出或抓起任一物件会触发 `fpga_connection_changed_under_power`；缺件/未释放/未稳定时上电触发 `fpga_power_on_without_connections`；配置或测试中断电触发 `fpga_power_interrupted`。对象掉落和双臂碰撞沿用工程的失败判定。正常关电清除配置，重新上电必须重新配置。PASS 由测试主机保存，关电后继续显示。

载板和两个接头是独立动态刚体，插槽由实体底面与侧壁组成；专家通过规划、夹爪接触、插入和逐步释放完成操作，不传送物件，也不在执行时添加吸附约束。两条线缆由无碰撞的视觉胶囊段表示，每步按接头实际位置更新；没有拉力、弯曲刚度、缠绕或长度约束。

## 运行

从项目根目录运行，需先按 README 准备机器人资产与仿真依赖；本任务不需要 AtomBridge 仪器资产。

```bash
source .venv/bin/activate
sci-sim view --task fpga_test --layout single
sci-sim render --task fpga_test --layout single --output outputs/fpga_test_single.png
sci-sim demo --task fpga_test --seed 42
sci-sim demo --task fpga_test --seed 43
# 加 --render 可显示操作窗口；无桌面环境使用 trace 渲染。
python scripts/validate_expert.py --task fpga_test --seed 42 \
  --output outputs/validation/fpga_seed42.json --trace
python scripts/render_task_trace.py outputs/validation/fpga_seed42.pkl

sci-sim collect --task fpga_test --episodes 1 --seed 42 \
  --root datasets/fpga_test --repo-id local/fpga_test
```

`collect` 已接入任务、英文指令、阶段索引及场景资产元数据；写入 LeRobot 仍需要 README 中的独立数据环境。

## 验证

2026-11-20，本机默认 UR7e + 2F-85：

- 最终专家从 reset 完整运行：seed 42 **1449 步**、seed 43 **1439 步**，均完成三件装配、上电、配置、测试、关电，最终 `success=true`。
- `pytest -m 'not integration' -q`：**67 passed**。
- `SCI_SIM_INTEGRATION=1 pytest tests/test_simulation.py -q`：**7 passed**，包含六个场景的 RGB-D reset/step 及 FPGA 就位方向/悬停/复位检查。插槽调整后，FPGA 两项再次通过。
- 全实验室检查：六桌、十二臂、二十四路 RGB-D，reset、step 和渲染通过。
- 早期 seed 43 因插头顶住槽口、释放后翻倒而失败；诊断发现约 1 mm 的跟踪偏差。随后加宽导向间隙、增加槽口上方的反馈校正并逐步松爪，未放宽就位判定。原始失败报告保留为 `outputs/validation/fpga_seed43_before_release_fix.json`。

报告：[seed 42](../outputs/validation/fpga_seed42.json)、[seed 43](../outputs/validation/fpga_seed43.json)。[完整操作视频](../outputs/validation/fpga_seed43.mp4)、[阶段图](../outputs/validation/fpga_seed43_stages.png)、[六桌总览](../outputs/fpga_test_lab.png)。这些本地生成文件不纳入 Git。

本任务的专家仅以默认 UR7e 和上述两个种子验证，不据此推断其他机械臂或大量随机布局的成功率。未在本次新增场景验证中实际写入 LeRobot 数据集。
