---
name: experiment-sim
description: 从照片、视频、CAD 或实验流程构建机器人实验仿真场景，适配不同机械臂、硬件和仪器，联合优化资产、动作与布局，并采集和验证 LeRobot 数据集。适用于新建实验 demo、扩展现有仿真或将场景工作流移植到其他 agent harness。
---

# Experiment Sim

把用户的实验意图转成可检查、可执行和可采集的仿真。适用于实验室、检测台、装配台及其他操作场景；机械臂型号、数量、末端执行器、仪器与传感器不设固定枚举。**任意设备是适配目标，不代表任意设备已即插即用。** 区分概念代理、可交互仿真、完整策略验证、数据回读验证四种完成状态。

本目录是便携技能包；相对路径以本目录为基准，不依赖 Codex、特定工作目录或网络服务。先确认 harness 的 Python、文件读写、图片查看及目标仿真后端；缺少图片查看时只能建立占位模型，不能声称读懂了照片。

## 入口与交付

用户提供照片即可开始，无需等全部实物参数。先检查提供的图片，提取设备、操作面、空间关系与运动部件。没有尺度时按明确标注的假设做初始 demo；精密插接、抓取或真实硬件执行前需校准相关尺寸。遵循 [照片与资产](references/photo-assets.md)。不把照片中看不见的机构、质量或电气协议当作已知事实。

```bash
python <skill>/scripts/sim_skill.py init --output <new-project> --name "实验台" --robot "任意型号" --task "实验操作与完成条件" --photo <reference.jpg>
python <skill>/scripts/sim_skill.py validate --scene <new-project>/scene.json
python <skill>/scripts/sim_skill.py preview --scene <new-project>/scene.json --output <new-project>/layout.svg
python <skill>/scripts/sim_skill.py plan --scene <new-project>/scene.json
```

`init` 复制并哈希照片，生成独立场景规范；**不进行图像识别或三维重建**。agent 按图修改规范和模型。`preview` 是带概念标记的 XY 包围盒示意，不是机器人渲染；在选定后端中实现三维资产和场景后，再交付真实渲染、可运行 demo 与操作视频。

## 构建与扩展

1. 从目标实验确定操作序列、可观测成功/失败条件、允许接触、时间和精度要求。沿用用户已有选择；用有标记的假设推进不依赖缺失参数的工作。
2. 用 [场景与适配器契约](references/adapters.md) 表达组件、坐标、关节、控制器、相机和任务状态机。只将后端真实消费的字段称为已生效；后端不支持的字段必须报错或列为缺口，不能静默忽略。
3. 查找合法且可追溯的 URDF/MJCF/USD/CAD。先建立可操作的低成本碰撞结构，再补外观；接口、孔洞、薄壁、夹持面和盖子扫掠空间优先。为新设备实现适配器，而不是改名字套用另一设备的动力学。
4. 验证资产装配与静态保持，再验证单动作、接触和完整任务。摄像机必须覆盖关键动作；相机数量、机器人数量和动作维度由当前适配器生成。
5. 按 [优化协议](references/optimization.md) 联合迭代资产、动作、布局，用同一任务、种子和预算比较候选，硬约束失败先淘汰。展示基线与改进结果，保留全部失败原因。
6. 按 [LeRobot 数据契约](references/lerobot.md) 采集并回读。不要把成功标志、插值轨迹、静态截图或规划结果当作已完成的物理执行。记录 privileged expert 信息和未模拟的物理过程。

现有 Sci-Sim 项目可作为首个后端，按 [Sci-Sim 接入](references/scisim.md) 操作。该后端当前固定双臂和四相机，通用 scene.json **不是**它的配置加载器；新场景要实现适配层或修改后端后验证。其他后端可独立采用同一契约，工具不要求安装 Sci-Sim。

## 数据和 harness

工具 stdout 为 JSON，正常退出 0，验证/操作失败退出 2。用 argv 数组执行工具，不用 shell 拼接用户提供的路径或文本；错误时保留已有产物，不覆盖数据目录，不隐式上传。部署、依赖和封装方式见 [其他 harness](references/harness.md)。

```bash
python <skill>/scripts/sim_skill.py rank --scene scene.json --results candidates.json
python <skill>/scripts/export_lerobot.py --manifest traces/manifest.json --validate-only
# 在独立 LeRobot 数据环境运行；默认本地保存并完整回读
python <skill>/scripts/export_lerobot.py --manifest traces/manifest.json --root <new-dataset> --repo-id local/experiment
```

最终交付场景规范、资产来源/许可/哈希、实际后端入口、三维预览或视频、验证与优化证据，以及数据路径和回读报告；只提供了概念草案时明确说明。无可用后端或运行环境时交付已完成的规范、模型与具体缺口，不宣称仿真或采集成功。实物控制属于独立执行模式，仿真成功不能自动授予真实仪器或机械臂的执行授权。
