# 场景契约与适配器

`assets/scene.json` 是可直接复制的 v1 设计规范。`sim_skill.py validate` 验证其字段、单位和引用，不证明物理可行性。扩展字段可放在组件的 `parameters` 中；由后端适配器检查支持情况。这个规范不是 URDF、USD、MJCF 或某个仿真引擎的替代品。

## 场景字段

- `schema_version: 1`；`units` 固定 m/rad/s，右手 Z-up，四元数 wxyz。导入源为 mm、厘米或 xyzw 时显式转换，保留原单位。
- `workspace.size_m/center_m` 描述规划工作空间，不自动生成桌面。组件 `position_m` 为局部包围盒中心的世界位置，`size_m` 为局部轴长度。模型原点到包围盒中心的变换放在 `parameters.model_to_bounds`，不得误作机器人根坐标变换。
- `components[]`: 唯一 `id`，开放的 `kind` 和 `model`，尺寸、位姿、能力、来源及保真级别。机器人、夹具、工具、输送带、仪器、线缆、试样均可作为独立组件。可无机器人或有任意多个机器人。
- `source`: `type`（photo/cad/urdf/mjcf/usd/procedural/measured）、路径或 URL、license、sha256、原始单位。保持源许可；本地照片和 CAD 默认不上传。
- `fidelity`: 用 proxy/visual/articulated/contact-calibrated 或项目明确说明的级别；写明碰撞近似、质量惯量、摩擦和仪器物理代理的依据。
- `cameras[]`: 任意数量和 ID，`parent` 为 world 或组件 ID，分辨率 [width,height]。进一步保存相机局部位姿、内参、近远平面、模态、曝光/同步与噪声模型。腕部相机随关节运动，每帧更新外参。
- `task.steps[]`: `skill`、存在的组件 `target`、非空 `preconditions/success/failure` 字符串列表。它们是实现要求，不是可执行表达式；不得直接 eval。适配器将其映射成传感器、位姿、接触、设备状态和持续时间判断。
- `dataset.state/action`: 每通道 `{name,unit,meaning}`。不要将 UR 的 14 维动作复制到其他机器人；夹爪可能用角度、宽度、力或开关量。
- `optimization`: 自变量分为 assets/actions/layout；constraints 为必须通过的具名检查；objectives 为 metric/direction/weight，权重为正数。
- `references` 保存原图及哈希；`assumptions` 明确尺度、不可见结构和物理代理等假设。

## 新后端最小实现

以下是建议的 Python 协议，**本包不自带通用物理引擎或自动插件加载器**。可在自有 harness 中实现同等 CLI、Python API、ROS 节点或服务，不要求这些类名：

```python
class ExperimentAdapter:
    def describe(self):
        # 支持的设备/模态/控制模式，版本和未支持能力
        ...
    def build(self, scene, output_dir):
        # 解析所有生效字段，生成资产/环境，返回资产哈希与实际配置
        ...
    def reset(self, seed):
        # 返回观测、实际初始位姿、域随机化参数
        ...
    def step(self, action):
        # 返回 obs_next, reward, terminated, truncated, info
        ...
    def schema(self):
        # 从实际控制器/传感器生成 features、units、fps
        ...
    def close(self):
        ...
```

机器人适配至少绑定 joint names/order/types/limits、mimic joints、驱动模式、TCP、末端工具、碰撞组、home 和安装姿态；非同构双臂分别声明。控制器须给出 action 到关节目标/速度/力/末端增量的变换。逆解和规划可替换，不能跳过执行验证。

仪器适配把视觉、碰撞、运动关节、交互表面和逻辑状态分开。示例：离心机 lid_open → loaded_and_balanced → lid_closed → running → stopped，明确开盖互锁和故障路径。温控、流体、电气或化学过程若只有计时模型，记录 timed proxy。按用户需要再接物理求解器或设备 SDK。

## 验证顺序与产物

- 静态：尺度、关节限位、安装、模型原点、初始穿插、惯量、掉落、相机视野。
- 单动作：到达、夹持、释放、插接、开盖、按键；计算真实接触与执行后的状态。
- 完整回合：记录每阶段、失败原因、超时和全部种子，区分 reset 成功与操作成功。
- 产出：实际配置、版本和种子、渲染/视频、逐回合指标、trace、LeRobot 回读报告。

状态机不应让计划器直接设置成功；观测判定成功后再终止。真实硬件接入需时钟同步、校准、速度/力限制和设备现场执行权限，不能继承仿真中的默认假设。
