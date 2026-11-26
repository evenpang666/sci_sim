# 任意 embodiment 的 LeRobot 采集

## 运行边界

内置通用导出器面向 **Python ≥3.12、lerobot==0.7.0**，lossless image 模式。其调用来自 Sci-Sim 已使用的 Dataset API。仿真和数据进程分离：现有 MPlib 0.2.1 依赖 NumPy <2，LeRobot 0.7.0 使用 NumPy ≥2，不能混装。更换 LeRobot 版本时需重新验证 API、深度和读取行为，不宣称自动兼容。

仅概念图或规划路径不能生成“成功专家数据”。先用实际仿真或已授权硬件运行，逐步记录：

```python
obs = adapter.reset(seed)
while True:
    action = policy(obs)
    next_obs, reward, terminated, truncated, info = adapter.step(action)
    recorder.append(obs, action, reward, terminated or truncated, info)
    obs = next_obs
    if terminated or truncated:
        break
```

每行 obs[t] 与 action[t] 同时刻，next.* 是执行后的结果；不额外追加空动作的终止观测。实际控制频率、动作单位、末端坐标系、控制器模式和观测延迟必须记录。仪器遥测可用额外 numeric features，不强制转换成机器人关节。RGB/深度与机械状态应有同步依据；非固定频率采样必须显式重采样并保留原始时间戳与插值方法。

## 可移植 trace 输入

一个 `manifest.json` 配一个或多个 NPZ 文件，每个 NPZ 按 feature 名存储数组，shape 为 `[T, *feature.shape]`；用 `np.savez_compressed(path, **arrays)`。禁止 pickle/object 数组。每个目录仅含一个 split，seed 不重复。所有成功和失败尝试均列入 manifest，失败数据通过 preflight 校验并记录，但默认不导入成功示范集合。

最小 manifest（可扩展任意维度、相机和仪器遥测）：

```json
{
  "fps": 20,
  "robot_type": "custom_single_arm_and_pressure_sensor",
  "alignment": "obs[t],action[t],outcome[t+1]",
  "features": {
    "observation.state": {"dtype": "float32", "shape": [2], "names": ["joint_1", "pressure"]},
    "action": {"dtype": "float32", "shape": [1], "names": ["joint_1_target"]},
    "next.reward": {"dtype": "float32", "shape": [1], "names": null},
    "next.done": {"dtype": "bool", "shape": [1], "names": null},
    "next.success": {"dtype": "bool", "shape": [1], "names": null}
  },
  "units": {"observation.state": ["rad", "Pa"], "action": ["rad"]},
  "controller": {"mode": "absolute_joint_position", "frame": "robot_base"},
  "episodes": [
    {"path": "attempt-000.npz", "seed": 42, "split": "train", "task": "Place sample", "success": true},
    {"path": "attempt-001.npz", "seed": 43, "split": "train", "task": "Place sample", "success": false, "failure_reason": "timeout"}
  ]
}
```

RGB 用 `observation.images.<id>`、dtype image、shape [H,W,3]，NPZ 为 uint8。深度用 `observation.depth.<id>`、dtype image、shape [H,W,1]、info 为 `{"is_depth_map":true,"depth_unit":"mm"}`，NPZ 为 uint16，0 为无效。米深度应先明确转换为毫米，超出范围要设为无效，不能直接截断溢出。非深度单通道图像也使用 uint8。

有相机时添加 `observation.camera.<id>.intrinsic_cv` float32 [9] 和 `extrinsic_cv` float32 [12]，记录 world-to-camera、OpenCV X-right/Y-down/Z-forward、row-major。运动相机每帧计算，不能固定首帧外参。模板允许无相机的 state-only 数据；不能因此宣称有视觉训练数据。

```bash
# NumPy 环境即可检查输入；不创建数据集
python <skill>/scripts/export_lerobot.py --manifest traces/manifest.json --validate-only
# 独立数据环境导出并通过 LeRobot loader 完整回读
<data-python> <skill>/scripts/export_lerobot.py --manifest traces/manifest.json --root datasets/new-run --repo-id local/new-run
```

导出器验证 shape/dtype/finite/唯一种子/终止位置/成功标签一致性；全部 features、全部已存帧经 loader 比较，RGB 读取预期为归一化 CHW，深度读取仍为毫米。输入的成功标签来自适配器，导出器不能证明机器人真实完成任务。长序列 NPZ 会逐回合载入内存；大规模数据可实现同契约的流式 writer，保持终止、失败记录和回读规则。

产物：LeRobot 原生目录、`meta/experiment_manifest.json`、`meta/experiment_attempts.jsonl`（含失败与源文件哈希）、`export_validation.json`。缺少最后一个成功报告的目录视为不完整，不能用于已验证数据交付。目录不得存在，不自动续写或上传。若所有尝试失败，validate-only 仍报告尝试，但 export 拒绝创建成功示范数据集。

跨导出任务的种子去重需由 harness 的运行清单维护；单次工具无法检测外部数据重复。记录源资产版本、控制/物理参数、专家 privileged observations、实际初始位姿、版本和各回合种子。报告所有尝试的成功率，不只报告保留回合。
