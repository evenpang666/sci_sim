# 资产、动作、布局联合优化

工具负责比较实测结果；候选生成与执行由 agent 和选定后端完成。没有模拟器时只能评估几何概念，不能编造成功率。`rank` 不自动寻找布局，也不把传入的证据路径当作已核验事实。

## 可执行循环

1. 固定任务协议、保真级别、训练/验证种子、时间预算、控制频率及指标定义，保存 baseline。优化只能用训练/验证种子，最终测试种子封存到选择完成后。
2. 选择有限的参数范围：资产 LOD/凸分解/夹持附件；动作抓取姿态/航点/速度/动作原语/臂分工；布局基座/设备/工作面/相机位姿。禁止缩小物体或放宽成功阈值偷偷提高成功率。
3. 使用网格搜索、随机搜索、贝叶斯优化或其他适合预算的方法提出候选；每个候选保存完整参数、源版本及与基线的差异。
4. 先拒绝越界、穿插、关节超限、负载/夹爪不适配和明显不可达候选。布局检查包含开盖/开门扫掠体、拿取路径和相机遮挡，静态 AABB 不足以证明可行。
5. 在相同种子和预算运行实际策略，计入所有失败与超时。记录成功率分子/分母、周期时间统计口径、路径长度、最小净空、掉落、跟踪误差、画面覆盖和资产内存/渲染成本。失败回合不可从成功率分母剔除；周期时间单列成功与失败样本。
6. 将实测指标放入候选报告，用下方命令过滤硬约束并比较 Pareto 集。排序使用每批可行候选内的 min-max 归一化与权重，分数不能跨批直接比较。最终选择仍结合证据和约束余量。
7. 交替调整三类参数，每次更新后重跑受影响验证；最后在保留种子上验证选定方案，再采集。

```bash
python <skill>/scripts/sim_skill.py rank --scene scene.json --results candidates.json
```

`candidates.json` 示例（示例数值不是项目实测数据）：

```json
{
  "benchmark": {"task": "insert_sample_v1", "seeds": [42,43,44], "budget": "3 attempts x 60s", "fidelity": "contact_v1"},
  "candidates": [
    {"id": "baseline", "constraints": {"no_forbidden_collision": true, "joint_limits": true, "task_success_verified": true, "dataset_contract": true},
     "metrics": {"success_rate": 0.6666667, "cycle_time_s": 21, "asset_memory_mb": 120, "layout_area_m2": 1.5},
     "evidence": ["runs/baseline/attempts.jsonl", "runs/baseline/video.mp4"]},
    {"id": "candidate-b", "constraints": {"no_forbidden_collision": true, "joint_limits": true, "task_success_verified": true, "dataset_contract": true},
     "metrics": {"success_rate": 1.0, "cycle_time_s": 18, "asset_memory_mb": 90, "layout_area_m2": 1.3},
     "evidence": ["runs/b/attempts.jsonl", "runs/b/video.mp4"]}
  ]
}
```

所有候选必须采用同一个顶层 benchmark，实际报告应包含配置哈希、尝试数和指标原始样本。`task_success_verified` 表示成功判据已经通过正反例验证，不表示每个尝试都成功；若有最低成功率要求，另加具名约束。缺少约束或值不是 JSON true 会淘汰，缺指标、NaN/Inf 或证据声明会报错。都不可行时 selected 为 null；继续改设计，不强行选最优。
