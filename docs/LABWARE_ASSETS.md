# 耗材模型与比例修复

> 本页记录早期资产。当前制膜线使用[独立玻片、立式料架、圆架和可搬运的 500 mL 烧杯](RACK_UV.md)，旋涂用[25 mL 前驱液杯](BEAKER.md)。下文五片固定载架、杯外夹块和 250 mL 旋涂杯不适用于当前制膜任务。

所有长度以米存储，Z 向上。本次直接替换各场景使用的耗材生成函数；无需重新导入 AtomBridge。原始导入资产保留，旧的微量管 OBJ 不再用作场景管体。

## 尺寸与参考范围

| 物体 | 场景尺寸 | 结构 |
|---|---|---|
| 1.5 mL 微量管 | 管身直径 10.8 mm，总长 44 mm；盖直径 15 mm | 透明薄壁、锥底、固定螺盖、防滑筋和刻度 |
| 六孔管架 | 112 × 72 × 28 mm；孔距 36 × 36 mm | 双层开放框架、阶梯导向孔、底板和四角支柱 |
| 通用烧杯 | 100 mL，直径 50 × 高 70 mm | 薄壁、卷口、导流嘴、贴合曲面的刻度 |
| 旋涂溶液烧杯 | 250 mL，直径 70 × 高 95 mm | 相同容器结构，液面保持在 60 mm |
| 清洗烧杯 | 600 mL，直径 90 × 高 125 mm | 2 mm 壁、4 mm 底、外置机器人夹持适配件 |
| 清洗玻片 | 25 × 75 × 1 mm，共五片 | 15 mm 磨砂标记端，固定在载架内 |
| 玻片载架 | 下框约 54 × 35 mm；玻片间距 10 mm、槽宽 2 mm | 排水开口、底部承托、双层定位梳槽、双杆提手 |

烧杯直径/高度参考 [DWK DURAN 低型带嘴烧杯](https://www.dwk.com/na/laboratory-products/duran-beaker-low-form-with-spout)及其[厂家产品目录](https://d3h4jppqn0j59k.cloudfront.net/pub/media/mageplaza/resource/pdf/DWK_DURAN_Laboratory_glassware_catalogue_EN.pdf)；导流嘴和卷口会超出名义管身直径。微量管直径/长度参考 [SARSTEDT 72.692.100](https://www.sarstedt.com/en/SG/c/life-science/sample-handling/screw-cap-micro-tubes/p/screw-cap-micro-tube-1-5-ml/72.692.100)。它们是基于外廓参数的程序化近似，不是厂家 CAD，也没有复制商标。管盖、刻度、玻片槽及架孔距为场景设计参数。

六孔架原来为 160 × 100 mm，现占地减少约 50%。36 mm 孔距比密集存储架宽，目的是保留双指夹爪访问邻孔的空间。盖直径和玻片架高提手、烧杯外夹块也属于机器人操作适配，不作为上述商品原配结构声称。

## 几何和接触

- 烧杯使用连续的 96 段回转网格，保留内壁、底厚和开口；不再用一圈方块作为玻璃外观。液体为视觉模型，棕色溶液采用不透明材质，避免同一容器内多层透明材质的排序遮挡。
- 物理容器由底部和分段壁组成，绝不使用封闭容器的实心凸包。导流嘴最外侧是外观细节，主体碰撞壁保持圆形；并非液体倾倒模型。
- 微量管的锥底使用相符的凸碰撞面，管身和管盖使用低复杂度代理；质量近似空管和样品载荷，不等同于材料精确积分。
- 架孔和离心机工作孔共用阶梯导向内衬，避免锥底管在原来过大的孔中倾斜。离心机仍保留竖直工作槽的任务简化，不声称还原实际倾斜转子孔。
- 玻片槽有真实空隙，玻片下缘由小台阶承托；玻片仍是载架刚体的一部分，尚不支持逐片取出。水面和刻度不参与碰撞；每个容器的弧面刻度合并为一个网格，减少绘制对象数量。
- 抓取、插入、搬运依靠接触；没有新增固定抓取约束或运行时传送物体。烧杯夹持块随杯口提高 10 mm，并增加防滑接触面，装载路径从实际夹持高度计算；干燥箱装载点向右移动 30 mm，预规划检查门侧间隙，给载荷和机器人腕部留出空间。
- 保留原有门侧碰撞余量和路径检查；释放后按实际接触、直立和稳定状态等待就位，仍要求真实支撑接触、释放稳定及最终关门。门角判断增加迟滞：首次打开须超过 1.15 rad，之后超过 1.0 rad 仍视为打开，以容纳自由门铰链的轻微回落；关闭阈值保持 0.05 rad。
- PCR 板仍为 114 × 76 mm 的机器人适配缩放模型，旋涂片仍为 25 × 25 × 2 mm；本次不把它们声称为标准 SBS 板或标准盖玻片。

## 复现

```bash
.venv/bin/python scripts/preview_labware.py
.venv/bin/python -m pytest -m 'not integration' -q
SCI_SIM_INTEGRATION=1 .venv/bin/python -m pytest tests/test_simulation.py tests/test_instrument_feedback_sim.py tests/test_labware_sim.py -q
.venv/bin/python scripts/validate_scenes.py --output outputs/labware_validation --steps 100
```

近景截图在 `outputs/labware_review/`，总图为 `labware_overview.png`。截图仅隐藏机器人和架台以便观察，不改变资产位姿、比例或几何。`assets/generated/labware-v1-*.obj` 是可重建缓存。

## 验证范围与未完成项

最终完整测试套件 **105 passed**（85 项非集成、20 项集成），新增文件 Ruff 检查及差异空白检查通过。测试通过不等同于完整专家轨迹通过，后者单独记录如下。

几何测试覆盖容器空腔、导向孔、玻片间隙及杯口与夹持块的间隙；物理测试在诊断位姿放置后运行 100 步，检查试管架、离心孔和嵌套玻片载架的支撑稳定性。诊断放置不算专家任务成功。

六场景各 100 步静置及四路 RGB-D 检查通过，最大漂移约 1.001 mm，记录见 `outputs/labware_validation/report.json`。seed 42 的混匀转移、离心和旋涂至闪蒸完整无渲染专家流程通过，记录见 `outputs/labware_validation/completed_experts.json`；没有据此声称多种子成功率。

**耗材更新后、调整布局之前的清洗至烘干完整回归未通过（历史）。** 清洗与台面回放已完成，但进入烘干柜阶段仍会出现 Cartesian IK 不连续；从真实开门检查点继续时，可以装载、释放并满足支撑稳定条件，随后空臂回撤的自碰撞检查仍可能失败。碰撞检查继续生效，未将这些回合计为成功示范。完整失败记录为 `outputs/labware_validation/cleaning_final.json`；随后按用户要求把干燥箱居中、清洗机右置，改为左臂开关门、右臂垂直夹持装载；seed 42/43 已完整通过，106 项测试通过。该段记录的是旧版清洗/烘干流程；当前清洗操作以 [Elmasonic S60H 任务说明](ELMASONIC_S60H_CLEANING.md) 为准。
