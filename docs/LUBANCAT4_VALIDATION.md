# LubanCat-4 交付与验证（2026-12-16）

**测试台更新：** 已接入浅槽导向、双侧取板缺口和独立夹具源工程，当前证据见 [浅槽测试座报告](LUBANCAT4_TEST_NEST.md)。下面的板卡评审及旧测试台测量保留为更新前基线；旧场景面数 275,219 与旧插头漂移属于该基线，新场景为 280,635 三角面。

当前交付为可运行的本地工程评审版本。精细板卡源工程、视觉资产、独立碰撞与 `rockchip_flash` 已接入；**精确 V1R2 外观仍未通过最终验收**。完整专家 demo 与自动采集未实现，符合本轮边界。

## 交付入口

- [Blender 5.3.0 源工程](../src/sci_sim/resources/bundled_assets/instruments/lubancat4/lubancat4.blend)：保留部件、材质、UV、打包图片、碰撞和交互坐标。
- [板卡 GLB](../src/sci_sim/resources/bundled_assets/instruments/lubancat4/board.glb)、[供电插头](../src/sci_sim/resources/bundled_assets/instruments/lubancat4/power_plug.glb)、[烧录插头](../src/sci_sim/resources/bundled_assets/instruments/lubancat4/usb_plug.glb)：独立运行视觉、自包含资源。
- [资产目录与编辑方法](../src/sci_sim/resources/bundled_assets/instruments/lubancat4/README.md)、[来源清单](../src/sci_sim/resources/bundled_assets/instruments/lubancat4/sources.json)、[资产契约](../src/sci_sim/resources/bundled_assets/instruments/lubancat4/asset_contract.json)。
- [独立任务协议、运行与代理范围](ROCKCHIP_FLASH.md)。验证命令在运行时将报告和轨迹写入指定目录，不随模型资产分发。

## 三种验证结论

| 结论 | 当前状态 | 实际依据 |
| --- | --- | --- |
| 视觉合格 | 本地评审可用；精确修订版未验收 | 已查看正反面、四周接口、MR 细节及三分之四视角；CAD 机械模板、底面旧丝印、芯片表面文字和小件估计仍有差异。 |
| 接触可用 | 仅所列局部探针动作通过 | SAPIEN 动态刚体实际抓取释放、两类插头插拔与释放保持、错误端口、MR 接触；复跑接触验证命令可生成轨迹与接触诊断。 |
| 完整专家执行 | 未实现、未执行 | 没有 UR7e 完整转移、同时保持 MR 与接电、主机升级、断线分流的专家 episode；遥操作入口可用不等于已执行完整流程。 |

板材为 85 × 56 × 1.6 mm，整板含突出连接器的视觉包围盒约 89.545 × 57.530 × 23.690 mm。三份 GLB 总计 **264,269 三角面**，加载后的板卡、插头、托盘、屏幕、线缆和指示灯总计 **275,219 三角面**，不含机器人与桌子；均在 30 万目标内。双面基色与 ORM 共四张 4096² 图片，GLB 嵌入资源，`.blend` 图片已打包。源板卡/器件保留 538,919 个求值三角面。

GLB 明确保留 Z-up 数值坐标（`export_yup=False`），SAPIEN 加载变换为单位变换；这不是默认 glTF Y-up 约定。切换消费者时应读取契约，避免重复旋转。

## 静置、接触与状态验证

源托盘和测试台各稳定 1 秒后测量 10 秒，本次记录最大漂移、转角均为 0，满足 ≤1 mm、≤1°。板卡由实际安装孔周围的原创开口支撑环承托，避免底面元件着地；支撑环不是原厂附件。

实际局部夹持抬升板卡 **24.778 mm** 后放回释放。两个插头均完成夹持、插入、释放、再夹持与拔出；释放后的 10 秒、2400 个物理步均保持就位和真实接触，最大漂移约为供电 **0.0870 mm**、USB **0.0882 mm**。错误 USB 插入供电口产生 `wrong_port=True`，没有误报两种正确连接。MR 实际按压与释放已通过。

这些动作用理想运动学实验夹持垫执行；板边垫仅 3 × 2 × 1.4 mm，不能外推到 UR7e/Robotiq 的几何可达性。夹持摩擦与物体惯性均为估计，运行报告中的力和穿透只用于求解器诊断，没有连接器弹片、损伤、按键键程或线缆张力模型。测试初始摆放属于诊断设置，后续动态轨迹才是动作证据。

独立主机 Start 键另用弹性驱动的动态实验指尖按压，生产事实测量得到 `[true, false]` 边沿，MR 全程为 False，峰值约 0.263 N。验证期间临时替换一根诊断指尖引用并在结束后恢复，原接触查询与阈值不变；这也不证明 UR7e 可达性。

独立状态测试覆盖正确顺序、提前释放 MR、错误端口、未识别、烧录中断、烧录失败、首次配置和重启、启动失败、断线及两种正确分流。设备失败后正确分到失败区仍是任务成功；掉落、严重机械臂碰撞或错误分流才是任务失败。四种设备结果/托盘组合另用实际支撑事实验证，但不是机器人搬运证据。

新包的 AST 导入检查没有旧 FPGA 专属代码依赖。旧 `fpga_test` 注册、重置与 100 步静置回归通过，最大对象位置变化约 1.0003 mm；其他旧任务各做 5 步加载/保持回归。全套 7 个环境均通过。这些检查不报告旧任务专家成功率。

## 参考差异与待办

目标资料为 `EBF410116V1R2_20251107`，但官方 R1/R2 的 STEP 字节相同，PCB 模板名含 20230612；较大整包 TOP/BOT DXF 实为同一顶面，小包底面又标有 `EBF410116V1R1 / 20241026`。当前如实保留来源，不将旧丝印改写成已核实的 V1R2。最终精确验收需要相互一致的双面资料或实板照片，并逐项校对实装与芯片文字。

官方下载未给出已核实的 CAD/衍生网格与丝印再分发许可。原始 CAD、照片、文档和中间缓存保留在忽略的本地参考区。仓库内本地派生资产不因此获得新的授权，详情见来源清单与第三方声明。

后续还需实测质量/质心/惯性/摩擦，确认实装和各器件材质，验证实际机械臂与夹爪的抓取和插接空间。固件烧录、USB 枚举、首次配置、重启、最终启动、LED 与主机消息均为确定性仿真代理，不运行真实固件。

## 复跑验证与预览

从仓库根目录执行，报告与轨迹写入忽略的 `outputs/`：

```bash
PYTHONPATH=src .venv/bin/python scripts/validate_rockchip_state.py
PYTHONPATH=src .venv/bin/python scripts/validate_rockchip_runtime.py --output outputs/rockchip-runtime --render
PYTHONPATH=src .venv/bin/python scripts/validate_rockchip_contacts.py --seed 42 --output outputs/rockchip-contacts
PYTHONPATH=src .venv/bin/python scripts/validate_rockchip_contacts.py --seed 42 --action usb --socket power --output outputs/rockchip-wrong-port
PYTHONPATH=src .venv/bin/python scripts/validate_rockchip_regression.py --output outputs/rockchip-regression
```

浅槽偏差落板与取板检查另见[测试座报告](LUBANCAT4_TEST_NEST.md)；严格归中诊断存在失败，不应将局部通过解释为全部通过。

预渲染图片保存在维护者本地归档，不随运行资产提交。使用 `sci-sim render --task rockchip_flash --layout single --output outputs/rockchip_flash.png` 查看当前场景，
或用 `scripts/validate_rockchip_runtime.py --render --output outputs/rockchip-runtime` 生成局部诊断图。
验证输出是运行期产物；命令重新执行后会将当前资产路径和哈希写入指定目录。
