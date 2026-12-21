# 仪器资产与动态反馈

> 当前薄膜线依次使用 Elmasonic S60H、BINDER FD 56、Novascan PSD-UV4、Ossila L2001A3 和 IKA RCT digital。见[当前型号和操作范围](RACK_UV.md)。本页保留旧版仪器的建模记录。

2026-11-20 更新。六个任务、八台主/辅仪器统一接入外观和运行反馈，包括 `bundled` 默认模式（兼容旧名 `atombridge`）及 `procedural` 预览模式。所有尺寸保持米制。原有抓取点、插入槽、关节行程与接触按钮保留。

## 型号和建模范围

| 仪器 | 参考与实际实现 |
|---|---|
| 混匀仪 | [Scientific Industries Vortex-Genie 2](https://www.scientificindustries.com/products/vortex-genie-2)：按 AutoBio 分体源网格重建机身、橡胶混匀头、开关和旋钮，接入源碰撞与惯性、URDF 偏心机构。任务默认接触模式，详见资产目录的 `README.md`。 |
| 热循环仪 | [Bio-Rad C1000](https://www.bio-rad.com/webroot/web/pdf/lsr/literature/PN_10010305.pdf)：保留外壳、翻盖、压力旋钮，按源控制面板方向安装独立发光屏幕。程序化备用模型仍标为 T100。 |
| 离心机 | [Eppendorf 5430](https://www.eppendorf.com/es-en/Products/Centrifugation/Microcentrifuges/Centrifuge-5430-5430R-p-PF-241000)：保留外壳、翻盖与 30 孔转子网格，将转子独立为可动画组件；屏幕沿倾斜面板布置。备用模型为 5425。 |
| 超声清洗槽 | [Elmasonic S 30 H](https://www.elma-ultrasonic.com/fileadmin/downloads/Produktprofile/Produktprofile_EN/Ultraschallgeraete/Elmasonic_S/PP_Elmasonic_S30H_EN.pdf)：参考不锈钢槽体、蓝色控制面和双旋钮。原任务的 280×280×180 mm 槽体保留，**不是**厂家 300×179×214 mm 外廓；动态进度屏是任务界面，并非原厂面板复刻。 |
| 旋涂仪 | [Laurell WS-650Mz-23NPP](https://www.laurell.com/literature/brochures/Laurell-650-Advantage.pdf)：参考白色耐腐蚀腔体、透明盖、深色控制面板和键盘；保留缩放任务几何与现有物理电机。未实现真实真空和气路。 |
| 干燥箱 | [BINDER ED 56](https://www.binder-world.com/int-en/products/drying-ovens/product/ed-56)：采用浅色搪瓷外壳、金属内胆、搁架、门封和观察窗方案。保留原任务缩小柜体及铰链方向，屏幕随门运动；不宣称实机尺寸或原厂控制器布局。 |
| 闪蒸仪 | 用户 GIF 对应的自定义腔体：保留蓝色基座、观察窗和多孔托盘，增加动态显示、结构细节。尚无足够依据认定为某个厂家型号，未虚构产品名。 |
| FPGA 测试台 | [Digilent Basys 3 手册](https://digilent.com/reference/_media/basys3:basys3_rm.pdf)作为上电/配置协议参考。仍是自定义载板测试工装，增加 PCB 焊盘/走线、接头细节与真实状态驱动的主机显示；不是 Basys 3 外形复刻。 |

厂商页面支持参考特征，不代表提供了厂家 CAD 或授权商标素材。型号、来源和仿真边界写入 `catalog.json` 与每台仪器的 `asset_metadata.appearance`，采集清单会保留这些信息。

## 外观与动作

- 外壳、桌边、夹具的较大不透明块增加小倒角；碰撞体不变。金属、浅色塑料/涂层和透明玻璃采用不同材质参数。
- 补充防滑脚、通风格栅、紧固件、后侧电源接口、面板边框及型号参考铭牌；装饰几何无碰撞。
- 耗材补充管盖防滑筋、管身/烧杯刻度、管架孔位标记、移液器显示窗和退吸头杆、PCB 焊盘与走线。
- 屏幕初始为暗屏；有效启动后显示亮屏、程序进度、完成、互锁故障。FPGA 按电源状态显示上电、配置、就绪和测试，关电后熄屏及运行指示。界面不伪造测得温度、压力、转速或液体状态。
- 重建混匀仪通过两条反向联动的物理关节产生 2 mm 偏心运动，接触模式下样品接触混匀头时启动，离开后停止。默认速度目标 600 rpm，实际转速明显较低且有波动，驱动参数尚需标定。程序化备用模型及旧资产覆盖副本保留原有演示动画。
- 离心机转子在闭盖有效运行时以 6 rad/s 演示速度转动；开盖互锁、故障或完成后停转。转子动画仅作用于网格，槽位碰撞和样品管不会被传送或强制旋转。闭合的不透明盖会遮住转子，符合外部观察实机的情况。
- 旋涂仪仍采用原有物理电机和接触摩擦驱动托盘/玻片；清洗槽运行时显示轻微水面涟漪；闪蒸显示运行指示及进度。
- 干燥任务只要求装载及关门，因此不会自动亮屏加热。保留这一流程边界，避免把“关门”误表示为启动烘干。
- 动画使用仿真时间而非墙钟；reset 会清空动画时钟、角度、灯光及屏幕。任务成功或故障统一清除运行标志，避免画面停留在持续工作状态。

## 预览与验证

```bash
# 六场景关闭/运行/故障/复位截图、对比总图和混匀头 GIF
.venv/bin/python scripts/preview_instrument_feedback.py --output outputs/asset_review
# 常规真实接触操作
.venv/bin/python -m sci_sim demo --task mix_transfer --seed 42
# 单元及真实 SAPIEN 检查
.venv/bin/python -m pytest -m 'not integration' -q
SCI_SIM_INTEGRATION=1 .venv/bin/python -m pytest tests/test_simulation.py tests/test_instrument_feedback_sim.py -q
```

预览脚本明确属于**注入状态的外观诊断**，会隐藏机器人和架台以便观察资产，不代表成功的机器人操作或采集示范。正常环境仍通过实际接触和互锁更新状态。运行中后处理状态不会倒推修改任务事实。

拆分网格按源 GLB 的 SHA256 缓存到 `assets/generated/`，原始导入 GLB 和清单不改写，也不需要重新访问 AtomBridge 原仓库。额外修复了关闭布局随机化时，导入 5430 外廓超出台面安全边界而无法 reset 的问题。

### 5430 模型资产修正已完成，demo 路径待修正

本阶段完成了 5430 转子视觉与手工碰撞网格接入、碰撞网格封闭性修复，以及目标孔位对齐数据整理。5430 的两个任务孔位取自 AutoBio slot 0 和 slot 15。几何核对表明 `model.json` 中的目标位姿与对应源碰撞孔轴线一致，两条孔轴都相对竖直方向倾斜约 50.4°。当前管身碰撞半径为 5.0 mm；对源 STL 孔道截面的检查发现局部有效半径约 4.8–5.0 mm，部分截面仍可能与管身碰撞代理相交。STL 来自凸分解，数值是几何诊断近似，不能当作厂家标称孔径。

此前 seed 42 demo 的插入失败包括夹爪失持、管子松爪后偏斜，以及后插入管子接触转子后影响已放置管。单纯减速或浅插后松爪没有通过放置容差。当前运行时将转子建为被动转动 link，暂未建立离心任务的转速控制；插入接触仍可能使转子转动。机械臂插管和松爪路径尚未完成修正，本次模型资产修正后也未完成端到端 demo 验收。

本次验证：81 项非集成测试通过；16 项 SAPIEN 集成测试通过（包含六场景 RGB-D、FPGA 复位和九项反馈/备用模型检查）；统一透明材质路径后，六场景 RGB-D 再次通过。六场景各 100 步静置检查无失败，最大物体漂移约 1.001 mm，四路相机 RGB 和深度均有效。报告位于 `outputs/asset_validation/report.json`。

下列结果是上一轮模型调整前的验证记录，不代表本次 5430 转子和试管模型修改后的状态。六个任务此前曾通过 seed 42 的完整规划与实际接触操作：混匀转移、热循环、离心、清洗入干燥箱、旋涂转闪蒸、FPGA 测试。除混匀外，其余完整流程采用无渲染模式；渲染另行验证。所有回合成功结束时 `running=false`，旋涂回合的 `flash_running=false`，FPGA 回合的 `powered=false`。结果汇总为 `outputs/asset_validation/completed_experts.json`。这是一组固定种子的回归结果，不代表随机种子总体成功率。
