# LubanCat-4 独立烧录任务

`rockchip_flash` 使用独立的板卡资产、场景适配与状态机，环境 ID 为
`SciSim-RockchipFlash-v0`。现有 `fpga_test` 保留；删除旧任务不应要求改写
`src/sci_sim/rockchip_flash/` 中的代码或迁移旧任务专属资产。

本轮重点是可编辑、可检查的真实板卡资产和局部接触操作。完整专家策略与自动采集尚未实现。
视觉合格、接触可用、完整机器人执行是三个独立结论，状态机测试不能替代后两项。

测试台已增加原创浅槽导向与双侧抓取缺口，保留供电、OTG 和 MR 操作空间。它作为辅助放置工具，偏差落板的可靠自动归中尚未通过；几何、可编辑源工程与验证见 [浅槽测试座](LUBANCAT4_TEST_NEST.md)。

## 板卡资料与资产边界

资料核查对象为标准 LubanCat-4，目标修订版 `EBF410116V1R2_20251107`。
官方 V1R2 DXF 的 PCB 轮廓约为 85 × 56 mm。参考资料于 2026-12-16 下载；
来源、下载内容、哈希与许可见
[来源清单](../src/sci_sim/resources/bundled_assets/instruments/lubancat4/sources.json)，
模型坐标与物理近似见
[资产契约](../src/sci_sim/resources/bundled_assets/instruments/lubancat4/asset_contract.json)。

官方整包中存在 STEP 板卡模型，但 R1 与 R2 目录的 STEP 字节相同；
较大整包的 V1R2 TOP/BOT DXF 也字节相同。不能仅凭解压目录名称宣称模型已逐器件匹配 V1R2。
最终模型需要与对应版本尺寸图、独立 TOP/BOT DXF、位号图和照片交叉核对。

官方文档版权页保留野火电子版权，当前未找到明确的 CAD 再分发许可。
下载的 CAD、图纸与照片留在忽略的本地参考区，不能将“可下载”解释为允许纳入仓库发布。
源文件和衍生资产各自记录许可状态；在未解决许可和修订版核对前，不能将官方 CAD 的发布状态写成已获许可。

资产目录约定为 `src/sci_sim/resources/bundled_assets/instruments/lubancat4/`：

- `.blend` 保留板卡、器件、附件、参考、碰撞和交互坐标的编辑结构。
- 视觉 GLB 分别表达板卡和刚性插头，纹理与 buffer 自包含。
- PCB 正反面分别使用 4K 图集；运行资产目标总计不超过 30 万三角面。
- 碰撞使用独立基本体与凸件，保留插口入口、插入通道、抓取边缘和 MR 操作空间。
- 供电和 USB 插头是刚体；线缆曲线只作视觉表现，不模拟柔体或线缆接触。
- 米制、Z 向上、原点、GLB 导出轴转换，以及所有插口、按键和抓取坐标写入资产契约。
- 质量、质心、惯量和摩擦有实测依据时注明来源，否则明确标为估计。

## 官方流程与任务协议

首版选择 Debian `update.img`、eMMC、RKDevTool 的 MASKROM 升级路径。
官方烧录指南的顺序是断开全部电源、先连 OTG 和主机、按住 MASKROM、再接独立供电，
主机显示发现 MASKROM 设备后松开按键，再选固件并升级。
官方首次启动指南说明烧录后的第一次启动会配置机器，并在一两分钟后自动重启。
这些资料并未要求本任务采用固定三秒 MR 长按或升级后必须手动 Reset。

任务将顺序表达为以下阶段。板载 MR 与主机升级控件是不同交互目标。

| 阶段 | 操作与可观测条件 |
| --- | --- |
| `place_board` | 板卡放到测试台，稳定且机械手已释放。 |
| `connect_usb` | 保持断电，将烧录 USB 插头接入正确 OTG 口。 |
| `hold_mr` | 按住板载 MR。 |
| `connect_power` | 持续按住 MR，再插入独立供电插头。 |
| `wait_maskrom` | 保持两条连接及 MR，等待主机报告 MASKROM。 |
| `release_mr` | 主机已识别 MASKROM，此时松开 MR。 |
| `host_flash` | 在主机端发起 Debian `update.img` 升级。 |
| `flashing` | 等待写入结束；此时尚未判为启动成功。 |
| `first_boot` | 首次系统配置代理。 |
| `rebooting` | 首次配置后的自动重启代理。 |
| `booting` | 等待最终启动结果。 |
| `disconnect` | 根据结果提示，断开供电与 USB；断开顺序不限。 |
| `sort_board` | 释放板卡到通过区或失败区，持续稳定。 |
| `complete` | 板卡结果与分流区域一致，任务完成。 |

MR 的有效保持时间由主机识别事件决定。`detection_seconds` 是可配置的识别代理延时，
不是额外的 MR 长按规则。提前松开 MR 会得到设备/流程失败结果。
主机升级只接受进入 `host_flash` 后的新按下边沿；提前按住主机控件不会缓存一次升级。

断电准备阶段丢失 USB 可退回接线阶段。上电后，MASKROM 识别、升级、首次配置和启动期间
必须保持两条线缆；断开任一线缆会锁存设备/流程失败结果。本任务选择在观察最终结果后统一断线分流，
此规则不表示真实 Linux 启动在电气上依赖 USB 线缆。

错误端口由场景测量的实际错误插入事实报告，不能用插头经过插口附近代替。
状态机不读取机器人动作命令推断插接、MR 接触、放置稳定或分流。

## 仿真代理与可重复场景

没有真实固件执行、USB 枚举、eMMC 写入、电路或操作系统仿真。
主机识别、进度、首次配置、重启、最终启动和指示灯均由独立状态和场景反馈适配器驱动。
主机画面应明确可见其代理性质，不能将屏幕提示解释为真实 RKDevTool 结果。

`RockchipTiming` 默认阈值如下，全部为仿真秒数：

| 阈值 | 默认值 | 用途 |
| --- | ---: | --- |
| `detection_seconds` | 0.25 | 满足连接与 MR 条件后的 MASKROM 识别延时。 |
| `detection_timeout_seconds` | 3.0 | 未识别场景的超时；不是 MR 固定长按时长。 |
| `flash_seconds` | 3.0 | 升级进度代理。 |
| `first_boot_seconds` | 2.0 | 首次配置代理。 |
| `reboot_seconds` | 1.0 | 自动重启代理。 |
| `boot_seconds` | 2.0 | 重启后的启动代理。 |
| `settle_seconds` | 0.3 | 释放到正确分流区后的连续稳定时间。 |

官方硬件规格书描述 PWR 为供电后常亮的红灯，正常运行的 SYS 为绿色双脉冲心跳。
资产反馈可以依据这些可观察模式表达电源和启动状态，但脉冲时长、代理启动结果与渲染帧
都不是板卡电气测量。

`LabConfig.rockchip_scenario` 与 CLI 的 `--rockchip-scenario` 选择确定性故障，
不随运行过程随机切换。遥操作的 `session.json` 同时记录 `seed`、`layout_seed`、完整 `config`、
`initial_layout`、`asset_metadata` 和最终 `task_state`；状态导出也含 `scenario` 与全部代理阈值。
有这些元数据不代表已经采集完整专家示范。

| 配置 | 设备结果 | 触发点 | 正确分流 |
| --- | --- | --- | --- |
| `success` | `pass` | 写入、首次配置、自动重启和最终启动全部完成。 | 通过区。 |
| `not_recognized` | `fail` | 条件正确时仍不能枚举 MASKROM，直到识别超时。 | 失败区。 |
| `flash_failure` | `fail` | 写入进度结束时返回升级失败。 | 失败区。 |
| `boot_failure` | `fail` | 写入和首次配置完成，但重启后的最终启动失败。 | 失败区。 |

协议错误或连接中断同样锁存 `board_result="fail"` 和相应 `result_reason`。
错误结果一旦锁存，本轮不尝试通过重复接线或再次升级改回通过；需断线并分流，重试另开一轮。

## 设备结果与任务成败

`board_result` 表达设备/流程结果，值为 `pending`、`pass` 或 `fail`；
`result_reason` 记录识别、升级、启动或操作顺序的具体原因。

`success`、`failed` 和 `failure_reason` 表达机器人操作任务的终止状态：

- 通过板断线后放入通过区，任务成功。
- 失败板断线后放入失败区，任务同样成功。
- 板卡掉落、严重机械臂碰撞或稳定释放到错误区域，任务失败。
- 未断开两条线缆不会完成分流；机械手持有板卡经过错误区域不会被当作已经错误分流。
- 分流稳定时间必须连续；不稳定或重新抓持会清零稳定计时。
- 成功或失败终止状态锁存，不被后续动作覆盖。

设备失败不等于机器人任务失败。训练、录制和分析时应分别读取两组字段。

## 入口与验证

资产和场景适配器准备好后，使用现有入口查看、渲染与遥操作，例如：

```bash
uv run sci-sim view --task rockchip_flash --layout single --seed 0
uv run sci-sim render --task rockchip_flash --layout single --seed 0 --output outputs/rockchip.png
uv run sci-sim teleop --task rockchip_flash --layout single --seed 0 --rockchip-scenario boot_failure
```

`demo --task rockchip_flash` 和 `collect --task rockchip_flash ...` 明确报告专家策略尚未实现并返回非零状态。
直接调用自动采集接口也抛出 `NotImplementedError`；不会借用旧 FPGA 专家策略。

纯状态逻辑验证入口：

```bash
PYTHONPATH=src uv run --no-project --python .venv/bin/python python scripts/validate_rockchip_state.py
```

该脚本使用缩短的代理时长，覆盖成功流程、首次配置与自动重启、提前释放 MR、可变识别延时、
未识别超时、错误上电顺序、错误端口、提前按主机控件、升级/启动故障、
识别/升级/启动各阶段两类线缆中断、断线前禁止分流、双向错误分流、持续稳定、
物理失败输入、终止锁存、确定性重放和无效参数。
这些断言只证明给定事实输入下的状态转换，不证明事实测量正确、插拔可行或真实机器人执行成功。

薄接入与旧任务回归入口：

```bash
PYTHONPATH=src uv run --no-project --python .venv/bin/python python scripts/validate_rockchip_regression.py --output .agents/validation/rockchip-regression
```

该脚本检查命令行场景配置、未支持命令的明确退出、Gym 注册、旧阶段编号、资源契约路径、
新包导入独立性和四种故障配置的录制元数据往返。默认对旧 `fpga_test` 重置后保持 100 步，
其他任务重置后保持 5 步；此短回归只发现加载、分派与初始物理异常，不报告完整任务成功率。

2026-12-16 的 UR7e、单桌、seed 42 回归通过：16 组纯状态检查、7 组薄接入检查、
4 种故障配置录制元数据往返，以及 7 个环境的重置和短时保持。
旧 `fpga_test` 保持 100 步，最大对象位置变化约 1.0003 mm；
其余旧任务各保持 5 步，新任务也只做 5 步加载检查。
这次回归未运行 SDL 手柄会话、渲染验收、实际插拔、抓取或完整专家流程。
最终完整回归已按当前代码重新执行，报告归档于
[regression_report.json](../src/sci_sim/resources/bundled_assets/instruments/lubancat4/validation/regression_report.json)。
开发期间发现的数组元数据序列化错误已修复；最终四种场景录制元数据均能往返。

资源闭包、尺度与轴向、碰撞叠加、10 秒静置漂移
（目标 ≤1 mm、≤1°）、抓取释放、供电和 USB 插拔及 MR 按压均已有独立局部证据。
截图只证明其画面内容；探针实际动作不证明完整机械臂执行。
详见 [交付与验证报告](LUBANCAT4_VALIDATION.md)。

## 官方来源

以下链接对应 2026-12-16 保留的下载证据；官方 `latest` 页面以后可能变化，
复核时应对照来源清单中的文件哈希：

- [硬件资料索引](https://doc.embedfire.com/lubancat-rk/hardware/ebf_lubancat_rk_hardware/zh/latest/board/ebf_lubancat_rk.html)：型号、修订版与硬件下载入口。
- [V1R2 独立资料包](https://mall-ebf.oss-cn-shenzhen.aliyuncs.com/product/sync/DEMO_BOARD/LubanCat4/Datasheet/鲁班猫4_V1R2_20251107.zip)：修订版位号、原理图、TOP/BOT DXF。
- [LubanCat-4 硬件整包](https://mall-ebf.oss-cn-shenzhen.aliyuncs.com/download/Linux产品线/鲁班猫_瑞芯微系列/2-硬件资料/开发板型号/LubanCat4/LubanCat4.zip)：官方 STEP、2D 图纸与尺寸图；见上文版本一致性警告。
- [RK3588 烧录指南 §4.1.1.3](https://doc.embedfire.com/linux/rk3588/quick_start/zh/latest/quick_start/flash1_img/flash1_img.html#maskrom)：Debian/Ubuntu20 的 MASKROM 接线、识别、固件选择与升级。
- [首次启动指南](https://doc.embedfire.com/linux/rk3588/quick_start/zh/latest/quick_start/board_startup/board_startup.html)：首次配置与自动重启。
- [硬件规格书 V1.2.2](https://mall-ebf.oss-cn-shenzhen.aliyuncs.com/download/Linux产品线/鲁班猫_瑞芯微系列/2-硬件资料/开发板型号/LubanCat4/[野火]鲁班猫4开发板硬件规格书_V1.2.2.pdf)：§4.5.14 指示灯说明；该文档不自动代表所有板卡修订版外观一致。
- [官方版权声明](https://doc.embedfire.com/linux/rk3588/quick_start/zh/latest/LICENSE.html)：不能据此推导 CAD 再分发授权。
