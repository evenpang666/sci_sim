# 安装和实际验证记录

## 2026-12-16：LubanCat-4 资产与独立任务

新增 `SciSim-RockchipFlash-v0` 的独立状态与场景分派，保留旧 `fpga_test`。
16 组纯状态验证、7 组注册/命令行/依赖检查及四种故障配置的录制元数据往返通过。
遥操作会话现在同时保存配置、布局种子、初始布局、资产元数据与最终任务状态；
修复 NumPy 多元素数组在 JSON 录制时误调用 `.item()` 的问题。
UR7e、单桌、seed 42 下，旧 FPGA 完成 100 步保持，最大对象位置变化约 1.0003 mm；
其他旧任务各 5 步重置保持通过，新任务也完成 5 步加载检查。
以上结果覆盖薄接入与初始物理回归。资产另交付 Blender 5.3.0 源工程、独立视觉 GLB、
双面 4K 基色/ORM、独立碰撞、来源及可重复导出脚本；运行任务资产约 27.5 万三角面。
SAPIEN 两处 10 秒静置、局部板卡抓取释放、两插头插拔与释放保持、MR 和主机 Start 接触、
错误端口与四种分流组合已分别取证；局部探针不证明完整机械臂执行。
官方旧 STEP 与底面 DXF 的版本差异使精确 V1R2 外观仍未通过最终验收，再分发许可待核实。
任务协议、官方依据与代理范围见 [任务说明](ROCKCHIP_FLASH.md)，
源工程、预览、最终原始报告与未完成项见 [交付与验证报告](LUBANCAT4_VALIDATION.md)。

## 2026-11-20：FPGA 芯片载板测试

新增 `SciSim-FPGATest-v0`：放置载板、插电源与 JTAG 接头、上电、配置、测试通过后关电。最终 UR7e seed 42/43 完整回合分别 **1449/1439 步**成功；67 项非集成测试、7 项场景/物理判定集成检查通过。实验室扩为六桌十二臂二十四路 RGB-D，已验证 reset、step、渲染。两个接头和载板独立参与接触物理；线缆为视觉模型，配置与功能测试为计时代理。早期插接失败与修复边界、资料来源及操作视频见 [FPGA 测试说明](FPGA_TEST.md)。


## 2026-11-16：清洗后整套入干燥箱，先拉后推开门

第四张桌增加带透明观察窗、竖直铰链门和搁板的干燥箱。清洗后保留烧杯与玻片槽的嵌套关系，先把整套载荷放回桌面；右臂抓把手拉开约 26°，松爪换位后用指端推开，整套入箱并关门。最终 seed 42/43 从 reset 完整运行，分别 **4478/4121 步**成功；56 项回归、五场景各 100 步稳定性与 RGB-D 检查通过。仍为五桌十臂、二十路相机。视频及物理轨迹位于 `outputs/slide_drying/`；任务终点为关门，没有启动加热或真空。（历史文档已随任务重建归档替换。）

## 2026-11-16：旋涂后新增闪蒸

第五张桌新增带观察窗翻盖、多孔托盘外观和启动按钮的闪蒸仪。完整链路为旋涂完成并停转、开两台仪器盖、转移同一正方形玻片、关闭闪蒸盖、按键运行；最终 seed 42/43 分别以 **6633/6310 步**完整成功。50 项回归、五场景各 100 步稳定性与 RGB-D 检查通过。视频、近景和原始证据位于 `outputs/spin_flash/`；闪蒸采用默认 2 s 计时，不模拟真空、传热或溶剂挥发。（历史文档已随任务重建归档替换。）

## 2026-11-15：旋涂玻片形状修正

历史任务记录：旧版程序化旋涂演示已由 ChemLab Ossila Spin Coater 任务取代；旧成功步数和图像不代表新任务验证结果。新资产与任务验证记录应以本文件末尾的 ChemLab 重建条目为准。

## 2026-11-15：新增旋涂场景

前一版旋涂任务曾实现：开盖、放玻片、移液器吸褐色液体、单滴释放、归架、关盖、按键旋转。UR7e seed 42/43 完整回合分别以 2693/3040 步成功，运行段玻片实际转动约 12.30/12.23 rad。42 项回归检查、五场景各 100 步稳定性与 RGB-D 检查通过；总览扩为五桌十臂二十路相机。液体转移为针尖位置/停留时间模型，托盘由关节电机驱动，玻片通过摩擦旋转。旧版记录仅供历史参考，不适用于 ChemLab 任务。

## 2026-11-15：新增清洗玻片场景

前一版清洗任务曾实现，完整五步操作在 UR7e 的 seed 42/43 下分别以 1448/1439 步成功完成。33 项回归测试通过，四场景各 100 步与 RGB-D 检查通过，并验证四桌八臂十六路相机。透明烧杯、提杆玻片槽和预装水超声槽为程序化模型；水/清洗为视觉与计时近似。旧版记录仅供历史参考，不适用于 ChemLab 任务。

以下为此前三个场景的历史记录。

更新于 2026-11-14，Asia/Shanghai。场景可运行与完整任务成功分别记录。

## 第五版：三个基本操作任务实际完成

默认双 UR7e + Robotiq 2F-85、AtomBridge 重建仪器，最终策略在两个随机布局种子上均从 `reset` 完整执行成功。使用 WSL CPU PhysX/MPlib；下表是六个有限回合的功能检查，不是大规模 benchmark 成功率。

| 任务 | seed 42 | seed 43 | 实际步骤 |
|---|---|---|---|
| 混匀并转移 | 成功，424 步 | 成功，425 步 | 左架取管、接触混匀头、右架放管并释放 |
| 热循环 | 成功，2754 步 | 成功，2815 步 | 开盖、直接抓放 PCR 板、关盖、夹持旋转压力旋钮、屏幕接触启动 |
| 离心 | 成功，2557 步 | 成功，2552 步 | 开盖、依次插入样品管/对置配平管、关盖、接触启动 |

- 可复现命令和具体判据见 [基本任务说明](BASIC_TASKS.md)。执行没有设置物体位姿或固定抓取约束；规划携带物仅作为 FCL 碰撞模型，实际抓取依赖接触力。示范专家使用仿真真实位姿和接触信息。
- 最终六份 JSON：`outputs/tasks/final_mix_transfer_42b.json`、`final_mix_transfer_43.json`、`verified_thermal_cycler_42.json`、`final_thermal_cycler_43.json`、`verified_centrifuge_42.json`、`verified_centrifuge_43.json`。同名 PKL 保存实际状态，MP4/PNG 由这些状态渲染。
- 调试中的失败记录保留。尤其 `final_centrifuge_43.json` 记录了配平管插入后倾倒；随后增加插入前测量抓持偏移与姿态反馈，在两个种子下重新完成全流程。旧失败、断点后缀验证和最终整回合结果不能混合计算成功率。
- 台面加深到 0.90 m，柜体与桌边留 5 cm；仪器向机械臂一侧布置以满足抓盖可达性。架台保持第四版等径圆柱 T 形和两侧真实 45° 切面。
- 重建 AtomBridge 离心管/PCR 板外观及 C1000 可转动旋钮；添加管架导向、反应槽、对置插管导向、抓盖把手和按钮接触代理。PCR 板采用 114×76 mm 缩放外廓；旋紧判据为 ≥1.4 rad，并非实际扭矩。流体、温控和高速转子物理未模拟。
- 规划修复了倾斜机器人基座坐标转换、复合持物碰撞体、UR 肩肘逆解选择及笛卡尔轨迹跟踪。轨迹由 RRTConnect、逐点 IK、密集碰撞检查和 TOPP 生成。
- WSL 最终回归 **24 passed**，包含三场景实际 RGB-D；日志 `outputs/tasks/pytest_final.log`。其他机器人仍只具备此前场景构造/初始保持检查，没有完整专家任务成功证据。
- **实际成功示范采集**：`datasets/basic_mix_demo_42`，seed 42，一次尝试一次成功，424 帧、20 Hz、四路 160×120 RGB-D。LeRobot 0.7.0 回读首/中/末帧，通过动作、深度毫米值、相机标定、末帧 done/success 检查；报告 `loader_validation.json`。它是一条成功示范，不同于早期三帧诊断数据。默认 640×480 的整回合采集尚未在本轮测量。
- 视频在 Windows 原生 Vulkan 上渲染同一组 WSL 物理快照；未把 Windows 回放当作另一轮独立任务验证。本机 WSL 仍是 Mesa 软件渲染。

## 第四版：横向圆柱两端真实 45° 斜切

- 第三版仍是平端圆柱叠加倾斜连接座，确实与机械臂基座相交；现已移除连接座，生成两端真实斜切、封闭且法向一致的圆柱网格。视觉与碰撞读取相同几何。
- 横梁中心高改为 1.43 m，与左右安装中心等高；竖柱与横梁直径均为 180 mm，安装轴保持左右朝外下倾 45°。
- UR7e/UR5e 根位姿不变。Franka 原始基座 STL 最低 Z=-0.032493 mm，xArm6 原凸分解碰撞网格最低 Z=-0.532 mm；分别向外补偿 0.0335/0.533 mm，避免源碰撞网格自身越过安装面。该补偿同步写入数据清单。
- 新增封闭网格/切面共面回归检查，以及 `scripts/validate_stand_clearance.py`：读取实际 SAPIEN 碰撞几何，检查四种模型全部连杆与整个架台，包含基座，不使用碰撞排除；检查初始化和保持 20 步后的状态，容差 10 µm。
- WSL 完整回归 **24 passed**（包含三场景 RGB-D）。四种模型共 8 次架台碰撞检查通过：UR7e/UR5e 最大接触深度约 0.0673 µm，Franka/xArm6 未检测到接触。记录为 `outputs/revision4/pytest.log` 和 `outputs/revision4/clearance.json`。
- 实际渲染近景 `outputs/revision4/mount_detail.png` 与全架台图 `outputs/revision4/stand.png` 已人工查看。此检查仅验证架台几何和初始保持状态，不代表完整任务轨迹成功。

## 第三版：等径圆柱 T 形支架（历史，端面相交已由第四版修复）

- 按用户最新纠正，用竖直圆柱与左右水平圆柱替换方柱和倒梯形顶部；两根圆柱直径统一为 180 mm。
- 当前 UR7e 碰撞网格测得基座 XY 外廓约 151 mm，因此采用略大的 180 mm 支撑直径。水平圆柱轴心高 1.49 m。
- 左右端短圆形连接座保留机械臂根位姿与朝外下倾 45° 的轴向；视觉几何和碰撞几何同步修改。
- 删除旧倒梯形网格文件；新版渲染为 `outputs/revision3/stand.png`，混匀场景已实际步进 20 步并检查无任务失败。
- WSL 回归测试 23 项通过，包含三场景 RGB-D 和实际基座安装轴检查；总览为 `outputs/revision3/overview.png`。

## 第二版：按照片修订架台与仪器（历史）

- 用户确认安装轴为左右分别朝外、向下 45°。已改为柜体、开槽顶板、单立柱、封闭倒梯形头部；机械臂实际根位姿随之修改。
- 基座中心为 x=±0.245、y=-0.74、z=1.43 m；这些尺寸为照片比例下的建模假设，并非实测尺寸。柜体与桌面独立，前缘距桌边约 10 cm。
- 四种机械臂的左右初始关节角重新通过碰撞感知 IK 求解，夹爪朝向桌面。四路相机仍为 RGB-D，frontcam 移到架台顶部前方，避开立柱。
- 历史资产生成阶段曾从用户提供的 AtomBridge 仓库只读导入并重建 Vortex-Genie 2、Bio-Rad C1000、Eppendorf 5430 的分部件网格、纹理和主盖铰链。源项目未修改，其插件未执行。
- 生成的 GLB、几何参数和源文件 SHA256 清单现已纳入 `src/sci_sim/resources/bundled_assets/`，随 wheel/源码包分发；部署无需原仓库或重新导入。
- 默认已从 T100/5425 切换为 C1000/5430；原程序化仪器仅在明确选择 `--instruments procedural` 时使用。
- 新版 WSL 测试 **23 passed**；UR7e 三场景各完成 100 步静止保持和四路 RGB-D 检查，无掉落/双臂碰撞失败。
- 新版 UR5e、Franka、xArm6 在 Windows 各完成三场景 20 步与四路 RGB-D 检查；报告位于 `outputs/revision2/{ur5e,franka,xarm6}/report.json`。前相机最终视野已检查，能够看到仪器与两侧耗材架。
- 新版证据目录：`outputs/revision2/`。`overview.png` 是三桌总览，`*_stand.png` 是架台近景；`*_instrument_open.png` 为直接设置关节角生成的几何检查图，**不是专家成功开盖轨迹**。
- 导入的基础碰撞体和主盖关节参与物理；次级锁杆/旋钮固定，5430 转子孔位仍为简化的垂直槽。温控、流体与高速旋转未模拟。
- 以下旧版轨迹失败报告保留为历史记录，不能用于新架台、新仪器的成功率判断。新版完整任务成功率尚未建立。

## 已安装环境

- WSL 3.0.5.0，内核 6.18.58.1，发行版 **SciSim-Ubuntu**，Ubuntu 26.04.1。
- 用户提供的 `ubuntu-26.04.1-wsl-amd64.wsl` 已导入，虚拟磁盘在项目 `.wsl/Ubuntu/`。
- Linux 用户 `scisim`；未设置密码或免密 sudo。系统管理通过 `wsl -d SciSim-Ubuntu -u root`。
- 仿真环境 `/home/scisim/.venvs/sci-sim`：Python 3.12.16、ManiSkill 3.0.1、SAPIEN 3.0.3、MPlib 0.2.1、NumPy 1.26.4、CPU Torch 2.7.1。
- 写入环境 `/home/scisim/.venvs/sci-data`：LeRobot 0.7.0、NumPy 2.x、CPU Torch 2.9.1、Torchvision 0.24.1、TorchCodec 0.9.1；兼容 Ubuntu 26.04 的 FFmpeg 8。
- 完整安装版本清单：`outputs/setup/sim_versions.json`、`data_versions.json`。这是环境快照，不是跨平台依赖锁。
- MPlib 与 LeRobot 的 NumPy 版本要求冲突，使用两个环境和私有子进程通信，不在一个环境强行混装。

## 图形能力

WSL 可以识别 NVIDIA GPU 的 CUDA 设备，但该环境提供给 Vulkan 的设备是 llvmpipe 软件渲染器。显式设置 `VK_ICD_FILENAMES=/usr/share/vulkan/icd.d/lvp_icd.json` 后，SAPIEN 软件渲染实测成功。**不能把这些结果称为 WSL GPU 渲染验证。**

`scripts/activate_wsl.sh` 激活所需环境，仅影响当前 shell。未安装 Linux NVIDIA 内核驱动，未修改用户全局代理设置。安装时的临时 WSL 代理转发已停止。

Windows `.venv-win` 环境也完成原生 Vulkan 渲染验证，使用 CPU 张量读回避开 Windows 不支持的 CUDA 图像互操作。交互查看窗口尚未验证，截图及 RGB-D 观测已验证。

## 第一版通过的检查（历史）

- WSL 完整测试：**19 passed**，包括三个真实场景 reset/step/RGB-D 集成测试。
- 默认 UR7e：三个场景各 **100 步**，种子 42；无掉落或双臂碰撞失败，耗材漂移最大约 4.3 微米。
- 每个场景 front、side、左右 wrist 的 RGB 为 320×240×3，深度为 uint16 毫米。有效深度像素比例约 53%–100%，图像非空。
- 三桌六臂总览在 WSL 内实际渲染并检查：`outputs/validation/wsl/overview.png`。
- UR5e、Franka 与 xArm6：分别完成三个场景各 20 步和四路 RGB-D 检查。xArm 重复材质问题已修复并重新验证。
- 四种机器人资产均已生成，URDF 图结构、关节、相对网格路径与材质唯一性纳入检查。
- LeRobot 写入三个真实静止场景帧，使用官方加载器读回，**全部四路深度像素完全一致**。存储为 uint16，加载为 float32，数值单位仍为毫米。状态 48 维、动作 14 维、相机内外参形状通过检查。

主要证据：

- `outputs/validation/wsl/report.json` 及同目录 RGB PNG、原始 `*_depth.npz`。
- `outputs/validation/windows/report.json`：Windows 三场景各 100 步验证。
- `outputs/validation/{ur5e,franka,xarm6}/report.json`：可选机器人验证。
- `outputs/validation/diagnostic_dataset/roundtrip_report.json`：深度往返检查。
- `diagnostic_dataset/DIAGNOSTIC_ONLY.json`：明确标记诊断帧，**不是成功任务示范**。

## 第一版未通过的完整操作（历史）

实际运行种子 42 的 UR7e 专家，修复了 MPlib 网格缩放、不唯一的障碍物名、持物模型基坐标系与接触预压问题。当前结果：

| 任务 | 实际进展 | 失败位置 |
|---|---|---|
| 混匀转移 | 右臂让位、左臂抓管、抬升、真实接触混匀 2 秒、转移、释放 | 820 步后试管最终放置未满足位置/直立条件 |
| 热循环仪 | 抓取盖把手并开始抬盖 | 486 步后 screw 规划失败；实际盖角约 -0.365 rad，未达到开盖条件 |
| 离心机 | 抓取盖把手并开始抬盖 | 490 步后 screw 规划失败，未达到开盖条件 |

详见 `outputs/validation/wsl/expert_{mix,thermal,centrifuge}.json`。碰撞检查没有被关闭，也未在执行过程中设置物体位姿或粘接物体。尚无可报告的完整任务成功率，尚未产生成功 benchmark 示范数据。仍需调整试管架约束、精细放置和盖子操作的抓持/可达性，并进行多种子评估。

完整 `collect` 入口也已运行：种子 42、160×120、一个混匀回合，执行 820 步后正确将未成功回合丢弃，保留 0 个示范并写入失败报告。见 `outputs/validation/collection_smoke/meta/scisim_summary.json` 和 `scisim_attempts.jsonl`。这验证了失败过滤与报告链路，没有验证成功示范的端到端采集。

## 复现

PowerShell：

```powershell
wsl -d SciSim-Ubuntu -u scisim
```

Ubuntu shell：

```bash
cd /mnt/c/Users/15261/Documents/GitHub/sci-sim
source scripts/activate_wsl.sh
sci-sim render --layout lab --output outputs/overview.png
SCI_SIM_INTEGRATION=1 pytest -q
python scripts/validate_scenes.py --output outputs/validation/recheck --steps 100
python scripts/validate_expert.py --task mix_transfer --output outputs/validation/expert_recheck.json
```

专家验证失败会保留 JSON 并返回非零退出码。正式采集的成功条件保持不变。

## 2026-11-20 仪器资产与动态反馈

六场景完成状态驱动的屏幕、混匀头/转子视觉动画、材质与倒角、耗材细节更新。81 项非集成测试与 16 项集成测试通过；六场景各 100 步 RGB-D/静置检查通过，最大漂移约 1.001 mm。六项完整任务 seed 42 均成功；除混匀采用 RGB-D 运行外，其余完整回归为无渲染接触/规划测试。外观预览与任务成功证据分别保存，详见 [资产与动态反馈](INSTRUMENT_ASSETS.md)。

## 2026-11-20 耗材比例与接触模型更新

重建微量管、六孔架、100/250/600 mL 烧杯及五片玻片载架，加入开放内腔、阶梯导向孔、排水梳槽和真实量级的壁厚。完整测试套件 105 项通过（含 20 项集成测试）。六场景静置/RGB-D 检查通过；混匀、离心、旋涂至闪蒸的 seed 42 完整专家回归通过。**新尺寸下清洗至烘干的完整专家回归未通过**，失败在烘干柜附近的 IK/空臂回撤碰撞检查；前一节的六任务成功记录属于本次耗材改动之前的版本，不能当作当前版本的六任务成功证据。详见 [耗材资产与验证范围](LABWARE_ASSETS.md)。

## 2026-11-20 中央干燥箱与左开右放

按用户建议将干燥箱移到中部、清洗机移到右侧；右臂负责清洗搬运与入柜，左臂负责开关门。改为垂直夹持，加入把手接近后的抓握路径预检，右侧暂存区与两臂等待位避开门扇通道。最终 seed 42/43 从 reset 完整成功（4164 / 4949 步），最终门角约 0.0203 / 0.0202 rad；106 项测试通过。前述耗材版本的清洗失败已在此布局下通过回归。（仅为旧版历史记录；当前任务流程已重建。）证据在 `outputs/centered_dryer/`，完整成功视频为 `verified_42.mp4`。

## ChemLab 清洗与旋涂任务（2026-12-10）

- 增加 Elmasonic S60H 与 Ossila Spin Coater ChemLab 资产，固定数据集 revision `3b67020dcccb22e60be3235f32b39d03da5959ab`，并保留 CC BY-NC 4.0 来源说明。`model.sim.urdf` 将需抓取部件分离，源 URDF 保持原样。
- 新入口为 `slide_cleaning` 与 `spin_coating`；清洗和旋涂周期均为定时状态代理，不表示已验证清洗效果或成膜曲线。
- UR7e、seed 42、single layout 下两个任务各完成 100 步 reset/静态保持；清洗载架漂移 5.94 mm、篮筐 1.00 mm；旋涂基片 1.00 mm、移液器 4.00 mm。资产目录校验通过。
- UR7e seed 42 专家流程尚未端到端通过：Elmasonic 在首次盖子动作的规划阶段失败；Ossila 盖子接近路径报告近似 RRT 结果/碰撞。没有放宽碰撞约束或成功条件，当前不宣称任务演示可用。四种机器人全量 reset、视觉检查与专家演示仍需完成。
- Ossila 场景新增 BINDER VD 56 源 URDF/碰撞几何，旋转 90° 以把门扇扫掠留在台面内，并将旋涂仪、载架和移液器布局纳入占地/边界检查。100 个随机布局样本通过；UR7e seed 42/43 各完成 100 步静置检查，基片漂移 1 mm、移液器漂移 8 mm，未触发掉落。尚未验证渲染、门扇实际扫掠接触或专家规划；VD 56 未接入机器人操作流程，外接真空源、温控与干燥过程均未模拟。

## 2026-12-11 Ossila 模型与任务状态适配

- 任务专用 `model.sim.urdf` 的 `chuck_joint` 改为连续旋转；源 `model.urdf` 保持有限角度示意模型不变。运行时以 24 rad/s 速度目标驱动，并用实际关节角速度判断旋涂是否有效。
- substrate 继续作为任务运行时独立 actor，但现在记录其相对 chuck 的初始位姿并在旋涂期间显式刚性随动；检测记录随动误差，不再把摩擦接触当作旋转来源。
- reset 默认上电；Start、Stop、闭盖、电源、面板准备和卡盘/基片运动均纳入状态机。旋涂完成不能只靠计时，运行中开盖、Stop 或断电会失败。
- 面板使用最小有序协议：`key_menu_0` rising edge 后 `key_menu_1` rising edge；持续按住不重复计数。移液器检测使用显式针尖局部坐标和源/样品区域几何代理。
- Ossila 近侧操作改由右臂负责，另一臂负责移液器和面板；VD 56 继续保留视觉和规划碰撞。布局预检已加入门扇扫掠区检查。
- 本阶段验收聚焦模型、事实、状态机、检测、契约和静态布局一致性，不把 `expert demo` 端到端通过作为阻断条件。当前仍可能在 Ossila/VD 56 相关 IK 和路径阶段失败；完整路径调试另行处理。完整 ChemLab panel runtime、CFD 和膜厚模型不在本次范围内。

## 2026-12-12 VD 56 干燥箱最小运行时适配

- Ossila 场景中的 BINDER VD 56 不再只有视觉和规划碰撞：新增独立的 `DryingOvenState`，默认上电、常压、环境温度，门关节保持可被机械臂手动操作。
- 新增门开/关、样品在下层搁板、上电、外接真空泵、准备、运行、完成、温度、压力和失败原因事实。当前 Ossila 的 substrate actor 可作为任务级样品被识别，不改变旋涂任务自身的成功条件。
- 新增最小设备协议：配置、启动、停止/故障、电源和泵连接；启动要求闭门、样品已装载并释放，真空模式要求外接泵；运行中开门、取样、断电或失泵立即失败。
- 利用源模型 `control_buttons` link 的两个外侧碰撞区域提供任务级 rising-edge Start/Stop 接触事件；由于源资产没有拆分五个 RD4 按键，本适配不宣称完整面板菜单已实现。
- 温度/压力使用可重复的时间常数代理，明确不代表真实加热器、真空泵、CFD、蒸发或膜厚物理。完整 RD4 面板手势与机械臂 demo 路径仍待后续接入。
- 新增 VD 56 状态机单元测试；当前新增测试与 Ossila 适配测试共 12 项通过。规划碰撞和 expert demo 仍不作为本阶段验收条件。

## 2026-12-11 Elmasonic 可拆盖与 GLB 篮筐适配

- 任务仿真 URDF 移除了源模型中的滑动盖和固定篮筐；源 `model.urdf` 未改动。通过 `scripts/build_elmasonic_task_parts.py` 从 `model.glb` 独立提取盖、盖把手和篮筐视觉网格。
- 场景将盖和篮筐作为动态独立物体创建，保留简化碰撞代理与把手抓取区域；二者质量/惯量沿用资产中的工程估计值，不代表实测物理参数。
- 专家流程改为移除并停放盖子、装载篮筐、放回盖子后启动；清洗结束后再次移除盖子，再取出篮筐和载架。任务布局为盖子停放区预留空间，状态判定改为检测盖子是否停放/放回。
- 本次实现尚未运行仿真或端到端专家回归。此前记录的首次盖子规划失败属于旧滑动盖实现；新实现的抓取、放置、接触与规划结果待验证。

## 2026-12-13 Ossila 替换为 ChemLab 热板

- 确认仓库已有完整的 `ika_plate_rctdigital` 热板资产：源 `model.urdf`、`model.glb`、碰撞代理、资产契约和操作面板描述均在 `src/sci_sim/resources/bundled_assets/instruments/ika_plate_rctdigital/`。
- Ossila 场景已用 IKA Plate RCT digital 替换 BINDER VD 56；热板位于后左侧，前排保持 `source rack → Ossila → target rack`，布局不再为真空箱门扫掠预留空间。BINDER 资产文件本身未删除，仍可供其他场景复用。
- 热板使用任务级温度/等待代理，默认设定温度 `120 °C`；旧 `drying_oven_*` 字段保留兼容别名，尚未调专家流程、Xbox 热板按键交互和真实热传递/溶剂挥发模型。
- 已通过编译、Ruff、资产布局校验、Ossila/UR7e/seed 42 静置 100 步和渲染检查；seed 42 基片漂移约 `4.2e-8 m`。专家流程仍不作为本阶段验收条件。

2026-12-16：LubanCat-4 测试台增加原创浅槽导向、23 mm 双侧取板缺口、石墨底板与倒角细节。名义 10 秒静置、约 45 mm 局部取板、插头/MR/主机操作及旧任务回归通过；偏差落板仍有失败，定位为辅助导向。源工程与证据见 [测试座报告](LUBANCAT4_TEST_NEST.md)。
