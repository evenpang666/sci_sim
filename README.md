# Sci-Sim：双臂实验室 ManiSkill benchmark

面向实验室具身操作的 ManiSkill 工程原型：七张实验桌、每桌独立柜式双臂架台、随包内置的仪器与耗材模型、每桌四路 RGB-D 和基于 MPlib 的示范采集。包含混匀转移、热循环仪、离心机、Elmasonic S60H 超声清洗、Ossila 旋涂、FPGA 测试和独立 LubanCat-4 烧录七个操作流程。LubanCat-4 当前支持查看、渲染与遥操作；完整专家和自动采集尚未实现。清洗、旋涂以及烧录/启动反馈包含明确标注的流程代理。

[钙钛矿薄膜制备](docs/RACK_UV.md)在两张相邻实验台上连续运行。四台 UR7e 从 15 片竖放玻片中选取一片，装入圆架。整架浸入去离子水，整杯进入超声槽。清洗后先取回整杯，再提出整架入烘箱。出箱后夹取单片，完成紫外臭氧处理，随后上片、滴液、旋涂、干燥、退火和冷却。用 `python -m sci_sim film --seed 42 --stock-slot C2 --stride 1 --save-actions --output outputs/recheck` 保存动作和逐帧证据。

[多片共架制膜](docs/BATCH_FILM.md)保留同一组自由玻片，一次整杯超声、一次整架烘干，随后从最外侧依次取片，分别进行紫外臭氧处理、移液、旋涂、退火与冷却。使用 `python -m sci_sim film-batch --stock-slots B3 C1 C2 C3 D1 --carry-scale 0.38 --output outputs/five`。上述命令运行相邻槽方案。隔槽方案在相同命令上追加 `--grooves 2 4 6 8 10 --insert-tilt 12` 并选择新的输出目录。可查看[隔槽整线](outputs/film_batch_5/spaced_chain.mp4)、[相邻槽整线](outputs/film_batch_5/full_chain.mp4)、[取片顺序对照](outputs/film_batch_5/order_review.mp4)、[邻片碰撞与取放近景](outputs/film_batch_5/collision_review.mp4)和[三维间隙复核](outputs/film_batch_5/review.html)。

[可选器具干扰实验](docs/FILM_OBSTACLES.md)保留为独立对照。使用 `--obstacles` 或 `--obstacles wet` 指定额外器具。默认制膜和数据采集均无这些器具。原有干扰实验报告对应旧布局，使用 `--legacy` 可重现原模型。

本地验收材料见[整线视频](outputs/rack_uv_film/full_chain.mp4)、[关键动作](outputs/rack_uv_film/highlights.jpg)和[复核说明](outputs/rack_uv_film/README.md)。这些输出单独存放。前一版平放进片的材料保留在 `outputs/edge_film/`。

2026-12-12 更新的六个场景均已用双 UR7e 和 2F-85 夹爪从初始状态运行到成功终态，随机种子为 42。[动作设计与视频复现](docs/SCENE_DEMOS.md) 列出了每个场景的动作、检查项和渲染命令。

2026-11-14：默认 UR7e + 2F-85 的三个任务在种子 42/43 下均已从 reset 完成实际规划与接触操作；24 项回归检查通过，并采集、回读了一条 424 帧的成功 LeRobot 示范。有限回合检查不代表大规模随机化成功率。见 [基本任务说明](docs/BASIC_TASKS.md) 和 [验证记录](docs/STATUS.md)。

2026-11-15：前一版清洗与旋涂任务曾通过 seed 42/43 完整操作；该结果不代表当前 ChemLab 仪器任务已经验证。

2026-11-16：旋涂场景同桌接入闪蒸，正方形玻片依次完成旋涂与转移闪蒸。最终 seed 42/43 完整回合通过，50 项回归检查通过；视频与历史验证记录见 `docs/STATUS.md`；该历史流程已由新的 Ossila 仪器任务替代。

2026-11-20：六场景仪器外观与动态反馈更新：独立运动的混匀头/转子、状态驱动的发光屏幕、材质/倒角/耗材细节与故障停机复位。型号参考、仿真边界及预览命令见 [资产与动态反馈](docs/INSTRUMENT_ASSETS.md)。

## 场景和机器人

| 任务 | 环境 ID | 仪器与成功条件 |
|---|---|---|
| LubanCat-4 烧录 | `SciSim-RockchipFlash-v0` | 浅槽测试座辅助放板、连接 OTG、按 MR 接电源、MASKROM 识别后释放 MR、主机升级、等待首次配置与自动重启、断线并按结果分流；识别与烧录/启动为代理 |
| FPGA 芯片载板测试 | `SciSim-FPGATest-v0` | 放置载板、插电源与 JTAG 接头、上电、配置、运行测试，PASS 后关电；接触判定和通电互锁 |
| 混匀并转移离心管 | `SciSim-MixTransfer-v0` | Vortex-Genie 2；夹持试管接触混匀头 2 秒，再放入目标架并释放 |
| 操作热循环仪 | `SciSim-ThermalCycler-v0` | Bio-Rad C1000；开盖、放 PCR 板、关盖、旋紧旋钮、接触屏幕启动按钮、完成抽象计时 |
| 操作离心机 | `SciSim-Centrifuge-v0` | Eppendorf 5430；开盖、放样品管和配平管到对置孔位、关盖、启动 |
| UV 臭氧与旋涂 | `SciSim-SpinCoating-v0` | 以已干燥玻片为输入，操作 Novascan PSD-UV4 的盖、后开关和面板。处理后取片，放入 Ossila 托座，手动移液、旋涂、热台干燥退火和回盘冷却 |
| 整杯清洗与整架烘干 | `SciSim-SlideCleaning-v0` | 立片入架，整架入 DI 水，整杯放入 Elmasonic S60H 网篮，按键清洗。先取杯再取架，带片进出 FD 56，单片转平后送入交接盘 |

默认 **UR7e + Robotiq 2F-85**，可切换 `ur5e`、`franka`（Panda）、`xarm6`；四种机械臂均装配同一 2F-85。UR7e 使用 Universal Robots 官方 `config/ur7e`，官方该配置复用 UR5e 外观网格，不是把 UR5e 类改名。

每张桌尺寸 1.4 × 0.9 m、台面高 0.76 m。架台为带脚轮的柜体、开槽顶板和 T 形圆柱支架：一根竖直圆柱加一根左右水平圆柱，二者直径均为 180 mm，略大于当前 UR7e 资产约 151 mm 的基座宽度。水平圆柱轴心高 1.43 m，两端为真实的 45° 斜切面，机械臂底座直接贴合切面；视觉和碰撞使用同一个封闭斜切网格。柜体与桌边间隔约 5 cm；两侧切面中心分别为 `(-0.245, -0.74, 1.43)` 和 `(0.245, -0.74, 1.43)` m，安装轴分别为 `(-1,0,-1)/√2` 和 `(1,0,-1)/√2`，即朝左右外侧、向下 45°。UR7e/UR5e 根坐标系直接位于切面中心；Franka/xArm6 原碰撞网格略低于其局部 Z=0 平面，分别沿安装轴补偿 0.0335/0.533 mm，避免基座网格嵌入架台，实际位姿写入采集清单。照片未提供尺寸，当前尺寸为建模假设；架台保持独立，脚轮仅为几何，采集时柜体固定于地面。

四种机械臂各自的左右初始关节角由 MPlib 在新安装姿态下离线求解，见 `resources/mount_homes.json`。frontcam 位于架台顶部前方、朝向桌面，避免立柱遮挡工作区。

`--layout lab` 是七桌十四臂总览；`--layout single` 是单桌双臂任务。总览有每桌四路、共二十八路相机，采集使用单桌四路：`frontcam`、`sidecam`、`left_wristcam`、`right_wristcam`。默认 640 × 480，20 Hz，理想渲染深度；不模拟 RealSense 的噪声、遮挡孔洞或主动红外物理。

## Linux 安装

推荐 Ubuntu + NVIDIA GPU + Vulkan，Python **3.12**。CPU PhysX 做接触仿真，GPU Vulkan 做渲染；v0 明确限制每进程一个环境，批量采集用多个独立进程。WSL2 的 CUDA 可用并不保证 Vulkan 渲染可用，需要分别检查。

```bash
# Ubuntu 系统依赖；WSL 内不要安装 Linux NVIDIA 内核驱动
sudo apt-get update
sudo apt-get install -y libvulkan1 vulkan-tools libgl1 libegl1 libx11-6 libxext6 libxrender1 ffmpeg

# 已安装 uv 后，在项目根目录
bash scripts/setup_linux.sh
source .venv/bin/activate
export SCI_SIM_DATA_PYTHON="$PWD/.venv-data/bin/python"
sci-sim prepare-assets
```

固定接口版本：ManiSkill 3.0.1、SAPIEN 3.0.3、MPlib 0.2.1、LeRobot 0.7.0。后者要求 Python ≥3.12。其余依赖由安装器解析，尚未提供经过部署验证的完整锁文件。

仿真/规划和数据写入使用两个独立环境：MPlib 0.2.1 要求 NumPy <2，而 LeRobot 0.7.0 要求 NumPy ≥2。采集器通过本地子进程写数据，不要将两个 extras 混装。ManiSkill 3.0.1 自带示例策略依赖旧版 MPlib，本项目通过 `constraints/mplib.txt` 明确覆盖到 0.2.1，仅调用自己的专家接口。

本机已安装的 WSL 发行版名为 `SciSim-Ubuntu`，Linux 用户为 `scisim`。在 PowerShell 进入它，再激活项目配置：

```powershell
wsl -d SciSim-Ubuntu -u scisim
```

```bash
cd /mnt/c/Users/15261/Documents/GitHub/sci-sim
source scripts/activate_wsl.sh
sci-sim render --layout lab --output outputs/overview.png
python scripts/validate_scenes.py --output outputs/validation/wsl --steps 100
```

本机 WSL 使用 Mesa llvmpipe **CPU 软件 Vulkan**，不是 RTX GPU 渲染；激活脚本仅在当前 shell 指定其 ICD。无显示窗口的 RGB-D 与截图已实测可用，交互窗口尚未验证。原生 Windows 环境 `.venv-win` 也已通过场景渲染与步进。ManiSkill 官方不承诺 WSL 的 GPU 仿真/渲染支持，正式大规模采集仍应使用原生 Linux GPU，见 [安装说明](https://maniskill.readthedocs.io/en/latest/user_guide/getting_started/installation.html)。

三台仪器（Vortex-Genie 2、Bio-Rad C1000、Eppendorf 5430）和耗材的 GLB/OBJ、纹理、关节/碰撞参数及来源清单位于 `src/sci_sim/resources/bundled_assets/`，随项目源码提供。从源码安装后即可使用，无需手动打包，也不需要 AtomBridge 仓库、插件或原始 MJCF。默认模式为 `--instruments bundled`；旧参数 `--instruments atombridge` 作为兼容别名，仍然只读取本地资产。`--instruments procedural` 保留旧版预览模型，但没有可操作的热循环仪旋钮，不支持完整热循环专家流程。

机器人资产仍通过 `sci-sim prepare-assets` 从官方来源下载：原始文件在 `upstream/`，URDF/SRDF 在 `robots/`，下载地址与 SHA256 在 `manifest.json`。可写资产目录按以下顺序选择：`SCI_SIM_ASSET_DIR`、源码检出目录下的 `assets/`、安装版的 `${XDG_CACHE_HOME:-~/.cache}/sci-sim/assets/`，不依赖启动目录。仪器和耗材默认读取包内资源。可写目录中的同名副本需带有 `manifest.json`。自动选择的仪器副本还需包含混匀仪、热循环仪和离心机的新版 URDF。显式指定 `SCI_SIM_ASSET_DIR` 时仍优先使用该目录中带清单的仪器副本。动画网格等生成文件只写入可写目录，不修改安装包。保留上游版权与许可文件，不要把仪器近似模型标注为厂家 CAD。

可选的 `sci-sim prepare-instruments` 将包内仪器和耗材复制到可写资产目录；`import-instruments` 是此命令的兼容名称，不再接受外部 `--source`。正常运行无需此步骤。

### 从源码安装

```bash
# 在项目根目录，将源码安装到已有的 Python 3.12 仿真环境
# 或直接使用上文 scripts/setup_linux.sh 创建环境并安装
uv pip install --python <sim-python> --override constraints/mplib.txt -e '.[sim,planning]'
<sim-python> -m sci_sim prepare-assets --robots ur7e
<sim-python> -m sci_sim render --task thermal_cycler --layout single --output overview.png
```

离线部署时，还需迁移已经准备好的整个机器人资产目录（包括 `robots/`、`upstream/`、`manifest.json`），用 `SCI_SIM_ASSET_DIR` 指向它，并预先安装 Python/仿真依赖及 Vulkan 驱动。项目源码内置的是仪器和耗材，不包含机器人下载包、Python 环境或系统驱动。第三方模型的来源和许可说明见 [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md)。

## 查看和采集

```bash
sci-sim catalog
sci-sim view --layout lab --robot ur7e
sci-sim render --layout lab --output outputs/overview.png
sci-sim view --task thermal_cycler --layout single --robot franka

# LubanCat-4 本地资产评审；支持查看、渲染和遥操作
sci-sim view --task rockchip_flash --layout single
sci-sim render --task rockchip_flash --layout single --output outputs/rockchip_flash.png
sci-sim teleop --task rockchip_flash --layout single --rockchip-scenario success

# 执行实际规划/接触操作；添加 --render 显示 Linux 上的实时窗口
sci-sim demo --task mix_transfer --seed 42
sci-sim demo --task thermal_cycler --seed 42
sci-sim demo --task centrifuge --seed 42
sci-sim demo --task slide_cleaning --seed 42
sci-sim demo --task spin_coating --seed 42
sci-sim demo --task fpga_test --seed 42

sci-sim collect --task mix_transfer --robot ur7e \
  --episodes 10 --max-attempts 100 --seed 42 --split train \
  --root datasets/mix_ur7e_train --repo-id local/mix_ur7e_train

sci-sim collect --task thermal_cycler --robot ur7e \
  --episodes 10 --root datasets/thermal_ur7e_train
sci-sim collect --task centrifuge --robot ur7e \
  --episodes 10 --root datasets/centrifuge_ur7e_train
```

### Xbox EEF 遥操作与资产诊断

安装可选的 SDL/pygame 输入依赖后，可以在现有任务场景中用 Xbox 手柄控制一只活动机械臂的 EEF，检查资产碰撞、抓取点和操作路径：

```bash
uv pip install --python .venv/bin/python -e '.[sim,planning,teleop]'
sci-sim xbox --probe
sci-sim xbox --task thermal_cycler --robot ur7e --arm left \
  --collision-policy report --record outputs/teleop/thermal_42
sci-sim xbox --task film --robot ur7e --seed 42 --no-randomize
```

默认从暂停开始，A 键循环切换暂停、普通控制和 0.1 倍速度的精细控制。film 场景包含清洗与旋涂两站共四只手臂，X/Y 分别循环选择上一只/下一只；RS 或 C 切换碰撞体积显示。完整按键、死区、碰撞记录和已知限制见 [Xbox 遥操作说明](docs/XBOX_TELEOP.md)。

每次尝试按种子重新采样器械、试管架和烧杯的 XY 位置（±18 mm），耗材随其支架放置，拒绝重叠和越界布局。v0 不随机化姿态、仪器类型、材料或物体质量。训练/验证/测试使用不同种子区间；不同数据集仍需自行避免重复使用同一 split 和种子序列。

专家使用 RRTConnect 到达预抓取点，通过逐点逆运动学与密集碰撞检查完成笛卡尔接近、插入、铰链弧线及旋钮旋转；TOPP 进行时间参数化。UR 逆解优先保持避开立柱的肩肘分支。双臂分时规划，另一只臂和所有场景碰撞体进入 FCL；手指与被抓取物、携带物与指定支撑体允许接触。携带物保留实际复合碰撞形状，盖子上的旋钮随盖一起规划。持物约束仅用于规划，物理执行依靠夹爪接触。抓取失败、跟踪误差、掉落、双臂碰撞、超时会丢弃回合并记录。

数据默认保存在本地，不自动上传 Hugging Face。目标目录必须不存在；没有覆盖或隐式续写。成功回合不足时命令退出码为 2，并保留已成功的数据与全部尝试报告。

示范专家使用仿真提供的物体位姿、关节角和接触信息，包括插管前的姿态反馈；它不是仅根据相机图像决策的策略。RGB-D 和动作供后续学习使用。

FPGA 场景使用程序化测试座、独立动态载板与接头；不依赖 AtomBridge 仪器资产。流程参考 Digilent 官方手册，连接器与载板按机器人操作需求放大，线缆仅作视觉表达，配置与功能测试为计时代理。详见 [FPGA 测试说明](docs/FPGA_TEST.md)。

LubanCat-4 使用真实资料派生的板卡视觉、独立碰撞和原创浅槽测试座，两侧留有取板缺口。
测试座提供辅助导向，偏差落板后可靠自动归中尚未验证。设备失败后正确断线、送入失败区也可完成任务。
资产、协议和证据见 [烧录任务说明](docs/ROCKCHIP_FLASH.md)、[交付与验证](docs/LUBANCAT4_VALIDATION.md)
及 [浅槽测试座](docs/LUBANCAT4_TEST_NEST.md)。板卡精确 V1R2 外观尚未验收，官方 CAD/丝印衍生资产的再分发许可待核实；当前为本地工程评审版本。

## 数据契约

下列 RGB-D 契约适用于单桌双臂 `collect`。连续四臂的关节与命令导出使用 [film_transitions.py](scripts/film_transitions.py)，其数据范围和复核方法见[整线说明](docs/RACK_UV.md)。

- `observation.state`：左右臂各自全部关节的 qpos、qvel，包含夹爪被动关节；名称在 feature schema 中。
- `action`：左臂关节目标 + 左夹爪目标 + 右臂关节目标 + 右夹爪目标，单位 rad。UR/xArm 是 14 维，Franka 是 16 维。不是末端 delta pose。
- `observation.images.*`：四路 uint8 RGB，LeRobot 原生 lossless image features。
- `observation.depth.*`：四路 uint16 毫米深度，0 表示无效值，LeRobot depth marker；不是 8-bit 伪彩色深度。
- `observation.camera.*`：每帧保存内参和 world-to-camera OpenCV 外参，包括运动腕部相机。
- 同一行严格为 `obs[t]`、`action[t]` 和该动作之后的 `next.reward/done/success/phase`；在第一个终止成功帧停止。
- `meta/scisim_manifest.json`：版本、任务配置、资产清单、阶段名表 `phases` 和单位约定；跨版本读取 `next.phase` 时按该数据集自己的阶段名表解码。
- `meta/scisim_episodes.jsonl`：成功回合随机种子、初始位姿与任务结果。
- `meta/scisim_attempts.jsonl` / `scisim_summary.json`：含失败的全部尝试及总体成功率，避免只报告保留数据的成功率。

LeRobot 加载器将存储的 uint16 深度转换为 float32 张量，数值仍为毫米，未除以 255。`scripts/validate_dataset.py` 与 `scripts/check_dataset.py` 可验证往返一致性；其产物明确标为诊断数据，不属于成功示范。

## 模型边界与下一步

默认仪器保留 AtomBridge 的分部件外观、纹理、主盖铰链及 C1000 压力旋钮；尺寸来自网格测量，未经厂家图纸独立核对。SAPIEN 使用基础碰撞体和任务专用近似，包括开放的反应槽、插管导向孔和机器人抓盖把手。盖子操作限位为 1.65 rad（约 94.5°），旋钮以转角达到 1.4 rad 表示旋紧；该判定不代表真实拧紧扭矩或厂家规定圈数。屏幕按钮按表面法向接触，其他次级锁杆固定。

PCR 板采用本地 AtomBridge 模型的 114 × 76 mm 外廓，夹爪直接夹持短边；这是可操作的缩放模型，并非标准 SBS 尺寸。微量管已改为 44 mm 长、10.8 mm 管身直径的程序化锥底薄壁结构，管盖固定；六孔架缩为 112 × 72 mm，采用上下导向孔。100/250/600 mL 烧杯按 DURAN 常见外廓建模，增加薄壁、卷口、导流嘴与刻度。玻片清洗架具有排水开口、定位梳槽及 25 × 75 × 1 mm 玻片。尺寸来源、机器人夹持适配和验证方法见 [耗材资产说明](docs/LABWARE_ASSETS.md)。

整线的圆形清洗架按两张实物照片建模。玻片、圆架、500 mL 烧杯、网篮各自参与接触求解。左侧工位的 FD 56 只安装下层固定搁架，机械臂开关箱门并整架搬运。右侧工位的 PSD-UV4 使用手动铰链盖，平台预调后固定。详见[模型尺度、操作顺序与证据](docs/RACK_UV.md)。上文中的长载玻片架属于旧耗材资产。

混匀是接触时长任务，不求解流体；热循环为抽象计时，不模拟温控；离心机为加载与互锁任务，按 5430 模型提供的孔位姿态将等质量管装入对置孔位，不模拟高速离心动力学或分离过程。未实现耗材开盖/拧盖和真实实验程序设置。制膜任务通过固定托盘在相邻机械臂之间分步交接，其他工位不包含跨桌运输。

当前完整任务验证限于默认 UR7e 和记录中的随机种子；其他机械臂已验证场景构造与初始保持，尚未验证这些完整操作策略。正式发布 benchmark 数据集前，需要在目标 Linux GPU 上扩大随机种子覆盖、统计全部尝试的成功率，并校准任务代理与实物的差异。

超声清洗的验收依据包括浸没深度、烧杯与网篮承托、按键接触、计时和整杯取回。水量和水面为静态近似，声场、去污效果、热湿传递、紫外辐照和臭氧浓度均未求解。ChemLab 来源和本地适配见 `src/sci_sim/resources/bundled_assets/instruments/CHEMLAB_ASSETS.md`。

```bash
pytest -m 'not integration'
SCI_SIM_INTEGRATION=1 pytest -m integration
```

旋涂工位保留 Ossila 无真空托座、手动移液器和 IKA 加热板。吸头已装好，旋涂程序预选，热台已预热。移液器柱塞由另一台机械臂按压，顺序与接触均参与验收。玻片上的薄膜表示流程状态，未预测膜厚和器件性能。详见[工艺边界](docs/RACK_UV.md)及[前驱液烧杯](docs/BEAKER.md)。

## 来源

- 默认仪器：随包提供的 `src/sci_sim/resources/bundled_assets/instruments/`；其 AtomBridge 来源相对路径与哈希保留在该目录的 `manifest.json`，仅作来源记录，不用于访问外部仓库。
- [ManiSkill 多机器人示例](https://github.com/mani-skill/ManiSkill/blob/main/mani_skill/envs/tasks/tabletop/two_robot_pick_cube.py)
- [UR 官方描述与 UR7e 参数](https://github.com/UniversalRobots/Universal_Robots_ROS2_Description/tree/0eb1a861f7772fceb38510d90fa2f98ec668070c/config/ur7e)
- [ManiSkill XArm6 / Robotiq 资产](https://github.com/haosulab/ManiSkill-XArm6/tree/v0.1.1)
- [旧版程序化 Bio-Rad T100 规格](https://www.bio-rad.com/sites/default/files/2021-08/10000145577.pdf)
- [旧版程序化 Eppendorf 5425](https://www.eppendorf.com/ar-en/Products/Centrifugation/Centrifuges/Centrifuge-5425-5425R-p-PF-934144)
- [Vortex-Genie 2](https://www.scientificindustries.com/products/vortex-genie-2)
- [LeRobot Dataset API](https://huggingface.co/docs/lerobot/main/api/datasets)

详细几何与型号来源也见 `src/sci_sim/catalog.json`。

## 可复用实验仿真 Skill

新增 [experiment-sim](skills/experiment-sim/SKILL.md)：将照片/CAD/实验流程到场景建模、设备适配、资产/动作/布局联合优化和 LeRobot 采集的工作流提炼为独立技能。场景规范可表达任意型号、数量的机械臂、仪器和传感器；新硬件仍需实现适配并完成验证，当前 Sci-Sim 内置后端保持上述支持范围。

便携工具不依赖 Codex，可由其他 harness 读取 SKILL.md、使用 [JSON 工具清单](skills/experiment-sim/tools.json)，或直接调用 CLI：

```bash
python skills/experiment-sim/scripts/sim_skill.py init \
  --output outputs/my-experiment --robot "自定义机械臂" --task "移液并称重" --photo /path/to/reference.jpg
python skills/experiment-sim/scripts/sim_skill.py validate --scene outputs/my-experiment/scene.json
python skills/experiment-sim/scripts/sim_skill.py preview \
  --scene outputs/my-experiment/scene.json --output outputs/my-experiment/layout.svg
python scripts/package_experiment_skill.py --output outputs/experiment-sim.zip
```

`init` 归档参考图并生成规范，图片理解与三维建模由使用技能的 agent 和后端完成；`preview` 仅生成布局概念图。通用 NPZ → LeRobot 导出器支持任意 state/action 维度、相机与仪器遥测，在独立数据环境运行，保留所有尝试并完整回读已导出帧。具体接口、依赖和边界见 [harness 接入](skills/experiment-sim/references/harness.md) 与 [数据契约](skills/experiment-sim/references/lerobot.md)。
