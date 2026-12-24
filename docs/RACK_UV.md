# 从立式玻片到带膜基底

> 这里说明单片基准。一次清洗和烘干多片、逐片臭氧旋涂的任务见[多片共架制膜](BATCH_FILM.md)。

默认的 `film` 从同一满载梳槽里选一片 25 × 25 × 2 mm 玻片。物理场景中只有这片玻璃参与后续制膜。成片应在输出盘中平稳放置，膜面朝上，机械臂松开并退离。检查包括前驱液单剂量转移、承片台带动玻片、湿膜干燥、退火和冷却。

[交互核对页](../outputs/rack_uv_film/inspect.html) · [整线视频](../outputs/rack_uv_film/full_chain.mp4) · [逐帧原速版](../outputs/rack_uv_film/realtime.mp4) · [动作近景](../outputs/rack_uv_film/highlights.jpg) · [本地验证记录](../outputs/rack_uv_film/README.md)

## 工位与交接

| 阶段 | 机械臂做什么 | 如何判定 |
|---|---|---|
| 立式装片 | 从 15 个竖槽中夹出一片，保持直立插进圆架第二道槽，松开 | 玻片两边都有接触，未夹上表面，原架其余 14 片留在原槽。圆架固定槽底承托目标片 |
| 整架入杯 | 夹偏心长提杆，提起带片圆架，垂直放进预装去离子水的烧杯 | 架底落在杯内，玻片仍直立，最高角低于模拟液面。烧杯保持在桌上 |
| 整杯清洗 | 两指夹住杯壁，将整个烧杯放进 S60H 槽内网篮，松开并按启动键 | 清洗时由槽承托网篮、网篮承托杯、杯承托架、架承托片。不能把架直接放进槽。槽内已有独立的耦合水 |
| 先取杯再取架 | 抓住杯壁提出整杯，回到台面并松开。改抓提杆，提出整架 | 检测整杯离开网篮和回台接触。提架时杯留在台面 |
| 整架烘干 | 经台面交接，开 FD 56 门，夹提杆把整架放到下层固定搁架，退臂关门。到温并保持后开门提回整架，落台、关门 | 玻片在槽内，杯留在桌上，架在搁架上。搁架接触与双指重新夹紧可以有短暂重叠。计时以关门且达到温度条件为准 |
| 从干架取片 | 整架离箱后夹住玻片两侧，上提离槽，转腕约 90°，正面向上落在两桌间的交接盘 | 出箱前取片会失败。相邻工位切换工作臂时，玻片实体 ID、所有物体及关节状态连续 |
| 装入 UV 臭氧仪 | 夹住 PSD-UV4 上盖把手开盖，从交接盘取片，平放样品台，松手退离，合盖 | 需测到开盖、双边夹持、样品在台、释放和闭盖联锁。开盖后才从交接盘拾片，干架取片发生在开盖前 |
| 处理与取片 | 拨后部电源，按 TIME，再按 START/STOP。完成曝光和闭盖等待，拨回关位，开盖取出。放到第二只交接盘，合上空盖 | 在每个物理子步检查盖位，记录开关角、按键实际行程与样品位置。既要断电也要重新开盖，只有抓住并提离处理台才算取出 |
| 旋涂及后处理 | 开 Ossila 盖、夹取处理过的玻片、放入托座。双臂配合操作移液器，滴液并归还，合盖按键旋涂。停转取湿膜，转至热台干燥与退火，回盘冷却 | 同一玻片在托座上跟转，液体计量状态守恒。未完成 UV 处理、少一次活塞行程、未退火或未冷却均不能交付 |

四台 UR7e 使用 Robotiq 2F-85 与 [PASCAL 指片](SUBSTRATE_HANDLING.md)。排布、轨迹和计时均为这个场景的实验设计。MPlib 规划使用仿真物体位姿和接触反馈，执行端接收绝对关节目标。杯、架、片和网篮为独立刚体，搬运通过重力、碰撞和摩擦求解。载荷包络只参与路径规划。没有给玻片增加夹耳、用吸附约束带动载荷，也没有在两张桌之间重置场景。离线渲染才加载已记录的逐帧状态。

## 实物参照和明确假设

| 部件 | 可核对的依据 | 在本场景中的处理 |
|---|---|---|
| 立式料架 | [Ossila E102](https://www.ossila.com/products/substrate-rack) 的 15 片容量及 86 × 32 × 20 mm 外廓 | 槽距 5.5 mm、槽宽 3.3 mm、槽底厚度 3 mm 为估计。原 A1 到 E3 索引依次映射到一排竖槽 |
| 清洗玻片架 | 用户提供的两张实物照片，显示灰色圆盘、平行长槽、偏心高提杆和一片立放玻璃 | 估计直径 64 mm、厚 11.5 mm、提杆顶距底 180 mm、质量 49 g。13 道几何槽，槽宽 2.8 mm、节距 3.8 mm。第 1 槽碰撞直段仅 23.10 mm，批次入口拒绝用于 25 mm 玻片；第 2–13 槽只通过名义尺寸检查，夹爪与轨迹另验。没有测得实际型号、材质耐温或多片满载性能 |
| 烧杯 | 照片可见 500 mL。选用 [Borosil 1070024 高型带嘴烧杯，产品册 1070 表](https://www.borosil.com/site/assets/files/2618/labglassware_catalogue_2021.pdf#page=36) 的 77 mm 外径、140 mm 高度 | 符合 2F-85 夹持范围的建模参照。杯壁 1.65 mm、底 2.6 mm、空杯 185 g、初装 DI 水 300 mL 为假设。水质量随杯，静态液位按内径计算，忽略排液、晃动、浮力和溅出 |
| 超声槽 | 原 ChemLab Elmasonic S60H 与[网篮规格](https://www.fishersci.co.uk/webfiles/uk/web-docs/PP_ELMASONIC_S60H_GB.PDF)，[Elma 使用说明](https://www.elmaultrasonic.com/faqs/) | 使用实际网篮外观和分片碰撞，网篮底留出耦合水空间。提杆高于槽口，原可拆槽盖预先放在一旁。未加电动升降或自动盖。仿真只检查间接清洗的几何和计时 |
| 烘箱 | ChemLab [BINDER FD 56](https://www.binder-world.com/uk-en/products/drying-ovens/product/fd-56) | 继续使用等比 0.8 模型。为给提杆留出净高，初始化只装固定下层搁架。门被动铰接，机械臂开关。电源和恒温设定预先就绪，外部逻辑统计载荷保温时间 |
| UV 臭氧仪 | [Novascan PSD 系列](https://www.novascan.com/uv-ozone-cleaners/)和[型号资料第 3 页](https://static1.squarespace.com/static/65a1800ad64a904bbb6b3c20/t/6745f9750fbad74fd26a4cc5/1732639095135/Novascan%2BPSD_PSDP_Series_Brochure%2Band%2BOptions%2BList%2B2024_2.pdf#page=3)，[PSD-UV3/4 手册 §4.11](https://microfluidics.cnsi.ucsb.edu/wiki/lib/exe/fetch.php?media=tools%3Anovascanozonecleaner%3Anovascan_uv-ozone_cleaner_user_guide.pdf#page=11) | 选手动预置计时版 PSD-UV4。外廓基准 393.7 × 304.8 × 266.7 mm、4 英寸灯栅。样品台预先调好并锁定，电源线预接，后部开关初始关闭。按键、摇臂、铰链、灯栅和密封边按产品照片及操作说明建模。局部坐标、行程、角度、摩擦及质量为估计，无自动开门、传送台或自动吹扫 |
| 旋涂及退火 | 原 ChemLab Ossila L2001A3、手动移液器、IKA RCT digital，见[已有几何说明](FILM_WORKFLOW.md) | 托座无真空，旋涂程序预选，移液器带吸头，热台预热。玻片上的液滴、湿膜、干膜与成膜外观来自模拟材料状态 |

真实产品名称用于确定参照。照片中的杯及操作者实验室的臭氧仪品牌均未确认。资料和实物照片不随工程分发。几何参数集中在 [wash_labware.py](../src/sci_sim/wash_labware.py) 和 [uv_ozone.py](../src/sci_sim/uv_ozone.py)。[catalog.json](../src/sci_sim/catalog.json) 和 [benchmark.yaml](../configs/benchmark.yaml) 是说明清单，修改这两个文件不会改变物理引擎。

当前移液器是 [manual_p200](../src/sci_sim/resources/bundled_assets/labware/manual_p200/asset.contract.json) 描述的程序化模型和可动物理柱塞；旧 `digital_micropipette/model.glb` 是未启用的外观备选。圆架和 UV 仪器的来源、几何假设及碰撞检查见[资产修复说明](FILM_ASSET_REPAIR.md)。这些资产契约写入场景 `asset_metadata`，并随 Xbox 的 `session.json` 保存；它们的尺寸说明不是替代 Python 构建器的配置入口。

## 时间和验证范围

- 仿真物理频率 240 Hz，控制与记录频率 20 Hz。每条命令有 12 个接触采样。玻片抓持监测一对相对侧边，承载杯和提杆时记录每个子步两指中较小的力。默认检查在 0.001 N 的检测阈值以上记录机器人与场景、机械臂之间的接触，并复核对象和接触部位。
- 曝光、闭盖等待分别取 PSD-UV4 的 15 分钟档和手册等待范围的 5 分钟端点。模型把这两段的 1 分钟映射为 1 仿真秒。其他时钟是各自的任务阈值。超声和旋涂各 2 秒，烘箱代理到达 60 °C 设定附近后保持 5 秒，湿膜在热台干燥 2 秒、退火 3 秒，回盘至少冷却 2 秒。视频快放倍率另行标注。
- 模型只校验设备操作、空间接触和流程顺序。没有求解声场、去污、湿度、紫外剂量、臭氧生成及消散、溶剂挥发、结晶或膜厚。上述时间、温度和力不能直接用作实机工艺或安全设定。真实设备还需依据实物、说明书及现场安全条件确认排风、联锁、夹持力和耐温。

## 复现

在项目根目录的仿真环境中运行。请给每次试验指定新目录。自有的 `trace.pkl` 供本地复核，外来记录优先用只读 JSON 检查器。

```bash
run=outputs/verify_rack_uv
python -m sci_sim film --seed 42 --stock-slot C2 --stride 1 --save-actions --output "$run"
python scripts/check_film.py "$run/report.json"
python scripts/check_film_trace.py "$run" --csv --challenges > "$run/audit.json"
python scripts/check_stock_slots.py --seed 42 --through-beaker --output "$run/slots.json"
python scripts/render_rack_uv.py "$run" --movie --stills --transfers --realtime
python scripts/render_glass_line.py "$run" --models --output "$run/models"
python scripts/inspect_substrate.py "$run"
```

- `report.json` 给出工位、抓取、仪器事件、接触、处理状态和末态。`check_film_trace.py` 从物体姿态和关节状态另算入槽、浸没、烘干、联锁及抓持，并用在内存中删改的副本检验拒绝能力。`--csv` 另存 `edges.csv`、`transfers.json` 和 `custody.csv`。最后一份逐控制帧记录玻片中心距桌面高度、片面倾角、支撑关系、炉门和臭氧仪的关节与计时。还包括每个物理子步对提杆、杯壁的较弱侧指垫接触力。空白表示该帧未采集此量，零表示实测读数为零。
- `check_stock_slots.py` 为每个槽位重新初始化满载料架。默认测试取片和竖直插槽。`--through-beaker` 还检查抬腕、转向、夹持提杆、整架入水和松手后撤。这些短回合不计作制膜成功。
- `--replay-actions "$run/commands.json"` 从初始场景重发控制指令，不会重置中途状态。`--obstacles` 仅用于显式的干扰对照。普通采集不生成干扰物。旧布局由 `--legacy` 或旧版指令带选择。
- `--separate-scenes` 分别测试单桌，按前一桌的实测托盘位姿初始化下一桌，不能用作同一实体连续交接的证明。单独启动 `spin_coating` 时，已清洗和干燥的来片是初始条件。默认整线必须自证这两个状态。
- 渲染器从头到尾覆盖控制时间轴。`--movie` 输出带倍率和工序说明的 `full_chain.mp4`，`--realtime` 输出所有记录帧的 `realtime.mp4`，`--stills` 输出 18 张近景和索引图。`--transfers` 单独导出 7 次夹片动作的原速跟拍。中文标题使用 Noto Sans CJK 字体。
- `--models` 提取记录帧中的 GLB 模型，包含装片圆架、杯中圆架和臭氧仪两种盖位。长宽单位为米，Y 轴向上。导出后重新读回检查边界尺寸。

本地打开 `inspect.html` 可旋转查看 7 个模型快照。使用“整线回放”可按工序定位，通过控制步左右两键前后逐帧检查。变速版每帧对应一个实际采样点，原速版可逐控制步复核。使用“夹片与受力”可点击两侧受力曲线回看对应视频帧。请将录像、索引文件和核对页保留在同一目录。

## 四臂数值数据

```bash
python scripts/film_transitions.py "$run"
python skills/experiment-sim/scripts/export_lerobot.py --manifest "$run/numeric/manifest.json" --validate-only
```

在安装了 LeRobot 0.7.0 的独立 Python 3.12 环境中使用同一份清单。导出器会通过 LeRobot 加载器逐行回读所有声明的通道。

```bash
python skills/experiment-sim/scripts/export_lerobot.py --manifest "$run/numeric/manifest.json" --root "$run/lerobot" --repo-id local/rack_uv_4arm
```

每行包含动作前关节位置和速度、实际下发的四臂绝对关节及夹爪指令、动作后奖励、终止标志、成功标志、阶段和工位序号。单位是 rad 和 rad/s。两桌边界只计一次。该导出只含数值通道和选中的复核回合，未包含相机图像。单桌四相机 RGB-D 的采集接口继续使用 `collect`。

## PSD-UV4 重建模型接入（2026-12-24）

默认紫外臭氧工位现加载 `instruments/novascan_psd_uv4/model.sim.urdf`，视觉来自 Blender 重建网格；详见该目录的 `README.md`。原程序化机壳、面板和把手不再生成。把手、样品台、两枚按键与背面竖向摇臂的交互坐标均已更新，任务计时、互锁和成功条件保持原要求。新过程记录包含 `uv_geometry`，检查器按记录中版本对应的样品台坐标判断。

已通过默认工位静置、四相机 RGB-D、双种子整线资产检查和局部探针接触。UR7e 试开盖在接近直立时发生 Cartesian IK failed，完整开盖及专家薄膜回合尚未通过；旧录像和旧命令轨迹不代表新模型的执行结果。
