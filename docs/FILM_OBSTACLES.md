# 薄膜制备中的可移动器具干扰实验

> 当前默认流程见[整杯清洗、整架烘干与紫外臭氧处理](RACK_UV.md)。本文的实验数字和示例坐标来自原布局。复现时在 `film` 后加 `--legacy`。新版保留可选开关，按设备占地调整了器具位置，历史成功率不适用于新线。

在[连续薄膜制备](FILM_WORKFLOW.md)中，给四台机械臂共享的两张实验台增加空量筒或洗瓶，分别检查规划中止、实际接触、倾倒和最终成膜。普通 `film` 命令不放这些器具，`collect` 不提供这一选项。无需改数据集配置或退出后手动复原。

## 启用与复现

在项目的 Python 环境中运行。示例使用随机种子 42、满盘中央的 C2 玻片和 CPU 物理仿真。每个命令都重新创建场景，清洗到制膜的交接期间不重置。所有预设只用于连续场景。

```bash
# 原任务，保持原输出位置、采样间隔和场景
python -m sci_sim film

# 启用四件器具，仍由原来的规划器执行任务
python -m sci_sim film --obstacles

# 逐个检查，避免第一处阻塞掩盖后续环节
python -m sci_sim film --obstacles feed
python -m sci_sim film --obstacles panel
python -m sci_sim film --obstacles door
python -m sci_sim film --obstacles dose
python -m sci_sim film --obstacles wet

# 同一支 100 mL 量筒向后移 52 cm，其余设置不变
python -m sci_sim film --obstacles wet_clear

# 四件相同的器具移至桌面后方
python -m sci_sim film --obstacles parked
```

原规划器能读取仿真器中的器具几何和位置。本实验保留原有终止条件和碰撞检测。任务中途停止时命令返回 1，并保留停止前的轨迹和原因。执行成功仍可能发生器具接触，需另查接触记录。不能把返回码单独用作无碰撞判据。

| 预设 | 新增自由刚体 | 关注的动作 | 种子 42 的底面中心 x、y，单位 m |
|---|---|---|---|
| `none` | 无 | 无障碍对照，默认 | — |
| `feed` | 250 mL 量筒 | 从原片盘取片后向清洗篮横移 | −0.880，−0.224 |
| `panel` | 250 mL 洗瓶 | 夹爪接近超声清洗机面板 | −1.431，−0.343 |
| `door` | 100 mL 量筒 | 开关烘箱门、向层架送片 | −0.384，−0.170 |
| `dose` | 25 mL 量筒 | 从移液器架向取液位移动 | 0.170，−0.290 |
| `wet` | 100 mL 量筒 | 旋涂仪向热台转运时的前臂扫掠 | 0.370，−0.305 |
| `wet_clear` | 同一支 100 mL 量筒 | 仅将 wet 的量筒向后平移 52 cm | 0.370，0.215 |
| `combined` | 三支量筒和一个洗瓶 | 同时放入 feed、panel、dose、wet，单写 `--obstacles` 即启用 | 见各行 |
| `parked` | 与 combined 完全相同的四件器具 | 将器具移出上述通道 | y 均为 0.215，x 依次为 −1.10、−1.45、0.20、0.50 |

放置时使用世界坐标，台面 z 为 0.76 m。底面比桌面高 0.05 mm 开始自由沉降。底座、瓶身和导管参与物理接触。器具没有焊接、轨迹驱动或触发后自动倾倒的机制。初始时按原片盘与清洗篮的实际间隙给量筒底座每侧留出 2 mm 余量。若容不下，就将其放在出篮至共用托盘的通道上。跨种子分析时须按 `initial_m` 区分这两类位置。程序接口为 `make_line(film_obstacles="feed")`，默认值为 `"none"`。

## 追加诊断：重新下发基准动作

若原规划器预见碰撞，轨迹会在实际接触前中止。可另做控制指令回放，检查没有重新规划的情况下原动作会发生什么。这组结果与原规划器分开报告。

```bash
python -m sci_sim film --save-actions
base=outputs/film_obstacles/plan/none/commands.json
python -m sci_sim film --replay-actions "$base"
python -m sci_sim film --obstacles feed --replay-actions "$base"
```

只有成功的录制才保存动作。回放时种子和槽位必须匹配，四台机械臂的关节目标及夹爪开度按 20 Hz 重新下发，命令逐步比对。玻片、机械臂和器具的运动仍由物理引擎计算。记录中的操作名和预期持片臂用于标记阶段和检查抓取。不会写回原轨迹中的位姿、夹持力或成功状态。碰撞、早停或累积偏差可能使本次结果改变。如果在接触前已失败，不能据此认定器具撞倒了玻片。此功能仅用于仿真诊断。

有时全程回放先在清洗台失败，无法检验制膜台上的摆位。可以在另一回合用 `--replay-from-coating` 让原规划器执行清洗，交接通过后才重发制膜段指令。两段共用同一物理场景，中途不重置、不校正玻片位姿。该对照在报告中标作 `open_loop_after_wash`，单独保存在 `outputs/film_obstacles/replay_coating/<预设>`。它与全程回放结果分开统计。

```bash
python -m sci_sim film --obstacles door --replay-actions "$base" --replay-from-coating
```

## 如何读取一次结果

未指定 `--output` 时，原任务仍写到 `outputs/film`。开启器具、录制或回放后分别写到 `outputs/film_obstacles/plan/<预设>` 或 `outputs/film_obstacles/replay/<预设>`，每控制步留一帧。多次运行同一条件可用 `--output` 另指定目录。本次留存的实测材料单独放在 [runs 目录](../outputs/film_obstacles/runs/)，见[实验记录](../outputs/film_obstacles/README.md)。本地输出和本地测试按仓库约定不随 Git 分发。

- `report.json` 的 `success` 仍代表原任务，包括同一块玻片连续交接、双侧持片、烘箱干燥、定量滴液、旋涂、热台干燥与退火、成品盘冷却。以顶层结果为准。规划失败时任务状态机本身可能尚未标为失败。
- `obstacles.contacts` 只记录新增器具与桌面之外物体的接触。每个 240 Hz 物理子步将接触点法向冲量的绝对值求和并除以步长，大于 0.001 N 才计入。同一器具与同一物体按接触对汇总，首末子步之间不一定连续受力。桌面支撑单独计数。机械臂编号 0、1 对应清洗台，2、3 对应制膜台。门、移液器等造成的间接接触单独列出，`robot_contact` 只表示连杆直接接触。
- `obstacles.bodies` 的 `max_tilt_deg` 是器具自身竖轴偏离竖直向上的最大角度。首次达到 60° 记为 `first_tip`。底面中心低于台面 40 mm 的首个物理子步另记为 `first_drop`。这些是实验判据。移位、倾倒、触碰和任务失败分别统计。
- `undisturbed_success` 要求原任务成功且新增器具无非桌面接触、无倾倒。视为仿真验收的附加指标，不改变任务终止行为。未加器具时不创建监测器。
- `obstacles.csv` 记录每个控制步的器具位置、wxyz 四元数和倾角。全线第一个动作对应第 1 步。物理步号从 1 计，除以 12 后向上取整即全线控制步。各阶段 `events[].step` 加上 `initial_control_step` 后对应同一时间轴。

```bash
trial=outputs/film_obstacles/plan/feed
python scripts/check_film_obstacles.py --trace "$trial"
python scripts/render_film_obstacles.py "$trial" --view feed --steps 516 578
python scripts/render_film_obstacles.py "$trial" --view feed --clip 490 578 --size 1280 720
python scripts/check_film_obstacles.py --trace --commands "$base" outputs/film_obstacles/replay/feed
```

核验工具默认只读 JSON 和 CSV。只有受信任的本地逐步轨迹才可用 `--trace` 和渲染脚本读取。图像与视频取自实测位姿，视频按 20 fps 输出。无轨迹或 `--stride` 大于 1 时可使用不带 `--trace` 的核验命令。相机仅用于复现记录，不参与规划。机械臂的碰撞网格与显示外壳略有不同，判断接触以物理子步记录为准。

本次图片与视频可按[镜头索引](../outputs/film_obstacles/figures.csv)中的相机名和全线步数重新导出。例如，查看烘箱门推动量筒和湿膜转运回放时的前臂接触。

```bash
runs=outputs/film_obstacles/runs
python scripts/render_film_obstacles.py "$runs/plan_door" --view door_pull --steps 3600 3671 --clip 3567 3733
python scripts/render_film_obstacles.py "$runs/post_wet" --view wet_contact --steps 10772 --clip 10719 10793
```

普通回放和原任务可能在碰到器具前已出现偏差。单量筒对照只改变起始位置，但清洗与交接时刻可能不同。请按交接点对齐制膜段，再核对接触前的机械臂与玻片状态。湿膜放到热台后，须同时确认承托和松爪才记录接片。玻片法向与竖直方向的点积须大于 0.97，约相当于倾角小于 14.07°。未通过此条件只表示当前姿态不合格。

## 器具模型与边界

量筒按 [DURAN 六角底量筒规格表](https://parkesscientific.com/p/duran-21390-measuring-cylinders-hexagonal-base-class-a-with-certificate?pvari=4712) 的外径、高度与刻度建模。25、100、250 mL 三种规格的外径与高度分别为 21 × 167、29 × 256、39 × 331 mm。玻璃器身有开口、倾倒唇、蓝色刻度、六角底座，碰撞近似采用 20 段薄壁。洗瓶按 [Thermo Scientific Nalgene 250 mL](https://www.thermofisher.com/order/catalog/product/jp/en/2401-0250PK) 的 61 mm 直径与 175 mm 总高建模，含旋盖和弯管。

以上仅以外形尺寸为依据。玻璃壁厚、底座、密度、空洗瓶质量及惯量、摩擦与恢复系数均为仿真假设。洗瓶按单刚体处理。未模拟溶剂流动、破碎、形变、污染或真实膜质。结果用于比较执行方式和摆位，不能外推到真机碰撞概率。
