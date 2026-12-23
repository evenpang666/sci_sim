# 多片玻片共用一个清洗架

这个任务在两张相邻实验台和四台 UR7e 上执行。每次只重置一次场景。15 片玻璃各有独立的刚体、位姿和碰撞体。选中的玻片共用去离子水清洗和整架烘干，之后按队列分别处理。已完成的玻片留在成品盘上，直到最后一片冷却。

[单片模式与仪器依据](RACK_UV.md) · [隔槽整线](../outputs/film_batch_5/spaced_chain.mp4) · [相邻槽整线](../outputs/film_batch_5/full_chain.mp4) · [五片装架与取片对照](../outputs/film_batch_5/order_review.mp4) · [五片槽位对照](../outputs/film_batch_5/spacing_review.mp4) · [三片同步取片对照](../outputs/film_batch_5/pick_compare.mp4) · [碰撞对照与取放近景](../outputs/film_batch_5/collision_review.mp4) · [原速录像](../outputs/film_batch_5/realtime.mp4) · [逐步复核](../outputs/film_batch_5/review.html)

## 当前布局的实测结果

下表来自种子 42 下的独立连续轨迹。腕角只改变从储片架上片到圆架时的夹爪朝向，玻片仍直立进入各自的槽。带载上限按原有的关节速度和加速度限制同时缩放。装架和出架两列的对象是指垫与架上非目标玻片。整架处理一列的对象是两片玻璃。单位均为 mm。

| 玻片数 | 槽号 | 装架腕角 | 带载上限 | 装架最小间隙 | 整架处理最小片间距 | 出架最小间隙 | 归位 |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 5 | 2、3、4、5、6 | 6° | 38% | 0.543 | 0.669 | 2.367 | 5/5 |
| 5 | 2、3、4、5、6 | 12° | 38% | 0.509 | 0.162 | 2.351 | 5/5 |
| 5 | 2、4、6、8、10 | 12° | 38% | 4.306 | 3.964 | 6.117 | 5/5 |
| 5 | 2、3、4、5、6 | 6° | 60% | 0.543 | 0.204 | 2.364 | 5/5 |
| 3 | 2、3、4 | 6° | 60% | 0.545 | 0.619 | 2.382 | 3/3 |
| 3 | 2、4、6 | 6° | 60% | 4.113 | 4.401 | 6.051 | 3/3 |

两组 12° 五片对照只改变槽位。三片 6° 对照也只改变槽位。按指垫与邻片的间隙，五片优先使用第 2、4、6、8、10 槽。机械臂从靠近提杆的第 10 槽开始放入，烘干后从第 2 槽开始取。若后续要试实物，建议先复测厚度、槽形、指尖和背部尺寸，再用隔槽组验证重复定位误差。隔槽能增加到邻片的距离，目标玻片本身仍需准确对准 2.8 mm 宽的槽口。

五片相邻槽、6° 装架腕角、38% 带载上限的主试验中，最小装架间隙出现在第 787 步，目标 C2 和邻片 C3 之间。最小出架间隙在第 30,325 步，仍然是同一对玻片附近。整杯返回台面时，第 4,131 步的 C2 与 C3 距离最近。该次运行的 688,104 个物理步内，机械臂对非目标玻片和片间的冲量读数峰值均为零。装架后，未使用的十片留在原储片架上。

- 五片装架时改为先装第 6、5、4、2 槽，再往第 3 槽补入 B3。前 844 步和连续装架的对照完全一致。执行到第 1,292 步后，MPlib 发现下一段下降中的右指垫会与第 2 槽 C1 冲突，整段下降没有下发。此时指垫仍距邻片 10.930 mm，物理引擎没有检测到邻片接触。
- 同一批五片在整架出箱后尝试直接取第 4 槽 C2。前 11,378 步和成功对照完全相同。第 11,595 步，指垫碰到前方的 B3 和 C1。两个玻片各自的最大单条接触读数为 65.57 和 42.91 mN。机械臂随即停止，目标玻片没有取出。
- 三片相邻时尝试先取中间片，前 9,628 个控制步和 115,536 组子步位姿与成功对照一致。第 9,848 步两指都碰到 C1，单条接触记录最高 61.34 mN。检查指垫背部很重要。
- 五片相邻时保留原带载上限，装架时的 1,363 个控制步与五片主试验一致。第 3,138 步整杯出槽时 C2 与 C3 发生接触，单条记录最高 3.70 mN。
- 保留 6° 腕角直接改用隔槽时，靠近提杆的第 10 槽和第 9 槽都出现夹爪基座与圆架的预测冲突，规划器提前停止。换成 12° 腕角后，第 2、4、6、8、10 槽顺利完成。第 1、3、5、7、9 槽仍在最后尝试放入第 1 槽时被拦停。第 1 槽碰撞几何的直段只有约 23.10 mm，短于模型中玻片的边长。
- 使用 12° 腕角且隔槽放置五片，烘干后直接取第 6 槽 C2。前 11,329 个控制步与隔槽成功组完全一致。规划器预计右夹指与第 2、4 槽的 B3、C1 冲突，在第 11,499 步后拦停，未执行下降。保持 12° 装架腕角，换为第 2 至 6 槽相邻放置，先取 C2 也在规划阶段被拦停，右夹指与 B3 预测冲突。[四组取片对照](../outputs/film_batch_5/middle_access.jpg)。
- 复核页中的偏移试算仅将两个指垫相对实际轨迹朝下一槽平移。将五片 6° 相邻槽主试验的指垫偏移 0.50 mm 后，装架的最小几何间隙约为 0.043 mm。这个离线试算无法反映重新抓取、槽口约束或受力，不能当作实机容差。

夹指与邻片之间的余量不能代替槽口的对准精度。对五片主试验的玻片碰撞盒逐个物理步切取槽口高度内的部分，测得装架时距单侧槽壁最近 0.367 mm，出架时最近 0.239 mm。两次最小值对应不同玻片。[槽口与玻片倾角](../outputs/film_batch_5/checks/slot_fit.csv)

以上是历史运行证据。当前批次入口在创建场景前检查名义槽口尺寸，含第 1 槽的配方立即报错并说明 23.10 mm 与 25 mm 的冲突。第 2–13 槽通过的仅是玻片轴对齐后的尺寸检查，不保证任意腕角、邻片配置或轨迹可达；没有放大圆架、缩小玻片或修改成功阈值。实物尺寸仍待校准。

## 复现

从工程根目录进入原 Sci-Sim 虚拟环境。需先具备与 `film` 相同的机器人和仪器资产。每次输出到新目录，防止覆盖已有的验证记录。

```bash
source .venv/bin/activate
python -m sci_sim film-batch --seed 42 --stock-slots B3 C1 C2 C3 D1 \
  --carry-scale 0.38 --output outputs/five
python scripts/check_film_batch.py outputs/five --output outputs/five/audit.json \
  --curves outputs/five/bounds.csv
python scripts/render_film_batch.py outputs/five --output outputs/five/full_chain.mp4 \
  --timeline outputs/five/full_chain.json
```

无渲染的仿真可在 CPU 上运行。渲染要有可用的 Vulkan 设备。Linux 上如已安装 Mesa 的 lavapipe，可在渲染命令前指定 `VK_ICD_FILENAMES=/usr/share/vulkan/icd.d/lvp_icd.json`。实际路径依系统而定。视频从真实控制步采样，每个镜头标出倍率。给渲染命令加 `--realtime` 可以用 20 fps 逐帧输出初始状态和每个控制步。

用相同队列和控制配置从头重放关节指令，复核每步状态。保留 `commands.npz` 同目录的 `report.json`。

```bash
python -m sci_sim film-batch --seed 42 --stock-slots B3 C1 C2 C3 D1 \
  --carry-scale 0.38 --replay-actions outputs/five/commands.npz --output outputs/five_replay
python scripts/compare_batch_replay.py outputs/five outputs/five_replay
SCI_SIM_BATCH_RESULT=outputs/five python -m pytest -q tests/test_film_batch_evidence.py
```

`film-batch` 单独启用多片流程。原来的 `film`、单片演示、默认采集与可选器具干扰入口保持原有用途。批处理场景不摆放额外干扰物。

## 主试验的样品、操作和顺序

| 储片架 | 圆架槽号 | 成品盘 | 出架顺序 |
| --- | --- | --- | --- |
| B3 | 2 | C2 | 1 |
| C1 | 3 | B2 | 2 |
| C2 | 4 | D2 | 3 |
| C3 | 5 | A2 | 4 |
| D1 | 6 | E2 | 5 |

同名的储片位和成品位属于不同托盘，玻片身份以 `report.json` 中的 `actor` 和 `entity` 为准。基底 25 × 25 × 2 mm，储片架槽距 5.5 mm。圆架按照片建模，有 13 条平行槽、偏心提杆和承托槽底。槽宽 2.8 mm，中心距 3.8 mm。忽略倾斜和偏心时，相邻片的公称面间距为 1.8 mm。提杆和槽位尺寸为仿真假设，未做实物测量。

1. 从储片架按表格逆序提取，机械臂夹持两侧窄边。腕部前倾 6°，保持玻片直立。第 6 槽先装，第 2 槽最后装。所有槽位都通过检测后才开始搬架。
2. 夹住偏心提杆，把整架放入预装 300 mL 去离子水的 500 mL 高型烧杯。改夹杯壁，把整杯放进 Elmasonic S60H 的网篮，按启动键。槽内另有耦合水，预先取下可拆槽盖。
3. 先拿出整杯，放回台面并松开。重新夹住提杆，单独取出玻片架。换臂开 BINDER FD 56 的门，整架放入固定下层搁架。关门、等待、开门、取出整架、放稳并关上空箱门，之后送回取片位。
4. 每次从已腾空的外侧夹取最前方玻片。向上脱槽后转成待涂面朝上，放在交接盘。使用 Novascan PSD-UV4 时由机械臂开盖、上片、关盖、拨主电源、按 TIME 和 START。处理结束后保持闭盖等待，再断电开盖取片。
5. 玻片送入 Ossila 旋涂仪。双臂配合手动移液器执行第一停点预压、浸液、释放吸液、定位、排液和归架。每片消耗一个抽象剂量。合盖按键，检查玻片随托座转动。停稳开盖后把湿膜片移到热台，完成干燥与退火，膜面朝上放入独立成品位冷却。
6. 下一轮开始前，旋涂侧两臂撤离交接区，清洗臂再返回圆架。旋涂仪在上一片取出后保持实际开盖状态。根据方形托座的停止角计算等价上片朝向，依照归架后移液器的实测位置调整抓取点。没有添加自动复位、自动夹具或虚构的抓取结构。

仅改变本轮关注的刚体引用。切换时不改写物体位姿，也不把玻片附着在架上。原有的清洗状态机保存整架一次处理的历史，提取下一片时从这份已验证的工艺记录开始，独立检查该片的脱槽、交接和成膜。取片之间的物理状态、关节和已完成的膜层持续保留。仅在最后一片冷却后给出整批成功。

## 对照和失败复现

```bash
python -m sci_sim film-batch --output outputs/adjacent3
python -m sci_sim film-batch --grooves 2 4 6 --output outputs/spaced3
python -m sci_sim film-batch --probe-middle --output outputs/middle3
python -m sci_sim film-batch --stock-slots B3 C1 C2 C3 D1 \
  --carry-scale 1 --output outputs/fast5
python -m sci_sim film-batch --stock-slots B3 C1 C2 C3 D1 \
  --carry-scale 0.38 --probe-gap --output outputs/gap5
python -m sci_sim film-batch --stock-slots B3 C1 C2 C3 D1 \
  --carry-scale 0.38 --probe-middle --output outputs/middle5
```

前两条使用相同种子、C1/C2/C3 和同一组控制参数，仅改变槽号。后四条分别测试三片先取中间片、五片高带载上限、五片最后补中间槽和五片先取中间片。出现预测路径冲突或实际碰撞时以非零状态退出，保留失败原因与执行过的轨迹。`--probe-middle` 和 `--probe-gap` 只用于诊断，即使没有碰片也不会作为完整批次。补片诊断要求最前面的三片在相邻槽上，只互换最后两次放入的目标槽。

`--stock-slots` 按出架顺序指定 2 至 5 个不同的储片位。`--grooves` 要求从外侧向提杆方向严格递增，可指定圆架第 1 到第 13 槽，机械臂的可达性仍由规划和试验检查。`--output-slots` 可指定成品位。这些参数只规定允许尝试的范围，全部 13 槽满载和任意槽位组合均未验证。`--insert-tilt` 调整从储片架到圆架时的腕部前倾角，默认 6°，保留玻片的竖直朝向。修改后的参数必须和重放指令一起指定。`--carry-scale` 同时缩放携带整架或整杯时的机械臂关节速度与加速度上限。共享处理过程中在 12 个物理子步上平滑发送相邻的位置控制目标，全部刚体由物理引擎推进。`--stepped` 可用于诊断阶跃目标。`--soft-seat` 是更小落差、延迟松爪与不同夹持偏移的独立试验参数。

```bash
for name in adjacent3 spaced3
do
  python scripts/check_film_batch.py outputs/$name --output outputs/$name/audit.json
done
for name in middle3 fast5 gap5 middle5
do
  python scripts/batch_clearance.py outputs/$name > outputs/$name/clearance.json
done
python scripts/render_batch_contacts.py --main outputs/five --outside outputs/adjacent3 \
  --middle outputs/middle3 --fast outputs/fast5 --spaced outputs/spaced3 \
  --output outputs/five/collision_review.mp4
python scripts/render_batch_order.py --main outputs/five --gap outputs/gap5 \
  --middle outputs/middle5 --output outputs/five/order_review.mp4
python scripts/batch_review.py outputs/five --main outputs/five --outer outputs/adjacent3 \
  --middle outputs/middle3 --fast outputs/fast5 --spaced outputs/spaced3 \
  --gap outputs/gap5 --buried outputs/middle5
```

## 五片相邻与隔槽对照

以下命令沿用前两节生成的 outputs/five 及各对照目录。前两条分别从头运行完整流程。运行结束后比较同一片 B3 最后装架、最先出架时的指垫间隙。视频左右两侧按各自指垫最接近邻片的控制步对齐，数字为各控制步中 12 个物理步的最小值。对照短片显示单次动作的间隙，批次表给出整组最小值。各组数据见[批次记录](../outputs/film_batch_5/run_comparison.csv)。

```bash
python -m sci_sim film-batch --seed 42 --stock-slots B3 C1 C2 C3 D1 \
  --insert-tilt 12 --carry-scale 0.38 --output outputs/dense12
python -m sci_sim film-batch --seed 42 --stock-slots B3 C1 C2 C3 D1 \
  --insert-tilt 12 --carry-scale 0.38 --grooves 2 4 6 8 10 --output outputs/w10t12
for name in dense12 w10t12
do
  python scripts/check_film_batch.py outputs/$name --output outputs/$name/audit.json
done
python scripts/render_film_batch.py outputs/w10t12 --output outputs/five/spaced_chain.mp4 \
  --timeline outputs/five/spaced_chain.json
python scripts/render_batch_spacing.py --adjacent outputs/dense12 --spaced outputs/w10t12 \
  --output outputs/five/spacing_review.mp4
python scripts/batch_review.py outputs/five --main outputs/five --outer outputs/adjacent3 \
  --middle outputs/middle3 --fast outputs/fast5 --spaced outputs/spaced3 \
  --gap outputs/gap5 --buried outputs/middle5 --tilted outputs/dense12 --wide outputs/w10t12
```

若要单独复核中间取片的限制，用新的输出目录重复本节前两条命令，各加 `--probe-middle`。这两次诊断都在尝试抓取 C2 后停止，不计入五片完成次数。与外侧取片试验共用的动作前缀见[记录](../outputs/film_batch_5/checks/matched.json)。

## 检测与证据边界

- **整机接触。** 每个控制步 50 ms，物理频率 240 Hz。检查四只机械臂所有连杆与非目标玻片、片与片、非预期支撑、臂与臂的接触。对每条 PhysX 接触记录，将其接触点的冲量模长之和除以物理步长，得到玻片相关负载读数。同一指垫含多块碰撞体，峰值为单条记录的最大值，不作整指合力解释。单条记录超过 0.001 N 即触发失败。另存 `contacts.csv` 中的法向接触峰值，核对各操作的连杆、目标物和夹爪。物理引擎的接触读数不能推算破损。
- **三维间隙。** 在装架、出架动作中比较两个指垫各三段碰撞盒和各张非目标玻片。用姿态变换和面法线投影下界筛选候选，再用分离轴、顶点对面、边对边计算三维表面最短距离。还计算运动玻片与相邻玻片、玻片与剩余储片、整架搬运期间各片之间的最小值。`bounds.csv` 是各控制步内的投影下界，`audit.json` 中的最小值经过精算。无邻片时没有该项测量。该数字只覆盖上述碰撞体，不代表整只机械臂的最小安全距离。
- **持续性。** `trace.npz` 的 `state[0]` 是初态，`state[k+1]` 为 `commands.npz` 中 `action[k]` 的结果。每步记录 4 × 7 个绝对关节控制量、各片膜层、控制结果、测量值以及夹持力序列。`geometry.npz` 保存装片、共享处理和取片的子步位姿。新版记录器另存 `finish_geometry.npz`，覆盖从热台到成品盘及放下后撤臂的玻片和旋涂侧两只指垫。对有该记录的轨迹，检查器在 `collection` 下给出与此前成品的距离。移交时断言整个物理场景连续。还核对未用玻片的初始槽位、所有在架玻片的位置和支撑、成品是否移动、每次工艺计时与每片剂量守恒。
- **工艺代理。** 清洗循环 2 仿真秒。烘箱设定 60 °C，在 ±1 °C 范围累计 5 仿真秒。臭氧仪 15 分钟档映射为 15 仿真秒，处理后闭盖再等待 5 仿真秒。旋涂有效跟随 2 仿真秒，热台干燥、退火和冷却分别按 2、3、2 仿真秒检查。这些均为程序验收条件，不能用作真实实验配方。
- **适用范围。** 已知布局，专家使用模拟器位姿、碰撞几何、接触与仪器状态。去离子水只建模静态液面和初始载荷。未模拟液体晃动、声场、污染去除、残水、臭氧剂量、膜厚、结晶质量、玻片破损或实机标定误差。成膜表示同一玻片表面的模拟材料状态保留到末帧。

## 数据

`python scripts/batch_transitions.py outputs/five` 复核成功后生成 `numeric/manifest.json` 与 `numeric/episode.npz`。一条轨迹包括整个批次，按动作前关节状态、控制量、动作后结果对齐。共享工艺的样品编号是 -1，其余按出架顺序从 0 计。该示范为关节状态数据，未包含 RGB-D 训练帧。失败记录保留在对照目录，不进入成功示范。
