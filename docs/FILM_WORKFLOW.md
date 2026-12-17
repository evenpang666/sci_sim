# 钙钛矿薄膜制备仿真与验收

> 当前默认流程见[整杯清洗、整架烘干与紫外臭氧处理](RACK_UV.md)。本文保留旧版直接入篮和单片烘干的基准。原命令加 `--legacy` 可选旧线。

目标是在一片 25 × 25 × 2 mm 方形玻片上完成一次模拟沉积。验收终点为膜面朝上、完成热台处理、在输出托盘冷却且夹爪已撤离的玻片。单独完成旋涂或把空玻片放到终点都不能通过。

**清洗 → FD 56 箱内干燥裸玻片 → 出箱、托盘交接、上片 → 滴液和旋涂 → 热台干燥湿膜、退火 → 托盘冷却。** 共用盘承接工位间的玻片，也暂存从烘箱取出的干玻片。盘上等待不计入干燥时间。

两张相邻实验台各有两台 UR7e，使用带平行薄指片的 Robotiq 2F-85、ManiSkill 3.0.1 和 CPU PhysX。两工位在同一场景中共用一只交接盘，玻片在场景中只有一个实体。实物依据、几何和接触检查见[玻片取放说明](SUBSTRATE_HANDLING.md)。控制频率 20 Hz，物理频率 240 Hz。专家轨迹用 MPlib 和模拟器提供的物体位姿、关节状态与接触信号生成。未训练视觉策略，也没有接入真实设备。

## 工艺依据与蒸镀的位置

- **裸玻片上的吸收层。** [Qaid 等，Coatings，2022，§2.2 和图 1](https://www.mdpi.com/2079-6412/12/5/549) 在清洗后的显微镜玻片上一步旋涂 MAPbI₃ 前驱液，经热台退火、冷却后直接表征薄膜。本任务采用这个样品终点。该文提到的烘箱用于前驱液处理。
- **上片前的干燥与电极蒸镀。** [Frolova 等，Chem. Commun.，2015](https://pubs.rsc.org/en/content/articlelanding/2015/cc/c5cc05205j) 的[补充材料第 1 页](https://www.rsc.org/suppdata/c5/cc/c5cc05205j/c5cc05205j1.pdf#page=1)记载，玻片清洗、漂洗后在 60 °C 烘箱中干燥 30 分钟。第 2 节的顶接触器件随后经氧等离子体处理、旋涂和退火，最后蒸镀金电极。第 1 节的底接触器件先蒸镀金电极再旋涂。本任务只制备玻片上的膜层，省去电极和等离子体处理。
- **气相制备吸收层。** [Liu 等，Nature，2013](https://www.nature.com/articles/nature12509) 用气相沉积制备钙钛矿吸收层。若选用该工艺，应另设成膜路线，替代本任务的前驱液滴加与旋涂。
- **湿膜闪蒸。** [Li 等，Science，2016](https://pubmed.ncbi.nlm.nih.gov/27284168/) 使用真空闪蒸辅助溶液成膜，目的是快速脱除溶剂。本场景未配置闪蒸或蒸镀操作。

上述研究分别为样品终点和工序顺序提供依据。仿真只演示机械操作和工艺状态，保温时间经过压缩，没有逐项复现任何一篇论文的配方、环境或材料结果。

## 器材与操作边界

早期 `outputs/compact_film/` 中的主动层架和吸附效果、`outputs/hardware/` 中跟随玻片运动的夹耳均已废弃。旧演示及分段调试记录不能作为本版整线验收。

| 环节 | 真实设备参考与实现 | 已知限制 |
|---|---|---|
| 清洗 | Elmasonic S60H 的盖与篮筐由夹爪搬运。放稳后接触启动键，取回同一编号的玻片 | 预先备液和设定时间。超声、漂洗与去污程度没有物理模型。清洗篮内采用项目自制的单片支座。控制权只在共用托盘已承托玻片，且清洗臂撤离后切换 |
| 烘箱 | [BINDER FD 56 操作手册](https://www.binder-world.com/fileadmin/shop/1.d/files/c/0/c093e825_BD_BF_ED_FD_FED_E31_03-2019_en.pdf#page=21)中开门暂停加热与风机。夹爪抓住把手，沿被动铰链拉门、送片到固定下层、关门、再次开门取片。无需软件启动 | 场景内将资产等比例缩到 80%，机身约 448 × 452 × 500 mm。保留原层架，导轨碰撞分成左右两条。模型没有锁舌细节。预先通电恒温，达到模拟 60 ± 1 °C 后带载保持 5 秒。实验计时器不控制烘箱，保温结束不会替设备断电 |
| 上片 | 左臂从层架取片，暂存并关门，在中间托盘交给右臂。右臂开盖，将玻片置于专用凹槽。根据实际位置修正夹指受力和落点 | 玻片本体没有夹耳。指片在松爪后退出，薄片抗弯和刮伤风险未标定。玻片的中心偏差必须小于 1 mm，支承高度偏差小于 0.4 mm，且接触转盘 |
| 移液 | [PIPETMAN Classic 操作手册](https://www.gilson.com/pub/media/docs/PIPETMAN_Classic_User_Guide_LT801120-H.pdf#page=9)。左臂夹持，右臂先在空中按到第一停点，两臂同步下移，吸头入液后释放。到玻片上方按到第一、第二停点，再归架 | 手动可调移液器按 P200 外形自建，开放叉架为自制设计。假设已装吸头、设定体积，单次试验后不再复用。未实现调节、换头和弃头。被动弹簧的行程和刚度是估计值。单份剂量守恒，液面及读数窗静态，未标定体积、液滴、气密性或残液 |
| 烧杯 | [DURAN 低型带嘴烧杯](https://www.dwk.com/na/laboratory-products/duran-beaker-low-form-with-spout)。[25 和 100 mL 模型](BEAKER.md)均有杯壁、底部、开口、卷边、导流嘴及贴合曲面的刻度 | 杯体固定。前驱液已备好，无称量、混合或过滤 |
| 旋涂 | [Ossila 说明书](https://www.ossila.com/pages/spin-coater-user-manual)采用无真空托座。机械合盖，按 Start 使用预选程序。仅电机驱动转盘，靠接触带动玻片。监测角度、滑移和停转，开盖后按实测角度取片 | 未实现完整菜单编辑。更换预选程序会使配置失效。仿真电机目标为 22.594 rad/s，名义运行 2 秒。没有真空吸附、强行随动、液体铺展或膜厚计算 |
| 热处理 | 加载 ChemLab 的 IKA Plate RCT digital 及独立加热盘碰撞面。放稳并撤手后，连续接触计时，湿膜脱溶和退火分别为 2 秒、3 秒 | 预先手动设温并预热，未仿真旋钮操作或热传导。两段由外部时钟标记，不会替热台切换程序。冷却在输出托盘计时 |

## 复现与验收

```bash
python -m sci_sim film --seed 42 --stock-slot C2 --stride 1 --output outputs/recheck
python scripts/check_film.py outputs/recheck/report.json > outputs/recheck/audit.json
python scripts/check_film_trace.py outputs/recheck --csv --challenges > outputs/recheck/trace_audit.json
python scripts/check_stock_slots.py --output outputs/recheck/extractions.json
python scripts/render_glass_line.py outputs/recheck --stills --models
python scripts/render_glass_line.py outputs/recheck
python scripts/render_glass_line.py outputs/recheck --transfers
python scripts/inspect_substrate.py outputs/recheck
SCI_SIM_INTEGRATION=1 SCI_SIM_LONG=1 python -m pytest -q tests/test_substrate_handling.py tests/test_film_visual.py tests/test_slide_cleaning.py tests/test_spin_coating.py tests/test_oven_expert.py tests/test_film_workflow.py
```

逐步核验和视频回放只加载自己生成的可信 pickle。核验包括 8 次玻片搬运的双边受力、各槽邻片状态、交接前后所有刚体和关节状态一致、门把手接触、固定层架承托、闭门干燥、开门夹取、上片、柱塞行程、剂量守恒、转盘随动和膜层阶段顺序。失败时保留实际中断点和已采集数据。

专家使用仿真器位姿、碰撞和接触真值。开门和面板路径包含针对当前 UR7e 与布局选择的关节路点，不能据此推断任意布局的成功率。开盖时夹指可能同时碰到透明盖，腕部与固定夹具底座也存在自接触。没有真机载荷、打滑、热变形或破片数据。

## 当前整线的验收记录

2026-12-15，随机种子 42，固定工位。分别从满盘中的中央 C2 和角落 E3 取一片，独立运行至成品盘 C2。每次从清洗到成膜都只初始化一次场景。交接前后核对了全部关节和刚体状态，未发现变化。两次试验没有共用玻片或中间存档。[C2 取片与成膜](../outputs/edge_film/handling.png) · [E3 取片与成膜](../outputs/edge_film/E3/handling.png)。

| 原片槽位 | 清洗步数 | 制膜步数 | 双边受力子步 / 带载子步 | 两侧最小法向力 | 成品中心误差 | 终态 |
|---|---:|---:|---:|---:|---:|---|
| [C2](../outputs/edge_film/trace_audit.json) | 3363 | 7959 | 16704 / 16704 | 0.1235 N | 0.0251 mm | 退火、冷却、松爪 |
| [E3](../outputs/edge_film/E3/trace_audit.json) | 3334 | 7962 | 16608 / 16608 | 0.1366 N | 0.0225 mm | 退火、冷却、松爪 |

[原片盘逐槽验证](../outputs/edge_film/extractions.json)与[独立复验](../outputs/edge_film/extractions_repeat.json)两次结果一致。每轮 15 次从满盘独立取片，全部完成进篮，另 14 片均保持在各自槽内。单轮累计 26556 个带载物理子步，检测到的邻片最大横向移动量为 0.000779 mm。这是仿真器的数值结果，不能外推为实际机械精度。未进行 15 片连续加工。

### C2 视频中的八次搬运

[四章整线视频](../outputs/edge_film/full_chain.mp4) · [原速夹持近景](../outputs/edge_film/grip_closeups.mp4) · [三维检查与逐子步曲线](../outputs/edge_film/inspect.html) · [夹持力原始数据](../outputs/edge_film/edges.csv) · [视频帧对应的控制步](../outputs/edge_film/full_chain.json)

表中时间对应四章整线视频首次确认夹紧的帧。带载时间从仿真记录计算。表中最小值取每个物理子步两侧较弱一侧的法向力，再取整次搬运的最小值。

| 取放动作 | 视频时间 | 机械臂 | 全局控制步 | 带载时间 | 子步数 | 最小力 |
|---|---:|---|---:|---:|---:|---:|
| 原片盘 → 清洗篮 | 00:10.25 | 清洗右臂 | 516–663 | 7.40 s | 1776 | 0.2191 N |
| 清洗篮 → 共用盘 | 00:35.05 | 清洗右臂 | 2979–3128 | 7.50 s | 1800 | 0.2967 N |
| 共用盘 → 箱内固定层架 | 00:47.95 | 制膜左臂 | 4254–4439 | 9.30 s | 2232 | 0.2188 N |
| 箱内固定层架 → 共用盘 | 01:05.60 | 制膜左臂 | 6143–6328 | 9.30 s | 2232 | 0.2015 N |
| 共用盘 → 交接座 | 01:15.90 | 制膜左臂 | 7259–7475 | 10.85 s | 2604 | 0.2118 N |
| 交接座 → 旋涂托座 | 01:27.10 | 制膜右臂 | 8172–8358 | 9.35 s | 2244 | 0.2252 N |
| 旋涂托座 → 热台 | 02:14.10 | 制膜右臂 | 10649–10778 | 6.50 s | 1560 | 0.1235 N |
| 热台 → 成品盘 | 02:26.85 | 制膜右臂 | 11038–11225 | 9.40 s | 2256 | 0.2219 N |

[八次搬运的姿态记录](../outputs/edge_film/transfers.json)来自 20 Hz 的刚体位姿。湿膜起片时，在台面内的朝向为 -47.98°。从旋涂仪移到热台期间，玻片偏离水平面的最大倾角为 0.747°。该值不代表液膜流动或均匀性。

干燥箱带载保温 5.00 秒。托座带片旋转 40 个控制步，最大中心跟随误差 0.0145 mm。湿膜在热台上完成干燥和退火阶段，出片后在成品盘冷却 2.25 秒。以上时间均为缩短后的仿真时间。

[验收脚本](../scripts/check_film_trace.py)拒绝了 24 个有意损坏的记录副本，包括仅缺失一个物理子步的单侧接触、湿膜翻面、替换样片、移动邻片和交接时重置关节。整线视频共 3128 帧，已完整解码并核对关键动作的步号。原速跟拍共 1856 帧，覆盖所有带载控制步，每段从夹紧确认前 1.3 秒保留到带载结束后 1.6 秒。[媒体检查](../outputs/edge_film/media_check.json) · [近景检查](../outputs/edge_film/closeup_check.json) · [成膜阶段图](../outputs/edge_film/phases.png) · [三维模型](../outputs/edge_film/tray_and_fingers.zip)。

[专项测试](../outputs/edge_film/targeted.log)全部 180 项通过。项目[全量回归](../outputs/edge_film/regression.json)为 248 项通过、9 项失败、1 项跳过。相同的 9 项失败均在修改前的代码上复现，涉及打包假设、旧仪器反馈和容器测试。跳过项缺少可选的 LeRobot 依赖。[本次源码包检查](../outputs/edge_film/package.json)另行验证了从源码包重建安装包、指片 CAD 与许可证及缓存机器人文件生成。

以上结果文件均位于本地 `outputs/edge_film/`。其他机器可根据复现命令重新生成场景数据。
