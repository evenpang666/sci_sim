# 25 mm 方形玻片的取放和存放

> 当前默认流程见[整杯清洗、整架烘干与紫外臭氧处理](RACK_UV.md)。本文的平放进片与旧版夹持数据对应 `--legacy`。新线保留端部指片和水平交接盘，入料改用立式梳槽。

旧版蓝色夹耳属于仿真辅助几何。查到的真实平台把夹持功能放在末端执行器上，没有发现需要让这对夹耳跟随每块玻片进入清洗篮、烘箱、旋涂仪和热台的依据。本版将玻片恢复为一个薄方片。夹爪张开后，指片和紧固件留在机械臂上。

## 实物依据

| 来源 | 能确定的事实 | 本场景的取舍 |
|---|---|---|
| [PASCAL 钙钛矿自动化平台，Digital Discovery 2024，图 1 及正文](https://pubs.rsc.org/en/content/articlehtml/2024/dd/d4dd00075g) | 龙门机械手用平行夹爪搬运方形基底，旋涂后送往热台，再放到铝底托盘冷却。平台的旋涂仪可用编码器停到已知角度。 | 采用相对侧边夹持和平放分格盘。保留本机的 UR7e 和 Ossila，读取实际停稳角，再调整手腕。没有给 Ossila 加自动回零。 |
| [PASCAL 夹爪指片 CAD](https://github.com/fenning-research-group/PASCAL/blob/c4e8273edef5a81b116f31ac1637f1bedcf8220e/3DP/Grippers/v2%20Linear%20Shafts/20210630%201mm%20Finger.STL) | 公开 STL 的包围盒为 5 × 25 × 1 mm，有两个安装孔。 | 每侧装一片原始 STL。为适配 Robotiq 2F-85 自建沉槽和齐平紧固件，指片伸出 5 mm。 |
| [PASCAL 存片盘配置 storage_v4](https://github.com/fenning-research-group/PASCAL/blob/c4e8273edef5a81b116f31ac1637f1bedcf8220e/frgpascal/hardware/versions/sampletrays/storage_v4.yaml#L19-L27) | 25.3 mm 方片的配置为 3 列 × 5 行，中心距 27.5 和 30.3 mm。27.3 mm 表示进槽时允许的夹爪开口。 | 使用相同阵列和节距，让较大节距沿夹持轴。保留 ChemLab 工位的 25 mm 方片，重做槽宽、框架和让位。 |
| [InfoMat 钙钛矿高通量平台，图 1](https://onlinelibrary.wiley.com/doi/full/10.1002/inf2.70039) | 搬运臂切换夹具后，把 ITO 基底从待机区转移至旋涂仪。 | 该案例也将搬运工具放在机械臂上。本项目只用固定指片，不引入自动换工具。 |
| [Ossila Substrate Rack，E102 规格](https://www.ossila.com/products/substrate-rack) | 批量清洗架有 15 个槽位，适配 25 × 25 mm、厚度不超过 3.3 mm 的基底。外形 86 × 32 × 20 mm，材料为聚丙烯。 | 紧凑批洗架与逐片进出旋涂工位的平放盘有不同的取放方向。当前整线采用 PASCAL 风格的平盘和篮内单片支座，未声称整批 15 片一起超声清洗。 |

指片 CAD 对应 PASCAL 提交 `c4e8273edef5a81b116f31ac1637f1bedcf8220e`，随项目附带[原始许可](../src/sci_sim/resources/bundled_assets/labware/pascal/LICENSE)。STL 的 SHA-256 为 `cdc10fb48667a3c3104170553aecade88d48b4d4a207e89a4ec2ef100b661ad4`。来源见[第三方声明](../THIRD_PARTY_NOTICES.md)。指片之外的转接件、托盘外廓、开槽、篮内支座和交接座均为本项目按工作空间设计的被动件，未经实物加工验证。

## 几何与抓取

- [方片与托盘](../src/sci_sim/substrate_tray.py)采用米为单位。每片 25 × 25 × 2 mm，质量约 3.125 g，只有一个盒形碰撞体。边缘高光在玻璃外廓内，不提供承力面。膜层显示共用玻片实体，不参与碰撞。
- 平放盘外廓为 165.1 × 99 mm，铝色支承面高 11 mm。槽宽 26.4 mm，挡边高 1.2 mm，给居中玻片每侧留 0.7 mm。两侧各留宽 11 mm 的指片通道。A–E 沿场景 X 轴，间距 30.3 mm。1–3 沿 Y 轴，间距 27.5 mm。黄色标记邻近 A1。C2 是中央槽位。
- [指片](../src/sci_sim/edge_tool.py)随原 2F-85 四连杆运动。生成独立的 `robot_pascal.urdf` 和 SRDF，原机器人文件保留。每侧指片的外露端、颈部和转接座有对应碰撞体。MPlib 和 PhysX 使用同一份装配几何。进入槽位时实测空载开口约 27.15 mm，随后渐进闭合。
- 起片时竖直提起，再横向转运。烘箱处将手腕倾斜 42°，保持玻片水平。在托座上方二次测量夹爪到玻片的相对位姿，低位松开。旋涂停止后按玻片实际角度安排取片。任何时刻都没有把玻片焊接或吸附到机械臂或转盘。
- 清洗工位和制膜工位各有两臂，连续场景只初始化一次。共用托盘固定在两工作区重叠位置。第一对机械臂撤离后，第二对接手。制膜左臂出箱后先将玻片放回托盘，关门后再送至单片交接座，右臂从座上取片。所有转移都经过接触抓取或实体支撑。

## 验证方法

1. 每个控制步 50 ms，含 12 个 PhysX 子步。逐子步把接触位置和法线变换到玻璃及各指片的局部坐标，检查受力点落在相对侧壁和指片内面。允许 0.2 mm 数值误差，要求法线沿玻片局部 X 轴的投影绝对值大于 0.97。
2. 搬运中每个物理子步要求两片不同的指片分别在两边受力，单侧合计法向力大于 0.02 N。每个控制步另核验 ManiSkill 抓持判据。记录从夹紧确认后开始，到发出松爪指令前结束。接近、夹紧和松爪不计入带载时间。
3. 检测机器人在上表面的法向接触、其他玻片与盘外物体之间的接触，阈值为 0.001 N。每个控制步检查所有余片的四角、支承高度、朝向和相对槽中心的横向位移，位移超过 0.25 mm 即失败。上表面检查只反映刚体接触，无法预测划伤和污染。
4. [报告核验](../scripts/check_film.py)独立重建起止工位、机械臂、顺序、最小抬升高度和触发条件。[逐步核验](../scripts/check_film_trace.py)再比对交接前后的全部刚体和关节、连续控制步、两指读数、邻片位姿与成膜终态。
5. [逐槽试验](../scripts/check_stock_slots.py)每次从独立的满盘初态取指定的一片放入清洗篮。该试验用来验证槽位可达性。只有 `film` 命令运行的整线才验证成膜。

## 复现

在已准备好 UR7e 资产、ManiSkill、SAPIEN 和 MPlib 的环境中，从项目根目录运行。核验和渲染仅加载自行生成的可信 pickle。视频需要可用的 Vulkan 渲染后端、Noto Sans CJK、Pillow 和 imageio-ffmpeg。

```bash
python -m sci_sim film --seed 42 --stock-slot C2 --stride 1 --output outputs/recheck
python scripts/check_film.py outputs/recheck/report.json > outputs/recheck/audit.json
python scripts/check_film_trace.py outputs/recheck --csv --challenges > outputs/recheck/trace_audit.json
python scripts/check_stock_slots.py --seed 42 --output outputs/recheck/extractions.json
python scripts/render_glass_line.py outputs/recheck --stills --models
python scripts/render_glass_line.py outputs/recheck
python scripts/render_glass_line.py outputs/recheck --transfers
python scripts/inspect_substrate.py outputs/recheck
```

若只想测试单个取片点，可在逐槽试验中指定 `--slots A1 C2 E3`。整线的 `--separate-scenes` 兼容模式会在第二场景重建玻片，仅适合独立调试，不能用于证明跨工位物理连续性。操作前提、工艺依据和实际验证范围见[制膜流程](FILM_WORKFLOW.md)。

## 如何查看

- `inspect.html` 在浏览器中离线打开。三种视图取自满盘初始状态、第一次起片后的第 8 个控制步和冷却终态。可旋转、缩放、隐藏托盘和指片。页面只提取了托盘、玻璃和安装指片的两只指垫，完整机械臂运动见视频。光照和玻璃透明度为检查视图单独调整。未启用 WebGL 时使用相同步号的截图。
- 如果同目录有完整视频、帧索引及逐子步力数据，生成页面时会一并加入八次搬运的受力曲线。点击动作会定位到夹紧前，松开后暂停。滑块每次移动一个 1/240 秒的仿真样本，对应视频帧取最近的控制步。可直接定位当前搬运两侧中的最小受力点。三维和曲线可离线打开，视频跳转需要把相应的 MP4 和页面放在一起。
- `tray_and_fingers.zip` 内有 3 个 GLB，单位米，Y 轴向上。模型直接从仿真中的可见几何和刚体位姿导出。指片许可随包附上。
- `full_chain.mp4` 有四个可跳转章节。视频按控制步抽帧，关键接触和工艺变化保留原始帧。标注的快进速度是近似值。`full_chain.json` 把每个视频帧映射至全局控制步号。
- `grip_closeups.mp4` 仅包含八次夹取和转移。每节从夹紧确认前 26 个控制步开始，持续至带载结束后 32 步。20 fps 原速显示每个控制步，镜头随玻片平移和旋转。工位进出烘箱时改从另一侧观察，避免倾斜的手腕遮挡接触点。这些是离线观察视角，未给机器人添加相机。检查页有两套录像时可以切换原速跟拍和整线视角。
- `edges.csv` 每行是一对玻片局部负 X、正 X 侧壁的法向力。两列的顺序由玻片局部轴定义，即使腕部旋转也不变。力是基于末端碰撞和物理材质计算的数值，不能直接作为夹爪的真机设定。
- `transfers.json` 按动作汇总局部 X 轴的水平朝向、膜面倾角、抬升量、最小力及其对应步号。水平朝向绕世界 Z 轴计，倾角是上表面法向与世界正 Z 轴的夹角。姿态取自 20 Hz 的刚体记录，双边力取自 240 Hz 的接触记录。
- `--challenges` 在副本上逐项移除证据，核对验收脚本能否拒绝单侧卸载、将湿膜翻到下方、越过门和热台约束、样品身份替换、关节重置等情况。原始记录保持不变。
