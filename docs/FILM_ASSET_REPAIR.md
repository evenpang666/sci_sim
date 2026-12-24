# Film 资产来源、槽口与把手修复

本轮保留已有 P200 移液器、圆形清洗架和 PSD-UV4 参照工位。目标是修正实际加载资产的说明、提前拒绝已知几何不相容配置，并让弯把手碰撞与外观一致。未开展液体仿真，也未把估计尺寸改称实测值。

## 移液器

`pipette_asset.py` 和 `pipette_mechanics.py` 生成当前场景使用的移液器、预装吸头和独立柱塞。这是有意采用的程序化模型，旧 `digital_micropipette/model.glb` 没有独立柱塞，不能直接替代现有手动按压流程。

- 新增 [P200 资产契约](../src/sci_sim/resources/bundled_assets/labware/manual_p200/asset.contract.json)，并在场景 `asset_metadata.hand_pipette` 中保存它及实际加载质量。
- 旧 GLB 的契约和耗材 manifest 明确标为未启用备选，旧文件和路径保留兼容。
- [Gilson Classic 规格第 2 页](https://www.gilson.com/pub/media/docs/PIPETMAN_CLASSIC_Specifications_LT801627_A.pdf)列出 P200 F123601 裸枪长 253 mm、质量 108 g。模拟器装头后的按钮至吸头端距离为 296 mm，不能把这两个长度混为一谈。
- 当前加载质量约 108.70 g，来自简化碰撞体和估计密度，并非质量标定；质量、惯量、外形、抓取点和柱塞参数均未在本轮改动。

## 圆架

[圆架契约](../src/sci_sim/resources/bundled_assets/labware/round_wash_carrier/asset.contract.json)将照片依据、尺寸假设、未知材质及耐温能力分开记录。13 是几何槽数。第 1 槽的直段碰撞开口约 23.10 mm，无法容纳轴对齐的 25 mm 方片。照片未提供支持扩大圆架的尺寸依据，因此保留原几何。

该契约还区分了入料梳槽与圆架：[Ossila E102 产品说明](https://www.ossila.com/products/substrate-rack)支持梳槽外廓和容量，但“支持 3.3 mm 厚基底”不是槽口宽度的量测数据。现有 5.5 mm 槽距、3.3 mm 槽宽和 3 mm 底厚继续标为假设。

`groove_fit()` 报告各槽的名义开口及单侧间隙；批次 `recipe()` 在创建场景之前拒绝尺寸不相容的槽号。默认单片第 2 槽、默认批次和 2/4/6/8/10 隔槽方案不变。第 2–13 槽只具有正的名义尺寸余量，不保证夹爪、邻片或路径可达。

验证脚本额外将真实玻片尺寸的薄切片与已加载碰撞体逐槽相交，避免只验证计算公式自身。切片位于槽底上方，仅验证横向开口，不代替完整玻片插入或承托验证。既有玻片尺寸、碰撞偏移和成功判据保持不变。

## UV 工位

新增 [UV 资产契约](../src/sci_sim/resources/bundled_assets/instruments/novascan_psd_uv4/asset.contract.json)，区分产品册外廓及灯栅依据与本地估计的铰链、按键、样品台、把手和质量参数。产品册的整体外廓不是这些局部结构的工程图。

原弯管外观由一条直圆柱和两条直圆柱代理接触，前方圆柱延伸到实际弯角外的空隙。本轮让可见管和碰撞胶囊体共用同一条折线中心线，保留中央抓持位置、管径、铰链和动力学参数，补齐视觉网格端盖。胶囊的球形端盖比可见平端保守延伸 8 mm，记录于契约中。不会产生额外物理驱动。

上盖碰撞形状由 12 个增加到 50 个，用于更贴合弯管。尚未测量这一变化的性能成本；若后续简化弯曲采样，应重新验证接触与抓持。

回归探针检查中央抓持区仍可接触、两处原有虚假延伸区已为空隙；完整开关盖动作仍须单独运行物理专家验证。由于缺少实物量测，按键力、铰链摩擦、上盖质量及局部尺寸仍未校准。

## 复核

```bash
.venv/bin/python scripts/validate_film_assets.py --output outputs/film_asset_review --render
.venv/bin/python -m sci_sim film --seed 42 --stock-slot C2 --no-trace \
  --output outputs/film_asset_review/full_chain
.venv/bin/python scripts/check_film.py outputs/film_asset_review/full_chain/report.json
```

第一条检查种子 42、43 的实际加载信息、全部槽口、把手碰撞，以及初始沉降后 100 步的静置漂移。浴槽盖在 reset 后自由落到桌上，初始沉降单独记录。图片仅隐藏机器人和支架的可见部分；`uv_open_posed` 图片通过设置铰链角度展示内部，不能作为物理开盖证据。第二、三条运行并审查单片整线；不代表多片或多种子成功率。

本轮本地验证：

- 资产脚本在种子 42、43 下通过全部槽口、中央把手及两处空隙碰撞检查，静置检查通过；碰撞显示未跳过形状。把手视觉网格封闭且面朝向一致。
- 单片整线种子 42、C2 通过：清洗 8,962 步、制膜 8,608 步；`check_film.py` 独立验收通过，最终状态 `annealed`，输出 XY 误差 0.0247 mm。包括真实接触开关 UV 盖、面板操作、移液、旋涂和热处理。此次未保存逐帧 trace，未做多片或多种子整线验收。
- Xbox 相关 18 项本地回归通过；wheel 构建通过，离开源码目录后可以导入新契约和圆架实现。修改的旧模块无新增 lint 诊断，其已有诊断未在本轮清理。
- 证据保存在本地忽略目录 `.agents/validation/film-asset-repair/`，包含 `final-checks/report.json`、检查图、把手前后碰撞对照、整线 `report.json` 与 `audit.json`。本地输出不随代码分发。

契约从包内读取，因为这些程序化资产的实现同样来自当前 Python 包。它们是来源与边界记录，未将 JSON 中的说明字段当成已生效的几何参数。

## 仍需的实物量测

- 圆架：外径、每槽直段长度/宽度/深度、节距、提杆位置、质量和材质。仅用照片无法确认这些尺寸，也不能判定烘箱耐温。
- UV 工位：铰链轴到样品台的位置、台面到灯管的间隙、把手管径及安装孔距、盖的质量、开盖限位、按键和后开关的行程/力。
- 移液器：确认实验室具体型号，并量测夹持区到吸头尖端、到释放按钮面的距离。当前来源是参照规格，不是对实验室那一支枪的校准。

这些资料补齐前，本轮结果为“带假设可用于模拟检查”，不作为实物级数字孪生或真实设备控制依据。
