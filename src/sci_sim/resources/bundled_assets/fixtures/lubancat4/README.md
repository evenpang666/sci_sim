# LubanCat-4 本地评审资产

本目录服务于独立的 `rockchip_flash` 任务。目标是野火标准 LubanCat-4、`EBF410116V1R2_20251107`，PCB 名义尺寸为 **85 × 56 × 1.6 mm**。模型以取得的官方 STEP 和 DXF 为依据，保留可编辑结构，并提供独立碰撞定义。

当前成果用于本地视觉、几何和接触评审。官方 STEP 沿用旧机械模板，底面 DXF 带旧版本丝印，小器件高度与材质有估计；因此**尚不具备精确 V1R2 最终验收资格**。视觉截图、局部接触和完整机器人执行分别取证。任务协议与运行入口见 [ROCKCHIP_FLASH.md](../../../../../../docs/ROCKCHIP_FLASH.md)。

本次已完成 Blender 源文件检查、SAPIEN 尺度/轴向/静置检查、板卡与插头局部接触动作、独立状态机及旧任务回归。验收范围和原始证据见 [验证说明](validation/README.md) 与 [交付报告](../../../../../../docs/LUBANCAT4_VALIDATION.md)。重新生成资产后必须重跑验证，不应沿用旧哈希对应的结论。

## 浅槽导向测试座更新

测试台现采用蓝绿色浅导向块、石墨色底板、倒角与紧固件细节，保留两侧 23 mm 抓取缺口和 +X 插头窗口。夹具源工程、视觉、独立碰撞、坐标和来源单独保存在 guided_test_nest 与 test_nest 命名的文件中。运行元数据逐个记录凸件文件哈希。

当前定位是辅助导向；探索性偏差落板仍有挂边和倾斜，不承诺可靠自动归中。名义静置、局部取板、两类插头和 MR 空间已复测。更新说明见 [浅槽测试座报告](../../../../../../docs/LUBANCAT4_TEST_NEST.md)，本次原始证据见 validation/guided_nest，根目录旧报告保留为历史基线。

## 交付与编辑结构

| 文件 | 用途 |
| --- | --- |
| `lubancat4.blend` | Blender 5.3.0 可编辑源文件；分部件网格、材质、UV、已打包图片、碰撞代理和交互坐标。 |
| `board.glb` | 板卡运行视觉；嵌入图片与 buffer。 |
| `power_plug.glb`、`usb_plug.glb` | 原创的 USB-C 尺度供电/烧录插头视觉，分开加载。 |
| `textures/pcb_top.png`、`pcb_bottom.png` | 4096 × 4096 基色；由深色阻焊、官方图形丝印和 PIN 显示蒙版合成。 |
| `textures/pcb_top_orm.png`、`pcb_bottom_orm.png` | 4096 × 4096 ORM；R 为常量 AO=1，G 为粗糙度，B 为金属度，没有照片烘焙 AO。 |
| `collision.json` | 板卡与两个插头的独立碰撞基本体；视觉 GLB 不承担碰撞网格职责。 |
| `asset_contract.json` | 尺寸、坐标、物理估计、插口、MR、LED、插头、抓取区域与导出约定。 |
| `sources.json` | 官方来源 URL、2026-12-16 取得记录、逐文件 SHA-256、许可状态及参考一致性矩阵。 |
| `previews/` | 可选的多视角评审图；截图不代表已经完成接触或专家策略验证。 |
| `validation/` | 独立状态、运行几何、局部实际接触、旧任务回归与打包证据；每项记录各自范围。 |

STEP 缓存共有 29 个 CAD 部件。当前排除 index `20`、`24`、`25` 的选装 Wi-Fi 模块、插入的 microSD 和 SIM 卡，保留 **26 个 CAD 部件，含 PCB**；卡座和其余连接器按源装配保留。源名称与装配路径写入对象属性。

Blender 分为 `COL_Board`、`COL_Components`、`COL_Accessory_power`、`COL_Accessory_usb`、`COL_Collision`、`COL_Interaction`、`COL_Reference` 与 `COL_Presentation` 集合。碰撞对象为线框并隐藏于渲染，交互坐标为带契约属性的 Empty。源文件在运行网格简化之前保存；启用 `--render` 时还保留评审摄影与灯光设置。

小件通过完整 PG 图形清单筛选补建，位置来自真实 DXF 图形的范围，不使用随机散布。TOP 保留 749 条、BOTTOM 保留 887 条 PG 图形；大部分是开放的分段轮廓，不能按“闭合”筛掉。最近 RD 位号仅为启发式候选；筛选、去重后的小件体型、高度、端子和材质仍是估计，不代表已确认全部实装器件。相同尺寸小件可能共享网格数据，逐件改形前可先转为单用户数据。

## 坐标与物理近似

资产局部单位为米，**+Z 向上**；PCB 中心为原点，板材 Z 范围为 `-0.0008..+0.0008 m`。+X 沿 85 mm 方向朝两个 USB-C 插口，+Y 沿 56 mm 方向朝相机接口侧：

```text
board_x_m = (dxf_x_mm - 42.5) / 1000
board_y_m = (dxf_y_mm - 28.0) / 1000
u = dxf_x_mm / 85
v = dxf_y_mm / 56
```

底面纹理保留源坐标与源文字镜像标志，无额外镜像或旋转。STEP 实际对齐矩阵写入 `alignment.json` 和资产契约，不应对已对齐的网格重复平移。

GLB 使用 **`export_yup=False`，保留局部 Z-up 数值坐标**。这是项目明确记录的加载约定；导入默认 glTF Y-up 的其他软件时应显式处理轴向。当前运行视觉变换为单位旋转和零位移，详见契约，避免重复旋转。

碰撞由独立基本体组成：PCB 安装孔以开口方孔近似，插口以分段外壳保留入口，细小被动器件不参与碰撞。两个 USB-C 插头为原创建模，金属壳、绝缘体、接点、握持体与应力释放部分可编辑；刚体接触代理简化为基本体，不表达弹片、锁止力或电接触。线缆只作视觉表现，其质量和张力不计入插头刚体。

板卡质量 55 g、插头质量各 9 g，以及质心、惯量、摩擦均为工程估计，尚未称重或测量。MR 为固定按压接触代理，无真实键程/弹簧。供电、主机枚举、烧录、重启与 LED 反馈是仿真代理，不构成实物烧录或插拔力学测试结果。

## 官方来源与一致性

原归档、解压 CAD、DXF、PDF、临时 Python 依赖和加工缓存位于忽略的 `.agents/references/lubancat4/`，不随仓库提交。使用者自行从官方取得源文件；构建脚本不下载 STEP。完整证据及哈希见 [sources.json](sources.json)。

| 参考 | 已核实内容 | 用途与限制 |
| --- | --- | --- |
| [V1R2 独立资料包](https://mall-ebf.oss-cn-shenzhen.aliyuncs.com/product/sync/DEMO_BOARD/LubanCat4/Datasheet/鲁班猫4_V1R2_20251107.zip) | 包含独立 TOP/BOT DXF、位号图、原理图。 | 当前双面丝印与 PIN 蒙版输入；BOT 实际文字为 `EBF410116V1R1`、`20241026`，未擅改为 V1R2。 |
| [LubanCat-4 硬件整包](https://mall-ebf.oss-cn-shenzhen.aliyuncs.com/download/Linux产品线/鲁班猫_瑞芯微系列/2-硬件资料/开发板型号/LubanCat4/LubanCat4.zip) | V1R2 的 `3D模型/LubanCat 4-PCB 3D 文件.STEP` 与 R1 STEP 字节相同；PCB 部件名为 `LubanCat 4-PCB-20230612`。 | 主要机械结构与装配依据；目录名不足以证明逐器件修订版。 |
| 整包内 V1R2 TOP/BOT DXF | 同哈希，读层后确认均只有 TOP，没有 BOTTOM，也无 EBF/2025/2024/2023 文字标记。 | 另一套官方顶面参考，不能当双面图；`PIN_SOLDERMASK_TOP` 是阻焊开窗，与独立包 `PIN_TOP` 不同。 |
| V1R2 位号/器件值 PDF | 文件内明确写有 `EBF410116V1R2`、`20251107`。 | 修订版小件布局依据；当前 3D 未逐器件重建全部更改。 |
| [V1R2 硬件变更通知](https://mall-ebf.oss-cn-shenzhen.aliyuncs.com/download/Linux产品线/鲁班猫_瑞芯微系列/2-硬件资料/开发板型号/LubanCat4/[野火]鲁班猫4(EBF410116V1R2_20251107)硬件变更通知_20260428.pdf) | 七项电路更改：5V 限流、输入过压保护、3V3 PMOS、PHY 电感/滤波、ESD、RTC alarm、耳机下拉。 | 未记载大连接器、板框或按键机械改动；不能据此断言旧 STEP 缺少某个主要机械件，也不能推定所有机械细节完全没变。 |

两套顶面 DXF 的板框顶点与 bulge 完全相同，PWR/OTG 口端线段中心一致，MR 左右封装轮廓一致。ON/OFF 左轮廓有 0.039675 mm 的 Y 差异；位号与小件图形也有差异，详见来源矩阵。STEP 保留的部分芯片表面文字实际为尺寸标记；当前已调整颜色，**仍不是最终实物芯片激光标记**。精确 V1R2 外观验收仍需对应实板照片或更新 CAD。

丝印只取 `BG_SILKSCREEN` 与 `PG_SILKSCREEN`；`RD_SILKSCREEN` 为位号覆盖层，仅用于定位。源 `STANDARD/txt` 字体经 ezdxf 可用字体替代，厂商原字形未恢复。PIN 蒙版是显示参考，不是制造用铜层或钻孔文件：闭合焊盘与微小圆点填充，大圆保持透明中心或排除，四安装孔中心清空，避免把孔画成实心金属。

## 从源资料重建

以下命令在仓库根目录执行，使用已有 `.venv/bin/python`、`uv` 与 Blender 5.3.0。依赖装入忽略目录，不改运行环境。已验证 CAD 依赖为 `cadquery-ocp==8.0.1.1.0`、匹配的 `cadquery-ocp-proxy==8.0.1.1.0`、`vtk==9.6.2`；OCP 8 API 与旧版不同，不应随意换版。

自行取得上述两个官方 ZIP，将小包保存为 `board_v1r2.zip`，从整包提取下列 STEP。Blender 路径为本次实际安装位置，可换为同版本的位置：

```bash
lubancat_cache=.agents/references/lubancat4
lubancat_asset=src/sci_sim/resources/bundled_assets/fixtures/lubancat4
lubancat_step="$lubancat_cache/official_v1r2/LubanCat4(EBF410116V1R2_20251107)/3D模型/LubanCat 4-PCB 3D 文件.STEP"
lubancat_blender=/usr/local/blender/blender-5.3.0-linux-x64/blender
mkdir -p "$lubancat_cache/python-deps" "$lubancat_cache/cad-deps" "$lubancat_cache/processed"

printf '%s  %s\n' bb6a686954c02bfec711f0ddada7e73e8881f079f4000f668485b5b007460c13 "$lubancat_cache/board_v1r2.zip" | sha256sum --check
printf '%s  %s\n' 8f14c9132006c7136013e8ffd373dd4a31ad18f30ddf61867e4e0b7a09e347fc "$lubancat_step" | sha256sum --check

uv pip install --python .venv/bin/python --target "$lubancat_cache/python-deps" \
  'ezdxf==1.4.5' 'matplotlib==3.11.2' 'Pillow==13.0.0' 'numpy==1.26.4'
uv pip install --python .venv/bin/python --target "$lubancat_cache/cad-deps" --no-deps \
  'cadquery-ocp==8.0.1.1.0' 'cadquery-ocp-proxy==8.0.1.1.0' 'vtk==9.6.2'

PYTHONPATH="$lubancat_cache/python-deps" .venv/bin/python scripts/prepare_lubancat4_textures.py \
  --archive "$lubancat_cache/board_v1r2.zip" \
  --output-dir "$lubancat_cache/processed" --size 4096

PYTHONPATH="$lubancat_cache/cad-deps:$lubancat_cache/python-deps" .venv/bin/python scripts/assets/tessellate_lubancat4.py \
  --step "$lubancat_step" \
  --output "$lubancat_cache/processed/official_meshes.json.gz" \
  --deflection-mm 0.04

PYTHONPATH="$lubancat_cache/python-deps" .venv/bin/python scripts/assets/prepare_lubancat4_contract.py \
  --processed "$lubancat_cache/processed" \
  --output "$lubancat_asset"

"$lubancat_blender" --background --factory-startup --python scripts/assets/build_lubancat4.py -- \
  --cache "$lubancat_cache/processed/official_meshes.json.gz" \
  --features "$lubancat_cache/processed/dxf_features.json" \
  --textures "$lubancat_asset/textures" \
  --alignment "$lubancat_cache/processed/alignment.json" \
  --output "$lubancat_asset" --render
```

整包 ZIP 的已核实 SHA-256 为 `49bbf5b6c08ffc79e2400e1a7a2b86e7c3b8fa625f3f2a7927ddad68153cb051`。解压层级可调整，但 `lubancat_step` 必须指向通过上述哈希校验的 STEP。纹理脚本另核对 ZIP 与两份 DXF 的固定哈希，防止静默混入其他修订版。

流程依次产生：双面丝印/PIN 与 `dxf_features.json` → `official_meshes.json.gz` → `alignment.json`、4K 基色/ORM、资产契约和碰撞 → `.blend`、三份 GLB 与可选预览。去掉 `--render` 可跳过评审图。更换官方输入前先审查来源记录与脚本固定哈希，再重建。相同环境下已检查纹理重复生成哈希一致；跨字体环境与不同 Blender 版本不保证字节级一致。

## 许可与后续验收

官方版权页保留野火电子版权，当前未核实允许再分发 CAD 或由其产生的网格、丝印的明确许可。下载可用不等于取得再分发权，本地派生文件也不因此成为原创官方资产。详见 `sources.json` 与仓库 [THIRD_PARTY_NOTICES.md](../../../../../../THIRD_PARTY_NOTICES.md)。

本轮继续进行本地实现与工程评审，许可缺口作为分享或发布这些衍生资产前的待核实项记录；不把许可尚未核实等同于本地工作的停止条件，也不作法律授权结论。原创插头、脚本和碰撞近似与官方 CAD 分开说明，其存在不改变官方来源的权利状态。

已经分别记录尺寸/朝向与资源自包含、静置和抓取释放、两接口插拔、MR 接触，以及设备代理各类结果与分流。真实修订版外观、质量/摩擦实测、精确器件实装、插头锁止与柔性线缆尚未完成；完整专家 demo 不作为当前资产交付的验收前提。
