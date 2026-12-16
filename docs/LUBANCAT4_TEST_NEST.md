# LubanCat-4 浅槽导向测试座（2026-12-16）

测试台已换为原创浅槽定位座，服务于“有一定导向作用、方便抓取、外观整洁”的使用目标。当前不承诺偏差落板后可靠自动归中；不使用吸附、瞬移或姿态纠正。板卡本体、独立烧录状态机与现有 fpga_test 保持各自职责。

## 形状与编辑入口

石墨色底板、蓝绿色导向块、倒角和四颗装饰紧固件形成独立内嵌测试座。两侧保留相对的取板缺口，接口一侧保持开放。后侧导向高度降低，留出连接器外壳空间。支撑环承托 PCB，底面元件不作为落脚面。

| 项目 | 设计值或约定 |
| --- | --- |
| 安装底板 | 140 × 102 × 1.5 mm，安装在现有测试台地板上 |
| 浅导向斜面 | 45°，垂直/水平导入量各 6 mm；主导向块顶部距测试台锚点 26 mm |
| PCB 名义边缘间隙 | 每侧 0.55 mm；这是设计间隙，不是已验证的机器人放置精度 |
| 取板缺口 | ±Y 两侧，X=-31..-8 mm，宽 23 mm；建议局部夹持中心 X=-20 mm |
| 缺口底面 | 锚点 Z=9.5 mm；PCB 中心名义 Z=20.8 mm |
| 插头操作窗口 | +X 侧，Y=-23..22.5 mm |
| 碰撞 | 17 个盒体与 9 个独立凸件；线缆仍为视觉表现 |
| 导向面摩擦 | 静摩擦 0.18、动摩擦 0.12、恢复系数 0，均为仿真估计 |

尺寸均属原创夹具设计假设，尚未制造或实物测量。米制、+Z 向上、原点及坐标记录在 [test_nest.json](../src/sci_sim/resources/bundled_assets/fixtures/lubancat4/test_nest.json)。GLB 保留 Z-up 数值，运行加载不再旋转。

- [可编辑夹具工程](../src/sci_sim/resources/bundled_assets/fixtures/lubancat4/guided_test_nest.blend)：视觉、独立碰撞和交互坐标分别成集合；保留倒角修改器。
- [视觉 GLB](../src/sci_sim/resources/bundled_assets/fixtures/lubancat4/guided_test_nest.glb)、[碰撞定义](../src/sci_sim/resources/bundled_assets/fixtures/lubancat4/test_nest_collision.json)、[原创来源与哈希](../src/sci_sim/resources/bundled_assets/fixtures/lubancat4/test_nest_sources.json)。
- [新验证摘要](../src/sci_sim/resources/bundled_assets/fixtures/lubancat4/validation/guided_nest/summary.json)：本次夹具的证据；原 validation 根目录报告保留为加导向槽前的历史基线。

夹具源文件不包含官方 CAD 网格。Blender 装板预览只在渲染时临时载入现有 board.glb，不会覆盖任一源工程；板卡本身的修订版与许可限制仍见原来源清单。紧固件仅在操作范围外作外观表现，没有细小螺钉碰撞。

## 已验证范围

名义姿态的真实动态板卡在测试座上先稳定 1 秒，再静置测量 10 秒，本次记录漂移 0、转角 0。通过不等于证明任意偏差都能落稳。

14 × 6 × 10 mm 的理想实验夹持垫从上方进入缺口，实际闭合夹持、抬升约 **44.992 mm**、放回并释放；夹持垫与测试座之间没有记录到实际接触。这个动作证明所列探针尺寸的局部空间，尚未验证真实 UR7e/Robotiq 的整只夹爪与机器人路径。

供电、USB 插头插入、释放保持 10 秒、再夹持与拔出均通过；插头保持阶段最大漂移约 **0.0688 / 0.0673 mm**。MR 与独立主机 Start 按压释放通过。新任务及旧任务回归通过。加载后的板卡、附件与任务场景共 **280,635 三角面**，不含机器人和桌子。

探索性落板测试保留了失败证据：27 个 XY=−2/0/+2 mm、偏航=−3/0/+3° 的组合，加 4 个 XY=±3 mm、俯仰/横滚=±2° 的组合，从名义座面上方 14 mm 释放。31 例中仅 6 例满足原先严格的归中诊断，其余可能残留偏差、挂边、倾斜或离开测试座；[原始报告](../src/sci_sim/resources/bundled_assets/fixtures/lubancat4/validation/guided_nest/nest/nest_report.json) 的整体 passed=false 如实保留。它不能被解释为机器人放置成功率，也不构成 ±2 mm 捕获保证。当前用途是接近目标时提供浅导向和边界提示，仍应采用受控下放。

没有通过放宽生产任务条件或修改状态机来隐藏这些结果。真实烧录、首次配置、重启、启动和指示灯仍沿用明确的仿真代理范围；本轮未执行完整专家 demo。

## 重建与复核

从仓库根目录执行：

    lubancat_asset=src/sci_sim/resources/bundled_assets/fixtures/lubancat4
    lubancat_blender=/usr/local/blender/blender-5.3.0-linux-x64/blender
    "$lubancat_blender" --background --factory-startup --python scripts/assets/build_lubancat4_test_nest.py -- --output "$lubancat_asset"
    "$lubancat_blender" --background --factory-startup --python scripts/assets/render_lubancat4_test_nest.py -- --assets "$lubancat_asset" --output .agents/validation/guided-nest-blender
    PYTHONPATH=src .venv/bin/python scripts/validate_rockchip_nest.py --output .agents/validation/guided-nest-review --render
    PYTHONPATH=src .venv/bin/python scripts/validate_rockchip_runtime.py --output .agents/validation/guided-nest-runtime --render
    PYTHONPATH=src .venv/bin/python scripts/validate_rockchip_contacts.py --output .agents/validation/guided-nest-contacts

探索性落板脚本保留严格诊断并会返回非零退出码；请分别查看 drops 和 extraction，不要把局部取板通过改写为全部捕获通过。

![SAPIEN 装板与浅导向座](../src/sci_sim/resources/bundled_assets/fixtures/lubancat4/previews/guided_nest_seated.png)

![SAPIEN 双侧缺口局部夹持验证](../src/sci_sim/resources/bundled_assets/fixtures/lubancat4/previews/guided_nest_grasp_access.png)
