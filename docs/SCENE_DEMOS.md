# Sci-Sim 六场景动作设计与视频验证

> 下列片段归档于早期版本。当前制膜工位使用无夹耳方片、15 槽托盘、被动箱门、固定层架、手动柱塞和无真空凹槽。请参见[现行流程和验收规则](FILM_WORKFLOW.md)。

2026-12-12 · 双 UR7e · Robotiq 2F-85 · 随机种子 42

本页记录 12 月 12 日归档演示。当前清洗与成膜流程见[钙钛矿薄膜验证](FILM_WORKFLOW.md)。下方复现命令使用当前任务名。

六段视频各对应一次从环境重置到首次成功的连续仿真。片头展示工位，随后切换到夹取、对位和按键特写。右上角标明当前动作，底栏显示仿真时间和播放速度。片尾的 SUCCESS 来自任务状态。

## 合集章节与单片

| 起点 | 场景 | 文件 | 片长 | 仿真步数 |
|---|---|---|---:|---:|
| 00:00.00 | 混匀与转移 | `mix_transfer.mp4` | 12.15 秒 | 427 |
| 00:12.15 | 热循环仪 | `thermal_cycler.mp4` | 47.25 秒 | 2,748 |
| 00:59.40 | 离心机 | `centrifuge.mp4` | 51.75 秒 | 3,017 |
| 01:51.15 | 超声清洗 | `elmasonic_cleaning.mp4` | 45.45 秒 | 2,638 |
| 02:36.60 | 旋涂 | `ossila_coating.mp4` | 51.30 秒 | 2,989 |
| 03:27.90 | FPGA 载板测试 | `fpga_test.mp4` | 26.05 秒 | 1,474 |

合集长 3 分 53.95 秒，含 6 个可跳转章节。H.264，1280 × 720，20 帧/秒。混匀片段为 2 倍速，其余为 3 倍速。首尾短暂停留便于看清起始布局与最终状态。

## 动作与检查项

1. **混匀与转移**　右臂先让出目标架上方空间。左臂夹起样品管，沿直线下压，保持与混匀头连续接触至少 2 秒。垂直抬离后跨过台面，将管放入目标架。检查连续接触时长、松爪和最终稳定放置。
2. **热循环仪**　先拨动压杆解锁，再沿铰链抬盖。夹持反应板短边，对准槽位后直线放入。合盖、锁回压杆、旋紧旋钮，最后接触屏幕启动区。检查板在位、盖闭合、旋钮锁紧和计时完成。
3. **离心机**　按键解锁后抬盖，按更新后的孔位朝向调整夹爪角度，依次将两支管放入对置孔位。夹爪从侧面引导盖缘，退出盖板运动范围，再从上方压紧。检查两管配平、盖锁闭合和启动后的计时。
4. **超声清洗**　左臂把可拆盖停在槽体左侧，右臂把玻片架放入独立篮筐，再将整篮落在槽内支撑上。左臂放回盖子并按键。计时完成后移盖，右臂取回篮筐并将玻片架放到输出托盘。检查运行期间盖合、篮筐回位及玻片架与托盘接触。
5. **旋涂**　左臂避开同桌的干燥箱。右臂沿铰链开盖，夹住基片上的凸片，放到转盘支承面。取移液器，在基片上方模拟滴液，归还支架后依次触碰两个程序键。合盖启动，停转后开盖回收基片。检查两次按键、运行期间基片接触及盖合、移液器归位和基片落到输出托盘。此归档版本只展示干燥箱外观。当前版本要求在箱内干燥玻片并从层架取片，见[新版验收](FILM_WORKFLOW.md)。
6. **FPGA 载板测试**　在断电状态下将载板、电源接头和 JTAG 接头分段对准并压入。上电、配置、触发功能测试，等待 PASS 再断电。检查载板及两个接头仍在位，测试已通过且电源关闭。

## 验证范围

- 仿真由 CPU PhysX 执行，控制频率为 20 Hz。规划器使用仿真物体位姿、关节与接触反馈。视频按控制步记录的物理状态回放，切镜保留原动作顺序。每段均核对了从第 0 步开始的连续记录、终态 `phase=complete`、`success=true`、无任务失败，以及终态释放和稳定条件。
- 下载包内的 `Sci-Sim_preview.jpg` 展示六个关键动作，每个 `*_stages.jpg` 展示一段视频的 16 个采样画面。`reports/<任务名>.json` 含操作起点、状态变化、最终接触和位置记录。`validation.json` 汇总视频帧数、时长、章节及 SHA-256。每段单片和合集均经完整解码检查。
- 使用默认资产路径和同一随机种子重新执行六个任务，逐步对照了动作、阶段、任务状态、物体及关节状态。六段轨迹均与录制时一致，比对结果见 `reports/recheck.json`。
- 演示使用一个随机种子。没有估计其他种子、机械臂型号或现实设备的成功率。清洗、滴液、旋涂、热循环等过程使用位置、接触和计时条件，无法据此推断实际实验效果。FPGA 测试也由仿真状态机判定。
- 保留更新后的源网格和 URDF。运行时适配了工位布局、篮筐支撑、托盘、基片抓取片、转盘垫及移液器支架等部件。移液器采用蓝色握柄和深色尖端，便于观察。

## 在项目目录复现单片

使用已准备好机器人资产和仿真依赖的环境。渲染需要 Vulkan、Pillow、Noto Sans CJK Medium/Bold 字体及支持 libx264 的 imageio-ffmpeg。未显式指定 `SCI_SIM_ASSET_DIR` 时，项目会跳过缺少新版仪器 URDF 的旧缓存。仅加载本人生成且可信的本地轨迹。

```bash
source .venv/bin/activate
mkdir -p outputs
run=$(mktemp -d outputs/scene_run.XXXXXXXX)
for task in mix_transfer thermal_cycler centrifuge slide_cleaning spin_coating fpga_test
do
    python scripts/validate_expert.py --task "$task" --seed 42 --trace --stride 1 \
        --output "$run/$task.json" &&
    python scripts/render_success.py "$run/$task.pkl" --output "$run/videos"
done
```

渲染脚本要求逐步采样且到达成功终态。运行失败时可查看对应 JSON 中的 `error`、`task_state.failure_reason` 和 `phases`。

## 资产署名

使用了 Zirui Song、Jiadong Zhang、Jiahao Zhang、Xiaosong Ma、Xiaojun Chang 和 Xiuying Chen 的 [ChemLab-Assets 1.5.0](https://huggingface.co/datasets/MBZUAI/ChemLab-Assets)，涉及 Elmasonic、Ossila 和 BINDER 三个模型。原资产采用 [CC BY-NC 4.0](https://creativecommons.org/licenses/by-nc/4.0/) 许可。项目对可拆部件、碰撞几何和抓取接口作了适配。其他资产的说明见项目的 `THIRD_PARTY_NOTICES.md` 和下载包的 `reports/` 目录。
