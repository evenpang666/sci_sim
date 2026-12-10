# Vortex-Genie 2 重建说明

本资产依据本地 AutoBio 的 `autobio/model/instrument/vortex_mixer_genie_2.xml` 和 `autobio/assets/instrument/vortex_mixer_genie_2/` 重建。源文件 SHA-256、原始尺寸和坐标变换记录在 `model.json`，质量、质心和惯量记录在 `physics.json`。来源仓库未记录该仪器资产的再分发许可，现有来源说明见仓库 `THIRD_PARTY_NOTICES.md`。

## 文件与坐标

- `body.glb`、`platform.glb`、`switch.glb`、`knob.glb` 分别保存机身、橡胶混匀头、拨动开关和旋钮。机身沿用源 OBJ 的 UV 与 `body-0.png`，图片嵌入 GLB。其他部分沿用源材质。
- `vortex.urdf` 定义部件层级、惯性和碰撞。视觉与碰撞位于同一 link 局部坐标系，关节原点负责装配。整体按源视觉外廓中心对齐 XY，并将视觉最低点移到 Z=0，单位为米。
- `collision/` 保存源碰撞网格及每个源图元的独立 STL，供检查。运行时机身和旋钮使用 STL，混匀头保留源定义的两个圆柱和 54 个球体，开关使用圆柱。URDF 直接加载这些精确图元。
- `build_assets.py` 可复现资产。`runtime.py` 负责 ManiSkill 装配、复位、控制档位与接触运行。

```sh
.venv/bin/python src/sci_sim/resources/bundled_assets/instruments/vortex_mixer_genie_2/build_assets.py \
  --source-root /mnt/Project/EIWorkspace/AutoBio/autobio
```

## 机构与物理近似

源模型的 `platform/pivot` 和 `platform/orbit` 为两条 Z 轴关节，轴距 2 mm。URDF 使用两个连续关节与倍率 −1 的 mimic 关系，SAPIEN 使用不回绕的关节角和固定 tendon，使混匀头保持朝向并作偏心运动。电机仅驱动 pivot，orbit 通过 tendon 跟随。

开关保留接触、停止和持续运行三个档位，旋钮保留 11 个档位。速度曲线沿用源程序的 600–3200 rpm。默认接触模式、旋钮第一非零档位，保持现有任务的操作流程。接触模式依据样品和混匀头之间大于 0.02 N 的接触力启动，这是对源程序接触判断的迁移近似。

质量按源惯性网格及 1000 kg/m³ 密度计算，总计约 2.32249 kg。各部件分别实测质量尚未提供。URDF 中间偏心载体分得混匀头质量及惯量的 0.1%，其余 99.9% 留在混匀头，总质量和组合质心惯量保持一致。所有惯量张量经过正定性和主惯量三角关系检查。

源 MuJoCo 的 armature 没有迁移。SAPIEN 电机采用有限力矩速度驱动，阻尼 0.01、力矩上限 0.2 N·m。档位使用位置驱动近似 detent，刚度 0.04、阻尼 0.002、力矩上限 0.02 N·m。接触摩擦采用工程设置，静摩擦 0.8、动摩擦 0.6、恢复系数 0。

600 rpm 是速度目标。当前实际转速受驱动参数、被动阻尼、tendon 和离散求解影响，明显低于目标并有波动。连续模式及任务接触阶段的平均轨道速度约 3.3 rad/s，即约 31 rpm。该阶段保留机构运动和任务接触行为，转速及带载动力学仍需后续标定。尚未建立液体涡旋或真实混匀效果模型。

## 验证结果

`mix_transfer`、UR7e、seed 42 的完整 demo 已通过，`has_mixed=true`、`success=true`。专家关键点和成功条件沿用现有定义。规划和接触检测中对混匀仪的引用更新为实际可动混匀头 link。已有旧版可写资产覆盖副本仍可由原加载分支处理。

本地 `.agents/validation/vortex-rebuild/` 保存几何、质量惯量、源碰撞数量、URDF 路径、控制模式、2 mm 偏心运动、多圈关节连续性、复位和四路 RGB-D 检查，以及完整 demo 的逐控制步轨迹。渲染检查覆盖前后视角。验证仅覆盖所述配置与种子。
