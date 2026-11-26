# 可移植部署与工具调用

复制整个 `experiment-sim/` 目录即可。支持 SKILL.md 的 harness 把目录放入自己的技能搜索路径；其他 harness 直接读取 SKILL.md 并注册 CLI 工具。无需 Codex 插件、凭据或绝对机器路径。

工具协议清单在 [tools.json](../tools.json)，每项给出参数 JSON Schema 和 argv 模板。它是本包的声明格式，不冒充某个产品自动识别的原生配置。harness 将 `<skill>` 替换成绝对目录，按参数构造 argv 后通过 subprocess 执行：

```python
import json, subprocess, sys
result = subprocess.run(
    [sys.executable, str(skill / 'scripts/sim_skill.py'), 'validate', '--scene', str(scene)],
    text=True, capture_output=True, check=False,
)
payload = json.loads(result.stdout)
if result.returncode != 0:
    raise RuntimeError(payload)
```

- sim_skill.py：Python ≥3.10，只有标准库，无仿真或网络依赖。
- export_lerobot.py --validate-only：Python + NumPy；实际 export 使用独立 Python ≥3.12、lerobot==0.7.0 环境。
- stdout：单个 JSON 对象；ok true/false。第三方库日志可能出现在数据导出的 stderr。进程启动失败、缺少 NumPy等 import 失败可能没有 JSON，由 harness 处理进程级错误。
- 退出码：0 成功，2 无效输入或执行失败。不要只判断文件存在就宣布成功。
- 写操作：init 新目录；preview 新文件；export 新数据集。无覆盖、自动上传或真实硬件执行。
- 路径相对工作目录；trace 内文件相对 manifest。照片复制到项目 references 后可脱离原机器使用。自行复制或归档所需 CAD 和许可证。

可在已有 MCP 服务中包一层 tools/list、tools/call，把这组 argv 工具作为本地子进程调用；本包不额外部署 MCP 守护进程或网络端口。不执行场景文件中的任意代码、shell 命令或 eval 谓词。

## 完整使用请求示例

“读取这三张照片，构建单臂移液并称重实验台。机械臂为指定型号，夹爪改用吸盘，天平通过串口提供数值。先用假设尺寸给我三维概念 demo，再优化设备位置、夹持结构和动作，最后采集带相机图像与重量读数的 LeRobot 数据。”

应进入照片、适配器、优化和数据四条路线，不能退回内置离心管双臂场景；没有机器人描述文件时可完成概念资产，但报告控制与接触验证缺口。没有图片理解能力时由 harness 提供人工标注或图片理解服务，不能仅靠 init 完成理解。
