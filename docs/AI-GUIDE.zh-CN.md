# 给 AI 的 MuJoCo 操作指南

系统包提供全局入口 `mujoco-zh-cn`。确认安装状态后，从普通用户账号运行 `mujoco-zh-cn --check` 和 `mujoco-zh-cn --replay --headless --seed 930000`。需要查阅或运行下文的相对路径示例时，系统包的根目录是 `/opt/mujoco-zh-cn`。把用户模型或输出放在可写目录。各发行版的安装、查询和卸载命令见[安装教程](INSTALL.zh-CN.md)。

适用于协助用户运行、检查和修改这套 MuJoCo 3.9.0 简体中文资源包的代码助手。以下命令均从含有 `start.sh` 的资源包根目录执行，原生程序通过 Bash 启动器加载随包引擎、插件和字体。

## 根据任务选择入口

| 用户意图 | 相关入口 | 可观察的结果 |
| --- | --- | --- |
| 查看或手动操作机械臂 | `bash start.sh`，指定模型用 `bash start.sh "模型路径"` | 显示中文场景标题，可用空格暂停、右侧“控制”滑块驱动关节 |
| 在服务器验证 XML / 动力学 | `bash scripts/mujoco compile`、`dependencies`、`testspeed` | 编译退出码、资源引用及步数统计，不需要打开窗体 |
| 写 Python 控制或查某个对象的物理状态 | `bash scripts/python`，主模型为 `examples/arm/scene.xml` | 实际数值，如仿真时间、关节角度和位点世界坐标 |
| 播放已有插入策略 | `bash scripts/replay --seed 930000` | 终端打印回放结果、插入深度及稳定时长 |
| 评估新策略或重新训练 | `bash scripts/setup-python --training` 后运行 `examples/arm/evaluate.py` 或 `train.py` | 在指定的输出目录读取评估 CSV、JSON 或新增的权重文件 |

Python 启动器在用户缓存中建立版本隔离的 CPython 3.12 环境，基础运行和内置策略可离线使用。遇到安装错误，区分本地缓存的可用空间、权限与 `--training` 专用联网依赖。运行 `bash scripts/check` 可使用仓库维护的离线自检。需要从源码定位问题时，先读[构建指南](BUILD.zh-CN.md)，再到 `source/mujoco/` 查找实现。上游许可证和第三方声明分别见根目录 `LICENSE` 与 `licenses/`。

## 任务一 · 验证下载的程序可运行

从编译到仿真走通一次。记录命令退出码及终端的中文编译、测速输出。程序有图形桌面时，再实际打开窗口检查中文和交互。

```bash
set -e
bash scripts/mujoco --check
OUT=$(mktemp -d)
bash scripts/mujoco dependencies examples/arm/scene.xml
bash scripts/mujoco compile examples/arm/scene.xml "$OUT/arm.mjb"
test -s "$OUT/arm.mjb"
bash scripts/mujoco testspeed "$OUT/arm.mjb" 200 1 0 0.1 0
```

`dependencies` 应列出机械臂网格，生成的 MJB 应能完成 200 个物理步。若 `--check` 提示架构或系统库不满足条件，记录 `uname -m` 和 `getconf GNU_LIBC_VERSION` 的输出。若 XML 编译失败，先从诊断定位缺失资源、拼写错误或无效属性。示例场景的网格在 `examples/arm/meshes/`。

## 任务二 · 改一个控制量并读回结果

用户说“让肩部转 0.15 弧度”时，转角目标是 `shoulder_target` 的 `ctrl`，实际位置要读 `shoulder_yaw` 的 `qpos`。这两个名字分别指执行器和关节。人类界面显示中文别名，程序查询使用 XML 的原始 `name`。滑动关节使用米，转动关节使用弧度。

```bash
bash scripts/python - <<'PY'
import numpy as np
import mujoco as mj

m = mj.MjModel.from_xml_path("examples/arm/scene.xml")
d = mj.MjData(m)
mj.mj_resetDataKeyframe(m, d, m.key("home").id)
start = float(d.joint("shoulder_yaw").qpos[0])
d.actuator("shoulder_target").ctrl[0] = 0.15
mj.mj_step(m, d, nstep=100)
mj.mj_forward(m, d)
angle = float(d.joint("shoulder_yaw").qpos[0])
tip = d.site("peg_tip").xpos.copy()
assert m.nq == m.nv == m.nu == 6
assert np.isclose(d.time, 100 * m.opt.timestep)
assert np.isfinite(tip).all() and angle > start
print("实际角度（弧度）", angle, "仿真时间（秒）", d.time, "尖端位置（米）", tip)
PY
```

这项验收要求肩关节朝目标运动、位点坐标有限、仿真时间约 0.2 秒。若对象查询失败，可分别枚举 `m.joint(i).name` 和 `m.actuator(i).name`。若需快照，对绑定返回的 NumPy 数组调用 `.copy()`。手工改 `qpos` 后，用 `mj_forward` 更新派生量再读取 `xpos`。

## 任务三 · 检查一次插入是否成功

单次复验内置策略时，运行 `bash scripts/replay --headless --seed 930000`，核对退出码 0、成功、深度约 22.031 毫米和稳定时长约 0.240 秒。该路径可离线运行。

用户只想验证机构时，执行 `bash scripts/python examples/arm/verify_scene.py`。它检查六个轴、执行器响应和几何插入，参考插入深度为 22.00 毫米。用户要求比较已训练策略时，用相同初始条件评估，分别读取基线和 PPO 的输出。

```bash
set -e
bash scripts/setup-python --training
OUT=$(mktemp -d)
bash scripts/python examples/arm/evaluate.py --stage insert \
  --insert-model examples/arm/runs/training/insert/best.zip \
  --episodes 5 --seed-start 930000 --out "$OUT/evaluation"
bash scripts/python - "$OUT/evaluation/summary.json" <<'PY'
import json
from pathlib import Path
import sys

summary = json.loads(Path(sys.argv[1]).read_text())
for name in ("baseline", "ppo"):
    counts = summary["results"]["insert"][name]["outcome_counts"]
    assert sum(counts.values()) == 5
    print(name, "成功回合", counts["success"], "/ 5", counts)
PY
```

若要验证受扰动后的行为，再运行 `bash scripts/python examples/arm/verify_task.py --insert-model examples/arm/runs/training/insert/best.zip`。几何自检、无扰动回合的成功数和扰动恢复记录回答三个不同的问题。报告时带上模型、策略、种子、样本数和对应输出文件。失败回合可从 `episodes.csv` 找到其种子，然后运行 `bash scripts/replay --seed 种子` 查看内置策略同一回合，测试其他权重则加 `--model`。

## 修改模型后如何复验

1. 在工作副本中保留 `scene.xml` 与 `meshes/` 的相对布局。查找或修改现有标识前，核对 `examples/arm/insertion_env.py`、`controllers.py` 和自检脚本的引用。更新中文显示名称时优先修改场景中 `ui.zh_CN.` 开头的自定义文本。
2. 先编译副本，再用同一副本做仿真步进。上面任务二的 Python 示例可直接替换模型路径。`verify_scene.py` 会打开与脚本同目录的 `scene.xml`。验证副本时运行副本中的自检脚本。
3. 图形行为由实际界面验证，例如在原生窗口按 `F1`、切换固定相机、显示接触点或截图。当前没有图形会话时，说明已经验证的无窗口项目和仍待观察的画面。
4. 保存实测输出。给用户返回实际运行的命令、关键结果和新文件位置。训练脚本接受 `--out`，单次测量使用新输出目录即可保留原有模型和结果。

界面键鼠和全部示例命令见[常用指令速查](COMMANDS.zh-CN.md)。给初次使用者演示时可按[第一次使用简体中文 MuJoCo](QUICKSTART.zh-CN.md)的顺序操作。
