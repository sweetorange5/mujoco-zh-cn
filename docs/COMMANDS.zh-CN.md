# MuJoCo 3.9.0 常用指令速查

适用于 MuJoCo 3.9.0 简体中文版 Linux 资源包。安装 DEB、RPM 或 Arch 包后，可从任意目录运行 `mujoco-zh-cn --help`、`mujoco-zh-cn --check` 和 `mujoco-zh-cn --replay`。要执行下表中使用相对路径的命令，先进入 `/opt/mujoco-zh-cn`，将导出、录像及训练结果写入个人可写目录。解压版请在解压后的目录（含 `start.sh`、`scripts/` 和 `examples/`）打开终端。下文命令都从这里执行。首次体验见[快速上手](QUICKSTART.zh-CN.md)。

## 在终端启动

| 想做什么 | 在终端执行 |
| --- | --- |
| 打开机械臂并手动调节 | `bash start.sh` |
| 打开空窗口，再把模型文件拖进去 | `bash scripts/mujoco simulate` |
| 用 Python 查看器打开机械臂 | `bash scripts/python -m mujoco.viewer --mjcf=examples/arm/scene.xml` |
| 观看训练好的 PPO 策略自动插销 | `bash scripts/replay --seed 930000` |
| 在服务器上执行 PPO 插入并查看结果 | `bash scripts/replay --headless --seed 930000` |
| 在应用菜单中登记模拟器 | `bash scripts/install-desktop` |
| 用同一个种子观看基线控制器 | `bash scripts/replay --baseline --seed 930000` |
| 打开精简的基础查看器 | `bash scripts/mujoco basic examples/arm/scene.xml` |
| 检查原生运行环境 | `bash scripts/mujoco --check` |
| 准备 Python 查看器和内置控制器回放 | `bash scripts/setup-python` |
| 查看 Python 加载的 MuJoCo 版本和位置 | `bash scripts/python -c 'import mujoco; print(mujoco.__version__, mujoco.__file__)'` |

## 桌面窗口的键盘和鼠标

以下操作适用于完整的 `simulate` 窗口。项目的 `replay.py` 使用单独的固定相机回放窗口。

| 按键 | 操作 |
| --- | --- |
| 空格 | 暂停或继续运行 |
| `→` | 暂停时前进一步。在历史记录中会先向前回看一帧 |
| `←` | 暂停并回到上一条可用的历史状态 |
| `=` / `-` | 提高 / 降低运行速度。加速按主键盘上的等号键，无需按 Shift |
| `Backspace` | 将仿真数据重置到模型初始状态 |
| `Ctrl+L` | 从磁盘重新加载模型。编辑并保存 XML 后使用 |
| `Tab` / `Shift+Tab` | 显示或隐藏左 / 右面板 |
| `F1` / `F2` | 开关快捷键帮助 / 仿真信息 |
| `F3` / `F4` | 开关性能分析 / 传感器图表 |
| `F5` | 切换全屏 |
| `F6` / `F7` | 依次切换三维坐标系 / 对象标签 |
| `[` / `]` | 切换模型定义的固定相机。本机械臂有全景和腕部特写两个视角 |
| `Esc` / `Ctrl+A` | 切回自由相机 / 重新对齐视角，让模型回到画面中 |
| `C` / `F` | 显示或隐藏接触点 / 接触力 |
| `Ctrl+C` | 将当前仿真状态按 MJCF 关键帧格式复制到剪贴板 |
| `Ctrl+P` | 保存窗口截图到 `screenshot.png` |
| `Ctrl+M` / `Ctrl+D` | 导出模型参数到 `MJMODEL.TXT` / 当前仿真数据到 `MJDATA.TXT` |
| `Ctrl+Q` | 退出桌面模拟器 |

| 鼠标操作 | 效果 |
| --- | --- |
| 在三维视图中左键拖动 | 旋转视角 |
| 右键拖动，或按住 Shift 再右键拖动 | 平移视角，Shift 切换移动平面 |
| 滚轮，或按住中键拖动 | 拉近或拉远 |
| 双击左键，再按 `Page Up` | 先选中刚体，再选择它的父刚体 |
| 双击右键 / `Ctrl` 加双击右键 | 将点击处移至画面中心 / 跟踪该刚体 |
| 选中刚体后，`Ctrl` 加右键拖动 / 左键拖动 | 对刚体施加平移 / 旋转扰动，可观察接触和恢复过程 |
| 在侧面板内按住右键 | 临时显示该面板各控件的快捷键 |
| 双击面板分区标题 | 一次展开或折叠各分区 |

**手动调机械臂**时，运行中拖动右侧“控制”面板的执行器滑块，可以观察关节如何跟随目标。按空格暂停后，右侧“关节”面板可以直接摆放关节。左侧“文件”面板的“保存 XML”和“保存 MJB”分别生成 `mjmodel.xml` 和 `mjmodel.mjb`。Linux 版的这些导出文件和截图都写入启动程序时的工作目录，再次导出会使用相同文件名。

## 检查模型、转换文件、测试速度

以下示例把输出放在新建的临时目录。请在同一终端执行后续命令，长期保存的输出可复制到自己的工作目录。

```bash
OUT=$(mktemp -d)
echo "$OUT"
```

| 操作 | 命令 |
| --- | --- |
| 检查 XML 能否编译，并显示冷、热缓存两次编译耗时 | `bash scripts/mujoco compile examples/arm/scene.xml` |
| 列出模型引用的网格等资源，检查缺失文件 | `bash scripts/mujoco dependencies examples/arm/scene.xml` |
| 将 MJCF 编译为可以直接加载的二进制模型 | `bash scripts/mujoco compile examples/arm/scene.xml "$OUT/arm.mjb"` |
| 打开上一步的二进制模型 | `bash scripts/mujoco simulate "$OUT/arm.mjb"` |
| 导出编译后的模型参数，便于搜索和比较 | `bash scripts/mujoco compile "$OUT/arm.mjb" "$OUT/model.txt"` |
| 对单个仿真实例测速，跑 10,000 步 | `bash scripts/mujoco testspeed examples/arm/scene.xml 10000 1 0 0.1 0` |
| 测 4 个仿真实例并行时的总吞吐量 | `bash scripts/mujoco testspeed examples/arm/scene.xml 10000 4 0 0.1 0` |

`testspeed` 在模型路径后依次接受**每实例步数、并行实例线程数、控制噪声标准差、噪声收敛率、引擎内部线程池大小**。例子中的噪声是 0，方便比较两次运行。在 `testspeed` 后只传 `examples/arm/scene.xml` 会使用程序默认参数。

导入自己的 URDF 时，把下面的输入路径换成实际文件。涉及相对网格路径的模型，应让输出 XML 仍能找到原始网格。二进制 MJB 适合运行，后续编辑请保留源 XML 或 URDF。

```bash
bash scripts/mujoco compile /实际路径/robot.urdf /实际路径/robot.xml
```

## 截图与录像

当前视角的一张图用 `Ctrl+P`。要把模型的物理仿真录成连续画面，在能运行 MuJoCo 图形程序的环境中执行下面的命令。最后的 `0` 关闭深度小窗，换成 `1` 可以显示深度。

```bash
bash scripts/mujoco record examples/arm/scene.xml 1 10 "$OUT/arm.rgb" 0
```

这会录制 1 秒仿真，目标帧率为 10，每帧是原始 RGB 像素。`record` 自行推进模型，PPO 控制器由 `replay.py` 单独运行。

转成 MP4 需要另行安装 FFmpeg。本项目场景配置的离屏尺寸是 **1536×1100**。下面的尺寸和帧率应与录制时使用的值一致。`vflip` 将 OpenGL 像素转为正常朝向。

```bash
ffmpeg -f rawvideo -pixel_format rgb24 -video_size 1536x1100 -framerate 10 \
  -i "$OUT/arm.rgb" -vf vflip -c:v libx264 -pix_fmt yuv420p "$OUT/arm.mp4"
```

## Python 控制机械臂

下面整个代码块可直接贴到终端。它让肩关节向 0.15 弧度的目标位置运动 100 个物理步，然后读取实际角度和插销尖端位置。本场景每步为 0.002 秒，100 步等于 0.2 秒仿真时间。

```bash
bash scripts/python - <<'PY'
import mujoco as mj

m = mj.MjModel.from_xml_path("examples/arm/scene.xml")
d = mj.MjData(m)
mj.mj_resetDataKeyframe(m, d, m.key("home").id)
d.actuator("shoulder_target").ctrl[0] = 0.15
mj.mj_step(m, d, nstep=100)
mj.mj_forward(m, d)

print("仿真时间（秒）", d.time)
print("肩关节实际角度（弧度）", d.joint("shoulder_yaw").qpos[0])
print("插销尖端世界坐标（米）", d.site("peg_tip").xpos.copy())
print("当前接触数", d.ncon)
PY
```

在 Python 中使用以下写法，`m` 是模型，`d` 是当前仿真数据。

| 想做什么 | Python 写法 |
| --- | --- |
| 加载 MJB | `m = mj.MjModel.from_binary_path("模型路径.mjb")`，然后重新创建 `d = mj.MjData(m)` |
| 查看位置变量数、速度自由度、执行器数 | `m.nq, m.nv, m.nu` |
| 列出全部关节名 / 执行器名 | `[m.joint(i).name for i in range(m.njnt)]` / `[m.actuator(i).name for i in range(m.nu)]` |
| 取当前关节位置、速度、控制量的快照 | `d.qpos.copy(), d.qvel.copy(), d.ctrl.copy()` |
| 改肩部转角，让模型立即按新姿态刷新 | `d.joint("shoulder_yaw").qpos[0] = 0.15`，然后调用 `mj.mj_forward(m, d)` |
| 设升降执行器目标为 1 厘米 | `d.actuator("z_target").ctrl[0] = 0.01`，然后用 `mj.mj_step(m, d)` 推进 |
| 查看肩部执行器可接受的目标范围 | `m.actuator("shoulder_target").ctrlrange` |
| 推进一个物理步 / 只更新派生量 | `mj.mj_step(m, d)` / `mj.mj_forward(m, d)` |
| 读取孔入口世界坐标 | `d.site("hole_entry").xpos.copy()` |
| 读取接触几何体编号对 | `[(c.geom1, c.geom2) for c in d.contact[:d.ncon]]` |
| 重置到默认状态 | `mj.mj_resetData(m, d)`，然后调用 `mj.mj_forward(m, d)` |
| 从 Python 打开交互窗口 | 先执行 `import mujoco.viewer`，再执行 `mujoco.viewer.launch(m, d)` |

脚本自己控制每一步时，可用 `mujoco.viewer.launch_passive(m, d)`，在循环中调用 `mj.mj_step(m, d)`，用窗口句柄的 `sync()` 刷新显示。两种查看器的调用示例见 [MuJoCo 3.9.0 官方 Python 文档](https://mujoco.readthedocs.io/en/3.9.0/python.html#interactive-viewer)。

## 本项目的机械臂自检、评估与训练

内置策略在第一次执行 `bash scripts/replay` 时从本地资源自动准备。下面的自定义 SB3 权重、带模型的任务校验、批量评估和重新训练使用训练依赖。在可联网的环境中执行以下命令，下载 CPU PyTorch 等训练依赖。

```bash
bash scripts/setup-python --training
```

| 任务 | 命令 |
| --- | --- |
| 检查关节方向、执行器、插入深度和孔壁接触 | `bash scripts/python examples/arm/verify_scene.py` |
| 检查任务条件及基线、PPO 接触扰动恢复 | `bash scripts/python examples/arm/verify_task.py --insert-model examples/arm/runs/training/insert/best.zip` |
| 换一组初始条件观看 PPO 插销 | `bash scripts/replay --seed 930001` |
| 指定 SB3 格式的插入策略权重回放 | `bash scripts/replay --model examples/arm/runs/training/insert/best.zip --seed 930000` |
| 查看项目脚本参数 | `bash scripts/replay --help`，其他脚本如 `evaluate.py`、`train.py` 也支持 `--help` |

**无窗口评估。** 在 5 组相同初始条件下对比基线和已有 PPO 插入策略。终端打印结果，逐回合数据和汇总分别写入 `$OUT/evaluation/episodes.csv` 和 `summary.json`。

```bash
bash scripts/python examples/arm/evaluate.py --stage insert \
  --insert-model examples/arm/runs/training/insert/best.zip \
  --episodes 5 --seed-start 930000 --out "$OUT/evaluation"
```

**重新训练。** 需要产生新策略时运行。下面依次训练对准和插入两个阶段，新权重写入本次输出目录的 `training/align/` 和 `training/insert/`。

```bash
bash scripts/python examples/arm/train.py --stage both --workers 6 --out "$OUT/training"
```

程序选项以资源包的二进制及项目脚本为准。各原生命令的用途可参阅 [MuJoCo 3.9.0 官方示例程序说明](https://mujoco.readthedocs.io/en/3.9.0/programming/samples.html)。
