# 第一次使用简体中文 MuJoCo

这节练习会带你打开六轴机械臂，调节一个肩关节，查看插销与孔的相对位置，再用固定种子回放一次自动插入。手动操作使用随包的 Linux 桌面程序，Python 用于后半节的自动控制。

兼容目标为带 AVX 的 x86_64 Linux、glibc 2.34 或更新版本。图形界面已在 Ubuntu 22.04 和 24.04 验证，使用系统 OpenGL 与 X11 或 Wayland 桌面。

## 打开第一个场景

1. 从项目的 Releases 下载 `mujoco-zh-cn-3.9.0-1-linux-x86_64.tar.gz` 与 `SHA256SUMS`，放进同一个目录。在这个目录打开终端执行下面三行。第一行应打印该资源包的 `OK` 或“成功”，再进行解压。

   ```bash
   sha256sum --ignore-missing -c SHA256SUMS
   tar -xzf mujoco-zh-cn-3.9.0-1-linux-x86_64.tar.gz
   cd mujoco-zh-cn-3.9.0-1
   ```

   已经解压或从 GitHub 克隆的读者，可以直接在含 `start.sh`、`scripts/` 和 `examples/` 的资源包根目录打开终端。
2. 运行离线自检，验证运行时与随包场景。

   ```bash
   bash scripts/check
   ```

3. 在图形桌面的终端中打开机械臂。

   ```bash
   bash start.sh
   ```

窗口中应出现“单臂机械臂水平插销”场景，左边能看到“文件”“选项”“仿真”，右边有“关节”和“控制”。如果右侧面板收起了，按 `Shift+Tab`。按 `F1` 可以随时查看中文快捷键。

希望从应用菜单日常启动时，可运行 `bash scripts/install-desktop` 为当前用户登记“MuJoCo 简体中文模拟器”。从菜单启动时，截图和导出保存到用户主目录。移动资源包后，再次运行登记命令即可。

## 让机械臂动起来

1. 在右侧展开“控制”。仿真运行时，把肩部执行器滑块从初始位置稍微向右拖动。你改变的是关节要追踪的目标值，随后能看到手臂向这个方向转动。
2. 按空格暂停。在“关节”面板小幅移动同一关节的滑块，观察姿态变化。按右方向键，每按一次，仿真向前走一个物理步。本场景的一个物理步是 0.002 秒。
3. 按 `Backspace` 重置。按 `]` 切换全景和腕部特写，观察插销尖端与孔口，按 `Esc` 回自由相机。左键拖动可旋转，滚轮可缩放。按 `C` 开关接触点，有物体接触时才会看见标记。
4. 需要保留当前画面时按 `Ctrl+P`。在启动终端的目录中找到 `screenshot.png`。要保存模型，展开左侧“文件”并选“保存 XML”或“保存 MJB”。

## 观看自动插入

关闭手动窗口，在同一目录准备 Python 环境并启动回放。首次运行会将随包的 CPython 和依赖解包到用户缓存，可以离线完成。默认缓存位于 `~/.cache/mujoco-zh-cn/`，设置了 `XDG_CACHE_HOME` 时使用对应目录。

```bash
bash scripts/setup-python
bash scripts/replay --seed 930000
```

窗口会从腕部特写展示对准和插入，叠加文字显示插入深度、横向误差、角度误差和稳定时长。结束后看终端的“回放结束”和结果。种子 `930000` 的参考结果为成功、插入深度约 22 毫米。比较基线控制器时保持种子相同。

```bash
bash scripts/replay --baseline --seed 930000
```

只有终端、没有图形桌面时，运行 `bash scripts/replay --headless --seed 930000` 可以执行同一内置策略并读取成功状态、插入深度和稳定时间。还可以验证机械臂运动范围和碰撞几何。此练习会让模型运动、插入、退出，再故意偏置位置触碰孔壁。

```bash
bash scripts/python examples/arm/verify_scene.py
```

正常输出包含 6 个关节、6 个执行器、插入深度约 22.00 毫米和 `PASS`。要写自己的控制器，见[指令速查中的 Python 示例](COMMANDS.zh-CN.md#python-控制机械臂)。

## 打开自己的模型

从文件管理器把模型 XML 拖进模拟器，或把以下路径换成实际文件。模型引用的网格和纹理要保留在它能找到的位置。

```bash
bash start.sh "/模型所在目录/场景.xml"
```

编辑并保存模型后，在窗口里按 `Ctrl+L` 重新加载。如果窗口提示编译失败，可以用 `bash scripts/mujoco compile "/模型所在目录/场景.xml"` 在终端查看完整错误及元素位置。

## 常见问题

| 现象 | 如何确定和处理 |
| --- | --- |
| 终端找不到 `start.sh` | 执行 `pwd`、`ls`。切换到包含 `start.sh` 的解压目录，保留它旁边的全部子目录。 |
| 提示缺少动态库、架构不匹配或需要更高版本的 glibc | 运行 `uname -m`、`getconf GNU_LIBC_VERSION` 和 `bash scripts/mujoco --check`，根据缺失的库名检查系统依赖。下载包的预编译目标是 Linux x86_64。源码位于 `source/mujoco/`，构建条件见[构建指南](BUILD.zh-CN.md)。 |
| 在 SSH 或服务器终端中图形窗口打不开 | 在已登录图形桌面的终端启动窗口。无桌面检查可直接运行 `bash scripts/mujoco compile examples/arm/scene.xml`、`testspeed` 或 Python 场景自检。 |
| 提示找不到 STL、纹理或其他资源 | 保持场景和 `meshes/` 的相对位置。先用随包场景确认安装，然后执行 `bash scripts/mujoco dependencies examples/arm/scene.xml` 查看引用示例。 |
| 菜单是英文或中文显示成方块 | 从这里的 `bash start.sh` 打开窗口。确认完整解压了 `runtime/fonts/` 和 `runtime/linux-x86_64/`，然后在本目录重新启动。Python 窗口用随包的 `bash scripts/python` 打开。 |
| 点击“控制”滑块，机械臂却停在原地 | 看窗口是否显示“暂停”。按空格恢复仿真，使执行器能够追踪目标。要在暂停时直接摆姿态，使用“关节”面板。 |
| 自定义策略回放提示缺少 PyTorch 或 Stable-Baselines3 | 执行 `bash scripts/setup-python --training`，然后用 `bash scripts/replay --model "你的策略.zip"` 打开插入任务的 SB3 权重。 |

完整的窗口操作、格式转换、录像和训练命令见[常用指令速查](COMMANDS.zh-CN.md)。希望让 AI 帮你操作或修改示例时，可把[给 AI 的操作指南](AI-GUIDE.zh-CN.md)一并交给它。
