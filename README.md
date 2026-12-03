# MuJoCo 3.9.0 简体中文版

用中文操作 MuJoCo，手动调节一台六轴机械臂，或观看它用训练好的策略完成水平插销。Linux 桌面版、简体中文字体、模型、回放权重、Python 运行环境、常用指令和汉化源码都在同一个资源包里。

**[下载 Ubuntu / Debian 安装包（.deb）](https://github.com/sweetorange5/mujoco-zh-cn/releases/download/v3.9.0-zh.2/mujoco-zh-cn_3.9.0-2_amd64.deb)** · [选择其他系统的安装包](docs/INSTALL.zh-CN.md) · [全部下载与 SHA-256](https://github.com/sweetorange5/mujoco-zh-cn/releases/tag/v3.9.0-zh.2)

![中文模拟器中加载的六轴机械臂，左右面板可调节仿真和控制参数](docs/images/simulator.png)

## 安装并打开

**Ubuntu 或 Debian 桌面用户**可以双击下载的 DEB，在软件安装器中点“安装”，然后在应用菜单搜索 **MuJoCo 简体中文模拟器**。终端安装请在下载文件的目录执行：

```bash
sudo apt install ./mujoco-zh-cn_3.9.0-2_amd64.deb
mujoco-zh-cn --check
mujoco-zh-cn
```

| 使用环境 | 下载 |
| --- | --- |
| Ubuntu、Debian | [DEB 安装包](https://github.com/sweetorange5/mujoco-zh-cn/releases/download/v3.9.0-zh.2/mujoco-zh-cn_3.9.0-2_amd64.deb) |
| Fedora | [RPM 安装包](https://github.com/sweetorange5/mujoco-zh-cn/releases/download/v3.9.0-zh.2/mujoco-zh-cn-3.9.0-2.x86_64.rpm) |
| Arch Linux、Manjaro | [pacman 安装包](https://github.com/sweetorange5/mujoco-zh-cn/releases/download/v3.9.0-zh.2/mujoco-zh-cn-3.9.0-2-x86_64.pkg.tar.zst) |
| 兼容 Linux 桌面，免管理员权限 | [单文件 AppImage](https://github.com/sweetorange5/mujoco-zh-cn/releases/download/v3.9.0-zh.2/MuJoCo-zh-CN-3.9.0-2-x86_64.AppImage) |
| 需要直接解压的运行环境和源码 | [完整便携包](https://github.com/sweetorange5/mujoco-zh-cn/releases/download/v3.9.0-zh.2/mujoco-zh-cn-3.9.0-2-linux-x86_64.tar.gz) |

详细图形安装步骤、各系统对应的命令、离线验证和卸载方法见[安装教程](docs/INSTALL.zh-CN.md)。系统包安装后，可在任意目录运行 `mujoco-zh-cn --replay --seed 930000` 观看自动插销。下方涉及 `bash scripts/…` 的示例从项目根目录运行，系统包的项目根目录为 `/opt/mujoco-zh-cn`。

窗口打开后，拖动右侧“控制”面板的肩部滑块观察运动。按 **空格** 暂停，按 **→** 前进一步，按 **F1** 打开中文快捷键帮助。通过 Git 克隆或 GitHub 的 Download ZIP 取得项目时，也可以进入解压后的根目录运行 `bash start.sh`。

预编译版面向 **Linux x86_64 桌面**，需要支持 AVX 的处理器、glibc 2.34 或更高版本。原生桌面版已在 Ubuntu 22.04 和 24.04 图形环境验证。窗口需要可用的 OpenGL 驱动，中文字体由资源包提供。无显示器的主机可以执行 `bash scripts/check`，检查模型编译、二进制模型回读、物理步进和中文诊断。使用缺少 AVX 的处理器或其他工具链时请参阅[源码构建指南](docs/BUILD.zh-CN.md)。

## 接下来想做什么

| 用途 | 入口 |
| --- | --- |
| 跟着练习调关节、观察插销、排查启动问题 | [给使用者的入门教程](docs/QUICKSTART.zh-CN.md) |
| 查终端命令、鼠标、快捷键、录像和 Python API | [中文常用指令大全](docs/COMMANDS.zh-CN.md) |
| 让 AI 启动示例、写控制脚本或完成验收 | [给 AI 的分步教学](docs/AI-GUIDE.zh-CN.md) · [仓库操作入口](AGENTS.md) |
| 观看已有 PPO 插销策略 | `bash scripts/replay --seed 930000` |
| 用相同种子观看基线控制器 | `bash scripts/replay --baseline --seed 930000` |
| 在中文 Python 查看器里打开机械臂 | `bash scripts/python -m mujoco.viewer --mjcf=examples/arm/scene.xml` |
| 打开自己的 MJCF 或二进制模型 | `bash start.sh "/你的模型路径/robot.xml"` |
| 将启动器添加到当前用户的 Linux 应用菜单 | `bash scripts/install-desktop` |
| 编译汉化源码或制作发行压缩包 | [构建与验收](docs/BUILD.zh-CN.md) |

首次使用 Python 查看器或内置策略回放时，启动器会离线展开随包的 CPython 3.12，用户缓存约占 216 MiB。默认 PPO 回放在 Ubuntu 22.04 和 24.04 均完成插销，种子 `930000` 的插入深度为 22.031 毫米。用自己的 Stable-Baselines3 权重或重新训练时，运行 `bash scripts/setup-python --training` 联网安装 CPU 训练依赖。

![腕部相机下的自动插销回放，画面显示中文任务阶段、插入深度和误差](docs/images/replay.png)

## 资源包目录

| 路径 | 内容 |
| --- | --- |
| `runtime/` | 原生模拟器、五个命令行工具、四个插件、引擎及字体 |
| `examples/arm/` | 场景、网格、控制器、训练权重和机械臂自检 |
| `python/`、`scripts/` | 随包 Python 环境、离线依赖和启动入口 |
| `source/mujoco/`、`source/changes/` | 可阅读和修改的汉化源码及对上游 3.9.0 的补丁 |
| `source/third_party/`、`source/toolchain/` | 固定版本的构建依赖和 Ubuntu 22.04 工具链 |
| `docs/`、`licenses/` | 教学、截图、构建方法和第三方许可 |

模型文件中的 MJCF 属性、关节 ID 和 Python API 使用原有技术标识。例如界面的“肩部偏航”在脚本里对应 `shoulder_yaw`。复用已有模型时，可以用原标识继续控制它。

## 项目与许可

这是对 MuJoCo 3.9.0 的社区简体中文发行。MuJoCo 源码及本项目新增代码的许可见 [Apache License 2.0](LICENSE) 和[版权声明](NOTICE)。第三方库、字体和工具链的许可及来源见[许可索引](licenses/README.zh-CN.md)。欢迎提交可复现的问题和翻译改进，步骤见[参与维护](CONTRIBUTING.md)。上游项目见 [Google DeepMind MuJoCo](https://github.com/google-deepmind/mujoco)。
