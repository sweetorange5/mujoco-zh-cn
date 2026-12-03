# MuJoCo 简体中文版安装教程

这份教程覆盖 Linux x86_64 安装包 3.9.0-2。安装好以后，应用菜单会出现 **MuJoCo 简体中文模拟器**。桌面程序、中文字体、机械臂示例和内置 PPO 回放都随包提供。

## 1. 选对下载文件

| 你的系统或用途 | 下载一个文件即可 | 安装方式 |
| --- | --- | --- |
| Ubuntu 22.04、24.04，Debian 12、13，或兼容的 Debian 系桌面 | [下载 DEB](https://github.com/sweetorange5/mujoco-zh-cn/releases/download/v3.9.0-zh.2/mujoco-zh-cn_3.9.0-2_amd64.deb) | 双击用软件安装器打开，或用 APT |
| Fedora 桌面 | [下载 RPM](https://github.com/sweetorange5/mujoco-zh-cn/releases/download/v3.9.0-zh.2/mujoco-zh-cn-3.9.0-2.x86_64.rpm) | 用软件中心打开，或用 DNF |
| Arch Linux、使用 pacman 的 Manjaro 桌面 | [下载 Arch 包](https://github.com/sweetorange5/mujoco-zh-cn/releases/download/v3.9.0-zh.2/mujoco-zh-cn-3.9.0-2-x86_64.pkg.tar.zst) | 用 pacman 安装本地文件 |
| 其他兼容 Linux 桌面，或没有管理员权限 | [下载 AppImage](https://github.com/sweetorange5/mujoco-zh-cn/releases/download/v3.9.0-zh.2/MuJoCo-zh-CN-3.9.0-2-x86_64.AppImage) | 设为可执行后双击，直接运行 |
| 想保留可移动的源码目录、学习或二次开发 | [下载完整便携包](https://github.com/sweetorange5/mujoco-zh-cn/releases/download/v3.9.0-zh.2/mujoco-zh-cn-3.9.0-2-linux-x86_64.tar.gz) | 解压后运行启动脚本 |

不清楚系统型号时，在终端执行下面三行。第一行显示发行版，第二行应显示 `x86_64`，第三行的 glibc 版本需要达到 2.34。预编译程序还需要 CPU 支持 AVX，桌面窗口需要 OpenGL 及可用的图形会话。Intel 和 AMD 的兼容 64 位处理器均可使用名为 `amd64` 的包。

```bash
cat /etc/os-release
uname -m
getconf GNU_LIBC_VERSION
```

本次发行面向 Linux。Apple Silicon、ARM Linux、原生 Windows 或 macOS 需要针对其平台单独构建。在完成过系统依赖安装的 Linux 桌面上，中文界面和内置回放可以离线使用。新系统首次用包管理器安装时，可能需要联网补齐系统图形库。

## 2. Ubuntu 或 Debian 双击安装

1. 从表格下载 **DEB**，等浏览器显示下载完成。在文件管理器打开“下载”目录。
2. 双击 `mujoco-zh-cn_3.9.0-2_amd64.deb`。如果看到的是压缩包内容，关闭窗口，右键文件，选择“打开方式”，再选择系统提供的“应用中心”“软件安装”或 GDebi。
3. 在安装器中核对包名 **mujoco-zh-cn**、版本 **3.9.0-2**。点击“安装”，按系统提示输入当前管理员账号的密码。安装完成后关闭安装器。
4. 在应用菜单搜索 **MuJoCo**，点击 **MuJoCo 简体中文模拟器**。第一次打开会直接加载六轴机械臂。按 **F1** 显示中文快捷键，按 **空格** 暂停或继续。
5. 想看自动插销，可以在应用图标右键菜单中选“观看机械臂自动插销”。桌面环境没有显示该操作时，可运行下一节的回放命令。

**终端安装同一个 DEB。** 在存放下载文件的文件夹内右键，选择“在终端中打开”，运行：

```bash
sudo apt install ./mujoco-zh-cn_3.9.0-2_amd64.deb
dpkg-query -W mujoco-zh-cn
mujoco-zh-cn
```

第一行的 `./` 表示安装当前目录中的文件。第二行应显示软件包名称和 `3.9.0-2`。软件中心打不开本地文件、或缺少默认图形安装器时，直接使用这个方法。

## 3. Fedora、Arch 或免安装方式

**Fedora。** 在图形桌面中可以尝试用“软件”打开下载的 RPM，核对包名后点击安装。用终端安装、查询版本、启动的命令如下，均从下载目录执行。

```bash
sudo dnf install ./mujoco-zh-cn-3.9.0-2.x86_64.rpm
rpm -q mujoco-zh-cn
mujoco-zh-cn
```

**Arch Linux 或 Manjaro。** 保留下载的 `.pkg.tar.zst` 原文件。从下载目录执行以下命令。安装器会列出本次事务及需要的依赖供确认。

```bash
sudo pacman -U ./mujoco-zh-cn-3.9.0-2-x86_64.pkg.tar.zst
pacman -Q mujoco-zh-cn
mujoco-zh-cn
```

**AppImage。** 把文件放到自己打算长期保存的目录，打开文件属性，在权限页勾选“允许作为程序执行”，然后双击。也可以在这个目录运行：

```bash
chmod u+x MuJoCo-zh-CN-3.9.0-2-x86_64.AppImage
./MuJoCo-zh-CN-3.9.0-2-x86_64.AppImage
```

遇到 FUSE 挂载受限时，使用下列备用方式。它会临时解包，需要可写且允许执行文件的临时目录。无显示器时在命令末尾加 `--check`，或加 `--replay --headless`。

```bash
./MuJoCo-zh-CN-3.9.0-2-x86_64.AppImage --appimage-extract-and-run
```

**完整便携包。** 在下载目录执行下面三行。目录可以移动，启动器按自身位置找到模型。在桌面环境执行 `bash scripts/install-desktop` 可以为当前用户添加菜单图标。

```bash
tar -xzf mujoco-zh-cn-3.9.0-2-linux-x86_64.tar.gz
cd mujoco-zh-cn-3.9.0-2
bash start.sh
```

## 4. 验证安装和第一次回放

安装了 DEB、RPM 或 Arch 包以后，在任意终端执行下表的命令。AppImage 用户可用 `./MuJoCo-zh-CN-3.9.0-2-x86_64.AppImage` 替换命令中的 `mujoco-zh-cn`。解压便携包时，使用 `bash scripts/launch`。

| 想做什么 | 命令 | 怎样算成功 |
| --- | --- | --- |
| 快速检查安装，无需图形桌面 | `mujoco-zh-cn --check` | 输出“通过”，模型编译、回读和 100 步仿真均完成 |
| 打开桌面模拟器 | `mujoco-zh-cn` | 能看到中文“文件”“仿真”面板和机械臂 |
| 观看已训练策略 | `mujoco-zh-cn --replay --seed 930000` | 回放窗口显示阶段、深度和误差，任务结束后正常退出 |
| 在服务器上验证完整策略 | `mujoco-zh-cn --replay --headless --seed 930000` | 打印“回放结束（成功）”，参考插入深度为 22.031 毫米 |
| 打开自己的模型 | `mujoco-zh-cn "/你的模型目录/robot.xml"` | 加载指定模型；网格和纹理应保持与 XML 的相对路径 |
| 查看可用命令 | `mujoco-zh-cn --help` | 列出自检、回放、Python 和工具入口 |

首次运行 Python 或 PPO 会从包内文件展开独立环境，缓存通常位于 `~/.cache/mujoco-zh-cn`，约占 216 MiB。普通用户直接启动即可。只有重新训练或加载自己的 SB3 策略时才需要运行 `mujoco-zh-cn --setup-python --training` 联网安装可选训练依赖。

系统包的程序、模型和文档位于 `/opt/mujoco-zh-cn`。要修改机械臂，先把完整的示例目录复制到个人目录，和模型一起保留网格：

```bash
cp -a /opt/mujoco-zh-cn/examples/arm "$HOME/mujoco-arm-demo"
mujoco-zh-cn "$HOME/mujoco-arm-demo/scene.xml"
```

第一次复制时请使用尚不存在的目标目录。从应用菜单启动模拟器时，截图和导出写入个人主目录。从终端启动时，默认写入该终端的当前目录。

## 5. 验证下载、升级和卸载

需要核对下载是否完整，可以把 [本版 SHA256SUMS](https://github.com/sweetorange5/mujoco-zh-cn/releases/download/v3.9.0-zh.2/SHA256SUMS) 与下载文件放进同一个目录，再执行：

```bash
sha256sum --ignore-missing -c SHA256SUMS
```

核对你选择的文件名后面显示 `OK` 或“成功”。校验失败时重新下载该文件。本项目通过 GitHub Releases 分发本地安装包；组织策略要求由受信软件源签名时，请按组织的软件登记流程处理，或使用允许的免安装版本。

| 安装方式 | 升级到以后发布的新版本 | 卸载 |
| --- | --- | --- |
| DEB | 下载新版 DEB，重新执行 `sudo apt install ./新版文件.deb` | `sudo apt remove mujoco-zh-cn` |
| RPM | 下载新版 RPM，执行 `sudo dnf upgrade ./新版文件.rpm` | `sudo dnf remove mujoco-zh-cn` |
| Arch | 下载新版 Arch 包，执行 `sudo pacman -U ./新版文件.pkg.tar.zst` | `sudo pacman -R mujoco-zh-cn` |
| AppImage | 下载新版文件，赋予执行权限后打开 | 关闭程序后将 AppImage 文件移到回收站 |
| 完整便携包 | 解压到新目录，若曾创建菜单图标，重新登记 | 将解压目录移到回收站，并清理用该目录登记的个人菜单项 |

包管理器负责系统文件；保存在个人目录的模型、截图及 Python 缓存由当前用户管理。如果已卸载所有版本且需要释放缓存空间，可在文件管理器地址栏输入 `~/.cache/mujoco-zh-cn`，将该缓存目录移到回收站。设置过 `XDG_CACHE_HOME` 时，使用其下的 `mujoco-zh-cn` 子目录。

## 6. 常见问题

| 看到的情况 | 检查和处理 |
| --- | --- |
| 双击后打开了归档管理器，或应用中心没有“安装” | 用上面的发行版终端命令，安装完成后从应用菜单启动 |
| 终端提示找不到下载文件 | 从文件管理器打开它所在的目录，再“在终端中打开”，用 `ls` 核对完整文件名 |
| 安装成功但仍打开旧的绿色版 | 先运行 `/usr/bin/mujoco-zh-cn`。如果曾给旧便携包登记过菜单项，请把 `~/.local/share/applications/mujoco-zh-cn.desktop` 中指向旧目录的条目移到备份目录，再重新搜索应用菜单 |
| 提示缺少显示器、OpenGL 或显卡驱动 | 在本地图形桌面的终端运行。先用 `--check` 验证物理引擎；服务器可用 `--replay --headless`。图形窗口另需发行版的可用 OpenGL 驱动 |
| 提示架构不兼容、缺少 AVX 或 glibc 版本过低 | 核对第一节中的系统条件。需为旧 x86_64 处理器关闭 AVX 构建时，参阅[源码构建指南](BUILD.zh-CN.md) |
| 第一次回放解包失败或提示空间不足 | 确认个人缓存目录可写，并留出展开空间。原生模拟器可单独用 `mujoco-zh-cn` 启动 |

下一步可阅读[第一次手动操作和自动插入](QUICKSTART.zh-CN.md)、[完整中文指令表](COMMANDS.zh-CN.md)或[给 AI 的教学](AI-GUIDE.zh-CN.md)。
