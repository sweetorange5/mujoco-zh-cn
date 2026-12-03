# 从源码构建和复验

以下命令从解压的项目根目录运行。直接体验已编译版本用 `bash start.sh`。需要修改 C/C++ 或 Python 原生绑定时再编译。

## 桌面版

参考构建环境为 Ubuntu 22.04 x86_64。源码、固定版本的第三方源码及这套系统使用的 LLVM 20.1.8 构建工具位于 `source/`。系统开发库需要预先安装。

```bash
sudo apt install build-essential cmake pkg-config python3-dev libeigen3-dev \
  libgl-dev libx11-dev libxrandr-dev libxinerama-dev libxcursor-dev libxi-dev \
  libwayland-dev wayland-protocols libxkbcommon-dev libfontconfig1-dev \
  libfreetype6-dev fonts-noto-cjk libstdc++6 libedit2 libffi8 libxml2 libzstd1
(cd source/toolchain/ubuntu-22.04-amd64 && sha256sum -c SHA256SUMS)
bash source/build-linux.sh "$PWD/build"
./build/install/bin/simulate examples/arm/scene.xml
```

构建会将编译器解压到构建目录，CMake 从包内读取依赖。可用 `JOBS=2 bash source/build-linux.sh "$PWD/build"` 限制并行度。对缺少 AVX 的 x86_64 CPU，使用 `MUJOCO_WITHOUT_AVX=1 bash source/build-linux.sh "$PWD/build-noavx"` 构建桌面版，然后运行 `./build-noavx/install/bin/simulate examples/arm/scene.xml`。使用其他 Linux 发行版时，可将 `LLVM_ROOT` 指向包含 Clang、libc++、libc++abi 和 libunwind 静态开发库的兼容工具链。

## Python 原生查看器

在安装了 `mujoco==3.9.0` 的独立开发虚拟环境内运行。下例在构建目录生成与当前解释器 ABI 相匹配的扩展。需要安装进该环境时加 `--install`，脚本会先备份受影响的组件。

```bash
python source/build-python.py "$PWD/build"
python source/build-python.py "$PWD/build" --install
python -m mujoco.viewer --mjcf=examples/arm/scene.xml
```

## 验收

先执行 `bash scripts/check` 检查随包程序和示例。桌面深度验收使用临时 X11 显示器，需要 Xvfb、xdotool 和 Pillow。Python 图形验收使用刚安装汉化绑定的 Python。

```bash
sudo apt install xvfb xdotool xauth python3-pil
/usr/bin/python3 source/verify-linux.py build/install --screenshots build/screenshots
PYGLFW_LIBRARY_VARIANT=x11 xvfb-run -a python source/verify-python.py
```

桌面测试覆盖编译、依赖、测速、录制、截图、中文诊断、空窗口、模型加载、面板和导出。Python 测试检查中文字符实际像素、字宽、异常处理、OpenGL 状态、被动查看器同步及仿真步进。

## 生成可分享压缩包

在 Git 检出目录运行 `bash scripts/make-release`。脚本将当前已提交版本导出到 `dist/`，生成 Linux 资源包和 `SHA256SUMS`。在 `dist/` 内运行 `sha256sum -c SHA256SUMS` 可复核下载文件。

## 重建 Linux 安装包

在 Git 检出目录中使用 `packaging/stage`，它从受 Git 跟踪的运行文件、源码和文档创建一个新的标准 Linux 安装目录树。四种包使用同一份应用文件。下面的构建器按需分别运行，输出目录可复用。

```bash
work=$(mktemp -d)
bash packaging/stage "$work/root"
bash packaging/build-deb "$work/root" "$work/out"
bash packaging/build-rpm "$work/root" "$work/out"
bash packaging/build-arch "$work/root" "$work/out"
bash packaging/build-appimage "$work/root" "$work/out"
```

DEB 需要 `dpkg-deb`，RPM 需要 `rpmbuild`。Arch 包在装有 makepkg 和 fakeroot 的 Arch 环境中由普通用户构建。AppImage 需要 `mksquashfs`，构建脚本校验随包的固定版本运行时。AppImage 上游的版权、依赖声明和重建来源见 [AppImage 运行时](https://github.com/sweetorange5/mujoco-zh-cn/blob/v3.9.0-zh.2/packaging/appimage/README.md)。
