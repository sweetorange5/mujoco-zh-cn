# Python 运行时与第三方许可

## Python 解释器

资源包保留了 Astral 发布的 CPython 3.12.16 Linux x86_64 安装归档。文件为 2026-12-01 发行版中的 `cpython-3.12.16+20261201-x86_64-unknown-linux-gnu-install_only_stripped.tar.gz`，SHA-256 为 `9c494efad4224aa6f6ed2e0083ff26abd2a743c6698451fd99758974b453a617`。可在 [发布页](https://github.com/astral-sh/python-build-standalone/releases/tag/20261201) 和 [发布者提供的 SHA256SUMS](https://github.com/astral-sh/python-build-standalone/releases/download/20261201/SHA256SUMS) 核对。

[CPython 许可](CPython-LICENSE.txt) 和 [解释器及依赖的许可](standalone/) 来自同一发行版。后者从同架构、同构建的完整归档 `cpython-3.12.16+20261201-x86_64-unknown-linux-gnu-pgo+lto-full.tar.zst` 提取，官方 SHA-256 为 `43ff94f45a5a4389e2ca457f39dfca384005cc212e502f854bee7e349c8eccd2`。pip 自身及其随附依赖的许可也保留在解释器归档的 `python/lib/python3.12/site-packages/pip-*.dist-info/licenses/`。

## Python 依赖

随包 14 个 wheel 均为 PyPI 上对应版本的原始发行文件。其下载地址与 SHA-256 见 [wheel 来源清单](../../python/wheel-sources.json)，每个文件下载后已与 PyPI 版本元数据中的散列值比对。许可可在 [wheels/](wheels/) 及 wheel 自身的发行元数据中查阅。PyOpenGL 的项目许可从 [PyPI 发布的同版本源码包](https://pypi.org/project/PyOpenGL/3.1.10/#files) 补入。NumPy 的发行许可同时列出所附数值计算库及相应源码信息。

MuJoCo 原始 wheel 保留原样。安装脚本将本项目构建的四类中文组件部署到单独的运行缓存中，包括查看器脚本、查看器原生扩展、物理引擎及插件。MuJoCo 使用 [Apache License 2.0](../../LICENSE)。查看器代码和对应的本地化变更位于 [source/mujoco/python/mujoco/](../../source/mujoco/python/mujoco/)。

可选的 CPU 训练组件在用户选择 `--training` 时按 [固定版本、地址和 SHA-256](../../python/training-wheels.txt) 在线下载。安装后可在缓存中各包对应的 `.dist-info/` 目录查阅发行元数据和许可。
