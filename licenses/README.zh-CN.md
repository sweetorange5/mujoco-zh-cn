# 许可、来源与修改记录

资源包本身的授权与上游归属见 [LICENSE](../LICENSE) 和 [NOTICE](../NOTICE)。MuJoCo 来自 Google DeepMind 的 3.9.0 版本，随包的原生模拟器、引擎、示例程序和四个插件基于该版本构建。上游整合组件的版权声明、许可全文及 LLVM 例外条款见 [MuJoCo 第三方声明](MuJoCo-THIRD_PARTY_NOTICES.txt)。简体中文版本的源码修改见[汉化补丁](../source/changes/MuJoCo-3.9.0-zh_CN.patch)。[MuJoCo 上游版本](https://github.com/google-deepmind/mujoco/tree/3.9.0)

| 组件 | 包内授权与来源 |
| --- | --- |
| Abseil、pybind11 | [Abseil 许可证](../source/third_party/abseil/LICENSE)、[pybind11 许可证](../source/third_party/pybind11/LICENSE) |
| libccd | [BSD 许可证](../source/third_party/ccd/BSD-LICENSE)。其附带测试框架 CU 另有 [LGPL](../source/third_party/ccd/src/testsuites/cu/COPYING.LESSER) 和 [GPL 正文](../source/third_party/ccd/src/testsuites/cu/COPYING) |
| GLFW、LodePNG | [GLFW 许可证](../source/third_party/glfw/LICENSE.md)、[LodePNG 许可证](../source/third_party/lodepng/LICENSE)。资源包修改了 LodePNG 的错误信息 |
| MarchingCubeCpp | 上游在 [README 的 Licence 段落](../source/third_party/marchingcubecpp/README.md#licence)说明授权选择 |
| miniz、TinyObjLoader、TinyXML-2 | [miniz 许可证](../source/third_party/miniz/LICENSE)、[TinyObjLoader 许可证](../source/third_party/tinyobjloader/LICENSE)、[TinyXML-2 许可证](../source/third_party/tinyxml2/LICENSE.txt) |
| Qhull | [原始版权和分发条款](../source/third_party/qhull/COPYING.txt)。源码来自 [Qhull 项目](https://www.qhull.org/) |
| LLVM/Clang 工具链、静态 C++ 运行库 | [工具链 Debian 版权声明](LLVM-toolchain-Debian-copyright.txt)、[Apache 2.0 正文](MuJoCo-Apache-2.0.txt)、[LLVM 上游](https://github.com/llvm/llvm-project/tree/llvmorg-20.1.8) |
| Noto CJK 字体 | [Noto CJK 版权和字体许可证](Noto-CJK.txt) |
| 便携 Python 环境 | [CPython 及其打包组件的许可目录](python/)，各 wheel 自带其上游版权与许可元数据 |

第三方源码固定版本见[依赖版本记录](../source/third_party/版本.txt)。MuJoCo 采用了 MatiasManevi 于 2025 年 10 月 8 日提交的 Qhull CMake 改动，使 Emscripten 构建有条件地创建共享库。此处沿用上游 MuJoCo 收录的补丁。[Qhull 原始补丁](https://github.com/qhull/qhull/pull/173.patch) · [随包补丁](../source/mujoco/cmake/qhull-support-emscripten.patch)

离线构建所用的七个 Ubuntu 22.04 amd64 工具链包来自 LLVM 20 的 Jammy 仓库，源包名为 `llvm-toolchain-20`。组件包括 `clang-20`、`libclang-common-20-dev`、`libclang-cpp20`、`libllvm20`、`libc++-20-dev`、`libc++abi-20-dev`、`libunwind-20-dev`。各包中的 `usr/share/doc/<包名>/copyright` 内容相同，已提取为上表可直接阅读的副本。软件包、签名索引和校验值保存在 [source/toolchain](../source/toolchain/)。[LLVM 官方软件源](https://apt.llvm.org/jammy/)

单臂插销示例的模型、十个 CAD 外形网格、控制器及配套训练权重随项目一起分享，授权见[项目声明](../NOTICE)。示例预览图来自该仿真场景。
