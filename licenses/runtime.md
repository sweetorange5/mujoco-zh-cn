# 便携桌面版组件

| 文件 | 来源与许可 |
| --- | --- |
| `runtime/linux-x86_64/bin/`、`runtime/linux-x86_64/lib/` | 由本项目的 MuJoCo 3.9.0 简体中文修改版构建。MuJoCo 采用 [Apache License 2.0](MuJoCo-Apache-2.0.txt)。链接到程序中的第三方组件和 LLVM 运行时声明见 [MuJoCo 第三方许可](MuJoCo-THIRD_PARTY_NOTICES.txt)。 |
| `runtime/fonts/NotoSansCJK-Regular.ttc` | Noto Sans CJK Regular 原始字体集合，来自 Ubuntu 22.04 的 `fonts-noto-cjk` 软件包（版本 `1:20220127+repack1-1`），采用 SIL Open Font License 1.1。字体版权声明和许可全文见 [Noto CJK 许可](Noto-CJK.txt)。 |

桌面模拟器通过系统图形驱动创建 OpenGL 上下文。随包的字体由启动脚本在该进程内选用，解压即可显示简体中文。
