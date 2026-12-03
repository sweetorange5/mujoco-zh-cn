# AppImage 运行时来源

本包使用 AppImage 官方 type-2 x86_64 运行时。构建脚本按 SHA-256 校验随仓库保留的 runtime-x86_64，再附加本项目的 SquashFS 文件系统。对应的上游版本为 fedfad51acc2860b2916a1eef32ba4a500ff31ef，二进制发布资产 ID 为 657374641，SHA-256 为 617aa77314d57c8b8e4fae9c3f0b35af7b30d5529cb69e98f64f92510ed98a46。

构建代码及第三方库的构建步骤可从[固定的上游源码](https://github.com/AppImage/type2-runtime/tree/fedfad51acc2860b2916a1eef32ba4a500ff31ef)获取。运行时及所含库的许可说明见[上游版权文件](LICENSE.runtime)。
