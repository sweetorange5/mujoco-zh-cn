# 参与维护

请在 GitHub Issues 中说明问题出现在哪个版本、哪个系统和哪个入口。翻译问题请贴出原文、当前中文及建议译法。图形问题请附窗口截图和显卡信息。复现模型可以使用随包的 `examples/arm/scene.xml`。

桌面翻译位于 `source/mujoco/simulate/`，字形渲染位于 `source/mujoco/src/render/classic/`，Python 查看器位于 `source/mujoco/python/mujoco/`。API 名、MJCF 属性和机器人控制标识被训练与建模代码直接引用，请在修改显示名称时保留这些标识。

提交拉取请求前，在项目根目录运行 `bash scripts/check`。修改引擎、字体、窗口或 Python 绑定后，按[源码构建指南](docs/BUILD.zh-CN.md)重建并运行对应的图形验收。请列出实际运行的命令、系统和结果。
