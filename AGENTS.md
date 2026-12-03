# 在本仓库中协助用户

这是面向 Linux 用户的 MuJoCo 3.9.0 简体中文资源包。以资源包根目录作为工作目录。入口、示例和可执行的验收步骤见[给 AI 的操作指南](docs/AI-GUIDE.zh-CN.md)。

- 用 `bash start.sh` 打开桌面机械臂。无图形会话时，用 `bash scripts/mujoco --check`、`compile` 和 `testspeed` 检查运行时、场景与仿真。
- Python 示例通过 `bash scripts/python` 运行。内置策略通过 `bash scripts/replay --seed 930000` 回放。训练环境通过 `bash scripts/setup-python --training` 准备。
- 示例模型、网格、控制器和测试都在 `examples/arm/`。界面的中文显示名和程序查询用的 MJCF 名称有不同用途。修改模型标识时一并检查控制器和自检脚本的引用。
- 模型变更先编译，再执行与修改内容匹配的物理或图形测试。面向人的教学和示例命令分别维护在[上手教程](docs/QUICKSTART.zh-CN.md)和[常用指令速查](docs/COMMANDS.zh-CN.md)。
