# 便携 Python、中文查看器与机械臂策略

在资源包根目录运行。桌面模拟器可以直接使用 `bash start.sh`。以下命令适用于 Python 接口与自动插销。

```bash
bash scripts/python -m mujoco.viewer --mjcf=examples/arm/scene.xml
bash scripts/replay --seed 930000
bash scripts/replay --baseline --seed 930000
bash scripts/replay --headless --seed 930000
```

首次运行会离线校验并解包自带的 CPython 3.12.16、MuJoCo 3.9.0 及其依赖，展开后约 215 MiB。可提前运行 `bash scripts/setup-python`。缓存位于 `${XDG_CACHE_HOME:-$HOME/.cache}/mujoco-zh-cn/`，按安装脚本和软件内容区分版本。同一用户可以移动资源包并复用已安装的缓存。启动器隔离外部环境的 `PYTHONHOME` 和 `PYTHONPATH`，可在 ROS、Conda 或普通终端中调用。编译后的运行时面向 x86_64 Linux，使用与桌面版相同的系统图形库及字体配置。

`--headless` 可以在服务器或自动化任务中运行完整的回合，插入成功时退出码为 0。默认种子 930000 的 PPO 回放实测插入深度为 22.031 毫米，稳定时间为 0.240 秒。回放的可选参数通过 `bash scripts/replay --help` 查看。

## 权重与训练

内置 `actor.npz` 由随包的 Stable-Baselines3 插入策略导出，包含两层 Tanh 策略网络及动作输出层的 float32 参数。查看器和默认回放只使用随包依赖。2,048 组固定随机观测上的最大动作绝对误差小于 0.000001；对种子 930000 至 930004 的 5 个完整回合，NumPy 和原 SB3 的策略均成功插入。

需要训练、用 SB3 权重评估，或要回放自定义 `.zip` 时，运行下面的命令。首次准备训练环境需要 `curl`、网络和额外约 1 GiB 可用空间，训练库安装后约 764 MiB。PyTorch 使用 CPU 版本。

```bash
bash scripts/setup-python --training
bash scripts/replay --model examples/arm/runs/training/insert/best.zip --seed 930000
bash scripts/python examples/arm/verify_task.py --insert-model examples/arm/runs/training/insert/best.zip
```

对自己的同结构策略，可执行 `bash scripts/python python/export-actor.py CHECKPOINT.zip actor.npz`。再使用 `bash scripts/replay --model actor.npz` 在默认运行环境播放。训练代码和原始权重位于 [examples/arm/](../examples/arm/)，第三方发行来源和许可位于 [licenses/python/](../licenses/python/README.md)。
