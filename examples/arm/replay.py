"""从固定的腕部相机回放一次闭环插销任务。"""
import argparse
from pathlib import Path
from time import monotonic, sleep

import glfw
import mujoco
from portable_policy import PortableActor

from controllers import baseline_action
from insertion_env import PinEnv


PHASE_NAMES = {'align': '对准', 'insert': '插入'}
OUTCOME_NAMES = {
    'running': '进行中', 'success': '成功', 'overforce': '受力过大',
    'jam': '卡滞', 'timeout': '超时',
}


def policy_step(env, policy, observation):
    action = baseline_action(env) if policy is None else policy.predict(observation, deterministic=True)[0]
    obs, _, _, _, info = env.step(action)
    return obs, info


def show_result(info):
    outcome = OUTCOME_NAMES.get(info['outcome'], info['outcome'])
    print(f"回放结束（{outcome}），插入深度 {info['depth_mm']:.3f} 毫米，稳定时长 {info['hold_s']:.3f} 秒。")


def watch(env, policy, seed, window):
    obs, info = env.reset(seed=seed)
    camera = mujoco.MjvCamera()
    camera.type = mujoco.mjtCamera.mjCAMERA_FIXED
    camera.fixedcamid = env.model.camera('wrist_detail').id
    options = mujoco.MjvOption()
    scene = mujoco.MjvScene(env.model, maxgeom=1000)
    context = mujoco.MjrContext(env.model, mujoco.mjtFontScale.mjFONTSCALE_150)
    try:
        while not glfw.window_should_close(window):
            started = monotonic()
            mujoco.mjv_updateScene(env.model, env.data, options, None, camera, mujoco.mjtCatBit.mjCAT_ALL, scene)
            viewport = mujoco.MjrRect(0, 0, *glfw.get_framebuffer_size(window))
            mujoco.mjr_render(viewport, scene, context)
            labels = '阶段\n插入深度\n横向误差\n角度误差\n稳定时长'
            phase = PHASE_NAMES.get(info['phase'], info['phase'])
            outcome = OUTCOME_NAMES.get(info['outcome'], info['outcome'])
            values = (f"{phase}  {outcome}\n{info['depth_mm']:.2f} 毫米\n"
                      f"{info['lateral_mm']:.2f} 毫米\n{info['angle_deg']:.2f} 度\n{info['hold_s']:.2f} 秒")
            mujoco.mjr_overlay(mujoco.mjtFont.mjFONT_SHADOW, mujoco.mjtGridPos.mjGRID_TOPLEFT,
                              viewport, labels, values, context)
            glfw.swap_buffers(window)
            glfw.poll_events()
            if info['outcome'] != 'running':
                show_result(info)
                glfw.wait_events_timeout(1.0)
                break
            obs, info = policy_step(env, policy, obs)
            sleep(max(0.0, env.dt - (monotonic() - started)))
    finally:
        context.free()


class ReplayHelp(argparse.HelpFormatter):
    def add_usage(self, usage, actions, groups, prefix=None):
        super().add_usage(usage, actions, groups, prefix or '用法：')


def main():
    parser = argparse.ArgumentParser(formatter_class=ReplayHelp, description=__doc__, add_help=False,
                                     usage='replay.py [-h] [--headless] [--seed 种子] [--baseline] [--model 模型]')
    parser._optionals.title = '选项'
    parser.add_argument('-h', '--help', action='help', help='显示帮助并退出')
    parser.add_argument('--seed', type=int, default=930000, metavar='种子', help='随机种子（默认 930000）')
    parser.add_argument('--headless', action='store_true', help='无窗口运行完整回合，成功时返回 0')
    parser.add_argument('--baseline', action='store_true', help='使用基线控制器')
    parser.add_argument('--model', type=Path, metavar='模型', default=Path(__file__).resolve().parent / 'runs/training/insert/actor.npz',
                        help='插入阶段的便携 .npz 或 Stable-Baselines3 .zip 权重文件')
    args = parser.parse_args()
    policy = None
    if not args.baseline:
        if args.model.suffix.lower() == '.npz':
            policy = PortableActor(args.model)
        else:
            try:
                from stable_baselines3 import PPO
            except ModuleNotFoundError as error:
                raise SystemExit('读取 SB3 权重前请运行 bash scripts/setup-python --training。') from error
            policy = PPO.load(args.model, device='cpu')
    if args.headless:
        with PinEnv(stage='insert') as env:
            obs, info = env.reset(seed=args.seed)
            while info['outcome'] == 'running':
                obs, info = policy_step(env, policy, obs)
            show_result(info)
            return 0 if info['outcome'] == 'success' else 1
    if not glfw.init():
        raise SystemExit('请在图形桌面中运行，或加 --headless 无窗口运行。')
    env = PinEnv(stage='insert')
    try:
        window = glfw.create_window(960, 640, '单臂机械臂插销回放', None, None)
        if not window:
            raise SystemExit('GLFW 无法打开回放窗口。')
        glfw.make_context_current(window)
        watch(env, policy, args.seed, window)
    finally:
        env.close()
        glfw.terminate()


if __name__ == '__main__':
    raise SystemExit(main())
