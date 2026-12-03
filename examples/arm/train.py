"""Train a goal-conditioned four-joint policy on CPU, then transfer it to insertion."""
import argparse
import csv
from dataclasses import asdict
from functools import partial
import json
from pathlib import Path
import time

import numpy as np
import torch
from stable_baselines3 import PPO
from stable_baselines3.common.env_checker import check_env
from stable_baselines3.common.logger import configure
from stable_baselines3.common.monitor import Monitor
from stable_baselines3.common.vec_env import DummyVecEnv, SubprocVecEnv

from insertion_env import PinEnv


VALIDATION_SEEDS = tuple(range(44000, 44008))


def make_env(stage, log_file):
    return Monitor(PinEnv(stage=stage), filename=str(log_file),
                   info_keywords=('outcome', 'is_success', 'depth_mm', 'lateral_mm',
                                  'angle_deg', 'peak_force_n', 'wall_contact_substeps'))


def validate(policy, env):
    """Use deterministic actions on fixed development cases, separate from the final test."""
    returns, successes, depths, lateral = [], [], [], []
    for seed in VALIDATION_SEEDS:
        obs, _ = env.reset(seed=seed)
        total = 0.0
        while True:
            action, _ = policy.predict(obs, deterministic=True)
            obs, reward, terminated, truncated, info = env.step(action)
            total += reward
            if terminated or truncated:
                break
        returns.append(total)
        successes.append(info['is_success'])
        depths.append(info['depth_mm'])
        lateral.append(info['lateral_mm'])
    return dict(successes=int(sum(successes)), mean_return=float(np.mean(returns)),
                depth_mm=float(np.mean(depths)), lateral_mm=float(np.mean(lateral)))


def train_stage(args, stage, warm_start=None):
    stage_dir = args.out / stage
    stage_dir.mkdir(parents=True, exist_ok=False)
    seed = args.seed if stage == 'align' else args.seed + 10000
    max_steps = args.align_steps if stage == 'align' else args.insert_steps
    factories = [partial(make_env, stage, stage_dir / f'worker_{i}') for i in range(args.workers)]
    vec = DummyVecEnv(factories) if args.workers == 1 else SubprocVecEnv(factories, start_method='fork')
    validation = PinEnv(stage=stage)
    tic = time.perf_counter()
    try:
        check_env(validation, warn=True, skip_render_check=True)
        if warm_start is None:
            model = PPO('MlpPolicy', vec, learning_rate=0.0005, n_steps=128, batch_size=128,
                        n_epochs=8, gamma=0.98, gae_lambda=0.92, seed=seed, device='cpu',
                        policy_kwargs=dict(net_arch=dict(pi=[64, 64], vf=[64, 64]), log_std_init=-0.8))
        else:
            model = PPO.load(warm_start, env=vec, device='cpu', learning_rate=0.0003,
                             seed=seed, n_steps=128)
            # Large exploration kicks interrupt the 200 ms stillness gate before
            # the agent can collect insertion experience. Keep the learned mean
            # and allow PPO to update the quieter exploration distribution.
            with torch.no_grad():
                model.policy.log_std.clamp_(max=float(np.log(0.05)))
        model.set_random_seed(seed)
        model.set_logger(configure(str(stage_dir), ['csv']))
        rollout = model.n_steps * vec.num_envs
        if any(n % rollout for n in (max_steps, args.eval_every)):
            raise ValueError(f'step budgets and --eval-every must be multiples of rollout size {rollout}')
        best_score, consecutive_full = (-1, -np.inf), 0
        completed = 0
        csv_path = stage_dir / 'validation.csv'
        with csv_path.open('w', newline='') as f:
            writer = csv.DictWriter(f, fieldnames=['steps', 'successes', 'mean_return', 'depth_mm', 'lateral_mm'])
            writer.writeheader()
            while completed < max_steps:
                chunk = min(max_steps - completed, args.eval_every)
                model.learn(chunk, reset_num_timesteps=(completed == 0), log_interval=1)
                completed += chunk
                stats = validate(model, validation)
                writer.writerow(dict(steps=completed, **stats))
                f.flush()
                score = (stats['successes'], stats['mean_return'])
                if score > best_score:
                    best_score = score
                    model.save(stage_dir / 'best')
                    best_step = completed
                print(f"{stage} {completed:>7} steps | validation {score[0]}/{len(VALIDATION_SEEDS)} | "
                      f"depth {stats['depth_mm']:.2f} mm | lateral {stats['lateral_mm']:.3f} mm | "
                      f"{time.perf_counter() - tic:.0f}s", flush=True)
                consecutive_full = consecutive_full + 1 if score[0] == len(VALIDATION_SEEDS) else 0
                if consecutive_full >= 2:
                    break
        model.save(stage_dir / 'last')
        summary = dict(stage=stage, seed=seed, requested_steps=max_steps, actual_steps=completed,
                       best_step=best_step, best_validation_successes=best_score[0],
                       validation_seeds=VALIDATION_SEEDS, warm_start=str(warm_start) if warm_start else None,
                       elapsed_seconds=time.perf_counter() - tic, workers=vec.num_envs,
                       task_parameters=asdict(validation.cfg),
                       args={k: str(v) if isinstance(v, Path) else v for k, v in vars(args).items()})
        (stage_dir / 'run.json').write_text(json.dumps(summary, indent=2) + '\n')
        return stage_dir / 'best.zip'
    finally:
        validation.close()
        vec.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--stage', choices=('both', 'align', 'insert'), default='both')
    parser.add_argument('--align-model', type=Path, help='alignment checkpoint for --stage insert')
    parser.add_argument('--out', type=Path, default=Path('runs/training'))
    parser.add_argument('--workers', type=int, default=6)
    parser.add_argument('--seed', type=int, default=713)
    parser.add_argument('--align-steps', type=int, default=98304)
    parser.add_argument('--insert-steps', type=int, default=147456)
    parser.add_argument('--eval-every', type=int, default=12288)
    args = parser.parse_args()
    if args.stage == 'insert' and args.align_model is None:
        parser.error('--stage insert requires --align-model')
    if min(args.align_steps, args.insert_steps, args.eval_every, args.workers) < 1:
        parser.error('workers, training budgets and validation interval must all be positive')
    torch.set_num_threads(1)
    torch.set_num_interop_threads(1)
    source = args.align_model
    if args.stage in ('both', 'align'):
        source = train_stage(args, 'align')
    if args.stage in ('both', 'insert'):
        train_stage(args, 'insert', warm_start=source)


if __name__ == '__main__':
    main()
