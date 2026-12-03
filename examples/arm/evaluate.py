"""Run baseline and frozen PPO on paired, held-out starts. No rendering required."""

import argparse
import csv
import hashlib
import json
from collections import Counter
from pathlib import Path

import numpy as np

from controllers import baseline_action
from insertion_env import PinEnv


def initial_signature(env, obs):
    """Check both the physical start and the policy-visible state for each pair."""
    digest = hashlib.sha256()
    for a in (env.data.qpos, env.data.qvel, env.data.ctrl, obs):
        digest.update(np.asarray(a, dtype="<f8").tobytes())
    return digest.hexdigest()


def rollout(env, seed, stage, learner=None):
    obs, start = env.reset(seed=seed)
    signature = initial_signature(env, obs)
    tip_delta = env.data.site("peg_tip").xpos - env.entry
    peg_axis = env.data.site("peg_tip").xmat.reshape(3, 3)[:, 2]
    yaw = np.arctan2(np.cross(env.axis, peg_axis)[2], env.axis @ peg_axis)
    row = {
        "stage": stage,
        "controller": "baseline" if learner is None else "ppo",
        "seed": seed,
        "initial_state_sha256": signature,
        "start_depth_mm": start["depth_mm"],
        "start_y_mm": float(tip_delta[1] * 1000),
        "start_z_mm": float(tip_delta[2] * 1000),
        "start_yaw_deg": float(np.degrees(yaw)),
    }
    target_mm = 1000 * (env.reference_depth if stage == "align" else env.depth_goal)
    steps = 0
    while True:
        if learner is None:
            action = baseline_action(env)
        else:
            action, _ = learner.predict(obs, deterministic=True)
        obs, _, terminated, truncated, info = env.step(action)
        steps += 1
        if terminated or truncated:
            break
    row.update(
        outcome=info["outcome"],
        success=bool(info["is_success"]),
        last_phase=info["phase"],
        goal_depth_mm=target_mm,
        final_depth_mm=info["depth_mm"],
        final_abs_depth_error_mm=abs(info["depth_mm"] - target_mm),
        final_lateral_mm=info["lateral_mm"],
        final_angle_deg=info["angle_deg"],
        final_tip_speed_mm_s=info["tip_speed_mm_s"],
        final_angular_speed_deg_s=info["angular_speed_deg_s"],
        final_hold_s=info["hold_s"],
        peak_inward_speed_mm_s=info["peak_inward_speed_mm_s"],
        insert_peak_inward_speed_mm_s=info["insert_peak_inward_speed_mm_s"],
        peak_force_n=info["peak_force_n"],
        contact_substeps=info["contact_substeps"],
        wall_contact_substeps=info["wall_contact_substeps"],
        sim_time_s=info["sim_time_s"],
        control_steps=steps,
    )
    return row


def stats(records, field):
    vals = np.asarray([r[field] for r in records], dtype=float)
    return {"mean": float(vals.mean()), "p95": float(np.percentile(vals, 95)), "max": float(vals.max())}


def summarize(records):
    # Include failures in final-state statistics to avoid survivor bias.
    counts = Counter(r["outcome"] for r in records)
    wall = sum(r["wall_contact_substeps"] > 0 for r in records)
    contact = sum(r["contact_substeps"] > 0 for r in records)
    return {
        "episodes": len(records),
        "success_rate": counts["success"] / len(records),
        "outcome_counts": {k: counts[k] for k in ("success", "jam", "overforce", "timeout")},
        "last_phase_counts": dict(Counter(r["last_phase"] for r in records)),
        "episodes_with_contact": int(contact),
        "episodes_with_pin_wall_contact": int(wall),
        "final_depth_mm": stats(records, "final_depth_mm"),
        "final_abs_depth_error_mm": stats(records, "final_abs_depth_error_mm"),
        "final_lateral_mm": stats(records, "final_lateral_mm"),
        "final_angle_deg": stats(records, "final_angle_deg"),
        "peak_inward_speed_mm_s": stats(records, "peak_inward_speed_mm_s"),
        "insert_peak_inward_speed_mm_s": stats(records, "insert_peak_inward_speed_mm_s"),
        "peak_force_n": stats(records, "peak_force_n"),
        "sim_time_s": stats(records, "sim_time_s"),
    }


def evaluate(args):
    args.out.mkdir(parents=True, exist_ok=True)
    models = {"align": args.align_model, "insert": args.insert_model}
    stages = ("align", "insert") if args.stage == "both" else (args.stage,)
    if any(models[s] for s in stages):
        import torch
        from stable_baselines3 import PPO

        torch.set_num_threads(1)
    results = []
    summary = {
        "seed_start": args.seed_start,
        "seed_end_inclusive": args.seed_start + args.episodes - 1,
        "checkpoints": {},
        "results": {},
    }
    for stage in stages:
        checkpoint = models[stage]
        learner = None
        if checkpoint is not None:
            learner = PPO.load(checkpoint, device="cpu")
            summary["checkpoints"][stage] = {
                "file": str(checkpoint),
                "sha256": hashlib.sha256(checkpoint.read_bytes()).hexdigest(),
            }
        env = PinEnv(stage=stage)
        try:
            for seed in range(args.seed_start, args.seed_start + args.episodes):
                reference = rollout(env, seed, stage)
                results.append(reference)
                if learner is not None:
                    learned = rollout(env, seed, stage, learner)
                    if learned["initial_state_sha256"] != reference["initial_state_sha256"]:
                        raise RuntimeError(f"Initial-state mismatch on {stage=} {seed=}")
                    results.append(learned)
        finally:
            env.close()
        summary["results"][stage] = {}
        for controller in (("baseline", "ppo") if learner is not None else ("baseline",)):
            records = [r for r in results if r["stage"] == stage and r["controller"] == controller]
            metrics = summarize(records)
            summary["results"][stage][controller] = metrics
            successes = metrics["outcome_counts"]["success"]
            print(f"{stage} {controller}: success {successes}/{len(records)}, "
                  f"mean lateral {metrics['final_lateral_mm']['mean']:.3f} mm, "
                  f"pin-wall contact {metrics['episodes_with_pin_wall_contact']}/{len(records)}, "
                  f"peak force {metrics['peak_force_n']['max']:.3f} N", flush=True)
    with (args.out / "episodes.csv").open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=results[0].keys())
        writer.writeheader()
        writer.writerows(results)
    with (args.out / "summary.json").open("w", encoding="utf-8") as f:
        json.dump(summary, f, indent=2, allow_nan=False)
        f.write("\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--stage", choices=("align", "insert", "both"), default="both")
    parser.add_argument("--align-model", type=Path, help="stage-one SB3 .zip checkpoint")
    parser.add_argument("--insert-model", type=Path, help="stage-two SB3 .zip checkpoint")
    parser.add_argument("--episodes", type=int, default=50, help="number of paired starts per stage")
    parser.add_argument("--seed-start", type=int, default=930000)
    parser.add_argument("--out", type=Path, default=Path("runs/evaluation"))
    args = parser.parse_args()
    if args.episodes < 1 or args.seed_start < 0:
        parser.error("episodes must be positive and seed-start nonnegative")
    evaluate(args)
