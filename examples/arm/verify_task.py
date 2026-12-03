"""Exercise insertion pass/fail conditions through real, bounded joint commands.

Each run uses the same seed and the production default settings. Offsets below
are deliberately faulty controller targets; the fixture and physics never move.
"""

import argparse
import hashlib
from math import cos, degrees, radians, sin
from pathlib import Path

import numpy as np

from controllers import baseline_action
from insertion_env import PinEnv


def biased_action(env, *, y=0.0, yaw=0.0):
    """Track a deliberately biased tip pose; distances in m and yaw in radians."""
    if env.phase == "align":
        return baseline_action(env)
    translation = env.entry + env.reference_depth * env.axis + [0, y, 0] - env.home_tip
    rotation = np.array([[cos(yaw), -sin(yaw)], [sin(yaw), cos(yaw)]])
    tip_shift = rotation @ env.home_wrist_to_tip - env.home_wrist_to_tip
    planar = env.motion.command(translation[:2] - tip_shift)
    planar[-1] += yaw
    delta = (np.r_[translation[2], planar] - env.data.qpos[env.active]) / env.increment
    return (delta / max(1.0, np.abs(delta).max())).astype(np.float32)


def rollout(env, name, expected, policy):
    _, info = env.reset(seed=9898)
    while True:
        action = policy(env, info)
        assert env.action_space.contains(action)
        _, _, terminated, truncated, info = env.step(action)
        if terminated or truncated:
            break
    assert info["outcome"] == expected, (name, info)
    assert terminated == (expected != "timeout") and truncated == (expected == "timeout")
    assert info["is_success"] == (expected == "success")
    if truncated:
        assert abs(info["sim_time_s"] - env.cfg.insert_timeout) < env.dt
    print(f"PASS {name}: {expected}, t={info['sim_time_s']:.3f} s, "
          f"depth={info['depth_mm']:.3f} mm, lateral={info['lateral_mm']:.3f} mm, "
          f"angle={info['angle_deg']:.3f} deg, peak={info['peak_force_n']:.3f} N, "
          f"wall_ticks={info['wall_contact_substeps']}, hold={info['hold_s']:.3f} s")
    return info


def check_hold(env):
    # A 50 ms upward servo command while already in tolerance breaks stillness.
    timing = {}

    def interrupt_once(env, info):
        if env.phase == "insert":
            if not timing and 0.0 < info["hold_s"] < env.cfg.hold_time:
                timing["partial"] = info["hold_s"]
                action = baseline_action(env)
                action[0] = 1.0
                return action
            if "partial" in timing and "restart" not in timing:
                assert info["hold_s"] == 0.0
                assert info["tip_speed_mm_s"] > env.cfg.linear_still * 1000
                timing["restart"] = info["sim_time_s"]
        return baseline_action(env)

    final = rollout(env, "interrupted hold, then settle", "success", interrupt_once)
    assert final["sim_time_s"] - timing["restart"] >= env.cfg.hold_time
    assert final["hold_s"] >= env.cfg.hold_time
    assert abs(final["depth_mm"] / 1000 - env.depth_goal) <= env.cfg.depth_tolerance
    assert final["lateral_mm"] <= env.cfg.lateral_tolerance * 1000
    assert final["angle_deg"] <= degrees(env.cfg.angle_tolerance)
    print(f"  stable time {timing['partial']:.3f} s -> 0 after pulse -> "
          f"{final['hold_s']:.3f} s at successful termination")


def contact_recovery(env, name, policy):
    """Hold planar joints and apply a bounded Z command until the first wall tick."""
    obs, info = env.reset(seed=9898)
    start = None
    release = None
    pulse = np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float32)
    while info["outcome"] == "running":
        if start is None and info["phase"] == "insert" and info["depth_mm"] >= 6.0:
            start = info
        pulsing = start is not None and release is None
        action = pulse if pulsing else policy(obs)
        obs, _, _, _, info = env.step(action)
        if pulsing:
            elapsed = info["sim_time_s"] - start["sim_time_s"]
            if (info["wall_contact_substeps"] > start["wall_contact_substeps"]
                    or elapsed >= 0.50 - 1e-9 or info["outcome"] != "running"):
                release = info
    print(name)
    if start is None:
        print("  6 mm trigger unreached")
    else:
        print(f"  trigger depth={start['depth_mm']:.3f} mm, prior wall ticks="
              f"{start['wall_contact_substeps']}, prior peak={start['peak_force_n']:.3f} N")
        print(f"  pulse={release['sim_time_s'] - start['sim_time_s']:.3f} s, "
              f"new wall ticks={release['wall_contact_substeps'] - start['wall_contact_substeps']}, "
              f"peak through release={release['peak_force_n']:.3f} N, "
              f"release depth={release['depth_mm']:.3f} mm, lateral={release['lateral_mm']:.3f} mm")
    print(f"  outcome={info['outcome']}, depth={info['depth_mm']:.3f} mm, "
          f"lateral={info['lateral_mm']:.3f} mm, axis angle={info['angle_deg']:.3f} deg, "
          f"hold={info['hold_s']:.3f} s, total peak={info['peak_force_n']:.3f} N, "
          f"wall ticks={info['wall_contact_substeps']}, t={info['sim_time_s']:.3f} s")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--insert-model", type=Path, help="run a separate paired pulse-recovery probe "
                        "with the supplied frozen insertion PPO model")
    args = parser.parse_args()
    env = PinEnv(stage="insert")
    try:
        if args.insert_model is not None:
            import torch
            from stable_baselines3 import PPO

            torch.set_num_threads(1)
            learner = PPO.load(args.insert_model, device="cpu")
            print(f"Contact recovery, seed 9898, default physics, checkpoint {args.insert_model}")
            print(f"SHA256 {hashlib.sha256(args.insert_model.read_bytes()).hexdigest()}")
            print("At first insertion depth >= 6 mm, apply action [+1,0,0,0] until a wall "
                  "contact is observed at a control tick, up to 0.50 s, then resume control.")
            contact_recovery(env, "Baseline", lambda obs: baseline_action(env))
            contact_recovery(env, "PPO", lambda obs: learner.predict(obs, deterministic=True)[0])
            return
        print(f"Default physics and thresholds, seed 9898, force limit {env.cfg.force_limit:g} N, "
              f"jam window {env.cfg.jam_time:g} s, hold {env.cfg.hold_time:g} s")
        idle = rollout(env, "stationary outside entry", "timeout",
                       lambda e, i: np.zeros(e.action_space.shape, dtype=np.float32))
        assert idle["depth_mm"] < 0 and idle["contact_substeps"] == 0

        twist_started = False

        def twist_inside(env, info):
            nonlocal twist_started
            twist_started = twist_started or info["depth_mm"] >= 15
            if twist_started:
                return biased_action(env, yaw=radians(8))
            return baseline_action(env)

        force = rollout(env, "command 8 deg yaw after 15 mm insertion", "overforce", twist_inside)
        assert force["wall_contact_substeps"] > 0 and force["peak_force_n"] > env.cfg.force_limit

        jam = rollout(env, "feed with +4 mm Y bias", "jam",
                      lambda e, i: biased_action(e, y=0.004))
        assert jam["wall_contact_substeps"] * env.model.opt.timestep >= env.cfg.jam_time
        assert 0 < jam["peak_force_n"] <= env.cfg.force_limit

        radial = rollout(env, "settle at depth with +1.1 mm Y bias", "timeout",
                         lambda e, i: biased_action(e, y=0.0011))
        angled = rollout(env, "settle at depth with 1.15 deg yaw", "timeout",
                         lambda e, i: biased_action(e, yaw=radians(1.15)))
        for info in (radial, angled):
            assert abs(info["depth_mm"] / 1000 - env.depth_goal) < env.cfg.depth_tolerance
            assert info["tip_speed_mm_s"] < env.cfg.linear_still * 1000 and info["hold_s"] == 0
        assert radial["lateral_mm"] > env.cfg.lateral_tolerance * 1000
        assert radial["angle_deg"] <= degrees(env.cfg.angle_tolerance)
        assert angled["lateral_mm"] <= env.cfg.lateral_tolerance * 1000
        assert angled["angle_deg"] > degrees(env.cfg.angle_tolerance)
        check_hold(env)
    finally:
        env.close()


if __name__ == "__main__":
    main()
