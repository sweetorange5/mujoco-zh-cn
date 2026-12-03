"""Geometric reference controller for the same four actions used by PPO."""

import numpy as np

from insertion_env import PinEnv


def baseline_action(env: PinEnv) -> np.ndarray:
    """Track the current axial waypoint with the neutral-pose planar IK."""
    target_tip = env.entry + env.axis * env.reference_depth
    translation = target_tip - env.home_tip
    # PlanarMotion chooses shoulder and elbow angles and cancels their yaw at the wrist.
    planar = env.motion.command(translation[:2])
    target_joints = np.r_[translation[2], planar]
    # Scale all axes together to preserve the direction when any joint hits its speed limit.
    delta = (target_joints - env.data.qpos[env.active]) / env.increment
    return (delta / max(1.0, np.max(np.abs(delta)))).astype(np.float32)
