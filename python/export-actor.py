"""从本项目的 Stable-Baselines3 插入策略导出可离线回放的动作网络。"""
import argparse
import hashlib
from pathlib import Path

import numpy as np
from stable_baselines3 import PPO
from torch import nn


def export(checkpoint, output):
    policy = PPO.load(checkpoint, device="cpu").policy
    network = policy.mlp_extractor.policy_net
    if ([type(layer) for layer in network] != [nn.Linear, nn.Tanh, nn.Linear, nn.Tanh]
            or not isinstance(policy.action_net, nn.Linear) or policy.squash_output
            or policy.observation_space.shape != (25,) or policy.action_space.shape != (4,)
            or policy.features_extractor.__class__.__name__ != "FlattenExtractor"):
        raise ValueError("该权重与本项目的两层 Tanh 连续动作网络不兼容。")
    arrays = {}
    for name, layer in (("first", network[0]), ("second", network[2]), ("output", policy.action_net)):
        arrays[name + "_weight"] = layer.weight.detach().numpy()
        arrays[name + "_bias"] = layer.bias.detach().numpy()
    np.savez(output, **arrays, action_low=policy.action_space.low, action_high=policy.action_space.high,
             source_sha256=hashlib.sha256(checkpoint.read_bytes()).hexdigest())


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("checkpoint", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    export(args.checkpoint, args.output)
