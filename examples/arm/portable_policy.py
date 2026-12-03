"""用 NumPy 执行内置 PPO 的确定性策略，与 Stable-Baselines3 共用观测和动作空间。"""
import numpy as np


class PortableActor:
    def __init__(self, filename):
        with np.load(filename, allow_pickle=False) as weights:
            self.first = weights["first_weight"], weights["first_bias"]
            self.second = weights["second_weight"], weights["second_bias"]
            self.output = weights["output_weight"], weights["output_bias"]
            self.action_low = weights["action_low"]
            self.action_high = weights["action_high"]

    def predict(self, observation, deterministic=True):
        if not deterministic:
            raise ValueError("便携回放使用确定性策略。")
        first_weight, first_bias = self.first
        second_weight, second_bias = self.second
        output_weight, output_bias = self.output
        inputs = np.asarray(observation, dtype=np.float32)
        hidden = np.tanh(inputs @ first_weight.T + first_bias)
        hidden = np.tanh(hidden @ second_weight.T + second_bias)
        action = np.clip(hidden @ output_weight.T + output_bias, self.action_low, self.action_high)
        return action, None
