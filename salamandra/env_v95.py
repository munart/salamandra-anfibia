import math
import numpy as np

from .env_v9 import SalamandraV9


class SalamandraV95(SalamandraV9):
    W_PROGRESS = 1.00
    W_LATERAL = 0.50
    W_VELOCITY = 0.10
    W_STABILITY = 0.10
    W_SMOOTHNESS = 0.001

    TRANSITION_BONUS = 0.50
    SUCCESS_BONUS = 2.00
    FAILURE_PENALTY = 2.00

    def reset(self, *, seed=None, options=None):

        obs, info = super().reset(seed=seed, options=options)

        self.previous_com_y = float(info["com_position"][1])

        self.previous_action = np.zeros(3, dtype=np.float64)

        self.transition_rewarded = False
        self.episode_reward_v95 = 0.0

        return obs, info

    def step(self, action):

        action = np.asarray(action, dtype=np.float32)

        obs, old_reward, terminated, truncated, info = super().step(action)

        dt = float(info["action_duration_s"])

        com_y = float(info["com_position"][1])

        delta_y = com_y - self.previous_com_y

        self.previous_com_y = com_y

        lateral = abs(float(info["com_lateral_offset_m"]))

        filtered_vx = abs(float(obs[22])) * 0.25

        tilt = abs(float(info["tilt_deg"]))

        blend = float(obs[16])
        front_fold = float(obs[17])
        rear_fold = float(obs[18])

        progress_reward = self.W_PROGRESS * delta_y

        lateral_penalty = self.W_LATERAL * lateral * dt

        velocity_penalty = self.W_VELOCITY * filtered_vx * dt

        stability_penalty = self.W_STABILITY * max(0.0, tilt - 15.0) / 30.0 * dt

        action_delta = action.astype(np.float64) - self.previous_action

        smoothness_penalty = self.W_SMOOTHNESS * float(np.sum(action_delta**2))

        self.previous_action = action.copy()

        aquatic = blend >= 0.95 and front_fold >= 0.95 and rear_fold >= 0.95

        transition_bonus = 0.0

        if aquatic and not self.transition_rewarded:
            transition_bonus = self.TRANSITION_BONUS
            self.transition_rewarded = True

        success = bool(info.get("is_success", False))

        success_bonus = self.SUCCESS_BONUS if success else 0.0

        failure_penalty = self.FAILURE_PENALTY if terminated and not success else 0.0

        reward = (
            progress_reward
            - lateral_penalty
            - velocity_penalty
            - stability_penalty
            - smoothness_penalty
            + transition_bonus
            + success_bonus
            - failure_penalty
        )

        if not math.isfinite(reward):
            raise RuntimeError("Reward V9.5 non finita")

        self.episode_reward_v95 += reward

        info.update(
            {
                "reward_original": float(old_reward),
                "reward_v95": float(reward),
                "reward_progress_v95": progress_reward,
                "penalty_lateral_v95": lateral_penalty,
                "penalty_velocity_v95": velocity_penalty,
                "penalty_stability_v95": stability_penalty,
                "penalty_smoothness_v95": smoothness_penalty,
                "bonus_transition_v95": transition_bonus,
                "bonus_success_v95": success_bonus,
                "penalty_failure_v95": failure_penalty,
                "episode_reward_v95": self.episode_reward_v95,
                "transition_completed_v95": self.transition_rewarded,
            }
        )

        return (obs, float(reward), terminated, truncated, info)
