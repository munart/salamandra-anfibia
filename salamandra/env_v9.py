import math
import gymnasium as gym
import numpy as np
from .bridge_originale import SalamanderEnv, CPG_BASE


class SalamandraV9(SalamanderEnv):
    def __init__(self, host="127.0.0.1", port=5009):
        super().__init__(host=host, port=port)
        self.observation_space = gym.spaces.Box(
            -2.0, 2.0, shape=(24,), dtype=np.float32
        )

    def reset(self, *, seed=None, options=None):
        gym.Env.reset(self, seed=seed)
        opts = dict(options or {})
        if set(opts) - {"perturb_force_n", "perturb_at_s", "record_trajectory"}:
            raise ValueError("Opzione non prevista")
        req = dict(
            CPG_BASE,
            type="reset",
            ppo_v9=True,
            hybrid_mode=True,
            aquatic_parameter_mode=True,
            fixed_cpg_parameters=True,
            slope_deg=8.0,
            start_offset_m=0.50,
            start_yaw_correction_rad=-0.07749254408007468,
            cpg_initial_phase_offset_rad=0.0,
            cpg_phase_profile="uniform",
            hybrid_aquatic_frequency=1.0,
            hybrid_aquatic_body_amplitude=math.radians(30),
            hybrid_aquatic_wave_number=0.5,
            hybrid_transition_tau_s=0.20,
            hybrid_enter_centers=3,
            hybrid_start_centers=2,
            hybrid_full_centers=8,
            hybrid_exit_centers=1,
            aquatic_legs_locked=False,
            aquatic_fold_angles_rad=[-math.pi / 2] * 4,
            aquatic_steering_enabled=True,
            record_contact_telemetry=False,
            record_solid_contact_detail=False,
            record_trajectory=False,
            perturb_force_n=0.0,
        )
        req.update(opts)
        data = self._send_request(req)
        obs = np.asarray(data["observation"], dtype=np.float32)
        if not self.observation_space.contains(obs):
            raise ValueError("Reset fuori dominio")
        return obs, data.get("info", {})

    def step(self, action):
        a = np.asarray(action, dtype=np.float32)
        if not self.action_space.contains(a):
            raise ValueError("Azione fuori dominio")
        result = super().step(a)
        if not self.observation_space.contains(result[0]) or not math.isfinite(
            result[1]
        ):
            raise ValueError("Stato o reward non valido")
        return result
