import math
import numpy as np

DELTA_DEMO_DEG = 3.4
WORLD = "worlds/esperimenti.wbt"


def make_env(*, demo=False):
    import gymnasium as gym
    from .env_v95 import SalamandraV95

    class Transport(SalamandraV95):
        fourth = 0.0
        slope = 8

        def _send_request(self, request, *args, **kwargs):
            if request["type"] == "reset":
                request = dict(
                    request,
                    v170=True,
                    cpg_leg_amplitude=0.45,
                    slope_deg=float(self.slope),
                )
                if demo:
                    yaw = request["start_yaw_correction_rad"] + math.radians(
                        DELTA_DEMO_DEG
                    )
                    request["start_yaw_correction_rad"] = yaw
                    reply = super()._send_request(request, *args, **kwargs)
                    if not math.isclose(
                        reply["info"]["initial_yaw_correction_rad"], yaw, abs_tol=1e-6
                    ):
                        raise RuntimeError("Correzione iniziale non confermata.")
                    return reply
            elif request["type"] == "step":
                request = dict(request, action=list(request["action"]) + [self.fourth])
            return super()._send_request(request, *args, **kwargs)

    class V17(gym.Wrapper):
        def __init__(self):
            super().__init__(Transport())
            self.action_space = gym.spaces.Box(-1.0, 1.0, shape=(4,), dtype=np.float32)

        def reset(self, *, seed=None, options=None):
            opts = dict(options or {})
            self.env.slope = opts.pop("slope_deg", 8)
            self.env.fourth = 0.0
            o, i = self.env.reset(seed=seed, options=opts)
            if (
                not i.get("v170")
                or abs(i["episode_ramp_setting_deg"] + self.env.slope) > 1e-5
            ):
                raise RuntimeError("Reset V17 non valido, controllare il mondo aperto")
            if demo and i.get("copia_iniziale") != "iniziale_ppo":
                raise RuntimeError("Apri worlds/salamandra.wbt per la demo")
            if not demo and not i.get("scenario_esperimenti"):
                raise RuntimeError(
                    "Apri worlds/esperimenti.wbt per addestramento e confronto"
                )
            if o.shape != (24,) or abs(i["leg_amplitude"] - 0.45) > 1e-6:
                raise RuntimeError("Reset V17 inatteso")
            return o, i

        def step(self, action):
            a = np.asarray(action, dtype=np.float32)
            if not self.action_space.contains(a):
                raise ValueError("Servono 4 comandi in [-1,1]")
            self.env.fourth = float(a[3])
            o, r, d, tr, i = self.env.step(a[:3])
            if not math.isfinite(r) or not np.allclose(i["action_normalized"], a):
                raise ValueError("Comandi o reward non validi")
            return o, r, d, tr, i

    return V17()
