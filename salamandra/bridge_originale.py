"""Gymnasium bridge for Salamandra PPO V8.

V8 action: CPG frequency, trunk amplitude, leg amplitude.
V8 observation: 15 normalized state variables.
"""

from __future__ import annotations

import json
import socket
from typing import Any

import gymnasium as gym
import numpy as np
from gymnasium import spaces

CPG_BASE = {
    "cpg_frequency": 1.30,
    "cpg_body_amplitude": 0.28,
    "cpg_leg_amplitude": 0.45,
    "cpg_body_phase_shift": 0.85,
    "cpg_alpha": 10.0,
    "cpg_coupling": 2.0,
}
SLOPE_LEVELS_DEG = (0.0, 2.0, 4.0, 6.0, 8.0, 10.0)


class SalamanderEnv(gym.Env):
    """Ambiente Gymnasium con protocollo TCP sincrono verso il Supervisor Webots."""

    metadata = {"render_modes": []}

    def __init__(
        self,
        host: str = "127.0.0.1",
        port: int = 5005,
        randomize_phase: bool = False,
        randomize_slope: bool = False,
        randomize_start_offset: bool = False,
        record_trajectory: bool = False,
        record_contact_telemetry: bool = False,
        timeout_s: float = 180.0,
    ) -> None:
        super().__init__()
        self.randomize_phase = bool(randomize_phase)
        self.randomize_slope = bool(randomize_slope)
        self.randomize_start_offset = bool(randomize_start_offset)
        self.record_trajectory = bool(record_trajectory)
        self.record_contact_telemetry = bool(record_contact_telemetry)
        self.episode_count = 0

        self.action_space = spaces.Box(low=-1.0, high=1.0, shape=(3,), dtype=np.float32)
        obs_low = np.asarray(
            [-2, -1, -2, -2, 0, -1, -1, -1, -2, -2, -1, 0, -1, -1, -1],
            dtype=np.float32,
        )
        obs_high = np.asarray(
            [2, 2, 2, 2, 2, 1, 1, 1, 2, 2, 0, 1, 1, 1, 1],
            dtype=np.float32,
        )
        self.observation_space = spaces.Box(
            low=obs_low, high=obs_high, dtype=np.float32
        )

        print(f"Connessione al controller Webots {host}:{port}...")
        self.connection = socket.create_connection((host, port), timeout=15.0)
        self.connection.settimeout(float(timeout_s))
        self.stream = self.connection.makefile("rwb")
        print("Connessione TCP V9 stabilita.")

    def _send_request(self, request: dict[str, Any]) -> dict[str, Any]:
        payload = (
            json.dumps(request, separators=(",", ":"), allow_nan=False) + "\n"
        ).encode("utf-8")
        self.stream.write(payload)
        self.stream.flush()
        response = self.stream.readline()
        if not response:
            raise ConnectionError("Webots ha interrotto la comunicazione TCP.")
        data = json.loads(response.decode("utf-8"))
        if not data.get("ok", False):
            raise RuntimeError(data.get("error", "Errore nel controller Webots."))
        return data

    def _sample_training_slope(self) -> float:
        """Curriculum per episodi: prima piano/rampa lieve, poi tutto il dominio."""
        n = self.episode_count
        if n < 80:
            max_slope = 4.0
        elif n < 220:
            max_slope = 8.0
        else:
            max_slope = 10.0
        allowed = [s for s in SLOPE_LEVELS_DEG if s <= max_slope]
        # 80% livelli noti con jitter moderato, 20% valori continui nel dominio.
        if self.np_random.random() < 0.80:
            base = float(self.np_random.choice(allowed))
            return float(
                np.clip(base + self.np_random.uniform(-0.25, 0.25), 0.0, max_slope)
            )
        return float(self.np_random.uniform(0.0, max_slope))

    def reset(self, *, seed: int | None = None, options: dict | None = None):
        super().reset(seed=seed)
        options = dict(options or {})
        if "slope_deg" in options:
            slope = float(options["slope_deg"])
        elif self.randomize_slope:
            slope = self._sample_training_slope()
        else:
            slope = 0.0

        if "cpg_initial_phase_offset_rad" in options:
            phase = float(options["cpg_initial_phase_offset_rad"])
        elif self.randomize_phase:
            phase = float(self.np_random.uniform(0.0, 2.0 * np.pi))
        else:
            phase = 0.0

        if "start_offset_m" in options:
            start_offset = float(options["start_offset_m"])
        elif self.randomize_start_offset:
            start_offset = float(self.np_random.uniform(-0.01, 0.01))
        else:
            start_offset = 0.0

        if not 0.0 <= slope <= 10.0:
            raise ValueError(
                f"Pendenza non ammessa per PPO V8: {slope}°; intervallo 0–10°."
            )
        if abs(start_offset) > 0.05:
            raise ValueError("start_offset_m deve essere compreso tra -0.05 e +0.05 m.")

        request = {
            "type": "reset",
            "slope_deg": slope,
            "cpg_initial_phase_offset_rad": phase,
            "start_offset_m": start_offset,
            "fixed_cpg_parameters": bool(options.get("fixed_cpg_parameters", False)),
            "record_trajectory": bool(
                options.get("record_trajectory", self.record_trajectory)
            ),
            "record_contact_telemetry": bool(
                options.get("record_contact_telemetry", self.record_contact_telemetry)
            ),
            **CPG_BASE,
        }
        # Consente override espliciti solo per esperimenti controllati.
        for key in CPG_BASE:
            if key in options:
                request[key] = float(options[key])
        data = self._send_request(request)
        observation = np.asarray(data["observation"], dtype=np.float32)
        if observation.shape != self.observation_space.shape:
            raise RuntimeError(
                f"Osservazione Webots non valida: attesa {self.observation_space.shape}, "
                f"ricevuta {observation.shape}. Verifica che il controller V8 sia installato."
            )
        info = data.get("info", {})
        info["sampled_slope_deg"] = slope
        info["sampled_phase_rad"] = phase
        info["sampled_start_offset_m"] = start_offset
        self.episode_count += 1
        return observation, info

    def step(self, action):
        action = np.asarray(action, dtype=np.float32)
        if action.shape != (3,):
            raise ValueError(f"Attesa azione shape (3,), ricevuta {action.shape}.")
        action = np.clip(action, -1.0, 1.0)
        data = self._send_request({"type": "step", "action": action.tolist()})
        observation = np.asarray(data["observation"], dtype=np.float32)
        if observation.shape != self.observation_space.shape:
            raise RuntimeError(
                f"Osservazione Webots non valida: {observation.shape}; attesa {self.observation_space.shape}."
            )
        return (
            observation,
            float(data["reward"]),
            bool(data["terminated"]),
            bool(data["truncated"]),
            data.get("info", {}),
        )

    def close(self):
        stream = getattr(self, "stream", None)
        connection = getattr(self, "connection", None)
        if stream is not None:
            try:
                stream.close()
            except OSError:
                pass
            self.stream = None
        if connection is not None:
            try:
                connection.close()
            except OSError:
                pass
            self.connection = None
        print("Connessione con Webots chiusa.")
