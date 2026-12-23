"""V17.1. Trasferimento PPO 3 -> 4 azioni e addestramento senza ostacolo."""

import argparse, csv, hashlib, json, random, shutil, time, zipfile
from datetime import datetime
from pathlib import Path
import numpy as np
from salamandra.ambiente import WORLD, make_env
from salamandra.risorse import verifica


N, BLOCK, SEED = 16384, 4096, 171
SLOPES = (4, 6, 8, 10)
LR = 2.5e-5


def ramps():
    rng = random.Random(SEED)
    while True:
        yield from rng.sample(SLOPES, len(SLOPES))


def transfer(old, new):
    src = old.policy.state_dict()
    dst = new.policy.state_dict()
    if src.keys() != dst.keys():
        raise ValueError("Architetture differenti")
    for key, v in src.items():
        w = dst[key]
        if w.shape == v.shape:
            dst[key] = v.clone()
        elif (
            key in ("action_net.weight", "action_net.bias", "log_std")
            and v.shape[0] == 3
            and w.shape[0] == 4
            and v.shape[1:] == w.shape[1:]
        ):
            w[:3].copy_(v)
            w[3:].fill_(-2.0 if key == "log_std" else 0.0)
        else:
            raise ValueError("Dimensione incompatibile: " + key)
    new.policy.load_state_dict(dst, strict=True)
    obs = np.random.default_rng(SEED).uniform(-1, 1, (128, 24)).astype(np.float32)
    a = old.predict(obs, deterministic=True)[0]
    b = new.predict(obs, deterministic=True)[0]
    if not np.allclose(a, b[:, :3], atol=1e-6, rtol=0) or not np.all(b[:, 3] == 0):
        raise RuntimeError("Trasferimento non verificato")
    print(
        "128 osservazioni sintetiche | scarto massimo prime 3 azioni",
        float(np.max(abs(a - b[:, :3]))),
        "| quarta azione neutra OK",
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--avvia", action="store_true")
    args = parser.parse_args()
    base = Path(__file__).resolve().parent
    verifica()
    import gymnasium as gym
    import torch, stable_baselines3 as sb

    torch.set_num_threads(1)
    root = base
    src = root / "models" / "ppo3.zip"
    digest = hashlib.sha256(src.read_bytes()).hexdigest()
    old = sb.PPO.load(str(src), device="cpu")
    if (old.num_timesteps, old.observation_space.shape, old.action_space.shape) != (
        28672,
        (24,),
        (3,),
    ):
        raise ValueError("Sorgente PPO inattesa")

    class Spaces(gym.Env):
        observation_space = old.observation_space
        action_space = gym.spaces.Box(-1.0, 1.0, shape=(4,), dtype=np.float32)

    cfg = dict(
        learning_rate=LR,
        n_steps=512,
        batch_size=64,
        n_epochs=10,
        gamma=0.99,
        gae_lambda=0.95,
        clip_range=0.2,
        ent_coef=0.0,
        vf_coef=0.5,
        max_grad_norm=0.5,
        policy_kwargs=dict(net_arch=dict(pi=[64, 64], vf=[64, 64]), log_std_init=-2.0),
        seed=SEED,
        device="cpu",
        verbose=0,
    )
    model = sb.PPO("MlpPolicy", Spaces(), **cfg)
    transfer(old, model)
    print("V17.1 | CPU | passi aggiuntivi", N, "| LR", LR, "| mondo", WORLD, flush=True)
    if not args.avvia:
        print("Controlli offline OK. Nessuna simulazione avviata.")
        return
    out = root / "runs" / ("V171_TRAIN_" + datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
    models = out / "modelli"
    models.mkdir(parents=True, exist_ok=False)
    print("Risultati", out, flush=True)
    (out / "config.json").write_text(
        json.dumps(
            dict(
                ppo=cfg,
                extra=N,
                block=BLOCK,
                slopes=[-s for s in SLOPES],
                world=WORLD,
                source=src.name,
                sha256=digest,
                sb3=sb.__version__,
                reward="V9.5",
                optimizer="new",
            ),
            indent=2,
        ),
        encoding="utf8",
    )
    for p in (Path(__file__), base / "salamandra" / "ambiente.py"):
        shutil.copyfile(p, out / p.name)
    episodes = []
    start = time.perf_counter()
    plan = ramps()

    class Log(gym.Wrapper):
        count = 0

        def reset(self, *, seed=None, options=None):
            self.slope = next(plan)
            o, i = self.env.reset(
                seed=seed,
                options=dict(
                    slope_deg=self.slope, record_trajectory=False, perturb_force_n=0.0
                ),
            )
            if (
                abs(float(i["leg_amplitude"]) - 0.45) > 1e-6
                or float(i["perturb_force_requested_n"]) != 0
            ):
                raise RuntimeError("Reset inatteso")
            self.peak = self.root_peak = self.total = self.abs_sum = 0.0
            self.water = None
            self.n = 0
            self.amps = []
            return o, i

        def step(self, a):
            o, r, d, tr, i = self.env.step(a)
            self.n += 1
            self.count += 1
            t = float(i["episode_elapsed_s"])
            amp = float(i["leg_amplitude"])
            x = 100 * float(i["com_lateral_offset_m"])
            z = 100 * float(i["lateral_offset_m"])
            y = float(i["forward_progress_m"])
            if (
                not np.isfinite([t, amp, x, z, y, r, *o]).all()
                or not 0.39999 <= amp <= 0.50001
            ):
                raise ValueError("Telemetria V17 non valida")
            if min(o[16:19]) >= 0.95 and self.water is None:
                self.water = t
            if o[16] < 0.05:
                self.amps.append(amp)
            self.peak = max(self.peak, abs(x))
            self.root_peak = max(self.root_peak, abs(z))
            self.abs_sum += abs(x)
            self.total += float(r)
            writer.writerow(
                [
                    self.count,
                    len(episodes) + 1,
                    -self.slope,
                    t,
                    y,
                    x,
                    z,
                    amp,
                    *a,
                    *o[16:19],
                    r,
                    int(d),
                    int(tr),
                ]
            )
            if d or tr:
                row = dict(
                    episodio=len(episodes) + 1,
                    passi_aggiunti=self.count,
                    rampa=-self.slope,
                    durata_s=t,
                    avanzamento_m=y,
                    nuoto=int(self.water is not None),
                    acqua_s=self.water,
                    successo=int(i["is_success"]),
                    reward=self.total,
                    com_medio_cm=self.abs_sum / self.n,
                    com_max_cm=self.peak,
                    root_max_cm=self.root_peak,
                    amp_media_terra=float(np.mean(self.amps)) if self.amps else None,
                    motivo=i.get("termination_reason") or ("timeout" if tr else "fine"),
                )
                with (out / "episodi.csv").open("a", encoding="utf8", newline="") as f:
                    w = csv.DictWriter(f, fieldnames=row.keys())
                    if not episodes:
                        w.writeheader()
                    w.writerow(row)
                episodes.append(row)
                trace.flush()
                eta = (time.perf_counter() - start) * (N - self.count) / self.count / 60
                print(
                    f"E{len(episodes)} | {self.count}/{N} | -{self.slope} gradi | acqua={row['nuoto']} successo={row['successo']} | picco COM={self.peak:.1f} cm | reward={self.total:.3f} | residuo {eta:.1f} min",
                    flush=True,
                )
            return o, r, d, tr, i

    raw = make_env()
    try:
        env = Log(raw)
        model.set_env(env)
        with (out / "passi.csv").open("x", encoding="utf8", newline="") as trace:
            writer = csv.writer(trace)
            writer.writerow(
                "passo episodio rampa t_s y_m com_cm root_cm amp_rad frequenza tronco sterzo zampe blend ant post reward done trunc".split()
            )
            for k in range(BLOCK, N + 1, BLOCK):
                model.learn(
                    total_timesteps=BLOCK, reset_num_timesteps=False, progress_bar=False
                )
                trace.flush()
                if model.num_timesteps != k or env.count != k:
                    raise RuntimeError("Conteggio passi errato")
                if not all(
                    torch.isfinite(p).all().item() for p in model.policy.parameters()
                ):
                    raise ValueError("Parametri non finiti")
                target = models / f"ppo_v171_extra_{k}.zip"
                model.save(str(target))
                with zipfile.ZipFile(target) as z:
                    if z.testzip() is not None:
                        raise RuntimeError("Checkpoint corrotto")
                print("Checkpoint verificato", target.name, flush=True)
    finally:
        raw.close()
    if hashlib.sha256(src.read_bytes()).hexdigest() != digest:
        raise RuntimeError("Sorgente modificata")
    print("V17.1 | episodi conclusi in addestramento")
    for s in (*SLOPES, None):
        g = [row for row in episodes if s is None or row["rampa"] == -s]
        if g:
            print(
                -s if s else "Totale",
                "| episodi",
                len(g),
                "| nuoto",
                sum(e["nuoto"] for e in g),
                "| successi",
                sum(e["successo"] for e in g),
                "| reward media",
                round(float(np.mean([e["reward"] for e in g])), 3),
            )
    print("Minuti reali", round((time.perf_counter() - start) / 60, 2))
    print("Modelli", models)


if __name__ == "__main__":
    main()
