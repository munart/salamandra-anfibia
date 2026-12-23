"""Confronto deterministico V17.3, senza aggiornamenti PPO."""

from pathlib import Path
from datetime import datetime
import argparse, csv, json, random, statistics as st, time
import numpy as np
from salamandra.ambiente import WORLD, make_env
from salamandra.risorse import verifica


METHODS = ("CPG", "PPO3", "PPO4", "PPO4_FISSO")
SLOPES = (5, 7, 9, 8)


def schedule():
    rng = random.Random(173)
    jobs = []
    for rep in (1, 2, 3):
        group = [(k, s, rep) for k in METHODS for s in SLOPES]
        rng.shuffle(group)
        jobs.extend(group)
    return jobs


def save(path, rows):
    with path.open("x", encoding="utf-8-sig", newline="") as f:
        w = csv.DictWriter(f, fieldnames=rows[0].keys())
        w.writeheader()
        w.writerows(rows)


def trial(env, model, k, s, rep, out):
    o, i = env.reset(
        options=dict(slope_deg=s, perturb_force_n=0.0, record_trajectory=False)
    )
    if (
        abs(i["episode_ramp_setting_deg"] + s) > 1e-5
        or float(i["perturb_force_requested_n"]) != 0
    ):
        raise RuntimeError("Reset inatteso")
    start = water = None
    rows = []
    with (out / f"{k}_rampa_{s}_R{rep}.csv").open(
        "x", encoding="utf8", newline=""
    ) as f:
        w = csv.writer(f)
        w.writerow(
            "t_s y_m com_cm root_cm amp_rad blend ant post freq tronco sterzo zampe reward zampe_proposte tilt_deg".split()
        )
        for _ in range(501):
            a = np.zeros(4, dtype=np.float32)
            if model is not None:
                pred = model.predict(o, deterministic=True)[0]
                a[: len(pred)] = pred
            requested = float(a[3])
            if k == "PPO4_FISSO":
                a[3] = 0.0
            o, r, d, tr, i = env.step(a)
            t = float(i["episode_elapsed_s"])
            y = float(i["forward_progress_m"])
            x = 100 * float(i["com_lateral_offset_m"])
            z = 100 * float(i["lateral_offset_m"])
            amp = float(i["leg_amplitude"])
            row = [t, y, x, z, amp, *o[16:19], *a, r, requested, float(i["tilt_deg"])]
            if (
                not np.isfinite(row).all()
                or not 0.39999 <= amp <= 0.50001
                or i.get("v14_force_steps", 0)
            ):
                raise ValueError("Telemetria anomala")
            if k != "PPO4" and abs(amp - 0.45) > 1e-6:
                raise ValueError("Ampiezza non nominale")
            w.writerow(row)
            rows.append(row)
            if start is None and o[16] >= 0.05:
                start = t
            if water is None and min(o[16:19]) >= 0.95:
                water = t
            if d or tr:
                break
        else:
            raise RuntimeError("Superato il limite episodio")
    mat = np.array(rows, dtype=float)
    land = mat[mat[:, 5] < 0.05, 4]
    return dict(
        metodo=k,
        rampa=-s,
        replica=rep,
        successo=int(i["is_success"]),
        nuoto=int(water is not None),
        durata_s=t,
        inizio_s=start,
        acqua_s=water,
        transizione_s=None if water is None else water - start,
        avanzamento_m=y,
        velocita_m_s=y / t,
        com_medio_cm=float(abs(mat[:, 2]).mean()),
        picco_cm=float(abs(mat[:, 2]).max()),
        root_max_cm=float(abs(mat[:, 3]).max()),
        tilt_max_deg=float(abs(mat[:, 14]).max()),
        finale_cm=x,
        amp_terra_rad=float(land.mean()) if land.size else None,
        variazione_terra_mrad=float(abs(land - 0.45).mean() * 1000)
        if land.size
        else None,
        reward=float(mat[:, 12].sum()),
        motivo=i.get("termination_reason") or ("timeout" if tr else "fine"),
    )


def summarize(rows):
    results = []
    for label, slopes in [("intermedie", (5, 7, 9)), ("standard", (8,))] + [
        (str(-s), (s,)) for s in (5, 7, 9)
    ]:
        for method in METHODS:
            g = [r for r in rows if r["metodo"] == method and -r["rampa"] in slopes]
            good = [r for r in g if r["successo"]]

            def avg(key, group):
                values = [r[key] for r in group if r[key] is not None]
                return round(st.mean(values), 5) if values else None

            row = dict(
                gruppo=label,
                metodo=method,
                prove=len(g),
                successi=len(good),
                nuoto=sum(r["nuoto"] for r in g),
            )
            for key in (
                "avanzamento_m",
                "com_medio_cm",
                "picco_cm",
                "root_max_cm",
                "tilt_max_deg",
                "variazione_terra_mrad",
                "reward",
                "transizione_s",
            ):
                row[key] = avg(key, g)
            for key in ("durata_s", "velocita_m_s"):
                row[key + "_successi"] = avg(key, good)
            results.append(row)
    return results


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--avvia", action="store_true")
    args = parser.parse_args()
    base = Path(__file__).resolve().parent
    verifica()
    import torch, hashlib
    from stable_baselines3 import PPO

    torch.set_num_threads(1)
    root = base
    paths = {k: root / "models" / (k.lower() + ".zip") for k in ("PPO3", "PPO4")}
    hashes = {k: hashlib.sha256(p.read_bytes()).hexdigest() for k, p in paths.items()}
    models = {"CPG": None}
    for key, p in paths.items():
        m = PPO.load(str(p), device="cpu")
        n, k = (3, 28672) if key == "PPO3" else (4, 12288)
        if (
            m.num_timesteps != k
            or m.observation_space.shape != (24,)
            or m.action_space.shape != (n,)
        ):
            raise ValueError("Checkpoint errato " + key)
        models[key] = m
        print("OK", p.name)
    models["PPO4_FISSO"] = models["PPO4"]
    if not args.avvia:
        print("Controlli completati, nessuna simulazione.")
        return
    jobs = schedule()
    out = (
        root
        / "runs"
        / ("V173_CONFRONTO_" + datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
    )
    out.mkdir(exist_ok=False)
    print("Risultati", out, flush=True)
    (out / "piano.json").write_text(
        json.dumps(
            dict(
                world=WORLD,
                models={k: p.name for k, p in paths.items()},
                sha256=hashes,
                jobs=jobs,
            ),
            indent=2,
        ),
        encoding="utf8",
    )
    env = make_env()
    rows = []
    tic = time.perf_counter()
    try:
        for j, (k, s, rep) in enumerate(jobs, 1):
            row = trial(env, models[k], k, s, rep, out)
            with (out / "episodi.csv").open("a", encoding="utf8", newline="") as f:
                w = csv.DictWriter(f, fieldnames=row.keys())
                if not rows:
                    w.writeheader()
                w.writerow(row)
            rows.append(row)
            eta = (time.perf_counter() - tic) * (len(jobs) - j) / j / 60
            print(
                f"{j}/{len(jobs)} | {k} -{s} R{rep} | acqua={row['nuoto']} successo={row['successo']} | picco={row['picco_cm']:.2f} cm | {row['motivo']} | residuo {eta:.1f} min",
                flush=True,
            )
    finally:
        env.close()
    result = summarize(rows)
    save(out / "riepilogo.csv", result)
    print("V17.3 | confronto finale")
    for r in result:
        print(" | ".join(f"{key}={v}" for key, v in r.items()))
    print(
        "Minuti reali", round((time.perf_counter() - tic) / 60, 2), "| risultati", out
    )


if __name__ == "__main__":
    main()
