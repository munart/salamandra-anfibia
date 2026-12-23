"""Avvia la demo CPG + PPO4 nel mondo definitivo."""

import argparse
from collections import deque
from salamandra.ambiente import DELTA_DEMO_DEG
import csv
from datetime import datetime
import math
import os
import shutil
import subprocess
import sys
import time
from pathlib import Path

from salamandra.risorse import BASE, MONDO, verifica


def webots_windows():
    """Cerca il launcher anche quando Windows non associa i file WBT."""
    roots = []
    if os.getenv("WEBOTS_HOME"):
        roots.append(Path(os.environ["WEBOTS_HOME"].strip('"')))
    for key in ("ProgramW6432", "ProgramFiles", "ProgramFiles(x86)", "LOCALAPPDATA"):
        if os.getenv(key):
            base = Path(os.environ[key])
            roots.extend(
                (base / "Webots", base / "Programs/Webots", base / "Cyberbotics/Webots")
            )
    for root in roots:
        for folder in ("msys64/ucrt64/bin", "msys64/mingw64/bin", "bin", ""):
            exe = root / folder / "webots.exe"
            if exe.is_file():
                return str(exe)
    return shutil.which("webots.exe")


def apri():
    if sys.platform == "win32":
        exe = webots_windows()
        if exe:
            print("Avvio di Webots:", exe)
            subprocess.Popen([exe, str(MONDO)], cwd=str(Path(exe).parent))
        else:
            os.startfile(str(MONDO))
        return
    exe = shutil.which("webots")
    home = os.environ.get("WEBOTS_HOME")
    if exe:
        subprocess.Popen([exe, str(MONDO)])
    elif home and (Path(home) / "webots").is_file():
        subprocess.Popen([str(Path(home) / "webots"), str(MONDO)])
    elif sys.platform == "darwin":
        subprocess.Popen(["open", "-a", "Webots", str(MONDO)])
    else:
        print("Apri il mondo manualmente con File > Open World.")


def modello():
    import numpy as np
    import torch
    from stable_baselines3 import PPO

    torch.set_num_threads(1)
    model = PPO.load(str(BASE / "models/ppo4.zip"), device="cpu")
    if model.observation_space.shape != (24,) or model.action_space.shape != (4,):
        raise ValueError("Dimensioni del modello diverse da 24 ingressi e 4 uscite.")
    action, _ = model.predict(np.zeros(24, dtype=np.float32), deterministic=True)
    if not model.action_space.contains(action):
        raise RuntimeError("Predizione di controllo non valida.")
    return model


class Correzione:
    """Media mobile su otto azioni da 0,2 s. Intervento limitato sul terzo comando."""

    def __init__(self):
        self.storia = deque(maxlen=8)
        self.u = 0.0
        self.attiva = False
        self.nuoto = False

    def aggiorna(self, c, blend, ant, post):
        self.storia.append(float(c))
        media = sum(self.storia) / len(self.storia)
        if min(blend, ant, post) >= 0.95:
            self.nuoto = True
        if self.nuoto:
            self.u = 0.0
            return self.u
        # Isteresi per evitare commutazioni ripetute vicino alla soglia.
        if len(self.storia) == 8 and abs(media) >= 0.08:
            self.attiva = True
        if abs(media) <= 0.04:
            self.attiva = False
        target = (
            -math.copysign(min(0.22, 2.0 * max(0.0, abs(media) - 0.04)), media)
            if self.attiva
            else 0.0
        )
        self.u += 0.30 * (target - self.u)
        return self.u


def esegui(sim, model, cartella, attesa=4):
    obs, info = sim.reset(
        options=dict(slope_deg=8, perturb_force_n=0.0, record_trajectory=False)
    )
    reg = Correzione()
    primo = None
    t = 0.0
    print(
        f"Direzione misurata {info['initial_forward_heading_yaw_deg']:.2f} gradi | correzione +{DELTA_DEMO_DEG} gradi"
    )
    angolo = float(info["angolo_letto"])
    if not math.isclose(angolo, 0.1396, abs_tol=1e-6):
        raise ValueError("Rampa modificata. Ricarica worlds/salamandra.wbt.")
    print(f"Discesa di {math.degrees(angolo):.4f} gradi. Avvio tra {attesa} secondi.")
    cartella.mkdir(parents=True, exist_ok=True)
    log = cartella / datetime.now().strftime("demo_%Y%m%d_%H%M%S_%f.csv")
    print("Log", log, flush=True)
    time.sleep(attesa)
    with log.open("x", newline="", encoding="utf-8") as file:
        w = csv.writer(file)
        w.writerow(
            "t_s avanzamento_m x_m y_m z_m scarto_com_m tilt_deg contatti_ant contatti_post immersione blend piega_ant piega_post frequenza_norm tronco_norm sterzo_norm zampe_norm reward successo motivo sterzo_ppo delta_sterzo scarto_nodo_m picco_nodo_m".split()
        )
        for j in range(501):
            a, _ = model.predict(obs, deterministic=True)
            originale = float(a[2])
            a[2] = max(-1.0, min(1.0, originale + reg.u))
            delta = float(a[2]) - originale
            if abs(delta) > 1e-6 and primo is None:
                primo = t
            obs, r, d, tr, i = sim.step(a)
            reg.aggiorna(i["com_lateral_offset_m"], *obs[16:19])
            t, y = i["episode_elapsed_s"], i["forward_progress_m"]
            w.writerow(
                [
                    t,
                    y,
                    *i["position"],
                    i["com_lateral_offset_m"],
                    i["tilt_deg"],
                    i["hybrid_front_contact_points"],
                    i["hybrid_rear_contact_points"],
                    *obs[15:19],
                    *a,
                    r,
                    int(i.get("is_success", False)),
                    i.get("termination_reason"),
                    originale,
                    delta,
                    i["lateral_offset_m"],
                    i["max_lateral_offset_m"],
                ]
            )
            if j % 5 == 0:
                file.flush()
                print(
                    f"{t:5.1f} s  |  {y:5.2f} m  |  transizione del tronco {obs[16]:.0%}",
                    flush=True,
                )
            if d or tr:
                print(
                    "Successo"
                    if i.get("is_success")
                    else "Episodio concluso senza successo",
                    i.get("termination_reason") or "limite di tempo",
                )
                peak = 100 * i["max_lateral_offset_m"]
                print(f"Picco laterale {peak:.2f} cm | margine {50 - peak:.2f} cm")
                print(
                    "Sterzo aggiuntivo non intervenuto"
                    if primo is None
                    else f"Primo intervento a {primo:.1f} s"
                )
                return log
    raise RuntimeError("Raggiunto il limite di 501 azioni senza terminazione.")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--check",
        action="store_true",
        help="Verifica locale con una predizione, senza Webots",
    )
    parser.add_argument(
        "--manual", action="store_true", help="Usa il mondo già aperto in Webots"
    )
    args = parser.parse_args()
    verifica()
    from salamandra.ambiente import make_env

    model = modello()
    print("File e predizione PPO4 verificati.")
    if args.check:
        return
    print("Mondo da aprire:", MONDO)
    if not args.manual:
        try:
            apri()
        except OSError as exc:
            print(
                "Apertura automatica non riuscita.", exc, "Apri il mondo manualmente."
            )
    input(
        "In Webots avvia Play a 1x. Quando vedi TCP 5009 nella console, premi Invio qui. "
    )
    sim = make_env(demo=True)
    try:
        esegui(sim, model, BASE / "runs")
    finally:
        sim.close()


if __name__ == "__main__":
    try:
        main()
    except ModuleNotFoundError as e:
        sys.exit(f"Dipendenza assente ({e.name}). Segui l'installazione nel README.")
    except (ConnectionError, TimeoutError) as e:
        sys.exit(
            f"Connessione interrotta ({e}). Ricarica salamandra.wbt, premi Play e riprova con --manual."
        )
    except KeyboardInterrupt:
        sys.exit("Demo interrotta.")
