"""Percorsi relativi alla copia locale e controllo dei checkpoint distribuiti."""

import hashlib
from pathlib import Path

BASE = Path(__file__).resolve().parents[1]
MONDO = BASE / "worlds/salamandra.wbt"
PESI = {
    "ppo4": "8cede5a12809ef85e2f3a136636e96af2027ebeddd8baea05dc70f48e0784e56",
    "ppo3": "822f15a98f0812ffea03113f45f2f12516791c17c3461518b594108fa03c3994",
}


def verifica():
    for nome, atteso in PESI.items():
        path = BASE / "models" / (nome + ".zip")
        if (
            not path.is_file()
            or hashlib.sha256(path.read_bytes()).hexdigest() != atteso
        ):
            raise RuntimeError(
                f"Checkpoint mancante o modificato: {path}. Ripristina il file originale."
            )
    for mondo, controller in [
        (MONDO, "iniziale_ppo"),
        (BASE / "worlds/esperimenti.wbt", "salamandra_v170"),
    ]:
        testo = mondo.read_text(encoding="utf-8")
        if f'controller "{controller}"' not in testo or "BIG_ISLAND" in testo:
            raise RuntimeError(f"Mondo inatteso: {mondo}")
        file = BASE / "controllers" / controller / (controller + ".py")
        compile(file.read_bytes(), str(file), "exec")
    if not (MONDO.parent / "sabbia_v17_25cm.png").is_file():
        raise FileNotFoundError("Texture della sabbia mancante")
