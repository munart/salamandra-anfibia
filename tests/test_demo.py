"""Verifica il client reale con risposte sintetiche, senza avviare Webots."""

import csv
import json
import socket
import tempfile
import threading
import unittest
from pathlib import Path
from unittest.mock import patch

from demo import modello, esegui
from evaluate import schedule
from salamandra.ambiente import make_env
from salamandra.risorse import BASE, MONDO, verifica


class TestProgetto(unittest.TestCase):
    def test_scena(self):
        verifica()
        scene = MONDO.read_text(encoding="utf-8")
        self.assertIn("DEF SMALL_ISLAND Solid", scene)
        self.assertNotIn("BIG_ISLAND", scene)
        self.assertIn("rotation -1 0 0 0.1396", scene)
        self.assertEqual(scene.count("sabbia_v17_25cm.png"), 2)
        self.assertIn("scale 32 22.947440", scene)
        self.assertIn("scale 32 12.569960", scene)
        self.assertEqual(scene.count("{"), scene.count("}"))

    def test_protocollo_storico(self):
        with (BASE / "docs/episodi.csv").open(encoding="utf-8-sig") as f:
            jobs = [
                (r["metodo"], -int(r["rampa"]), int(r["replica"]))
                for r in csv.DictReader(f)
            ]
        self.assertEqual(len(jobs), 48)
        self.assertEqual(jobs, schedule())

    def test_episodio_sintetico(self):
        model = modello()
        client, server = socket.socketpair()
        ricevuti = []

        def rispondi():
            with server, server.makefile("rwb") as stream:
                for j in range(3):
                    r = json.loads(stream.readline())
                    ricevuti.append(r)
                    info = dict(
                        v170=True,
                        initial_yaw_correction_rad=-0.07749254408007468,
                        initial_forward_heading_yaw_deg=89.931,
                        lateral_offset_m=0.0,
                        max_lateral_offset_m=0.0,
                        copia_iniziale="iniziale_ppo",
                        episode_ramp_setting_deg=-8.0,
                        angolo_letto=0.1396,
                        leg_amplitude=0.45,
                        com_position=[0, j * 0.01, 0],
                        position=[0, j * 0.01, 0],
                        action_duration_s=0.2,
                        com_lateral_offset_m=0.0,
                        tilt_deg=0.0,
                        action_normalized=r.get("action"),
                        episode_elapsed_s=j * 0.2,
                        forward_progress_m=j * 0.01,
                        hybrid_front_contact_points=1,
                        hybrid_rear_contact_points=2,
                        is_success=j == 2,
                    )
                    rep = dict(
                        ok=True,
                        observation=[0.0] * 24,
                        reward=0.0,
                        terminated=j == 2,
                        truncated=False,
                        info=info,
                    )
                    stream.write((json.dumps(rep) + "\n").encode())
                    stream.flush()

        worker = threading.Thread(target=rispondi, daemon=True)
        worker.start()
        with patch("socket.create_connection", return_value=client) as conn:
            sim = make_env(demo=True)
            conn.assert_called_once_with(("127.0.0.1", 5009), timeout=15.0)
            try:
                with tempfile.TemporaryDirectory() as output:
                    file = esegui(sim, model, Path(output), attesa=0)
                    with file.open(encoding="utf-8") as f:
                        rows = list(csv.DictReader(f))
                    self.assertEqual(len(rows), 2)
                    self.assertEqual(rows[-1]["successo"], "1")
                    self.assertNotIn(None, rows[-1])
            finally:
                sim.close()
        worker.join(timeout=3)
        self.assertEqual([r["type"] for r in ricevuti], ["reset", "step", "step"])
        self.assertEqual(ricevuti[0]["slope_deg"], 8)
        self.assertTrue(ricevuti[0]["v170"])
        self.assertAlmostEqual(
            ricevuti[0]["start_yaw_correction_rad"],
            -0.07749254408007468,
        )
        for r in ricevuti[1:]:
            self.assertEqual(len(r["action"]), 4)
            self.assertTrue(all(-1 <= a <= 1 for a in r["action"]))

    def test_sterzo(self):
        from demo import Correzione

        for sign in (-1, 1):
            c = Correzione()
            for _ in range(7):
                self.assertEqual(c.aggiorna(sign * 0.13, 0, 0, 0), 0)
            self.assertAlmostEqual(c.aggiorna(sign * 0.13, 0, 0, 0), -sign * 0.066)
            for _ in range(20):
                self.assertLessEqual(abs(c.aggiorna(sign * 0.25, 0.8, 1, 0.5)), 0.22)
            self.assertEqual(c.aggiorna(0.2, 0.95, 1, 1), 0)
            self.assertEqual(c.aggiorna(0.2, 0.8, 0.9, 0.9), 0)

    def test_sotto_soglia_precedente(self):
        from demo import Correzione
        c = Correzione()
        for _ in range(8):
            c.aggiorna(0.02, 0, 0, 0)
        self.assertAlmostEqual(c.u, -0.012)
