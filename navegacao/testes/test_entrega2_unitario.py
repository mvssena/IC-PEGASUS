from __future__ import annotations

import time
import unittest
from typing import Any, Dict, Optional

from navegacao.enlace.comandos import armar, definir_modo
from navegacao.enlace.preflight import EKF_POS_HORIZ_ABS, EKF_PRED_POS_HORIZ_ABS, pronto_para_armar


class _FakeMav:
    def __init__(self, master: "_FakeMaster"):
        self._master = master
        self.comandos = []

    def command_long_send(self, target_sys, target_comp, command, confirmation, p1, p2, p3, p4, p5, p6, p7):
        self.comandos.append((command, p1))
        if command == 400 and p1 == 1 and self._master.aceitar_arm:
            self._master.armado = True
        elif command == 400 and p1 == 0:
            self._master.armado = False


class _FakeMaster:
    def __init__(self):
        self.target_system = 1
        self.target_component = 1
        self.modo = "STABILIZE"
        self.armado = False
        self.aceitar_arm = True
        self.mav = _FakeMav(self)

    def mode_mapping(self):
        return {"STABILIZE": 0, "GUIDED": 4, "RTL": 6, "LAND": 9}

    def set_mode(self, mode_id: int):
        for nome, cid in self.mode_mapping().items():
            if cid == mode_id:
                self.modo = nome


class _FakeLink:
    def __init__(self):
        self.master = _FakeMaster()
        self.estado: Dict[str, Any] = {}
        self.eventos_statustext = []
        self._set_valido()

    def _set_valido(self):
        agora = time.time()
        self.estado["HEARTBEAT"] = (agora, {"custom_mode": 4, "base_mode": 0})
        self.estado["GPS_RAW_INT"] = (agora, {"fix_type": 3, "satellites_visible": 10, "eph": 120})
        self.estado["EKF_STATUS_REPORT"] = (agora, {"flags": EKF_POS_HORIZ_ABS | EKF_PRED_POS_HORIZ_ABS})
        self.estado["SYS_STATUS"] = (
            agora,
            {
                "onboard_control_sensors_present": 0x3F,
                "onboard_control_sensors_enabled": 0x3F,
                "onboard_control_sensors_health": 0x3F,
            },
        )

    def enviar(self, fn):
        return fn(self.master)

    def obter(self, tipo: str) -> Optional[Dict[str, Any]]:
        ent = self.estado.get(tipo)
        return dict(ent[1]) if ent else None

    def idade(self, tipo: str) -> float:
        ent = self.estado.get(tipo)
        if ent is None:
            return float("inf")
        return max(0.0, time.time() - ent[0])

    def modo_atual(self) -> str:
        return self.master.modo

    def esta_armado(self) -> bool:
        return self.master.armado


class TestEntrega2PreflightEComandos(unittest.TestCase):
    def test_preflight_aprovado_quando_tudo_valido(self):
        link = _FakeLink()
        ok, motivo = pronto_para_armar(link)
        self.assertTrue(ok, motivo)
        self.assertIn("Pronto", motivo)

    def test_recusa_fix_menor_que_3(self):
        link = _FakeLink()
        link.estado["GPS_RAW_INT"] = (time.time(), {"fix_type": 2, "satellites_visible": 10, "eph": 120})
        ok, motivo = pronto_para_armar(link)
        self.assertFalse(ok)
        self.assertIn("fix_type", motivo)

    def test_recusa_satelites_insuficientes(self):
        link = _FakeLink()
        link.estado["GPS_RAW_INT"] = (time.time(), {"fix_type": 3, "satellites_visible": 7, "eph": 120})
        ok, motivo = pronto_para_armar(link)
        self.assertFalse(ok)
        self.assertIn("satellites_visible", motivo)

    def test_recusa_eph_alto_ou_invalido(self):
        link = _FakeLink()
        link.estado["GPS_RAW_INT"] = (time.time(), {"fix_type": 3, "satellites_visible": 10, "eph": 180})
        ok, motivo = pronto_para_armar(link)
        self.assertFalse(ok)
        self.assertIn("eph", motivo)

        link.estado["GPS_RAW_INT"] = (time.time(), {"fix_type": 3, "satellites_visible": 10, "eph": 65535})
        ok2, _ = pronto_para_armar(link)
        self.assertFalse(ok2)

    def test_recusa_ekf_sem_flags(self):
        link = _FakeLink()
        link.estado["EKF_STATUS_REPORT"] = (time.time(), {"flags": EKF_POS_HORIZ_ABS})
        ok, motivo = pronto_para_armar(link)
        self.assertFalse(ok)
        self.assertIn("EKF_PRED_POS_HORIZ_ABS", motivo)

    def test_recusa_sensor_em_falha_no_sys_status(self):
        link = _FakeLink()
        link.estado["SYS_STATUS"] = (
            time.time(),
            {
                "onboard_control_sensors_present": 0x21,
                "onboard_control_sensors_enabled": 0x21,
                "onboard_control_sensors_health": 0x01,  # GPS (0x20) em falha
            },
        )
        ok, motivo = pronto_para_armar(link)
        self.assertFalse(ok)
        self.assertIn("GPS", motivo)

    def test_recusa_mensagem_antiga(self):
        link = _FakeLink()
        link.estado["GPS_RAW_INT"] = (time.time() - 3.0, {"fix_type": 3, "satellites_visible": 10, "eph": 100})
        ok, motivo = pronto_para_armar(link)
        self.assertFalse(ok)
        self.assertIn("expirada", motivo)

    def test_armar_recusa_sem_enviar_comando_quando_preflight_falha(self):
        link = _FakeLink()
        link.estado["GPS_RAW_INT"] = (time.time(), {"fix_type": 1, "satellites_visible": 4, "eph": 500})
        ok, motivo = armar(link, timeout_s=1.0)
        self.assertFalse(ok)
        self.assertIn("recusado", motivo.lower())
        self.assertEqual(link.master.mav.comandos, [])

    def test_armar_entra_em_guided_e_confirma_pelo_heartbeat(self):
        link = _FakeLink()
        ok, motivo = armar(link, timeout_s=2.0)
        self.assertTrue(ok, motivo)
        self.assertEqual(link.modo_atual(), "GUIDED")
        self.assertTrue(link.esta_armado())


if __name__ == "__main__":
    unittest.main()
