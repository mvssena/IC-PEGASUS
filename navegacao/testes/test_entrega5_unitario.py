from __future__ import annotations

import time
import unittest
from typing import Any, Dict

from navegacao.enlace.preflight import EKF_POS_HORIZ_ABS, EKF_PRED_POS_HORIZ_ABS
from navegacao.fsm.estado import Contexto, Resultado
from navegacao.missoes.missao_busca import montar_missao_busca
from navegacao.percepcao_mock.mock import PercepcaoMock


class _FakeMav:
    def __init__(self, master: "_FakeMaster"):
        self._master = master

    def command_long_send(self, target_sys, target_comp, command, confirmation, p1, p2, p3, p4, p5, p6, p7):
        if command == 400:
            self._master.armado = (p1 == 1)

    def set_position_target_local_ned_send(self, *args, **kwargs):
        pass


class _FakeMaster:
    def __init__(self):
        self.target_system = 1
        self.target_component = 1
        self.modo = "GUIDED"
        self.armado = True
        self.mav = _FakeMav(self)

    def mode_mapping(self):
        return {"STABILIZE": 0, "GUIDED": 4, "RTL": 6, "LAND": 9}

    def set_mode(self, mode_id: int):
        for nome, cid in self.mode_mapping().items():
            if cid == mode_id:
                self.modo = nome
                if nome == "LAND":
                    self.armado = False


class _FakeLink:
    def __init__(self):
        self.master = _FakeMaster()
        self.eventos_statustext = []
        agora = time.time()
        self.estado: Dict[str, Any] = {
            "HEARTBEAT": (agora, {"custom_mode": 4, "base_mode": 128}),
            "GPS_RAW_INT": (agora, {"fix_type": 3, "satellites_visible": 10, "eph": 110}),
            "EKF_STATUS_REPORT": (agora, {"flags": EKF_POS_HORIZ_ABS | EKF_PRED_POS_HORIZ_ABS}),
            "SYS_STATUS": (
                agora,
                {
                    "onboard_control_sensors_present": 0x3F,
                    "onboard_control_sensors_enabled": 0x3F,
                    "onboard_control_sensors_health": 0x3F,
                },
            ),
            "GLOBAL_POSITION_INT": (agora, {"relative_alt": 3000}),
            "SERVO_OUTPUT_RAW": (agora, {"servo9_raw": 1900}),
        }

    def enviar(self, fn):
        return fn(self.master)

    def obter(self, tipo: str):
        if tipo == "GLOBAL_POSITION_INT" and self.master.modo == "LAND":
            return {"relative_alt": 0}
        ent = self.estado.get(tipo)
        return dict(ent[1]) if ent else None

    def idade(self, tipo: str) -> float:
        return 0.05 if tipo in self.estado else float("inf")

    def modo_atual(self) -> str:
        return self.master.modo

    def esta_armado(self) -> bool:
        return self.master.armado


class TestEntrega5MissaoCompleta(unittest.TestCase):
    def _rodar_cenario(self, cenario: str):
        link = _FakeLink()
        mock = PercepcaoMock(
            cenario=cenario,
            tempo_aparecer_s=0.1,
            tempo_convergir_s=0.2,
            tempo_sumir_apos_achar_s=0.1,
            seed=7,
        )
        maquina = montar_missao_busca(
            altura_m=3.0,
            timeout_decolar_s=3.0,
            timeout_busca_s=0.5,
            timeout_aproximar_s=2.0,
            timeout_liberar_s=2.0,
            timeout_pousar_s=3.0,
            freq_hz=30.0,
        )
        # Acelera tempos internos para teste unitário rápido
        maquina.estado_inicial.estavel_s = 0.05
        ctx = Contexto(link=link, percepcao=mock)
        final = maquina.executar(ctx)
        return maquina, ctx, mock, final

    def test_cenario_normal_completa_todos_estados(self):
        maquina, ctx, _, (ultimo, res) = self._rodar_cenario("normal")
        estados = [h[0] for h in maquina.historico]
        self.assertEqual(estados, ["decolar", "buscar_serpentina", "aproximar_alvo", "liberar_carga", "pousar"])
        self.assertIn("carga_liberada", ctx.dados)
        self.assertEqual((ultimo, res), ("pousar", Resultado.SUCESSO))

    def test_cenario_alvo_nunca_aparece_da_timeout_e_pousa(self):
        maquina, ctx, _, (ultimo, res) = self._rodar_cenario("alvo_nunca_aparece")
        self.assertEqual([(h[0], h[1]) for h in maquina.historico], [
            ("decolar", Resultado.SUCESSO),
            ("buscar_serpentina", Resultado.TIMEOUT),
            ("pousar", Resultado.SUCESSO),
        ])
        self.assertNotIn("carga_liberada", ctx.dados)
        self.assertEqual((ultimo, res), ("pousar", Resultado.SUCESSO))

    def test_cenario_alvo_some_aproximacao_da_falha_e_pousa(self):
        maquina, ctx, _, (ultimo, res) = self._rodar_cenario("alvo_some_aproximacao")
        self.assertEqual([(h[0], h[1]) for h in maquina.historico], [
            ("decolar", Resultado.SUCESSO),
            ("buscar_serpentina", Resultado.SUCESSO),
            ("aproximar_alvo", Resultado.FALHA),
            ("pousar", Resultado.SUCESSO),
        ])
        self.assertNotIn("carga_liberada", ctx.dados)
        self.assertEqual((ultimo, res), ("pousar", Resultado.SUCESSO))

    def test_cenario_sempre_instavel_ignora_e_pousa_por_timeout(self):
        maquina, ctx, _, (ultimo, res) = self._rodar_cenario("sempre_instavel")
        self.assertEqual([(h[0], h[1]) for h in maquina.historico], [
            ("decolar", Resultado.SUCESSO),
            ("buscar_serpentina", Resultado.TIMEOUT),
            ("pousar", Resultado.SUCESSO),
        ])
        self.assertNotIn("carga_liberada", ctx.dados)
        self.assertEqual((ultimo, res), ("pousar", Resultado.SUCESSO))

    def test_cenario_perda_10_porcento_tolera_e_conclui_missao(self):
        maquina, ctx, _, (ultimo, res) = self._rodar_cenario("perda_10_porcento")
        estados = [h[0] for h in maquina.historico]
        self.assertEqual(estados, ["decolar", "buscar_serpentina", "aproximar_alvo", "liberar_carga", "pousar"])
        self.assertIn("carga_liberada", ctx.dados)
        self.assertEqual((ultimo, res), ("pousar", Resultado.SUCESSO))


if __name__ == "__main__":
    unittest.main()
