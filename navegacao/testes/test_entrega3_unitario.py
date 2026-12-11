from __future__ import annotations

import time
import unittest
from typing import Any, Dict, List, Optional

from navegacao.enlace.preflight import EKF_POS_HORIZ_ABS, EKF_PRED_POS_HORIZ_ABS
from navegacao.fsm.estado import Contexto, Estado, Resultado
from navegacao.fsm.estados import (
    AproximarAlvo,
    BuscarSerpentina,
    Decolar,
    DeslocarBody,
    LiberarCarga,
    Pousar,
)
from navegacao.fsm.maquina import Maquina


class _FakeMav:
    def __init__(self, master: "_FakeMaster"):
        self._master = master
        self.vel_cmds: List[tuple] = []
        self.servo_cmds: List[tuple] = []
        self.takeoff_alt: Optional[float] = None

    def command_long_send(self, target_sys, target_comp, command, confirmation, p1, p2, p3, p4, p5, p6, p7):
        if command == 400:
            self._master.armado = (p1 == 1)
        elif command == 22:
            self.takeoff_alt = p7
        elif command == 183:  # MAV_CMD_DO_SET_SERVO
            self.servo_cmds.append((int(p1), int(p2)))

    def set_position_target_local_ned_send(
        self, time_boot_ms, target_sys, target_comp, coord_frame, type_mask,
        x, y, z, vx, vy, vz, afx, afy, afz, yaw, yaw_rate
    ):
        self.vel_cmds.append((coord_frame, type_mask, vx, vy, vz))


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


class _FakeLink:
    def __init__(self):
        self.master = _FakeMaster()
        self.estado: Dict[str, Any] = {}
        self.eventos_statustext = []
        agora = time.time()
        self.estado["HEARTBEAT"] = (agora, {"custom_mode": 4, "base_mode": 128})
        self.estado["GPS_RAW_INT"] = (agora, {"fix_type": 3, "satellites_visible": 10, "eph": 110})
        self.estado["EKF_STATUS_REPORT"] = (agora, {"flags": EKF_POS_HORIZ_ABS | EKF_PRED_POS_HORIZ_ABS})
        self.estado["SYS_STATUS"] = (
            agora,
            {
                "onboard_control_sensors_present": 0x3F,
                "onboard_control_sensors_enabled": 0x3F,
                "onboard_control_sensors_health": 0x3F,
            },
        )
        self.estado["GLOBAL_POSITION_INT"] = (agora, {"relative_alt": 3000})

    def enviar(self, fn):
        return fn(self.master)

    def obter(self, tipo: str):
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


class _EstadoLento(Estado):
    nome = "lento"

    def update(self, ctx: Contexto, dt: float) -> Resultado:
        return Resultado.CONTINUA


class _EstadoSimples(Estado):
    def __init__(self, nome: str, resultado: Resultado, timeout_s: float = 2.0):
        self.nome = nome
        super().__init__(timeout_s=timeout_s)
        self._res = resultado

    def update(self, ctx: Contexto, dt: float) -> Resultado:
        return self._res


class TestEntrega3FSM(unittest.TestCase):
    def test_timeout_obrigatorio(self):
        with self.assertRaises(ValueError):
            _EstadoLento(timeout_s=0)
        with self.assertRaises(ValueError):
            _EstadoLento(timeout_s=-5)

    def test_maquina_forca_timeout(self):
        ctx = Contexto(link=_FakeLink())
        m = Maquina(estado_inicial=_EstadoLento(timeout_s=0.15), transicoes={}, freq_hz=20.0)
        nome, res = m.executar(ctx)
        self.assertEqual(nome, "lento")
        self.assertEqual(res, Resultado.TIMEOUT)

    def test_maquina_transicoes_desacopladas(self):
        e1 = _EstadoSimples("etapa_a", Resultado.SUCESSO)
        e2 = _EstadoSimples("etapa_b", Resultado.SUCESSO)
        m = Maquina(
            estado_inicial=e1,
            transicoes={
                ("etapa_a", Resultado.SUCESSO): e2,
                ("etapa_b", Resultado.SUCESSO): None,
            },
            freq_hz=20.0,
        )
        nome, res = m.executar(Contexto(link=_FakeLink()))
        self.assertEqual((nome, res), ("etapa_b", Resultado.SUCESSO))
        self.assertEqual(len(m.historico), 2)

    def test_estado_decolar(self):
        link = _FakeLink()
        link.estado["GLOBAL_POSITION_INT"] = (time.time(), {"relative_alt": 2950})
        est = Decolar(altura=3.0, timeout_s=2.0, estavel_s=0.1)
        m = Maquina(estado_inicial=est, transicoes={}, freq_hz=20.0)
        _, res = m.executar(Contexto(link=link))
        self.assertEqual(res, Resultado.SUCESSO)
        self.assertEqual(link.master.mav.takeoff_alt, 3.0)

    def test_estado_deslocar_body(self):
        link = _FakeLink()
        est = DeslocarBody(dx=0.4, dy=0.0, dz=0.0, velocidade=1.0, tolerancia=0.1, timeout_s=2.0)
        m = Maquina(estado_inicial=est, transicoes={}, freq_hz=20.0)
        _, res = m.executar(Contexto(link=link))
        self.assertEqual(res, Resultado.SUCESSO)
        self.assertGreater(len(link.master.mav.vel_cmds), 1)
        # Último comando zera velocidade
        self.assertEqual(link.master.mav.vel_cmds[-1][2:], (0.0, 0.0, 0.0))

    def test_estado_buscar_serpentina_encontra_alvo_estavel(self):
        link = _FakeLink()
        chamadas = {"n": 0}

        def perc():
            chamadas["n"] += 1
            if chamadas["n"] < 3:
                return {"target_id": "ALVO_01", "estavel": False}
            return {"target_id": "ALVO_01", "estavel": True, "erro_frente": 0.2, "erro_lateral": 0.1}

        ctx = Contexto(link=link, percepcao=perc)
        est = BuscarSerpentina(largura=2.0, passo=1.0, alvo="ALVO_01", timeout_s=2.0)
        _, res = Maquina(est, {}, freq_hz=20.0).executar(ctx)
        self.assertEqual(res, Resultado.SUCESSO)
        self.assertIn("alvo_encontrado", ctx.dados)

    def test_estado_aproximar_alvo_sucesso_e_falha_perda(self):
        link = _FakeLink()
        # Sucesso: erro dentro da tolerância por 3 quadros seguidos
        ctx_ok = Contexto(
            link=link,
            percepcao=lambda: {"estavel": True, "erro_frente": 0.05, "erro_lateral": -0.04},
        )
        est_ok = AproximarAlvo(tolerancia=0.20, quadros_seguidos=3, timeout_s=2.0)
        _, res_ok = Maquina(est_ok, {}, freq_hz=20.0).executar(ctx_ok)
        self.assertEqual(res_ok, Resultado.SUCESSO)

        # Falha: alvo perdido por mais de 3 ciclos
        ctx_fail = Contexto(link=link, percepcao=lambda: None)
        est_fail = AproximarAlvo(tolerancia=0.20, max_ciclos_perdido=3, timeout_s=2.0)
        _, res_fail = Maquina(est_fail, {}, freq_hz=20.0).executar(ctx_fail)
        self.assertEqual(res_fail, Resultado.FALHA)

    def test_estado_liberar_carga(self):
        link = _FakeLink()
        link.estado["SERVO_OUTPUT_RAW"] = (time.time(), {"servo9_raw": 1900})
        ctx = Contexto(link=link)
        est = LiberarCarga(canal=9, pwm=1900, tempo_acionamento_s=0.1, timeout_s=2.0)
        _, res = Maquina(est, {}, freq_hz=20.0).executar(ctx)
        self.assertEqual(res, Resultado.SUCESSO)
        self.assertEqual(link.master.mav.servo_cmds, [(9, 1900)])
        self.assertTrue(ctx.dados["carga_liberada"]["confirmado_servo_raw"])

    def test_estado_pousar(self):
        link = _FakeLink()
        link.master.armado = False
        link.estado["GLOBAL_POSITION_INT"] = (time.time(), {"relative_alt": 50})
        est = Pousar(timeout_s=2.0)
        _, res = Maquina(est, {}, freq_hz=20.0).executar(Contexto(link=link))
        self.assertEqual(res, Resultado.SUCESSO)
        self.assertEqual(link.modo_atual(), "LAND")


if __name__ == "__main__":
    unittest.main()
