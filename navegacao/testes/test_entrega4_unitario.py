from __future__ import annotations

import unittest
from typing import List

from pymavlink import mavutil

from navegacao.enlace.comandos import (
    TYPE_MASK_POSICAO_BODY,
    TYPE_MASK_VELOCIDADE_BODY,
    comandar_servo,
    enviar_posicao_offset_body,
    enviar_velocidade_body,
)
from navegacao.fsm.estado import Contexto, Resultado
from navegacao.fsm.estados.aproximar_alvo import AproximarAlvo


class _MockMav:
    def __init__(self):
        self.ned_cmds: List[tuple] = []
        self.servo_cmds: List[tuple] = []

    def set_position_target_local_ned_send(
        self, time_boot_ms, target_sys, target_comp, coord_frame, type_mask,
        x, y, z, vx, vy, vz, afx, afy, afz, yaw, yaw_rate
    ):
        self.ned_cmds.append((coord_frame, type_mask, x, y, z, vx, vy, vz))

    def command_long_send(self, target_sys, target_comp, command, confirmation, p1, p2, p3, p4, p5, p6, p7):
        if command == mavutil.mavlink.MAV_CMD_DO_SET_SERVO:
            self.servo_cmds.append((int(p1), int(p2)))


class _MockMaster:
    def __init__(self):
        self.target_system = 1
        self.target_component = 1
        self.mav = _MockMav()


class _MockLink:
    def __init__(self):
        self.master = _MockMaster()

    def enviar(self, fn):
        return fn(self.master)


class TestEntrega4CorpoControladorServo(unittest.TestCase):
    def test_mascaras_e_frames_body_ned(self):
        link = _MockLink()
        enviar_velocidade_body(link, 0.5, -0.2, -0.3)
        enviar_posicao_offset_body(link, 1.0, 2.0, -0.5)

        vel_cmd = link.master.mav.ned_cmds[0]
        pos_cmd = link.master.mav.ned_cmds[1]

        self.assertEqual(vel_cmd[0], mavutil.mavlink.MAV_FRAME_BODY_NED)
        self.assertEqual(vel_cmd[1], TYPE_MASK_VELOCIDADE_BODY)
        self.assertEqual(vel_cmd[1], 0b0000111111000111)
        self.assertEqual(vel_cmd[5:], (0.5, -0.2, -0.3))

        self.assertEqual(pos_cmd[0], mavutil.mavlink.MAV_FRAME_BODY_OFFSET_NED)
        self.assertEqual(pos_cmd[1], TYPE_MASK_POSICAO_BODY)
        self.assertEqual(pos_cmd[1], 0b0000111111111000)
        self.assertEqual(pos_cmd[2:5], (1.0, 2.0, -0.5))

    def test_controlador_zona_morta_e_saturacao(self):
        link = _MockLink()
        # Erro grande -> satura em v_max=0.5; erro lateral dentro da zona morta (0.03 < 0.05) -> vy=0.0
        ctx = Contexto(
            link=link,
            percepcao=lambda: {"estavel": True, "erro_frente": 5.0, "erro_lateral": 0.03},
        )
        est = AproximarAlvo(tolerancia=0.20, kp=0.5, v_max=0.5, zona_morta=0.05, timeout_s=5.0)
        est.on_enter(ctx)
        res = est.update(ctx, 0.1)
        self.assertEqual(res, Resultado.CONTINUA)
        vx, vy, vz = link.master.mav.ned_cmds[-1][5:]
        self.assertAlmostEqual(vx, 0.5, places=5)
        self.assertAlmostEqual(vy, 0.0, places=5)
        self.assertAlmostEqual(vz, 0.0, places=5)

    def test_controlador_ignora_estavel_false(self):
        link = _MockLink()
        ctx = Contexto(
            link=link,
            percepcao=lambda: {"estavel": False, "erro_frente": 2.0, "erro_lateral": -2.0},
        )
        est = AproximarAlvo(tolerancia=0.20, max_ciclos_perdido=5, timeout_s=5.0)
        est.on_enter(ctx)
        res = est.update(ctx, 0.1)
        self.assertEqual(res, Resultado.CONTINUA)
        # Deve comandar velocidade zero quando estavel=False
        self.assertEqual(link.master.mav.ned_cmds[-1][5:], (0.0, 0.0, 0.0))

    def test_comando_servo(self):
        link = _MockLink()
        comandar_servo(link, 9, 1900)
        self.assertEqual(link.master.mav.servo_cmds, [(9, 1900)])


if __name__ == "__main__":
    unittest.main()
