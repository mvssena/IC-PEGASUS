from __future__ import annotations

import threading
import time
import unittest
from queue import Empty, Queue

from navegacao.enlace.link import Link


class _FakeMsg:
    def __init__(self, msg_type: str, data: dict):
        self._type = msg_type
        self._data = data

    def get_type(self) -> str:
        return self._type

    def to_dict(self) -> dict:
        return dict(self._data)


class _FakeMav:
    def __init__(self):
        self.heartbeats = []
        self._in_send = False
        self.concurrent_violation = False

    def heartbeat_send(self, mav_type, autopilot, base_mode, custom_mode, system_status):
        if self._in_send:
            self.concurrent_violation = True
        self._in_send = True
        try:
            self.heartbeats.append((time.monotonic(), threading.current_thread().name, mav_type, autopilot))
            time.sleep(0.005)
        finally:
            self._in_send = False


class _FakeMaster:
    def __init__(self):
        self.mav = _FakeMav()
        self.target_system = 1
        self.target_component = 1
        self._queue: Queue = Queue()
        self.recv_threads = set()
        self.closed = False

    def push_msg(self, msg_type: str, data: dict) -> None:
        self._queue.put(_FakeMsg(msg_type, data))

    def recv_match(self, blocking: bool = True, timeout: float = 1.0):
        self.recv_threads.add(threading.current_thread().name)
        try:
            return self._queue.get(block=blocking, timeout=min(timeout, 0.05))
        except Empty:
            return None

    def mode_mapping(self):
        return {"STABILIZE": 0, "GUIDED": 4, "RTL": 6, "LAND": 9}

    def close(self):
        self.closed = True


class TestLinkEntrega1(unittest.TestCase):
    def test_heartbeat_em_thread_dedicada_continua_durante_bloqueio(self):
        master = _FakeMaster()
        link = Link(master=master, heartbeat_hz=10.0, iniciar_heartbeat_thread=True)
        try:
            time.sleep(0.15)
            antes = link.heartbeats_enviados
            # Simula bloqueio do laço principal
            time.sleep(0.35)
            depois = link.heartbeats_enviados
            self.assertGreaterEqual(depois - antes, 2)
            self.assertFalse(master.mav.concurrent_violation)
            threads_hb = {entry[1] for entry in master.mav.heartbeats}
            self.assertEqual(threads_hb, {"Link-Heartbeat"})
        finally:
            link.fechar()

    def test_modo_bloqueante_para_heartbeats_durante_bloqueio(self):
        master = _FakeMaster()
        link = Link(master=master, heartbeat_hz=10.0, iniciar_heartbeat_thread=False)
        try:
            link.enviar_heartbeat()
            antes = link.heartbeats_enviados
            time.sleep(0.25)
            depois = link.heartbeats_enviados
            self.assertEqual(depois, antes)
        finally:
            link.fechar()

    def test_unica_thread_leitora_e_idade_da_telemetria(self):
        master = _FakeMaster()
        link = Link(master=master, heartbeat_hz=5.0, iniciar_heartbeat_thread=True)
        try:
            self.assertEqual(link.idade("GPS_RAW_INT"), float("inf"))
            master.push_msg("GPS_RAW_INT", {"fix_type": 3, "satellites_visible": 12, "eph": 110})
            master.push_msg("HEARTBEAT", {"autopilot": 3, "base_mode": 128, "custom_mode": 4})
            time.sleep(0.12)
            gps = link.obter("GPS_RAW_INT")
            self.assertIsNotNone(gps)
            self.assertEqual(gps["satellites_visible"], 12)
            self.assertLess(link.idade("GPS_RAW_INT"), 1.0)
            self.assertEqual(link.modo_atual(), "GUIDED")
            self.assertTrue(link.esta_armado())
            self.assertEqual(master.recv_threads, {"Link-Leitor"})
        finally:
            link.fechar()


if __name__ == "__main__":
    unittest.main()
