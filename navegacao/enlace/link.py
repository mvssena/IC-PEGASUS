from __future__ import annotations

import logging
import threading
import time
from typing import Any, Callable, Dict, Optional, Tuple

from pymavlink import mavutil

logger = logging.getLogger("navegacao.enlace.link")


class Link:
    """Enlace MAVLink robusto com três threads de responsabilidades separadas.

    Arquitetura (PT18796 — Entrega 1):
      - Thread heartbeat: envia HEARTBEAT a 1 Hz, nada mais.
      - Thread leitora: ÚNICA thread que chama recv_match(); atualiza self.estado.
      - Thread principal: lógica de missão; lê self.estado, nunca lê do socket.

    Regras não negociáveis:
      1. Todo envio MAVLink passa por self._lock (pymavlink não é thread-safe).
      2. Apenas a thread leitora chama self.master.recv_match().
      3. Toda entrada em self.estado carrega timestamp; use idade(tipo) antes de confiar.
    """

    def __init__(
        self,
        endpoint: str = "udp:127.0.0.1:14550",
        source_system: int = 255,
        heartbeat_hz: float = 1.0,
        timeout_conexao: float = 15.0,
        iniciar_heartbeat_thread: bool = True,
        master: Any = None,
    ) -> None:
        self.endpoint = endpoint
        self.source_system = source_system
        self._heartbeat_periodo = 1.0 / max(heartbeat_hz, 0.1)
        self._iniciar_heartbeat_thread = iniciar_heartbeat_thread

        self._lock = threading.Lock()          # protege todos os envios MAVLink
        self._estado_lock = threading.Lock()   # protege leitura/escrita do dicionário estado
        self.estado: Dict[str, Tuple[float, Dict[str, Any]]] = {}
        self.heartbeats_enviados: int = 0
        self.ultimo_heartbeat_enviado: Optional[float] = None
        self.eventos_statustext: list = []

        self._modo_anterior: Optional[str] = None
        self._armado_anterior: Optional[bool] = None
        self._rodando = False

        if master is not None:
            self.master = master
        else:
            logger.info("Conectando ao enlace MAVLink em %s (source_system=%d)...", endpoint, source_system)
            self.master = mavutil.mavlink_connection(endpoint, source_system=source_system)
            hb = self.master.wait_heartbeat(timeout=timeout_conexao)
            if hb is None:
                raise TimeoutError(f"Sem HEARTBEAT da controladora em {endpoint} após {timeout_conexao:.1f}s")
            logger.info(
                "HEARTBEAT recebido! target_system=%s target_component=%s",
                getattr(self.master, "target_system", "?"),
                getattr(self.master, "target_component", "?"),
            )

        self._rodando = True
        self._thread_leitora = threading.Thread(
            target=self._loop_leitor, name="Link-Leitor", daemon=True
        )
        self._thread_leitora.start()

        self._thread_heartbeat: Optional[threading.Thread] = None
        if self._iniciar_heartbeat_thread:
            self._thread_heartbeat = threading.Thread(
                target=self._loop_heartbeat, name="Link-Heartbeat", daemon=True
            )
            self._thread_heartbeat.start()
            logger.info("Thread de heartbeat dedicada iniciada (%.2f Hz).", heartbeat_hz)
        else:
            logger.warning(
                "Thread de heartbeat dedicada DESATIVADA (modo controle negativo / envio manual na thread principal)."
            )

    def enviar(self, fn: Callable[[Any], Any]) -> Any:
        """Executa um envio MAVLink sob proteção de self._lock."""
        with self._lock:
            return fn(self.master)

    def enviar_heartbeat(self) -> None:
        """Envia um único HEARTBEAT protegido por self._lock."""
        with self._lock:
            self.master.mav.heartbeat_send(
                mavutil.mavlink.MAV_TYPE_ONBOARD_CONTROLLER,
                mavutil.mavlink.MAV_AUTOPILOT_INVALID,
                0,
                0,
                0,
            )
            self.heartbeats_enviados += 1
            self.ultimo_heartbeat_enviado = time.time()
            count = self.heartbeats_enviados
        logger.debug("HEARTBEAT #%d enviado (sysid=%d).", count, self.source_system)

    def _loop_heartbeat(self) -> None:
        while self._rodando:
            inicio = time.monotonic()
            try:
                self.enviar_heartbeat()
            except Exception as exc:
                logger.error("Erro ao enviar HEARTBEAT: %s", exc)
            restante = self._heartbeat_periodo - (time.monotonic() - inicio)
            if restante > 0:
                time.sleep(restante)

    def _loop_leitor(self) -> None:
        while self._rodando:
            try:
                msg = self.master.recv_match(blocking=True, timeout=1.0)
            except Exception as exc:
                if self._rodando:
                    logger.error("Erro em recv_match(): %s", exc)
                continue

            if not msg:
                continue

            tipo = msg.get_type()
            if tipo == "BAD_DATA":
                continue

            agora = time.time()
            dados = msg.to_dict()
            with self._estado_lock:
                self.estado[tipo] = (agora, dados)

            self._processar_eventos(tipo, dados, agora)

    def _processar_eventos(self, tipo: str, dados: Dict[str, Any], ts: float) -> None:
        if tipo == "STATUSTEXT":
            texto = str(dados.get("text", "")).strip()
            severidade = dados.get("severity", -1)
            self.eventos_statustext.append((ts, severidade, texto))
            if "failsafe" in texto.lower() or "gcs" in texto.lower():
                logger.warning("[STATUSTEXT sev=%s] %s", severidade, texto)
            else:
                logger.info("[STATUSTEXT sev=%s] %s", severidade, texto)
        elif tipo == "HEARTBEAT":
            # Ignora heartbeats que não sejam da controladora (ex.: outra GCS)
            if dados.get("autopilot") == mavutil.mavlink.MAV_AUTOPILOT_INVALID:
                return
            armado = bool(dados.get("base_mode", 0) & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
            modo = self._decodificar_modo(dados.get("custom_mode"))
            if modo != self._modo_anterior:
                logger.info("Mudança de modo da aeronave: %s -> %s", self._modo_anterior, modo)
                self._modo_anterior = modo
            if armado != self._armado_anterior:
                logger.info("Estado de armamento: %s -> %s", self._armado_anterior, "ARMADO" if armado else "DESARMADO")
                self._armado_anterior = armado

    def _decodificar_modo(self, custom_mode: Optional[int]) -> str:
        if custom_mode is None:
            return "DESCONHECIDO"
        try:
            mapping = self.master.mode_mapping()
            if isinstance(mapping, dict):
                for nome, codigo in mapping.items():
                    if codigo == custom_mode:
                        return str(nome)
        except Exception:
            pass
        return f"MODO_{custom_mode}"

    def obter(self, tipo: str) -> Optional[Dict[str, Any]]:
        """Retorna cópia do dicionário da última mensagem recebida do tipo informado, ou None."""
        with self._estado_lock:
            entrada = self.estado.get(tipo)
            if entrada is None:
                return None
            return dict(entrada[1])

    def idade(self, tipo: str) -> float:
        """Retorna a idade em segundos da última mensagem do tipo informado (inf se nunca recebida)."""
        with self._estado_lock:
            entrada = self.estado.get(tipo)
            if entrada is None:
                return float("inf")
            ts, _ = entrada
        return max(0.0, time.time() - ts)

    def modo_atual(self) -> str:
        hb = self.obter("HEARTBEAT")
        if hb is None:
            return "DESCONHECIDO"
        return self._decodificar_modo(hb.get("custom_mode"))

    def esta_armado(self) -> bool:
        hb = self.obter("HEARTBEAT")
        if hb is None:
            return False
        return bool(hb.get("base_mode", 0) & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)

    def fechar(self) -> None:
        """Encerra as threads de forma limpa e fecha a conexão MAVLink."""
        if not self._rodando:
            return
        logger.info("Encerrando Link MAVLink...")
        self._rodando = False
        if self._thread_heartbeat is not None and self._thread_heartbeat.is_alive():
            self._thread_heartbeat.join(timeout=2.0)
        if self._thread_leitora.is_alive():
            self._thread_leitora.join(timeout=2.0)
        try:
            with self._lock:
                self.master.close()
        except Exception:
            pass
        logger.info("Link MAVLink encerrado.")

    close = fechar
