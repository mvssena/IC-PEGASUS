from __future__ import annotations

import logging
import time
from typing import Any, Tuple

from pymavlink import mavutil

from .preflight import pronto_para_armar

logger = logging.getLogger("navegacao.enlace.comandos")


def solicitar_telemetria(link: Any, taxa_hz: int = 4) -> None:
    """Solicita streams de telemetria ao ArduPilot (sob proteção de link._lock)."""
    intervalo_us = int(1_000_000 / max(taxa_hz, 1))
    mensagens = (
        mavutil.mavlink.MAVLINK_MSG_ID_GPS_RAW_INT,
        mavutil.mavlink.MAVLINK_MSG_ID_EKF_STATUS_REPORT,
        mavutil.mavlink.MAVLINK_MSG_ID_SYS_STATUS,
        mavutil.mavlink.MAVLINK_MSG_ID_GLOBAL_POSITION_INT,
    )

    def _enviar(master: Any) -> None:
        master.mav.request_data_stream_send(
            master.target_system,
            master.target_component,
            mavutil.mavlink.MAV_DATA_STREAM_ALL,
            taxa_hz,
            1,
        )
        for msg_id in mensagens:
            master.mav.command_long_send(
                master.target_system,
                master.target_component,
                mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
                0,
                msg_id,
                intervalo_us,
                0,
                0,
                0,
                0,
                0,
            )

    link.enviar(_enviar)
    logger.debug("Telemetria solicitada a %d Hz (GPS_RAW_INT, EKF_STATUS_REPORT, SYS_STATUS, GLOBAL_POSITION_INT).", taxa_hz)


def definir_modo(link: Any, modo: str = "GUIDED", timeout_s: float = 10.0) -> Tuple[bool, str]:
    """Altera o modo de voo e confirma pelo HEARTBEAT (custom_mode)."""
    mapping = link.master.mode_mapping()
    if not isinstance(mapping, dict) or modo not in mapping:
        motivo = f"Modo '{modo}' não encontrado no mode_mapping da controladora."
        logger.error(motivo)
        return False, motivo

    mode_id = mapping[modo]
    logger.info("Solicitando mudança de modo para %s (id=%s)...", modo, mode_id)
    link.enviar(lambda master: master.set_mode(mode_id))

    inicio = time.monotonic()
    while time.monotonic() - inicio < timeout_s:
        if link.modo_atual() == modo and link.idade("HEARTBEAT") < 2.0:
            logger.info("Modo %s CONFIRMADO pelo HEARTBEAT.", modo)
            return True, f"Modo {modo} confirmado"
        time.sleep(0.1)

    motivo = f"Timeout ({timeout_s:.1f}s) aguardando confirmação do modo {modo} (atual={link.modo_atual()})."
    logger.error(motivo)
    return False, motivo


def armar(
    link: Any,
    timeout_s: float = 10.0,
    max_idade_s: float = 2.0,
) -> Tuple[bool, str]:
    """Sequência segura de armamento (PT18796 — Entrega 2):

      1. set_mode("GUIDED") -> confirmar pelo HEARTBEAT (custom_mode)
      2. pronto_para_armar(link) -> se falhar, aborta e devolve motivo
      3. MAV_CMD_COMPONENT_ARM_DISARM (param1=1) sob link._lock
      4. confirmar pelo HEARTBEAT (base_mode & MAV_MODE_FLAG_SAFETY_ARMED)
    """
    ok_modo, msg_modo = definir_modo(link, "GUIDED", timeout_s=timeout_s)
    if not ok_modo:
        return False, f"Falha ao entrar em GUIDED: {msg_modo}"

    aprovado, motivo_preflight = pronto_para_armar(link, max_idade_s=max_idade_s)
    if not aprovado:
        logger.error("ARMAMENTO ABORTADO pelo preflight: %s", motivo_preflight)
        return False, f"Armamento recusado: {motivo_preflight}"

    idx_statustext_antes = len(getattr(link, "eventos_statustext", []))
    logger.info("Preflight aprovado. Enviando MAV_CMD_COMPONENT_ARM_DISARM (ARM)...")
    link.enviar(
        lambda master: master.mav.command_long_send(
            master.target_system,
            master.target_component,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            0,
            1,  # 1 = armar
            0,
            0,
            0,
            0,
            0,
            0,
        )
    )

    inicio = time.monotonic()
    while time.monotonic() - inicio < timeout_s:
        if link.esta_armado() and link.idade("HEARTBEAT") < 2.0:
            logger.info("ARMAMENTO CONFIRMADO pelo HEARTBEAT (MAV_MODE_FLAG_SAFETY_ARMED).")
            return True, "Aeronave armada e confirmada em GUIDED"
        time.sleep(0.1)

    eventos_novos = getattr(link, "eventos_statustext", [])[idx_statustext_antes:]
    recusas = [txt for _, _, txt in eventos_novos if "prearm" in txt.lower() or "arm" in txt.lower()]
    detalhe = f" | STATUSTEXT: {'; '.join(recusas)}" if recusas else ""
    motivo = f"Timeout ({timeout_s:.1f}s) aguardando confirmação de armamento pelo HEARTBEAT{detalhe}"
    logger.error(motivo)
    return False, motivo


def desarmar(link: Any, timeout_s: float = 10.0) -> Tuple[bool, str]:
    """Envia comando de desarme e confirma pelo HEARTBEAT."""
    logger.info("Enviando MAV_CMD_COMPONENT_ARM_DISARM (DISARM)...")
    link.enviar(
        lambda master: master.mav.command_long_send(
            master.target_system,
            master.target_component,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            0,
            0,  # 0 = desarmar
            0,
            0,
            0,
            0,
            0,
            0,
        )
    )
    inicio = time.monotonic()
    while time.monotonic() - inicio < timeout_s:
        if not link.esta_armado() and link.idade("HEARTBEAT") < 2.0:
            logger.info("DESARME CONFIRMADO pelo HEARTBEAT.")
            return True, "Aeronave desarmada"
        time.sleep(0.1)
    motivo = f"Timeout ({timeout_s:.1f}s) aguardando confirmação de desarme pelo HEARTBEAT."
    logger.error(motivo)
    return False, motivo


def decolar(link: Any, altura_m: float) -> None:
    """Envia MAV_CMD_NAV_TAKEOFF para altura_m (sob proteção de link._lock)."""
    logger.info("Enviando MAV_CMD_NAV_TAKEOFF para %.2f m...", altura_m)
    link.enviar(
        lambda master: master.mav.command_long_send(
            master.target_system,
            master.target_component,
            mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
            0,
            0,
            0,
            0,
            0,
            0,
            0,
            float(altura_m),
        )
    )
