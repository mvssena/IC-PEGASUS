from __future__ import annotations

import logging
import time
from typing import Any, Optional, Tuple

from pymavlink import mavutil

from .preflight import pronto_para_armar

logger = logging.getLogger("navegacao.enlace.comandos")

# Máscaras SET_POSITION_TARGET_LOCAL_NED (bit 1 = ignorar campo)
TYPE_MASK_VELOCIDADE_BODY = 0b0000111111000111  # usa apenas vx, vy, vz
TYPE_MASK_POSICAO_BODY = 0b0000111111111000     # usa apenas x, y, z


def solicitar_telemetria(link: Any, taxa_hz: int = 4) -> None:
    """Solicita streams de telemetria ao ArduPilot (sob proteção de link._lock)."""
    intervalo_us = int(1_000_000 / max(taxa_hz, 1))
    mensagens = (
        mavutil.mavlink.MAVLINK_MSG_ID_GPS_RAW_INT,
        mavutil.mavlink.MAVLINK_MSG_ID_EKF_STATUS_REPORT,
        mavutil.mavlink.MAVLINK_MSG_ID_SYS_STATUS,
        mavutil.mavlink.MAVLINK_MSG_ID_GLOBAL_POSITION_INT,
        mavutil.mavlink.MAVLINK_MSG_ID_LOCAL_POSITION_NED,
        mavutil.mavlink.MAVLINK_MSG_ID_SERVO_OUTPUT_RAW,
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
    logger.debug("Telemetria solicitada a %d Hz.", taxa_hz)


def altitude_relativa(link: Any, max_idade_s: float = 2.0) -> Optional[float]:
    """Retorna altitude relativa em metros de GLOBAL_POSITION_INT se fresca, senão None."""
    if link.idade("GLOBAL_POSITION_INT") >= max_idade_s:
        return None
    pos = link.obter("GLOBAL_POSITION_INT")
    if pos is None:
        return None
    return float(pos.get("relative_alt", 0.0)) / 1000.0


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
      1. set_mode("GUIDED") -> confirmar pelo HEARTBEAT
      2. pronto_para_armar(link) -> se falhar, aborta e devolve motivo
      3. MAV_CMD_COMPONENT_ARM_DISARM (param1=1) sob link._lock
      4. confirmar pelo HEARTBEAT (MAV_MODE_FLAG_SAFETY_ARMED)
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
            1,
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
            0,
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


def enviar_velocidade_body(link: Any, vx: float, vy: float, vz: float = 0.0) -> None:
    """Envia velocidade em referencial de corpo NED (MAV_FRAME_BODY_NED = 8).

    Eixos NED de corpo: x = frente, y = direita, z = PARA BAIXO (positivo desce!).
    Reenvie a pelo menos 5 Hz enquanto o movimento estiver ativo.
    """
    logger.debug("BODY_NED vel: vx=%.3f vy=%.3f vz=%.3f", vx, vy, vz)
    link.enviar(
        lambda master: master.mav.set_position_target_local_ned_send(
            0,
            master.target_system,
            master.target_component,
            mavutil.mavlink.MAV_FRAME_BODY_NED,
            TYPE_MASK_VELOCIDADE_BODY,
            0.0,
            0.0,
            0.0,
            float(vx),
            float(vy),
            float(vz),
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
        )
    )


def enviar_posicao_offset_body(link: Any, dx: float, dy: float, dz: float = 0.0) -> None:
    """Envia deslocamento relativo em corpo NED (MAV_FRAME_BODY_OFFSET_NED = 9).

    Eixos NED de corpo: dx = frente, dy = direita, dz = PARA BAIXO (positivo desce!).
    """
    logger.debug("BODY_OFFSET_NED pos: dx=%.3f dy=%.3f dz=%.3f", dx, dy, dz)
    link.enviar(
        lambda master: master.mav.set_position_target_local_ned_send(
            0,
            master.target_system,
            master.target_component,
            mavutil.mavlink.MAV_FRAME_BODY_OFFSET_NED,
            TYPE_MASK_POSICAO_BODY,
            float(dx),
            float(dy),
            float(dz),
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
        )
    )


def comandar_servo(link: Any, canal: int, pwm: int) -> None:
    """Envia MAV_CMD_DO_SET_SERVO (param1=canal, param2=PWM) sob link._lock."""
    logger.debug("DO_SET_SERVO: canal=%d pwm=%d", canal, pwm)
    link.enviar(
        lambda master: master.mav.command_long_send(
            master.target_system,
            master.target_component,
            mavutil.mavlink.MAV_CMD_DO_SET_SERVO,
            0,
            int(canal),
            int(pwm),
            0,
            0,
            0,
            0,
            0,
        )
    )
