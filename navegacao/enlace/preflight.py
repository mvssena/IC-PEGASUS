from __future__ import annotations

import logging
from typing import Any, List, Tuple

from pymavlink import mavutil

logger = logging.getLogger("navegacao.enlace.preflight")

EKF_POS_HORIZ_ABS = getattr(mavutil.mavlink, "EKF_POS_HORIZ_ABS", 0x08)
EKF_PRED_POS_HORIZ_ABS = getattr(mavutil.mavlink, "EKF_PRED_POS_HORIZ_ABS", 0x100)

_SENSORES_NOMES = {
    0x01: "3D_GYRO",
    0x02: "3D_ACCEL",
    0x04: "3D_MAG",
    0x08: "ABS_PRESSURE",
    0x10: "DIFF_PRESSURE",
    0x20: "GPS",
    0x40: "OPTICAL_FLOW",
    0x80: "VISION_POS",
    0x100: "LASER_POS",
    0x200: "EXT_GROUND_TRUTH",
    0x400: "ANGULAR_RATE_CTRL",
    0x800: "ATTITUDE_STAB",
    0x1000: "YAW_POS",
    0x2000: "Z_ALT_CTRL",
    0x4000: "XY_POS_CTRL",
    0x8000: "MOTOR_OUTPUTS",
    0x10000: "RC_RECEIVER",
    0x20000: "3D_GYRO2",
    0x40000: "3D_ACCEL2",
    0x80000: "3D_MAG2",
    0x100000: "GEOFENCE",
    0x200000: "AHRS",
    0x400000: "TERRAIN",
    0x800000: "REVERSE_MOTOR",
    0x1000000: "LOGGING",
    0x2000000: "BATTERY",
    0x4000000: "PROXIMITY",
    0x8000000: "SATCOM",
    0x10000000: "PREARM_CHECK",
}


def _descrever_sensores(mascara: int) -> str:
    nomes: List[str] = []
    for bit, nome in _SENSORES_NOMES.items():
        if mascara & bit:
            nomes.append(nome)
    if not nomes:
        return f"0x{mascara:x}"
    return ", ".join(nomes)


def pronto_para_armar(
    link: Any,
    max_idade_s: float = 2.0,
    min_fix: int = 3,
    min_satelites: int = 8,
    max_eph_cm: int = 150,
) -> Tuple[bool, str]:
    """Verifica prontidão explícita para armamento (PT18796 — Entrega 2).

    Critérios obrigatórios:
      - GPS_RAW_INT (idade < max_idade_s):
          * fix_type >= 3 (fix 3D)
          * satellites_visible >= 8
          * eph <= 150 (em cm; 150 ≈ HDOP 1.5; 65535 = inválido)
      - EKF_STATUS_REPORT (idade < max_idade_s):
          * flags contendo EKF_POS_HORIZ_ABS e EKF_PRED_POS_HORIZ_ABS
      - SYS_STATUS (idade < max_idade_s):
          * sem sensores presentes e habilitados em estado de falha

    Retorna (aprovado, motivo_legivel).
    """
    # 1. Checagem de idade e presença de cada mensagem obrigatória
    for tipo in ("GPS_RAW_INT", "EKF_STATUS_REPORT", "SYS_STATUS"):
        msg = link.obter(tipo)
        idade = link.idade(tipo)
        if msg is None:
            motivo = f"{tipo} ausente (nenhuma mensagem recebida)"
            logger.warning("[PREFLIGHT REPROVADO] %s", motivo)
            return False, motivo
        if idade >= max_idade_s:
            motivo = f"{tipo} expirada (idade={idade:.2f}s >= {max_idade_s:.2f}s)"
            logger.warning("[PREFLIGHT REPROVADO] %s", motivo)
            return False, motivo

    # 2. GPS_RAW_INT
    gps = link.obter("GPS_RAW_INT")
    fix_type = int(gps.get("fix_type", 0))
    sats = int(gps.get("satellites_visible", 0))
    eph = int(gps.get("eph", 65535))

    if fix_type < min_fix:
        motivo = f"GPS_RAW_INT: fix_type insuficiente ({fix_type} < {min_fix})"
        logger.warning("[PREFLIGHT REPROVADO] %s", motivo)
        return False, motivo
    if sats < min_satelites:
        motivo = f"GPS_RAW_INT: satellites_visible insuficiente ({sats} < {min_satelites})"
        logger.warning("[PREFLIGHT REPROVADO] %s", motivo)
        return False, motivo
    if eph == 65535 or eph > max_eph_cm:
        motivo = f"GPS_RAW_INT: eph/HDOP fora do limite (eph={eph} cm > {max_eph_cm} cm)"
        logger.warning("[PREFLIGHT REPROVADO] %s", motivo)
        return False, motivo

    # 3. EKF_STATUS_REPORT
    ekf = link.obter("EKF_STATUS_REPORT")
    flags = int(ekf.get("flags", 0))
    faltando_ekf: List[str] = []
    if not (flags & EKF_POS_HORIZ_ABS):
        faltando_ekf.append("EKF_POS_HORIZ_ABS")
    if not (flags & EKF_PRED_POS_HORIZ_ABS):
        faltando_ekf.append("EKF_PRED_POS_HORIZ_ABS")
    if faltando_ekf:
        motivo = f"EKF_STATUS_REPORT: flags ausentes ({', '.join(faltando_ekf)}; flags=0x{flags:x})"
        logger.warning("[PREFLIGHT REPROVADO] %s", motivo)
        return False, motivo

    # 4. SYS_STATUS
    sys_st = link.obter("SYS_STATUS")
    present = int(sys_st.get("onboard_control_sensors_present", 0))
    enabled = int(sys_st.get("onboard_control_sensors_enabled", 0))
    health = int(sys_st.get("onboard_control_sensors_health", 0))
    em_falha = (present & enabled) & ~health
    if em_falha != 0:
        motivo = (
            f"SYS_STATUS: sensor(es) em falha ({_descrever_sensores(em_falha)}; "
            f"mascara=0x{em_falha:x})"
        )
        logger.warning("[PREFLIGHT REPROVADO] %s", motivo)
        return False, motivo

    resumo = (
        f"Pronto para armar (fix={fix_type}, sats={sats}, eph={eph}cm, "
        f"ekf_flags=0x{flags:x}, sys_status=OK)"
    )
    logger.info("[PREFLIGHT APROVADO] %s", resumo)
    return True, resumo
