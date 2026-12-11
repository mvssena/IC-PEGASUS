from __future__ import annotations

import argparse
import logging
import os
import sys
import time
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from navegacao.enlace.comandos import armar, desarmar, solicitar_telemetria
from navegacao.enlace.link import Link
from navegacao.enlace.preflight import pronto_para_armar


def configurar_logging(caminho_log: Path) -> logging.Logger:
    caminho_log.parent.mkdir(parents=True, exist_ok=True)
    formato = "%(asctime)s.%(msecs)03d [%(levelname)s] [%(threadName)s] %(message)s"
    datefmt = "%Y-%m-%d %H:%M:%S"
    logging.basicConfig(
        level=logging.INFO,
        format=formato,
        datefmt=datefmt,
        handlers=[
            logging.StreamHandler(sys.stdout),
            logging.FileHandler(caminho_log, mode="w", encoding="utf-8"),
        ],
        force=True,
    )
    return logging.getLogger("teste_entrega2")


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Entrega 2 (PT18796): verificação de prontidão (preflight) e sequência segura de armamento."
    )
    parser.add_argument(
        "--modo",
        choices=["normal", "recusa"],
        default="normal",
        help="'normal' = testa preflight aprovado + armamento confirmado; 'recusa' = testa recusa de armamento (ex.: com SIM_GPS_DISABLE=1).",
    )
    parser.add_argument(
        "--endpoint",
        default=os.environ.get("MAVLINK_ENDPOINT", "udpin:127.0.0.1:14552"),
        help="Endpoint MAVLink (padrão: udpin:127.0.0.1:14552).",
    )
    parser.add_argument(
        "--espera",
        type=float,
        default=3.0,
        help="Segundos de coleta inicial de telemetria após solicitar streams (padrão: 3.0).",
    )
    args = parser.parse_args()

    nome_log = (
        "entrega2_preflight_aprovado.log"
        if args.modo == "normal"
        else "entrega2_preflight_recusa.log"
    )
    caminho_log = REPO_ROOT / "navegacao" / "logs" / nome_log
    log = configurar_logging(caminho_log)

    log.info("======================================================================")
    log.info("ENTREGA 2 — PREFLIGHT E ARMAMENTO SEGURO (modo=%s)", args.modo.upper())
    log.info("Endpoint: %s | Arquivo de log: %s", args.endpoint, caminho_log)
    log.info("======================================================================")

    link = Link(endpoint=args.endpoint)
    try:
        solicitar_telemetria(link, taxa_hz=4)
        log.info("Aguardando %.1f s para receber GPS_RAW_INT, EKF_STATUS_REPORT e SYS_STATUS...", args.espera)
        time.sleep(args.espera)

        # Exibe snapshot da telemetria recebida
        for tipo in ("GPS_RAW_INT", "EKF_STATUS_REPORT", "SYS_STATUS"):
            dados = link.obter(tipo)
            idade = link.idade(tipo)
            if dados is None:
                log.info("  [%s] AUSENTE", tipo)
            elif tipo == "GPS_RAW_INT":
                log.info(
                    "  [GPS_RAW_INT] idade=%.2fs | fix_type=%s | sats=%s | eph=%s cm",
                    idade,
                    dados.get("fix_type"),
                    dados.get("satellites_visible"),
                    dados.get("eph"),
                )
            elif tipo == "EKF_STATUS_REPORT":
                log.info("  [EKF_STATUS_REPORT] idade=%.2fs | flags=0x%x", idade, int(dados.get("flags", 0)))
            elif tipo == "SYS_STATUS":
                p = int(dados.get("onboard_control_sensors_present", 0))
                e = int(dados.get("onboard_control_sensors_enabled", 0))
                h = int(dados.get("onboard_control_sensors_health", 0))
                log.info("  [SYS_STATUS] idade=%.2fs | present=0x%x enabled=0x%x health=0x%x falhas=0x%x", idade, p, e, h, (p & e) & ~h)

        # Executa checagem explícita + tentativa de armamento
        aprovado, motivo_pf = pronto_para_armar(link)
        log.info("Resultado pronto_para_armar(): aprovado=%s | motivo=%s", aprovado, motivo_pf)

        armado, motivo_arm = armar(link)
        log.info("Resultado armar(): sucesso=%s | detalhe=%s", armado, motivo_arm)

        if armado:
            log.info("Aeronave armada e confirmada! Aguardando 3 s antes de desarmar com segurança...")
            time.sleep(3.0)
            desarmar(link)

        log.info("======================================================================")
        log.info("FIM DO TESTE ENTREGA 2 (modo=%s) | armado=%s", args.modo.upper(), armado)
        log.info("======================================================================")
        return 0
    finally:
        link.fechar()


if __name__ == "__main__":
    raise SystemExit(main())
