from __future__ import annotations

import argparse
import logging
import os
import sys
import time
from pathlib import Path

# Garante que a raiz do repositório esteja no sys.path
REPO_ROOT = Path(__file__).resolve().parents[2]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from navegacao.enlace.link import Link


def configurar_logging(caminho_log: Path, debug: bool = False) -> logging.Logger:
    caminho_log.parent.mkdir(parents=True, exist_ok=True)
    formato = "%(asctime)s.%(msecs)03d [%(levelname)s] [%(threadName)s] %(message)s"
    datefmt = "%Y-%m-%d %H:%M:%S"

    handlers = [
        logging.StreamHandler(sys.stdout),
        logging.FileHandler(caminho_log, mode="w", encoding="utf-8"),
    ]
    logging.basicConfig(
        level=logging.DEBUG if debug else logging.INFO,
        format=formato,
        datefmt=datefmt,
        handlers=handlers,
        force=True,
    )
    return logging.getLogger("teste_entrega1")


def executar_teste(modo: str, endpoint: str, aquecimento_s: float, bloqueio_s: float, pos_s: float) -> int:
    logs_dir = REPO_ROOT / "navegacao" / "logs"
    nome_log = (
        "entrega1_passa_thread.log"
        if modo == "thread"
        else "entrega1_falha_bloqueante.log"
    )
    caminho_log = logs_dir / nome_log
    log = configurar_logging(caminho_log, debug=True)

    log.info("======================================================================")
    log.info("ENTREGA 1 — TESTE DE ENLACE MAVLINK ROBUSTO (modo=%s)", modo.upper())
    log.info("Endpoint: %s | Aquecimento: %.1fs | Bloqueio: %.1fs", endpoint, aquecimento_s, bloqueio_s)
    log.info("Arquivo de log: %s", caminho_log)
    log.info("Lembrete SITL: FS_GCS_ENABLE=1, SIM_SPEEDUP=1, MAVProxy sem mascarar heartbeat (set heartbeat 0)")
    log.info("======================================================================")

    usar_thread = modo == "thread"
    link = Link(endpoint=endpoint, iniciar_heartbeat_thread=usar_thread)

    try:
        # Fase 1: aquecimento (estabelece vínculo de heartbeat com o ArduPilot)
        log.info("[FASE 1] Aquecimento por %.1f s (estabelecendo heartbeats a 1 Hz)...", aquecimento_s)
        if usar_thread:
            time.sleep(aquecimento_s)
        else:
            fim = time.monotonic() + aquecimento_s
            while time.monotonic() < fim:
                link.enviar_heartbeat()
                time.sleep(1.0)

        modo_antes = link.modo_atual()
        armado_antes = link.esta_armado()
        hb_antes = link.heartbeats_enviados
        idade_hb = link.idade("HEARTBEAT")
        log.info(
            "[ANTES DO BLOQUEIO] modo=%s | armado=%s | heartbeats_enviados=%d | idade_HEARTBEAT=%.3fs",
            modo_antes,
            armado_antes,
            hb_antes,
            idade_hb,
        )
        if not armado_antes:
            log.warning(
                "AVISO: A aeronave está DESARMADA! No ArduCopter, FS_GCS_ENABLE=1 normalmente só "
                "dispara failsafe quando o drone está ARMADO (em voo/GUIDED). Arme o drone no SITL "
                "antes de rodar o teste para comprovar o caso que falha!"
            )

        # Fase 2: bloqueio do laço principal (simula carregamento do firmware da IMX500)
        log.warning("[FASE 2] BLOQUEANDO o laço principal por %.1f s (simulando carga IMX500)...", bloqueio_s)
        time.sleep(bloqueio_s)
        log.info("[FASE 2] Laço principal DESBLOQUEADO.")

        # Fase 3: observação pós-bloqueio
        if not usar_thread:
            # Retoma envio na thread principal por alguns segundos para ler eventos finais
            fim_pos = time.monotonic() + pos_s
            while time.monotonic() < fim_pos:
                link.enviar_heartbeat()
                time.sleep(1.0)
        else:
            time.sleep(pos_s)

        modo_depois = link.modo_atual()
        armado_depois = link.esta_armado()
        hb_depois = link.heartbeats_enviados
        hb_durante = hb_depois - hb_antes

        failsafe_detectado = any(
            ("failsafe" in texto.lower() or "gcs" in texto.lower())
            for _, _, texto in link.eventos_statustext
        ) or (modo_antes != modo_depois and modo_depois in ("RTL", "LAND", "SMART_RTL"))

        log.info("======================================================================")
        log.info("RESUMO DA EXECUÇÃO (modo=%s)", modo.upper())
        log.info("  Modo antes  : %s  ->  Modo depois  : %s", modo_antes, modo_depois)
        log.info("  Armado antes: %s  ->  Armado depois: %s", armado_antes, armado_depois)
        log.info("  Heartbeats enviados durante/após bloqueio: %d (total=%d)", hb_durante, hb_depois)
        log.info("  Idade última telemetria HEARTBEAT: %.3f s", link.idade("HEARTBEAT"))
        log.info("  Failsafe detectado nos eventos/modo: %s", "SIM" if failsafe_detectado else "NÃO")
        log.info("======================================================================")
        return 0
    finally:
        link.fechar()


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Entrega 1 (PT18796): prova de enlace MAVLink robusto com e sem thread de heartbeat."
    )
    parser.add_argument(
        "--modo",
        choices=["bloqueante", "thread"],
        required=True,
        help="'bloqueante' = caso que FALHA (heartbeat na thread principal); 'thread' = caso que PASSA (thread dedicada).",
    )
    parser.add_argument(
        "--endpoint",
        default=os.environ.get("MAVLINK_ENDPOINT", "udpin:127.0.0.1:14552"),
        help="Endpoint MAVLink (padrão: udpin:127.0.0.1:14552; no SITL sem --out use udpin:127.0.0.1:14550).",
    )
    parser.add_argument("--aquecimento", type=float, default=5.0, help="Segundos antes do bloqueio (padrão: 5.0).")
    parser.add_argument("--bloqueio", type=float, default=10.0, help="Segundos de bloqueio da thread principal (padrão: 10.0).")
    parser.add_argument("--pos", type=float, default=3.0, help="Segundos de observação após o bloqueio (padrão: 3.0).")
    args = parser.parse_args()
    return executar_teste(args.modo, args.endpoint, args.aquecimento, args.bloqueio, args.pos)


if __name__ == "__main__":
    raise SystemExit(main())
