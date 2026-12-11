from __future__ import annotations

import argparse
import logging
import os
import sys
import time
from pathlib import Path
from typing import Tuple

REPO_ROOT = Path(__file__).resolve().parents[2]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from navegacao.enlace.comandos import solicitar_telemetria
from navegacao.enlace.link import Link
from navegacao.fsm.estado import Contexto, Resultado
from navegacao.fsm.estados import (
    AproximarAlvo,
    BuscarSerpentina,
    Decolar,
    LiberarCarga,
    Pousar,
)
from navegacao.fsm.maquina import Maquina
from navegacao.percepcao_mock.mock import CENARIOS_PERCEPCAO, PercepcaoMock


def configurar_logging(caminho_log: Path, debug: bool = False) -> logging.Logger:
    caminho_log.parent.mkdir(parents=True, exist_ok=True)
    formato = "%(asctime)s.%(msecs)03d [%(levelname)s] [%(name)s] %(message)s"
    datefmt = "%Y-%m-%d %H:%M:%S"
    logging.basicConfig(
        level=logging.DEBUG if debug else logging.INFO,
        format=formato,
        datefmt=datefmt,
        handlers=[
            logging.StreamHandler(sys.stdout),
            logging.FileHandler(caminho_log, mode="w", encoding="utf-8"),
        ],
        force=True,
    )
    return logging.getLogger("missao_busca")


def montar_missao_busca(
    altura_m: float = 3.0,
    tolerancia_alvo_m: float = 0.20,
    canal_servo: int = 9,
    pwm_servo: int = 1900,
    timeout_decolar_s: float = 35.0,
    timeout_busca_s: float = 12.0,
    timeout_aproximar_s: float = 20.0,
    timeout_liberar_s: float = 10.0,
    timeout_pousar_s: float = 60.0,
    freq_hz: float = 10.0,
) -> Maquina:
    """Compõe a missão completa da Entrega 5:

        Decolar(3 m) -> BuscarSerpentina(...) -> AproximarAlvo(0.2 m)
                     -> LiberarCarga(...)     -> Pousar()

    Toda a lógica de transição (inclusive tratamento de FALHA e TIMEOUT) mora aqui.
    Nenhum estado conhece o nome de outro estado.
    """
    est_decolar = Decolar(altura=altura_m, timeout_s=timeout_decolar_s)
    est_buscar = BuscarSerpentina(
        largura=4.0,
        passo=1.5,
        alvo="ALVO_01",
        velocidade=0.5,
        pernas=4,
        timeout_s=timeout_busca_s,
    )
    est_aproximar = AproximarAlvo(
        tolerancia=tolerancia_alvo_m,
        quadros_seguidos=5,
        kp=0.5,
        v_max=0.5,
        zona_morta=0.05,
        max_ciclos_perdido=12,
        timeout_s=timeout_aproximar_s,
    )
    est_liberar = LiberarCarga(
        canal=canal_servo,
        pwm=pwm_servo,
        tempo_acionamento_s=1.0,  # latência medida na Entrega 4: ~503 ms (margem de segurança 1,0 s)
        timeout_s=timeout_liberar_s,
    )
    est_pousar = Pousar(timeout_s=timeout_pousar_s)

    transicoes = {
        # Decolar
        (est_decolar.nome, Resultado.SUCESSO): est_buscar,
        (est_decolar.nome, Resultado.FALHA): est_pousar,
        (est_decolar.nome, Resultado.TIMEOUT): est_pousar,
        # BuscarSerpentina
        (est_buscar.nome, Resultado.SUCESSO): est_aproximar,
        (est_buscar.nome, Resultado.FALHA): est_pousar,
        (est_buscar.nome, Resultado.TIMEOUT): est_pousar,
        # AproximarAlvo (em caso de perda/falha/timeout, aborta liberação e pousa em segurança)
        (est_aproximar.nome, Resultado.SUCESSO): est_liberar,
        (est_aproximar.nome, Resultado.FALHA): est_pousar,
        (est_aproximar.nome, Resultado.TIMEOUT): est_pousar,
        # LiberarCarga
        (est_liberar.nome, Resultado.SUCESSO): est_pousar,
        (est_liberar.nome, Resultado.FALHA): est_pousar,
        (est_liberar.nome, Resultado.TIMEOUT): est_pousar,
        # Pousar -> fim da missão
        (est_pousar.nome, Resultado.SUCESSO): None,
        (est_pousar.nome, Resultado.FALHA): None,
        (est_pousar.nome, Resultado.TIMEOUT): None,
    }

    return Maquina(estado_inicial=est_decolar, transicoes=transicoes, freq_hz=freq_hz)


def executar_missao(
    cenario: str,
    endpoint: str,
    altura_m: float = 3.0,
    timeout_busca_s: float = 12.0,
    canal_servo: int = 9,
    pwm_servo: int = 1900,
) -> Tuple[str, Resultado]:
    caminho_log = REPO_ROOT / "navegacao" / "logs" / f"entrega5_missao_{cenario}.log"
    log = configurar_logging(caminho_log)

    log.info("======================================================================")
    log.info("ENTREGA 5 — MISSÃO COMPLETA DE BUSCA (cenário=%s)", cenario.upper())
    log.info("Endpoint: %s | Altura: %.1fm | Timeout busca: %.1fs", endpoint, altura_m, timeout_busca_s)
    log.info("Arquivo de log: %s", caminho_log)
    log.info("======================================================================")

    percepcao = PercepcaoMock(cenario=cenario, alvo="ALVO_01")
    maquina = montar_missao_busca(
        altura_m=altura_m,
        timeout_busca_s=timeout_busca_s,
        canal_servo=canal_servo,
        pwm_servo=pwm_servo,
    )

    link = Link(endpoint=endpoint)
    try:
        solicitar_telemetria(link, taxa_hz=5)
        time.sleep(2.0)

        ctx = Contexto(link=link, percepcao=percepcao)
        ultimo_estado, ultimo_resultado = maquina.executar(ctx)

        log.info("======================================================================")
        log.info("RESUMO DA MISSÃO (cenário=%s)", cenario.upper())
        for origem, res, destino, tempo_s in maquina.historico:
            log.info("  %s --[%s]--> %s (%.3fs)", origem, res.name, destino, tempo_s)
        log.info(
            "  Percepção mock: emitidas=%d | perdidas=%d",
            percepcao.mensagens_emitidas,
            percepcao.mensagens_perdidas,
        )
        log.info("  Carga liberada: %s", "SIM" if "carga_liberada" in ctx.dados else "NÃO")
        log.info("  Estado final: %s (%s)", ultimo_estado, ultimo_resultado.name)
        log.info("======================================================================")
        return ultimo_estado, ultimo_resultado
    finally:
        link.fechar()


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Entrega 5 (PT18796): Missão completa de busca em SITL com cenários de falha."
    )
    parser.add_argument(
        "--cenario",
        choices=list(CENARIOS_PERCEPCAO),
        default="normal",
        help="Cenário do mock de percepção (padrão: normal).",
    )
    parser.add_argument(
        "--endpoint",
        default=os.environ.get("MAVLINK_ENDPOINT", "udpin:127.0.0.1:14552"),
        help="Endpoint MAVLink (padrão: udpin:127.0.0.1:14552).",
    )
    parser.add_argument("--altura", type=float, default=3.0)
    parser.add_argument("--timeout-busca", type=float, default=12.0)
    parser.add_argument("--canal", type=int, default=9)
    parser.add_argument("--pwm", type=int, default=1900)
    args = parser.parse_args()

    _, res = executar_missao(
        cenario=args.cenario,
        endpoint=args.endpoint,
        altura_m=args.altura,
        timeout_busca_s=args.timeout_busca,
        canal_servo=args.canal,
        pwm_servo=args.pwm,
    )
    return 0 if res == Resultado.SUCESSO else 1


if __name__ == "__main__":
    raise SystemExit(main())
