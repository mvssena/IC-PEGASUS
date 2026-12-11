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

from navegacao.enlace.comandos import solicitar_telemetria
from navegacao.enlace.link import Link
from navegacao.fsm.estado import Contexto
from navegacao.fsm.estados import (
    AproximarAlvo,
    BuscarSerpentina,
    Decolar,
    DeslocarBody,
    LiberarCarga,
    Pousar,
)
from navegacao.fsm.maquina import Maquina


class _PercepcaoSimplesMock:
    """Mock mínimo para permitir testar BuscarSerpentina e AproximarAlvo isoladamente no SITL."""

    def __init__(self, modo: str, alvo: str = "ALVO_01") -> None:
        self.modo = modo
        self.alvo = alvo
        self._t0 = None

    def obter_deteccao(self):
        if self._t0 is None:
            self._t0 = time.monotonic()
        decorrido = time.monotonic() - self._t0
        if self.modo == "buscar":
            if decorrido < 3.0:
                return None
            return {
                "target_id": self.alvo,
                "erro_frente": 0.4,
                "erro_lateral": -0.3,
                "confidence": 0.92,
                "estavel": True,
            }
        if self.modo == "aproximar":
            # Simula convergência suave do erro ao longo de 4 s
            fator = max(0.0, 1.0 - decorrido / 4.0)
            return {
                "target_id": self.alvo,
                "erro_frente": 0.6 * fator,
                "erro_lateral": -0.4 * fator,
                "confidence": 0.95,
                "estavel": True,
            }
        return None


def configurar_logging(caminho_log: Path) -> logging.Logger:
    caminho_log.parent.mkdir(parents=True, exist_ok=True)
    formato = "%(asctime)s.%(msecs)03d [%(levelname)s] [%(name)s] %(message)s"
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
    return logging.getLogger("testa_estado")


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Entrega 3 (PT18796): executa um único estado da FSM isoladamente no SITL."
    )
    parser.add_argument(
        "--estado",
        choices=["decolar", "deslocar", "buscar", "aproximar", "liberar", "pousar"],
        required=True,
        help="Nome do estado isolado a executar.",
    )
    parser.add_argument(
        "--endpoint",
        default=os.environ.get("MAVLINK_ENDPOINT", "udpin:127.0.0.1:14552"),
        help="Endpoint MAVLink (padrão: udpin:127.0.0.1:14552).",
    )
    parser.add_argument("--altura", type=float, default=3.0, help="Altura para Decolar (m).")
    parser.add_argument("--dx", type=float, default=2.0, help="Deslocamento frente (m) para DeslocarBody.")
    parser.add_argument("--dy", type=float, default=0.0, help="Deslocamento direita (m) para DeslocarBody.")
    parser.add_argument("--dz", type=float, default=0.0, help="Deslocamento baixo (m) para DeslocarBody.")
    parser.add_argument("--canal", type=int, default=9, help="Canal do servo para LiberarCarga.")
    parser.add_argument("--pwm", type=int, default=1900, help="PWM do servo para LiberarCarga.")
    parser.add_argument("--timeout", type=float, default=30.0, help="Timeout do estado (s).")
    args = parser.parse_args()

    caminho_log = REPO_ROOT / "navegacao" / "logs" / f"entrega3_estado_{args.estado}.log"
    log = configurar_logging(caminho_log)
    log.info("======================================================================")
    log.info("ENTREGA 3 — TESTE ISOLADO DE ESTADO: %s", args.estado.upper())
    log.info("Endpoint: %s | Timeout: %.1fs | Log: %s", args.endpoint, args.timeout, caminho_log)
    log.info("======================================================================")

    percepcao = None
    if args.estado == "decolar":
        estado = Decolar(altura=args.altura, timeout_s=args.timeout)
    elif args.estado == "deslocar":
        estado = DeslocarBody(dx=args.dx, dy=args.dy, dz=args.dz, timeout_s=args.timeout)
    elif args.estado == "buscar":
        percepcao = _PercepcaoSimplesMock("buscar", alvo="ALVO_01")
        estado = BuscarSerpentina(largura=4.0, passo=1.5, alvo="ALVO_01", timeout_s=args.timeout)
    elif args.estado == "aproximar":
        percepcao = _PercepcaoSimplesMock("aproximar", alvo="ALVO_01")
        estado = AproximarAlvo(tolerancia=0.20, quadros_seguidos=5, timeout_s=args.timeout)
    elif args.estado == "liberar":
        estado = LiberarCarga(canal=args.canal, pwm=args.pwm, timeout_s=args.timeout)
    elif args.estado == "pousar":
        estado = Pousar(timeout_s=args.timeout)
    else:
        raise ValueError(f"Estado desconhecido: {args.estado}")

    link = Link(endpoint=args.endpoint)
    try:
        solicitar_telemetria(link, taxa_hz=4)
        time.sleep(2.0)

        ctx = Contexto(link=link, percepcao=percepcao)
        maquina = Maquina(estado_inicial=estado, transicoes={}, freq_hz=10.0)
        nome_final, resultado = maquina.executar(ctx)

        log.info("======================================================================")
        log.info("RESULTADO FINAL: estado=%s | resultado=%s | dados=%s", nome_final, resultado.name, ctx.dados)
        log.info("======================================================================")
        return 0 if resultado.name == "SUCESSO" else 1
    finally:
        link.fechar()


if __name__ == "__main__":
    raise SystemExit(main())
