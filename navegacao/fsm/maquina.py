from __future__ import annotations

import logging
import time
from typing import Dict, List, Optional, Tuple

from .estado import Contexto, Estado, Resultado

logger = logging.getLogger("navegacao.fsm.maquina")


class Maquina:
    """Executor da máquina de estados finitos com timeout obrigatório.

    A tabela `transicoes` mora na missão:
      transicoes: {(nome_estado, Resultado): proximo_estado_ou_None}
    """

    def __init__(
        self,
        estado_inicial: Estado,
        transicoes: Dict[Tuple[str, Resultado], Optional[Estado]],
        freq_hz: float = 10.0,
    ) -> None:
        if estado_inicial is None:
            raise ValueError("estado_inicial não pode ser None.")
        self.estado_inicial = estado_inicial
        self.transicoes = transicoes
        self.periodo_s = 1.0 / max(freq_hz, 1.0)
        self.historico: List[Tuple[str, Resultado, Optional[str], float]] = []

    def executar(self, ctx: Contexto) -> Tuple[str, Resultado]:
        """Executa a máquina até atingir transição None. Retorna (ultimo_estado, ultimo_resultado)."""
        atual: Optional[Estado] = self.estado_inicial
        ultimo_nome = atual.nome
        ultimo_resultado = Resultado.FALHA

        while atual is not None:
            ultimo_nome = atual.nome
            t_inicio = time.monotonic()
            t_anterior = t_inicio
            logger.info("Entrando no estado '%s' (timeout=%.1fs).", atual.nome, atual.timeout_s)

            try:
                atual.on_enter(ctx)
            except Exception as exc:
                logger.exception("Exceção em on_enter() do estado '%s': %s", atual.nome, exc)
                resultado = Resultado.FALHA
            else:
                resultado = Resultado.CONTINUA
                while resultado == Resultado.CONTINUA:
                    agora = time.monotonic()
                    dt = agora - t_anterior
                    t_anterior = agora
                    decorrido = agora - t_inicio

                    if decorrido >= atual.timeout_s:
                        logger.warning(
                            "TIMEOUT no estado '%s' após %.3fs (limite=%.1fs).",
                            atual.nome,
                            decorrido,
                            atual.timeout_s,
                        )
                        resultado = Resultado.TIMEOUT
                        break

                    try:
                        resultado = atual.update(ctx, dt)
                    except Exception as exc:
                        logger.exception("Exceção em update() do estado '%s': %s", atual.nome, exc)
                        resultado = Resultado.FALHA
                        break

                    if resultado == Resultado.CONTINUA:
                        restante = self.periodo_s - (time.monotonic() - agora)
                        if restante > 0:
                            time.sleep(restante)

            tempo_gasto = time.monotonic() - t_inicio
            try:
                atual.on_exit(ctx, resultado)
            except Exception as exc:
                logger.exception("Exceção em on_exit() do estado '%s': %s", atual.nome, exc)

            proximo = self.transicoes.get((atual.nome, resultado), None)
            nome_destino = proximo.nome if proximo is not None else "FIM"
            self.historico.append((atual.nome, resultado, nome_destino, tempo_gasto))

            logger.info(
                "TRANSIÇÃO: %s --[%s]--> %s (tempo=%.3fs)",
                atual.nome,
                resultado.name,
                nome_destino,
                tempo_gasto,
            )

            ultimo_resultado = resultado
            atual = proximo

        return ultimo_nome, ultimo_resultado
