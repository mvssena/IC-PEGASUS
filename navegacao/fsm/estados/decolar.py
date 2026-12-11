from __future__ import annotations

import logging
import time
from typing import Optional

from navegacao.enlace.comandos import altitude_relativa, armar, decolar, definir_modo
from navegacao.fsm.estado import Contexto, Estado, Resultado

logger = logging.getLogger("navegacao.fsm.estados.decolar")


class Decolar(Estado):
    """Decola até `altura` metros.

    Condição de SUCESSO: altitude relativa >= 95% da alvo, estável por `estavel_s` (1,0 s).
    """

    nome = "decolar"

    def __init__(
        self,
        altura: float = 3.0,
        timeout_s: float = 25.0,
        estavel_s: float = 1.0,
        fator_alvo: float = 0.95,
    ) -> None:
        super().__init__(timeout_s=timeout_s)
        self.altura = float(altura)
        self.estavel_s = float(estavel_s)
        self.fator_alvo = float(fator_alvo)
        self._inicio_estavel: Optional[float] = None
        self._falha_entrada: bool = False

    def on_enter(self, ctx: Contexto) -> None:
        self._inicio_estavel = None
        self._falha_entrada = False

        if not ctx.link.esta_armado():
            ok, motivo = armar(ctx.link)
            if not ok:
                logger.error("Decolar abortado: falha ao armar (%s).", motivo)
                self._falha_entrada = True
                return
        else:
            if ctx.link.modo_atual() != "GUIDED":
                ok_modo, motivo_modo = definir_modo(ctx.link, "GUIDED")
                if not ok_modo:
                    logger.error("Decolar abortado: falha ao entrar em GUIDED (%s).", motivo_modo)
                    self._falha_entrada = True
                    return

        decolar(ctx.link, self.altura)
        logger.info("Decolagem comandada para %.2f m (limiar=%.2f m).", self.altura, self.altura * self.fator_alvo)

    def update(self, ctx: Contexto, dt: float) -> Resultado:
        if self._falha_entrada:
            return Resultado.FALHA

        alt = altitude_relativa(ctx.link)
        if alt is None:
            return Resultado.CONTINUA

        limiar = self.altura * self.fator_alvo
        if alt >= limiar:
            if self._inicio_estavel is None:
                self._inicio_estavel = time.monotonic()
            elif (time.monotonic() - self._inicio_estavel) >= self.estavel_s:
                ctx.dados["altitude_decolagem_m"] = alt
                logger.info("Decolagem concluída: altitude=%.2f m estável por %.1f s.", alt, self.estavel_s)
                return Resultado.SUCESSO
        else:
            self._inicio_estavel = None

        return Resultado.CONTINUA

    def on_exit(self, ctx: Contexto, resultado: Resultado) -> None:
        logger.info("Saindo de Decolar com resultado=%s.", resultado.name)
