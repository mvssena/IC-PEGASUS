from __future__ import annotations

import logging

from navegacao.enlace.comandos import altitude_relativa, definir_modo
from navegacao.fsm.estado import Contexto, Estado, Resultado

logger = logging.getLogger("navegacao.fsm.estados.pousar")


class Pousar(Estado):
    """Comanda modo LAND e aguarda pouso completo.

    Condição de SUCESSO: desarmado e altitude relativa ~= 0.
    """

    nome = "pousar"

    def __init__(self, timeout_s: float = 35.0, tolerancia_alt_m: float = 0.25) -> None:
        super().__init__(timeout_s=timeout_s)
        self.tolerancia_alt_m = float(tolerancia_alt_m)
        self._falha_entrada: bool = False

    def on_enter(self, ctx: Contexto) -> None:
        self._falha_entrada = False
        ok, motivo = definir_modo(ctx.link, "LAND", timeout_s=min(10.0, self.timeout_s))
        if not ok:
            logger.error("Falha ao entrar em modo LAND: %s", motivo)
            self._falha_entrada = True
        else:
            logger.info("Modo LAND confirmado; aguardando toque no solo e desarme.")

    def update(self, ctx: Contexto, dt: float) -> Resultado:
        if self._falha_entrada:
            return Resultado.FALHA

        armado = ctx.link.esta_armado()
        alt = altitude_relativa(ctx.link)
        alt_ok = (alt is None) or (abs(alt) <= self.tolerancia_alt_m)

        if (not armado) and alt_ok:
            logger.info("Pouso concluído: aeronave desarmada (altitude=%s m).", f"{alt:.2f}" if alt is not None else "N/A")
            return Resultado.SUCESSO

        return Resultado.CONTINUA

    def on_exit(self, ctx: Contexto, resultado: Resultado) -> None:
        logger.info("Saindo de Pousar (resultado=%s).", resultado.name)
