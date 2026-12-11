from __future__ import annotations

import logging
from typing import Any, List, Optional, Tuple

from navegacao.enlace.comandos import enviar_velocidade_body
from navegacao.fsm.estado import Contexto, Estado, Resultado

logger = logging.getLogger("navegacao.fsm.estados.buscar_serpentina")


class BuscarSerpentina(Estado):
    """Varredura em serpentina em referencial de corpo até a percepção confirmar o alvo.

    Condição de SUCESSO: percepção retornou detecção do alvo com `estavel == True`.
    """

    nome = "buscar_serpentina"

    def __init__(
        self,
        largura: float = 4.0,
        passo: float = 1.5,
        alvo: Optional[str] = None,
        velocidade: float = 0.5,
        pernas: int = 4,
        timeout_s: float = 60.0,
    ) -> None:
        super().__init__(timeout_s=timeout_s)
        self.largura = float(largura)
        self.passo = float(passo)
        self.alvo = alvo
        self.velocidade = max(0.1, float(velocidade))
        self.pernas = max(1, int(pernas))
        self._segmentos: List[Tuple[float, float, float]] = []
        self._idx_seg: int = 0
        self._tempo_seg: float = 0.0

    def _construir_segmentos(self) -> List[Tuple[float, float, float]]:
        # Cada segmento: (vx, vy, duracao_s)
        segs: List[Tuple[float, float, float]] = []
        t_largura = self.largura / self.velocidade
        t_passo = self.passo / self.velocidade
        for i in range(self.pernas):
            direcao_y = 1.0 if (i % 2 == 0) else -1.0
            segs.append((0.0, direcao_y * self.velocidade, t_largura))
            if i < self.pernas - 1:
                segs.append((self.velocidade, 0.0, t_passo))
        return segs

    @staticmethod
    def _ler_deteccao(ctx: Contexto) -> Optional[dict]:
        if ctx.percepcao is None:
            return None
        if hasattr(ctx.percepcao, "obter_deteccao"):
            return ctx.percepcao.obter_deteccao()
        if hasattr(ctx.percepcao, "get_latest_detection"):
            return ctx.percepcao.get_latest_detection()
        if callable(ctx.percepcao):
            return ctx.percepcao()
        return None

    def on_enter(self, ctx: Contexto) -> None:
        self._segmentos = self._construir_segmentos()
        self._idx_seg = 0
        self._tempo_seg = 0.0
        logger.info(
            "Iniciando BuscarSerpentina (largura=%.1fm, passo=%.1fm, alvo=%s, segmentos=%d).",
            self.largura,
            self.passo,
            self.alvo,
            len(self._segmentos),
        )

    def update(self, ctx: Contexto, dt: float) -> Resultado:
        det: Any = self._ler_deteccao(ctx)
        if isinstance(det, dict) and det.get("estavel") is True:
            tid = det.get("target_id")
            if self.alvo is None or tid == self.alvo:
                ctx.dados["alvo_encontrado"] = dict(det)
                enviar_velocidade_body(ctx.link, 0.0, 0.0, 0.0)
                logger.info("Alvo confirmado na busca em serpentina: %s", det)
                return Resultado.SUCESSO

        if self._idx_seg >= len(self._segmentos):
            enviar_velocidade_body(ctx.link, 0.0, 0.0, 0.0)
            logger.warning("Varredura em serpentina concluída sem encontrar o alvo '%s'.", self.alvo)
            return Resultado.FALHA

        vx, vy, duracao = self._segmentos[self._idx_seg]
        enviar_velocidade_body(ctx.link, vx, vy, 0.0)
        self._tempo_seg += max(dt, 0.0)
        if self._tempo_seg >= duracao:
            self._idx_seg += 1
            self._tempo_seg = 0.0

        return Resultado.CONTINUA

    def on_exit(self, ctx: Contexto, resultado: Resultado) -> None:
        enviar_velocidade_body(ctx.link, 0.0, 0.0, 0.0)
        logger.info("Saindo de BuscarSerpentina (resultado=%s).", resultado.name)
