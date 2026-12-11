from __future__ import annotations

import logging
import math
from typing import Optional, Tuple

from navegacao.enlace.comandos import enviar_velocidade_body
from navegacao.fsm.estado import Contexto, Estado, Resultado

logger = logging.getLogger("navegacao.fsm.estados.deslocar_body")


class DeslocarBody(Estado):
    """Deslocamento relativo (dx, dy, dz) em referencial de corpo NED.

    Eixos NED de corpo: dx = frente, dy = direita, dz = PARA BAIXO.
    Usa streaming contínuo de velocidade (MAV_FRAME_BODY_NED) para evitar expiração em GUIDED.
    Condição de SUCESSO: deslocamento concluído dentro da tolerância.
    """

    nome = "deslocar_body"

    def __init__(
        self,
        dx: float,
        dy: float = 0.0,
        dz: float = 0.0,
        velocidade: float = 0.5,
        tolerancia: float = 0.25,
        timeout_s: float = 25.0,
    ) -> None:
        super().__init__(timeout_s=timeout_s)
        self.dx = float(dx)
        self.dy = float(dy)
        self.dz = float(dz)
        self.velocidade = max(0.1, float(velocidade))
        self.tolerancia = max(0.05, float(tolerancia))

        self._pos_inicial: Optional[Tuple[float, float, float]] = None
        self._percorrido: float = 0.0
        self._distancia_alvo: float = math.sqrt(self.dx ** 2 + self.dy ** 2 + self.dz ** 2)

    @staticmethod
    def _ler_local_ned(ctx: Contexto) -> Optional[Tuple[float, float, float]]:
        if ctx.link.idade("LOCAL_POSITION_NED") >= 2.0:
            return None
        pos = ctx.link.obter("LOCAL_POSITION_NED")
        if pos is None:
            return None
        return float(pos.get("x", 0.0)), float(pos.get("y", 0.0)), float(pos.get("z", 0.0))

    def on_enter(self, ctx: Contexto) -> None:
        self._pos_inicial = self._ler_local_ned(ctx)
        self._percorrido = 0.0
        logger.info(
            "Iniciando DeslocarBody: dx=%.2f dy=%.2f dz=%.2f (dist=%.2f m, v=%.2f m/s).",
            self.dx,
            self.dy,
            self.dz,
            self._distancia_alvo,
            self.velocidade,
        )

    def update(self, ctx: Contexto, dt: float) -> Resultado:
        if self._distancia_alvo <= self.tolerancia:
            return Resultado.SUCESSO

        # Mede progresso real via LOCAL_POSITION_NED se disponível; caso contrário integra dt * v
        pos_atual = self._ler_local_ned(ctx)
        if self._pos_inicial is not None and pos_atual is not None:
            dist_medida = math.sqrt(
                (pos_atual[0] - self._pos_inicial[0]) ** 2
                + (pos_atual[1] - self._pos_inicial[1]) ** 2
                + (pos_atual[2] - self._pos_inicial[2]) ** 2
            )
            self._percorrido = dist_medida
        else:
            self._percorrido += self.velocidade * max(dt, 0.0)

        restante = self._distancia_alvo - self._percorrido
        if restante <= self.tolerancia:
            enviar_velocidade_body(ctx.link, 0.0, 0.0, 0.0)
            ctx.dados["ultimo_deslocamento_m"] = self._percorrido
            logger.info("DeslocarBody concluído (percorrido=%.2f m / alvo=%.2f m).", self._percorrido, self._distancia_alvo)
            return Resultado.SUCESSO

        # Direção unitária escalada pela velocidade (reduz proporcionalmente perto do fim)
        v_cmd = min(self.velocidade, max(0.15, restante))
        escala = v_cmd / self._distancia_alvo
        vx = self.dx * escala
        vy = self.dy * escala
        vz = self.dz * escala
        enviar_velocidade_body(ctx.link, vx, vy, vz)
        return Resultado.CONTINUA

    def on_exit(self, ctx: Contexto, resultado: Resultado) -> None:
        enviar_velocidade_body(ctx.link, 0.0, 0.0, 0.0)
        logger.info("Saindo de DeslocarBody (resultado=%s, percorrido=%.2f m).", resultado.name, self._percorrido)
