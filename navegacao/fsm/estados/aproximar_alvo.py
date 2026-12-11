from __future__ import annotations

import logging
import math
from typing import Optional

from navegacao.enlace.comandos import enviar_velocidade_body
from navegacao.fsm.estado import Contexto, Estado, Resultado

logger = logging.getLogger("navegacao.fsm.estados.aproximar_alvo")


def _clamp(valor: float, minimo: float, maximo: float) -> float:
    return max(minimo, min(maximo, valor))


class AproximarAlvo(Estado):
    """Controlador proporcional simples em referencial de corpo sobre o erro da percepção.

    Regras (PT18796 — Entregas 3 e 4):
      - Só age sobre detecção com `estavel == True`.
      - Zona morta para evitar oscilação ("caçando").
      - Saturação `v_max` (iniciando baixa: 0,5 m/s).
      - Perdeu o alvo por mais de `max_ciclos_perdido` ciclos -> FALHA.
      - Condição de SUCESSO: erro < `tolerancia` por `quadros_seguidos` (M) ciclos seguidos.
    """

    nome = "aproximar_alvo"

    def __init__(
        self,
        tolerancia: float = 0.20,
        quadros_seguidos: int = 5,
        kp: float = 0.5,
        v_max: float = 0.5,
        zona_morta: float = 0.05,
        max_ciclos_perdido: int = 15,
        timeout_s: float = 30.0,
    ) -> None:
        super().__init__(timeout_s=timeout_s)
        self.tolerancia = float(tolerancia)
        self.quadros_seguidos = max(1, int(quadros_seguidos))
        self.kp = float(kp)
        self.v_max = float(v_max)
        self.zona_morta = float(zona_morta)
        self.max_ciclos_perdido = max(1, int(max_ciclos_perdido))

        self._quadros_ok: int = 0
        self._ciclos_perdido: int = 0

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
        self._quadros_ok = 0
        self._ciclos_perdido = 0
        logger.info(
            "Iniciando AproximarAlvo (tol=%.2fm, M=%d, kp=%.2f, v_max=%.2fm/s, zona_morta=%.2fm).",
            self.tolerancia,
            self.quadros_seguidos,
            self.kp,
            self.v_max,
            self.zona_morta,
        )

    def update(self, ctx: Contexto, dt: float) -> Resultado:
        det = self._ler_deteccao(ctx)
        if not isinstance(det, dict) or det.get("estavel") is not True:
            self._quadros_ok = 0
            self._ciclos_perdido += 1
            enviar_velocidade_body(ctx.link, 0.0, 0.0, 0.0)
            if self._ciclos_perdido > self.max_ciclos_perdido:
                logger.warning(
                    "Alvo perdido/instável por %d ciclos (> %d). Retornando FALHA.",
                    self._ciclos_perdido,
                    self.max_ciclos_perdido,
                )
                return Resultado.FALHA
            return Resultado.CONTINUA

        self._ciclos_perdido = 0
        erro_frente = float(det.get("erro_frente", det.get("err_x", 0.0)))
        erro_lateral = float(det.get("erro_lateral", det.get("err_y", 0.0)))
        erro_norma = math.hypot(erro_frente, erro_lateral)

        if erro_norma < self.tolerancia:
            self._quadros_ok += 1
            enviar_velocidade_body(ctx.link, 0.0, 0.0, 0.0)
            if self._quadros_ok >= self.quadros_seguidos:
                ctx.dados["erro_final_aproximacao_m"] = erro_norma
                logger.info(
                    "Aproximação concluída: erro=%.3fm < %.2fm por %d quadros seguidos.",
                    erro_norma,
                    self.tolerancia,
                    self._quadros_ok,
                )
                return Resultado.SUCESSO
            return Resultado.CONTINUA

        self._quadros_ok = 0
        vx = 0.0 if abs(erro_frente) < self.zona_morta else _clamp(self.kp * erro_frente, -self.v_max, self.v_max)
        vy = 0.0 if abs(erro_lateral) < self.zona_morta else _clamp(self.kp * erro_lateral, -self.v_max, self.v_max)
        enviar_velocidade_body(ctx.link, vx, vy, 0.0)
        return Resultado.CONTINUA

    def on_exit(self, ctx: Contexto, resultado: Resultado) -> None:
        enviar_velocidade_body(ctx.link, 0.0, 0.0, 0.0)
        logger.info("Saindo de AproximarAlvo (resultado=%s).", resultado.name)
