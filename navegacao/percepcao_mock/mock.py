from __future__ import annotations

import logging
import random
import time
from typing import Any, Dict, Optional

logger = logging.getLogger("navegacao.percepcao_mock")

CENARIOS_PERCEPCAO = (
    "normal",
    "alvo_nunca_aparece",
    "alvo_some_aproximacao",
    "sempre_instavel",
    "perda_10_porcento",
)


class PercepcaoMock:
    """Gerador sintético de percepção para a Entrega 5 (PT18796).

    Implementa a mesma interface `obter_deteccao() -> Optional[dict]` que será
    usada pelo publicador de replay do colega.

    Cenários suportados:
      - `normal`: alvo aparece após `tempo_aparecer_s` e converge até erro < 0,2 m.
      - `alvo_nunca_aparece`: nunca retorna detecção (prova TIMEOUT em BuscarSerpentina).
      - `alvo_some_aproximacao`: alvo aparece na busca, mas some no meio da aproximação (prova FALHA em AproximarAlvo).
      - `sempre_instavel`: mensagens chegam continuamente com `estavel=False` (FSM ignora e dá TIMEOUT).
      - `perda_10_porcento`: descarta aleatoriamente 10% das mensagens (FSM tolera e conclui a missão).
    """

    def __init__(
        self,
        cenario: str = "normal",
        alvo: str = "ALVO_01",
        tempo_aparecer_s: float = 3.0,
        tempo_convergir_s: float = 4.0,
        tempo_sumir_apos_achar_s: float = 1.5,
        seed: int = 42,
    ) -> None:
        if cenario not in CENARIOS_PERCEPCAO:
            raise ValueError(f"Cenário inválido '{cenario}'. Use um de: {CENARIOS_PERCEPCAO}")
        self.cenario = cenario
        self.alvo = alvo
        self.tempo_aparecer_s = float(tempo_aparecer_s)
        self.tempo_convergir_s = max(0.1, float(tempo_convergir_s))
        self.tempo_sumir_apos_achar_s = float(tempo_sumir_apos_achar_s)
        self._rng = random.Random(seed)

        self._t_inicio: Optional[float] = None
        self._t_encontrado: Optional[float] = None
        self.mensagens_emitidas: int = 0
        self.mensagens_perdidas: int = 0

    def resetar(self) -> None:
        self._t_inicio = None
        self._t_encontrado = None
        self.mensagens_emitidas = 0
        self.mensagens_perdidas = 0

    def obter_deteccao(self) -> Optional[Dict[str, Any]]:
        agora = time.monotonic()
        if self._t_inicio is None:
            self._t_inicio = agora
        decorrido = agora - self._t_inicio

        # Cenário 1: alvo nunca aparece
        if self.cenario == "alvo_nunca_aparece":
            return None

        # Antes do tempo de surgimento do alvo (durante início da busca)
        if decorrido < self.tempo_aparecer_s:
            return None

        if self._t_encontrado is None:
            self._t_encontrado = agora
        dt_pos_achar = agora - self._t_encontrado

        # Cenário 2: alvo some no meio da aproximação
        if self.cenario == "alvo_some_aproximacao" and dt_pos_achar >= self.tempo_sumir_apos_achar_s:
            return None

        # Cenário 4: perda aleatória de 10% das mensagens
        if self.cenario == "perda_10_porcento" and self._rng.random() < 0.10:
            self.mensagens_perdidas += 1
            return None

        # Cenário 3: mensagem chegando sempre com estavel: False
        estavel = self.cenario != "sempre_instavel"

        fator = max(0.0, 1.0 - (dt_pos_achar / self.tempo_convergir_s))
        payload = {
            "timestamp_ms": int(time.time() * 1000),
            "target_id": self.alvo,
            "erro_frente": round(0.60 * fator, 4),
            "erro_lateral": round(-0.40 * fator, 4),
            "confidence": 0.94 if estavel else 0.72,
            "estavel": estavel,
        }
        self.mensagens_emitidas += 1
        return payload
