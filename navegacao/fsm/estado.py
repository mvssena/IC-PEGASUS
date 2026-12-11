from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum
from typing import Any, Dict, Optional


class Resultado(Enum):
    CONTINUA = 0
    SUCESSO = 1
    FALHA = 2
    TIMEOUT = 3


@dataclass
class Contexto:
    """Contexto compartilhado passado aos estados.

    Regra de desacoplamento (PT18796):
      Nenhum estado conhece o nome de outro estado.
      Estados só trocam informações intermediárias via `ctx.dados`.
    """

    link: Any
    percepcao: Optional[Any] = None
    dados: Dict[str, Any] = field(default_factory=dict)


class Estado:
    """Classe base para todos os estados da máquina de estados finitos."""

    nome: str = "base"

    def __init__(self, timeout_s: float) -> None:
        if timeout_s is None or timeout_s <= 0:
            raise ValueError(
                f"Estado '{self.nome}' exige timeout_s > 0 obrigatório (recebido: {timeout_s})."
            )
        self.timeout_s = float(timeout_s)

    def on_enter(self, ctx: Contexto) -> None:
        """Chamado uma vez ao entrar no estado."""

    def update(self, ctx: Contexto, dt: float) -> Resultado:
        """Chamado periodicamente pelo executor enquanto retornar CONTINUA."""
        return Resultado.SUCESSO

    def on_exit(self, ctx: Contexto, resultado: Resultado) -> None:
        """Chamado uma vez ao sair do estado, com o resultado final."""
