from __future__ import annotations

import logging
import time

from navegacao.enlace.comandos import comandar_servo
from navegacao.fsm.estado import Contexto, Estado, Resultado

logger = logging.getLogger("navegacao.fsm.estados.liberar_carga")


class LiberarCarga(Estado):
    """Aciona servo de liberação via MAV_CMD_DO_SET_SERVO.

    No ArduPilot, a saída precisa estar com `SERVOn_FUNCTION = 0`.
    Condição de SUCESSO: servo comandado e confirmado (via SERVO_OUTPUT_RAW ou tempo de acionamento).
    """

    nome = "liberar_carga"

    def __init__(
        self,
        canal: int = 9,
        pwm: int = 1900,
        tempo_acionamento_s: float = 1.0,
        tolerancia_pwm: int = 25,
        timeout_s: float = 10.0,
    ) -> None:
        super().__init__(timeout_s=timeout_s)
        self.canal = int(canal)
        self.pwm = int(pwm)
        self.tempo_acionamento_s = float(tempo_acionamento_s)
        self.tolerancia_pwm = int(tolerancia_pwm)
        self._t_comando: float = 0.0
        self._confirmado_raw: bool = False

    def on_enter(self, ctx: Contexto) -> None:
        self._t_comando = time.monotonic()
        self._confirmado_raw = False
        comandar_servo(ctx.link, self.canal, self.pwm)
        logger.info("Servo canal=%d comandado para PWM=%d.", self.canal, self.pwm)

    def update(self, ctx: Contexto, dt: float) -> Resultado:
        # Tenta confirmar pelo SERVO_OUTPUT_RAW se disponível
        if ctx.link.idade("SERVO_OUTPUT_RAW") < 2.0:
            raw = ctx.link.obter("SERVO_OUTPUT_RAW")
            if raw is not None:
                campo = f"servo{self.canal}_raw"
                if campo in raw and abs(int(raw[campo]) - self.pwm) <= self.tolerancia_pwm:
                    self._confirmado_raw = True

        decorrido = time.monotonic() - self._t_comando
        if decorrido >= self.tempo_acionamento_s:
            ctx.dados["carga_liberada"] = {
                "canal": self.canal,
                "pwm": self.pwm,
                "confirmado_servo_raw": self._confirmado_raw,
            }
            logger.info(
                "Liberação de carga concluída (canal=%d, pwm=%d, confirmado_raw=%s).",
                self.canal,
                self.pwm,
                self._confirmado_raw,
            )
            return Resultado.SUCESSO

        return Resultado.CONTINUA

    def on_exit(self, ctx: Contexto, resultado: Resultado) -> None:
        logger.info("Saindo de LiberarCarga (resultado=%s).", resultado.name)
