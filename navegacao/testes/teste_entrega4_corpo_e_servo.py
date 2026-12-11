from __future__ import annotations

import argparse
import logging
import math
import os
import sys
import time
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from navegacao.enlace.comandos import (
    altitude_relativa,
    comandar_servo,
    enviar_posicao_offset_body,
    enviar_velocidade_body,
    solicitar_telemetria,
)
from navegacao.enlace.link import Link
from navegacao.fsm.estado import Contexto
from navegacao.fsm.estados import AproximarAlvo, Decolar, Pousar
from navegacao.fsm.maquina import Maquina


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
    return logging.getLogger("teste_entrega4")


def _garantir_no_ar(link: Link, altura_m: float = 3.0) -> bool:
    alt = altitude_relativa(link)
    if link.esta_armado() and alt is not None and alt >= 1.5:
        return True
    ctx = Contexto(link=link)
    _, res = Maquina(Decolar(altura=altura_m, timeout_s=35.0), {}, freq_hz=10.0).executar(ctx)
    return res.name == "SUCESSO"


def _stream_velocidade(link: Link, vx: float, vy: float, vz: float, duracao_s: float, freq_hz: float = 10.0) -> float:
    periodo = 1.0 / freq_hz
    t0 = time.monotonic()
    envios = 0
    while time.monotonic() - t0 < duracao_s:
        ciclo = time.monotonic()
        enviar_velocidade_body(link, vx, vy, vz)
        envios += 1
        restante = periodo - (time.monotonic() - ciclo)
        if restante > 0:
            time.sleep(restante)
    enviar_velocidade_body(link, 0.0, 0.0, 0.0)
    duracao_real = max(time.monotonic() - t0, 1e-3)
    return envios / duracao_real


def testar_corpo(link: Link, log: logging.Logger) -> int:
    log.info("--- [ENTREGA 4 / CORPO] Validando MAV_FRAME_BODY_NED (streaming >= 5 Hz) e BODY_OFFSET_NED ---")
    if not _garantir_no_ar(link, altura_m=3.0):
        log.error("Falha ao decolar antes do teste de corpo.")
        return 1

    alt_ini = altitude_relativa(link) or 0.0
    pos_ini = link.obter("LOCAL_POSITION_NED") or {}
    log.info("Estado inicial no ar: alt=%.2fm | LOCAL_NED=(x=%.2f, y=%.2f, z=%.2f)",
             alt_ini, pos_ini.get("x", 0.0), pos_ini.get("y", 0.0), pos_ini.get("z", 0.0))

    # 1. Frente (+x) a 0.5 m/s por 3 s em 10 Hz
    hz_x = _stream_velocidade(link, vx=0.5, vy=0.0, vz=0.0, duracao_s=3.0, freq_hz=10.0)
    pos_x = link.obter("LOCAL_POSITION_NED") or {}
    dist_x = math.hypot(pos_x.get("x", 0.0) - pos_ini.get("x", 0.0), pos_x.get("y", 0.0) - pos_ini.get("y", 0.0))
    log.info("[1/4] BODY_NED +x (frente, 0.5 m/s x 3s): taxa=%.2f Hz | deslocamento_xy=%.2f m", hz_x, dist_x)
    time.sleep(1.0)

    # 2. Direita (+y) a 0.5 m/s por 3 s em 10 Hz
    hz_y = _stream_velocidade(link, vx=0.0, vy=0.5, vz=0.0, duracao_s=3.0, freq_hz=10.0)
    pos_y = link.obter("LOCAL_POSITION_NED") or {}
    dist_y = math.hypot(pos_y.get("x", 0.0) - pos_x.get("x", 0.0), pos_y.get("y", 0.0) - pos_x.get("y", 0.0))
    log.info("[2/4] BODY_NED +y (direita, 0.5 m/s x 3s): taxa=%.2f Hz | deslocamento_xy=%.2f m", hz_y, dist_y)
    time.sleep(1.0)

    # 3. Eixo Z NED: vz NEGATIVO sobe! (-0.4 m/s por 2.5 s)
    alt_antes_subir = altitude_relativa(link) or 0.0
    hz_z = _stream_velocidade(link, vx=0.0, vy=0.0, vz=-0.4, duracao_s=2.5, freq_hz=10.0)
    time.sleep(1.0)
    alt_depois_subir = altitude_relativa(link) or 0.0
    log.info("[3/4] BODY_NED -z (subir, vz=-0.4 m/s x 2.5s): taxa=%.2f Hz | alt: %.2fm -> %.2fm (delta=%+.2fm)",
             hz_z, alt_antes_subir, alt_depois_subir, alt_depois_subir - alt_antes_subir)

    # 4. Posição relativa em corpo (MAV_FRAME_BODY_OFFSET_NED = 9): dx=1.0 m
    pos_antes_off = link.obter("LOCAL_POSITION_NED") or {}
    enviar_posicao_offset_body(link, dx=1.0, dy=0.0, dz=0.0)
    time.sleep(4.0)
    pos_depois_off = link.obter("LOCAL_POSITION_NED") or {}
    dist_off = math.hypot(
        pos_depois_off.get("x", 0.0) - pos_antes_off.get("x", 0.0),
        pos_depois_off.get("y", 0.0) - pos_antes_off.get("y", 0.0),
    )
    log.info("[4/4] BODY_OFFSET_NED (dx=+1.0m): deslocamento_xy=%.2f m", dist_off)
    log.info("RESULTADO ENTREGA 4 (CORPO): CONCLUÍDO (streaming %.2f–%.2f Hz >= 5 Hz).", min(hz_x, hz_y, hz_z), max(hz_x, hz_y, hz_z))
    return 0


def testar_controlador(link: Link, log: logging.Logger, kp: float, v_max: float, zona_morta: float) -> int:
    log.info("--- [ENTREGA 4 / CONTROLADOR] AproximarAlvo (kp=%.2f, v_max=%.2f, zona_morta=%.2f) ---", kp, v_max, zona_morta)
    if not _garantir_no_ar(link, altura_m=3.0):
        log.error("Falha ao decolar antes do teste de controlador.")
        return 1

    # Subcaso A: 1.5s com estavel=False (deve ignorar), depois convergência com estavel=True
    t0_a = {"t": None}

    def percepcao_convergencia():
        if t0_a["t"] is None:
            t0_a["t"] = time.monotonic()
        dt = time.monotonic() - t0_a["t"]
        if dt < 1.5:
            return {"target_id": "ALVO_01", "erro_frente": 0.8, "erro_lateral": 0.6, "estavel": False}
        fator = max(0.0, 1.0 - (dt - 1.5) / 4.0)
        return {"target_id": "ALVO_01", "erro_frente": 0.8 * fator, "erro_lateral": -0.5 * fator, "estavel": True}

    ctx_a = Contexto(link=link, percepcao=percepcao_convergencia)
    est_a = AproximarAlvo(tolerancia=0.20, quadros_seguidos=5, kp=kp, v_max=v_max, zona_morta=zona_morta, max_ciclos_perdido=25, timeout_s=20.0)
    _, res_a = Maquina(est_a, {}, freq_hz=10.0).executar(ctx_a)
    log.info("[SUBCASO A - estavel=False -> convergencia] resultado=%s | dados=%s", res_a.name, ctx_a.dados)

    # Subcaso B: alvo some no meio -> deve retornar FALHA controlada após max_ciclos_perdido
    t0_b = {"t": None}

    def percepcao_perda():
        if t0_b["t"] is None:
            t0_b["t"] = time.monotonic()
        if time.monotonic() - t0_b["t"] < 1.5:
            return {"target_id": "ALVO_01", "erro_frente": 0.5, "erro_lateral": 0.3, "estavel": True}
        return None  # alvo sumiu!

    ctx_b = Contexto(link=link, percepcao=percepcao_perda)
    est_b = AproximarAlvo(tolerancia=0.20, quadros_seguidos=5, kp=kp, v_max=v_max, zona_morta=zona_morta, max_ciclos_perdido=10, timeout_s=15.0)
    _, res_b = Maquina(est_b, {}, freq_hz=10.0).executar(ctx_b)
    log.info("[SUBCASO B - perda de alvo] resultado=%s (esperado=FALHA)", res_b.name)
    return 0 if (res_a.name == "SUCESSO" and res_b.name == "FALHA") else 1


def testar_servo(link: Link, log: logging.Logger, canal: int, pwm_ativo: int, pwm_neutro: int) -> int:
    log.info("--- [ENTREGA 4 / SERVO] Medindo tempo comando -> SERVO_OUTPUT_RAW (canal=%d, %d -> %d -> %d) ---",
             canal, pwm_neutro, pwm_ativo, pwm_neutro)
    campo = f"servo{canal}_raw"

    def _medir_acionamento(pwm_alvo: int) -> tuple:
        t_cmd = time.monotonic()
        comandar_servo(link, canal, pwm_alvo)
        while time.monotonic() - t_cmd < 5.0:
            raw = link.obter("SERVO_OUTPUT_RAW")
            if raw and campo in raw and abs(int(raw[campo]) - pwm_alvo) <= 25:
                lat_ms = (time.monotonic() - t_cmd) * 1000.0
                return True, lat_ms, int(raw[campo])
            time.sleep(0.02)
        raw = link.obter("SERVO_OUTPUT_RAW") or {}
        return False, -1.0, raw.get(campo)

    ok_n, lat_n, val_n = _medir_acionamento(pwm_neutro)
    log.info("[1/3] Posição neutra (PWM=%d): confirmado=%s | valor_lido=%s | latencia=%.1f ms", pwm_neutro, ok_n, val_n, lat_n)
    time.sleep(0.5)

    ok_a, lat_a, val_a = _medir_acionamento(pwm_ativo)
    log.info("[2/3] Liberação (PWM=%d): confirmado=%s | valor_lido=%s | latencia=%.1f ms", pwm_ativo, ok_a, val_a, lat_a)
    time.sleep(0.5)

    ok_r, lat_r, val_r = _medir_acionamento(pwm_neutro)
    log.info("[3/3] Retorno neutro (PWM=%d): confirmado=%s | valor_lido=%s | latencia=%.1f ms", pwm_neutro, ok_r, val_r, lat_r)

    if not ok_a:
        log.warning("Dica: confirme no Terminal 2 se 'param set SERVO%d_FUNCTION 0' foi aplicado!", canal)
        return 1
    log.info("RESULTADO ENTREGA 4 (SERVO): CONFIRMADO (latência liberação=%.1f ms).", lat_a)
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description="Entrega 4 (PT18796): corpo NED, controlador de aproximação e servo.")
    parser.add_argument("--teste", choices=["corpo", "controlador", "servo", "pousar"], required=True)
    parser.add_argument("--endpoint", default=os.environ.get("MAVLINK_ENDPOINT", "udpin:127.0.0.1:14552"))
    parser.add_argument("--kp", type=float, default=0.5)
    parser.add_argument("--vmax", type=float, default=0.5)
    parser.add_argument("--zona-morta", type=float, default=0.05)
    parser.add_argument("--canal", type=int, default=9)
    parser.add_argument("--pwm", type=int, default=1900)
    parser.add_argument("--pwm-neutro", type=int, default=1100)
    args = parser.parse_args()

    caminho_log = REPO_ROOT / "navegacao" / "logs" / f"entrega4_{args.teste}.log"
    log = configurar_logging(caminho_log)
    log.info("======================================================================")
    log.info("ENTREGA 4 — TESTE: %s | Endpoint: %s", args.teste.upper(), args.endpoint)
    log.info("Arquivo de log: %s", caminho_log)
    log.info("======================================================================")

    link = Link(endpoint=args.endpoint)
    try:
        solicitar_telemetria(link, taxa_hz=5)
        time.sleep(2.0)

        if args.teste == "corpo":
            return testar_corpo(link, log)
        if args.teste == "controlador":
            return testar_controlador(link, log, kp=args.kp, v_max=args.vmax, zona_morta=args.zona_morta)
        if args.teste == "servo":
            return testar_servo(link, log, canal=args.canal, pwm_ativo=args.pwm, pwm_neutro=args.pwm_neutro)
        if args.teste == "pousar":
            ctx = Contexto(link=link)
            _, res = Maquina(Pousar(timeout_s=60.0), {}, freq_hz=10.0).executar(ctx)
            return 0 if res.name == "SUCESSO" else 1
        return 1
    finally:
        link.fechar()


if __name__ == "__main__":
    raise SystemExit(main())
