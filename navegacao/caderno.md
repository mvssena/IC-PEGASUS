# Caderno de Bordo — PT18796 (Navegação Autônoma e Execução de Missões)

## Entrega 1 — Enlace MAVLink Robusto (11/12/2026)

- **Objetivo:** Separar a comunicação MAVLink em 3 threads (`Link-Heartbeat` a 1 Hz, `Link-Leitor` como única leitora de `recv_match()` com timestamp e `idade(tipo)`, e `MainThread` da missão) garantindo proteção de envio via `threading.Lock` (`_lock`).
- **Arquivos criados:**
  - `navegacao/enlace/link.py`
  - `navegacao/testes/teste_entrega1_heartbeat.py`
  - `navegacao/testes/test_link_unitario.py` (3/3 testes unitários OK)

### Configuração do SITL para a prova
- **Firmware:** ArduCopter V4.3.8 (SITL)
- **Parâmetros obrigatórios:** `FS_GCS_ENABLE = 1` (failsafe de GCS -> RTL), `FS_GCS_TIMEOUT = 5.0 s`, `SIM_SPEEDUP = 1`, `SYSID_MYGCS = 255`.
- **Isolamento de fonte de heartbeat:** executada em instância dedicada do SITL (`tcp:127.0.0.1:5770`, sem MAVProxy) para garantir que nenhuma outra GCS mascarasse a ausência de heartbeat do script Python e que o relógio rodasse em tempo real (`RTF = 1.0x`).
- **Estado inicial em ambos os testes:** aeronave armada em `GUIDED` a ~2,7 m de altitude, com 5 s de aquecimento (5 heartbeats a 1 Hz) antes do bloqueio artificial de 10,0 s do laço principal (simulando carga de firmware na IMX500).

### Resultados das execuções (11/12/2026)

| Caso | Comando | Failsafe disparou? | Modo antes → depois | Heartbeats durante bloqueio (10 s) | Log salvo |
| --- | --- | --- | --- | --- | --- |
| **Teste A — Controle negativo (falha esperada)** | `python3 navegacao/testes/teste_entrega1_heartbeat.py --modo bloqueante --bloqueio 10 --endpoint tcp:127.0.0.1:5770` | **SIM** (`GCS Failsafe` após ~5,18 s do último HB) | `GUIDED` → `RTL` | **0** (total 8: 5 antes + 3 depois) | `navegacao/logs/entrega1_falha_bloqueante.log` |
| **Teste B — Enlace robusto (passa esperada)** | `python3 navegacao/testes/teste_entrega1_heartbeat.py --modo thread --bloqueio 10 --endpoint tcp:127.0.0.1:5770` | **NÃO** | `GUIDED` → `GUIDED` | **10** enviados por `Link-Heartbeat` a 1 Hz (total 18) | `navegacao/logs/entrega1_passa_thread.log` |

### Trechos-chave dos logs

**Caso que falha (`entrega1_falha_bloqueante.log`):**
```text
2026-12-11 12:26:19.726 [DEBUG] [MainThread] HEARTBEAT #5 enviado (sysid=255).
2026-12-11 12:26:20.728 [WARNING] [MainThread] [FASE 2] BLOQUEANDO o laço principal por 10.0 s (simulando carga IMX500)...
2026-12-11 12:26:24.904 [INFO] [Link-Leitor] Mudança de modo da aeronave: GUIDED -> RTL
2026-12-11 12:26:24.905 [WARNING] [Link-Leitor] [STATUSTEXT sev=4] GCS Failsafe
2026-12-11 12:26:30.744 [INFO] [MainThread] [FASE 2] Laço principal DESBLOQUEADO.
2026-12-11 12:26:30.746 [DEBUG] [MainThread] HEARTBEAT #6 enviado (sysid=255).
2026-12-11 12:26:30.895 [WARNING] [Link-Leitor] [STATUSTEXT sev=4] GCS Failsafe Cleared
```

**Caso que passa (`entrega1_passa_thread.log`):**
```text
2026-12-11 12:27:04.853 [WARNING] [MainThread] [FASE 2] BLOQUEANDO o laço principal por 10.0 s (simulando carga IMX500)...
2026-12-11 12:27:04.870 [DEBUG] [Link-Heartbeat] HEARTBEAT #6 enviado (sysid=255).
... (10 heartbeats consecutivos a ~1,00 Hz durante o bloqueio) ...
2026-12-11 12:27:13.913 [DEBUG] [Link-Heartbeat] HEARTBEAT #15 enviado (sysid=255).
2026-12-11 12:27:14.882 [INFO] [MainThread] [FASE 2] Laço principal DESBLOQUEADO.
2026-12-11 12:27:17.891 [INFO] [MainThread] Modo antes : GUIDED -> Modo depois : GUIDED | Failsafe: NÃO
```

### Lições técnicas registradas nos ensaios preliminares (Gazebo + MAVProxy)
1. **Mascaramento de heartbeat pelo MAVProxy:** enquanto o MAVProxy permanece com `heartbeat` ativo (`type=6`, `sysid=255`), ele continua mantendo o temporizador de GCS vivo na controladora, mascarando falhas do script Python. É obrigatório desativá-lo (`set heartbeat 0`) ou testar sem MAVProxy.
2. **Real-Time Factor (RTF) do Gazebo no WSL2:** nos ensaios acoplados ao Gazebo, o intervalo real entre heartbeats de 1 Hz da controladora foi de ~2,1–2,3 s (`RTF ≈ 0,44×`). Como `FS_GCS_TIMEOUT = 5,0 s` opera no relógio simulado, um bloqueio de 10 s reais equivale a ~4,4 s simulados; no Gazebo foi necessário `--bloqueio 15` (onde `GCS Failsafe` e `GUIDED -> RTL` também foram confirmados às 12:14:59).
3. **Pré-armamento / EKF:** tentar armar antes de `EKF3 IMU0 is using GPS` gera `Arm: Need Position Estimate`; isso reforça a necessidade da Entrega 2 (`preflight.py`).

---

## Entrega 2 — Verificação de Prontidão (`preflight.py`) e Armamento Seguro (`comandos.py`) (11/12/2026)

- **Objetivo:** Implementar verificação explícita de prontidão antes de armar (`GPS_RAW_INT`, `EKF_STATUS_REPORT`, `SYS_STATUS`, todos com `idade < 2,0 s`) com motivo legível de recusa, além da sequência segura em `comandos.py` (`set_mode("GUIDED")` confirmado por `HEARTBEAT` → `pronto_para_armar()` → `ARM` confirmado por `HEARTBEAT` + monitoramento de `STATUSTEXT`).
- **Arquivos criados:**
  - `navegacao/enlace/preflight.py`
  - `navegacao/enlace/comandos.py`
  - `navegacao/testes/teste_entrega2_preflight.py`
  - `navegacao/testes/test_entrega2_unitario.py` (9/9 testes unitários OK)

### Resultados das execuções no SITL + Gazebo (11/12/2026)

| Caso | Condição no SITL | Telemetria medida | `pronto_para_armar()` | `armar()` | Log salvo |
| --- | --- | --- | --- | --- | --- |
| **Caso de recusa (`--modo recusa`)** | `SIM_GPS_DISABLE = 1` | `fix_type=1`, `sats=3`, `eph=121 cm`, `ekf=0xa7`, `sys_falhas=0x0`, idades ≤ 0,08 s | **Reprovado** (`GPS_RAW_INT: fix_type insuficiente (1 < 3)`) | **Abortado** (`armado=False`; comando ARM não enviado) | `navegacao/logs/entrega2_preflight_recusa.log` |
| **Caso aprovado (`--modo normal`)** | `SIM_GPS_DISABLE = 0` | `fix_type=6`, `sats=10`, `eph=121 cm`, `ekf=0x33f`, `sys_falhas=0x0`, idades ≤ 0,19 s | **Aprovado** | **Confirmado** (`GUIDED` + `ARM` + `DISARM` confirmados pelo `HEARTBEAT`) | `navegacao/logs/entrega2_preflight_aprovado.log` |

### Trechos-chave dos logs

**Recusa (`entrega2_preflight_recusa.log`):**
```text
2026-12-11 13:57:10.404 [INFO] [MainThread]   [GPS_RAW_INT] idade=0.07s | fix_type=1 | sats=3 | eph=121 cm
2026-12-11 13:57:10.404 [INFO] [MainThread]   [EKF_STATUS_REPORT] idade=0.05s | flags=0xa7
2026-12-11 13:57:10.505 [INFO] [MainThread] Modo GUIDED CONFIRMADO pelo HEARTBEAT.
2026-12-11 13:57:10.507 [ERROR] [MainThread] ARMAMENTO ABORTADO pelo preflight: GPS_RAW_INT: fix_type insuficiente (1 < 3)
2026-12-11 13:57:10.508 [INFO] [MainThread] FIM DO TESTE ENTREGA 2 (modo=RECUSA) | armado=False
```

**Aprovado (`entrega2_preflight_aprovado.log`):**
```text
2026-12-11 13:57:51.761 [INFO] [MainThread]   [GPS_RAW_INT] idade=0.16s | fix_type=6 | sats=10 | eph=121 cm
2026-12-11 13:57:51.762 [INFO] [MainThread]   [EKF_STATUS_REPORT] idade=0.11s | flags=0x33f
2026-12-11 13:57:51.762 [INFO] [MainThread] [PREFLIGHT APROVADO] Pronto para armar (fix=6, sats=10, eph=121cm, ekf_flags=0x33f, sys_status=OK)
2026-12-11 13:57:52.355 [INFO] [Link-Leitor] Estado de armamento: False -> ARMADO
2026-12-11 13:57:52.373 [INFO] [MainThread] ARMAMENTO CONFIRMADO pelo HEARTBEAT (MAV_MODE_FLAG_SAFETY_ARMED).
2026-12-11 13:57:55.586 [INFO] [MainThread] DESARME CONFIRMADO pelo HEARTBEAT.
```

---

## Entrega 3 — Máquina de Estados Finitos e 6 Estados Independentes (11/12/2026)

- **Objetivo:** Implementar a classe base `Estado` (com `timeout_s > 0` obrigatório), o executor `Maquina` (tabela de transições externa e desacoplamento total entre estados), os 6 estados independentes e o executor isolado `navegacao/testes/testa_estado.py`.
- **Arquivos criados/atualizados:**
  - `navegacao/fsm/estado.py`, `navegacao/fsm/maquina.py`, `navegacao/fsm/__init__.py`
  - `navegacao/fsm/estados/`: `decolar.py`, `deslocar_body.py`, `buscar_serpentina.py`, `aproximar_alvo.py`, `liberar_carga.py`, `pousar.py`
  - `navegacao/enlace/comandos.py` (`enviar_velocidade_body`, `enviar_posicao_offset_body`, `comandar_servo`, `altitude_relativa`)
  - `navegacao/testes/testa_estado.py` e `navegacao/testes/test_entrega3_unitario.py` (21/21 testes unitários OK)

### Resultados dos testes isolados no SITL + Gazebo (`testa_estado.py`, 11/12/2026)

| Estado | Comando | Resultado | Tempo | Evidência medida no log | Log salvo |
| --- | --- | --- | --- | --- | --- |
| `Decolar` | `--estado decolar --altura 3` | **SUCESSO** | `14,931 s` | Preflight aprovado, ARM confirmado, `altitude=3,06 m` estável por `1,0 s` | `navegacao/logs/entrega3_estado_decolar.log` |
| `DeslocarBody` | `--estado deslocar --dx 2 --dy 0 --dz 0` | **SUCESSO** | `7,333 s` | `percorrido=1,76 m / alvo=2,00 m` (dentro da tolerância `0,25 m`) | `navegacao/logs/entrega3_estado_deslocar.log` |
| `BuscarSerpentina` | `--estado buscar` | **SUCESSO** | `3,057 s` | Varredura em corpo até confirmação de `ALVO_01` (`estavel=True`) salvo em `ctx.dados` | `navegacao/logs/entrega3_estado_buscar.log` |
| `AproximarAlvo` | `--estado aproximar` | **SUCESSO** | `3,375 s` | `erro=0,114 m < 0,20 m` mantido por `5` quadros seguidos | `navegacao/logs/entrega3_estado_aproximar.log` |
| `LiberarCarga` | `--estado liberar --canal 9 --pwm 1900` | **SUCESSO** | `1,009 s` | `canal=9`, `pwm=1900`, `confirmado_servo_raw=True` (via `SERVO_OUTPUT_RAW` com `SERVO9_FUNCTION=0`) | `navegacao/logs/entrega3_estado_liberar.log` |
| `Pousar` | `--estado pousar --timeout 60` | **SUCESSO** | `33,142 s` | `GUIDED -> LAND` confirmado, motores desarmados a `altitude=0,05 m` | `navegacao/logs/entrega3_estado_pousar.log` |

---

## Entrega 4 — Deslocamento em Referencial de Corpo, Controlador e Servo (11/12/2026)

- **Objetivo:** Validar comandos em `MAV_FRAME_BODY_NED` (8, máscara `0b0000111111000111`) com streaming contínuo ≥ 5 Hz, `MAV_FRAME_BODY_OFFSET_NED` (9, máscara `0b0000111111111000`), convenção de sinal do eixo `z` NED (`z` negativo sobe), controlador proporcional de `AproximarAlvo` (zona morta, saturação `v_max`, filtro `estavel == True` e perda de alvo → `FALHA`), e medição de latência do servo (`MAV_CMD_DO_SET_SERVO` com `SERVO9_FUNCTION=0`).
- **Arquivos criados:**
  - `navegacao/testes/teste_entrega4_corpo_e_servo.py`
  - `navegacao/testes/test_entrega4_unitario.py` (4/4 testes unitários OK)

### Resultados das execuções no SITL + Gazebo (11/12/2026)

| Teste | O que foi validado | Resultado | Métricas medidas | Log salvo |
| --- | --- | --- | --- | --- |
| `--teste corpo` | `BODY_NED` (`+x`, `+y`, `-z`) em streaming contínuo + `BODY_OFFSET_NED` (`dx=+1m`) | **CONCLUÍDO** | Streaming **`9,45–9,90 Hz`** (≥ 5 Hz); `-z` (`vz=-0,4 m/s`) subiu de `3,09 m` → `3,50 m` (`+0,41 m`); `BODY_OFFSET_NED` deslocou `0,61 m` | `navegacao/logs/entrega4_corpo.log` |
| `--teste controlador` | `AproximarAlvo` (`kp=0,5`, `v_max=0,5`, `zona_morta=0,05`) — Subcaso A (`estavel=False` → convergência) e Subcaso B (perda de alvo) | **PASSOU** | Subcaso A: **`SUCESSO`** (`erro=0,093 m < 0,20 m` por 5 quadros, `5,107 s`); Subcaso B: **`FALHA`** controlada após 11 ciclos perdidos (`2,566 s`) | `navegacao/logs/entrega4_controlador.log` |
| `--teste servo` | `MAV_CMD_DO_SET_SERVO` canal 9 (`1100 → 1900 → 1100`) com `SERVO9_FUNCTION=0` | **CONFIRMADO** | Neutro `1100`: `276,9 ms`; Liberação `1900`: **`502,7 ms`**; Retorno `1100`: `270,2 ms` (confirmado em `SERVO_OUTPUT_RAW`) | `navegacao/logs/entrega4_servo.log` |
| `--teste pousar` | Retorno ao solo e desarme após os ensaios | **SUCESSO** | `GUIDED -> LAND`, desarmado a `altitude=0,24 m` (`37,847 s`) | `navegacao/logs/entrega4_pousar.log` |
